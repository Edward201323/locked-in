#include "film.h"

#include <algorithm>
#include <cmath>
#include <fstream>

#include "parallel.h"
#include "shader_types.h"

namespace pathtracer {

namespace {

class DownscaledLight {
public:
    DownscaledLight(const Picture& picture, int cellPixels, int threads)
        : cellPixels_(cellPixels),
          columns_(cellsToCover(picture.width, cellPixels)),
          rows_(cellsToCover(picture.height, cellPixels)),
          averages_(static_cast<size_t>(columns_) * rows_) {
        inParallel(rows_, threads, [&](int row) {
            for (int column = 0; column < columns_; ++column) {
                averages_[static_cast<size_t>(row) * columns_ + column] = averageOfCell(picture, column, row);
            }
        });
    }

    float3 interpolatedAt(float x, float y) const {
        const float cellX = clamp(x / cellPixels_ - 0.5f, 0, static_cast<float>(columns_ - 1));
        const float cellY = clamp(y / cellPixels_ - 0.5f, 0, static_cast<float>(rows_ - 1));
        const int left = static_cast<int>(cellX);
        const int top = static_cast<int>(cellY);
        const int right = std::min(left + 1, columns_ - 1);
        const int bottom = std::min(top + 1, rows_ - 1);
        const float3 upper = mix(cellAt(left, top), cellAt(right, top), cellX - left);
        const float3 lower = mix(cellAt(left, bottom), cellAt(right, bottom), cellX - left);
        return mix(upper, lower, cellY - top);
    }

    std::vector<float4> averagesAndCounts(const Picture& picture) const {
        std::vector<float4> cells;
        for (int row = 0; row < rows_; ++row) {
            for (int column = 0; column < columns_; ++column) {
                const int across = std::min(cellPixels_, picture.width - column * cellPixels_);
                const int down = std::min(cellPixels_, picture.height - row * cellPixels_);
                cells.push_back(simd::make_float4(cellAt(column, row), static_cast<float>(across * down)));
            }
        }
        return cells;
    }

private:
    float3 averageOfCell(const Picture& picture, int column, int row) const {
        const int left = column * cellPixels_;
        const int top = row * cellPixels_;
        const int right = std::min(left + cellPixels_, picture.width);
        const int bottom = std::min(top + cellPixels_, picture.height);
        float3 sum = vec3(0);
        for (int y = top; y < bottom; ++y) {
            for (int x = left; x < right; ++x) sum += picture.light[static_cast<size_t>(y) * picture.width + x];
        }
        return sum / static_cast<float>((right - left) * (bottom - top));
    }

    float3 cellAt(int column, int row) const { return averages_[static_cast<size_t>(row) * columns_ + column]; }

    int cellPixels_, columns_, rows_;
    std::vector<float3> averages_;
};

}

int farBloomCellPixels(int width, int height) { return nearBloomCellPixels(width, height) * kNearCellsPerFarCell; }

std::vector<float4> coarseLight(const Picture& picture, int threads) {
    return DownscaledLight(picture, farBloomCellPixels(picture.width, picture.height), threads).averagesAndCounts(picture);
}

std::vector<unsigned char> develop(const Picture& picture, int threads, const Sensor& sensor) {
    const int width = picture.width;
    const int height = picture.height;
    std::vector<unsigned char> rgb(static_cast<size_t>(width) * height * 3);
    if (rgb.empty()) return rgb;
    const int nearCellPixels = nearBloomCellPixels(width, height);
    const DownscaledLight nearBloom(picture, nearCellPixels, threads);
    const DownscaledLight farBloom(picture, nearCellPixels * kNearCellsPerFarCell, threads);
    const bool isOfSensor = changesPicture(sensor);
    inParallel(height, threads, [&](int y) {
        for (int x = 0; x < width; ++x) {
            const size_t pixel = static_cast<size_t>(y) * width + x;
            const float3 bloom =
                0.5f * (nearBloom.interpolatedAt(x + 0.5f, y + 0.5f) + farBloom.interpolatedAt(x + 0.5f, y + 0.5f));
            const float3 light = picture.light[pixel];
            const uint column = static_cast<uint>(x), row = static_cast<uint>(y);
            const float3 color = isOfSensor ? developPixelOfSensor(light, bloom, column, row, width, height, sensor) : developPixel(light, bloom, column, row, width, height);
            for (int channel = 0; channel < 3; ++channel) {
                rgb[pixel * 3 + channel] = static_cast<unsigned char>(clamp(color[channel] + 0.5f, 0, 255));
            }
        }
    });
    return rgb;
}

bool writePfm(const std::string& path, const Picture& picture) {
    const char* const kLittleEndian = "-1.0";
    std::ofstream file(path, std::ios::binary);
    file << "PF\n" << picture.width << " " << picture.height << "\n" << kLittleEndian << "\n";
    std::vector<float> row(static_cast<size_t>(picture.width) * 3);
    for (int y = picture.height - 1; y >= 0; --y) {
        for (int x = 0; x < picture.width; ++x) {
            const float3 light = picture.light[static_cast<size_t>(y) * picture.width + x];
            row[x * 3] = light.x;
            row[x * 3 + 1] = light.y;
            row[x * 3 + 2] = light.z;
        }
        file.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size() * sizeof(float)));
    }
    return static_cast<bool>(file);
}

}
