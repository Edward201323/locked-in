#include "film.h"

#include <algorithm>
#include <cmath>
#include <fstream>

#include "parallel.h"

namespace pathtracer {

namespace {

const float kExposure = 1.12f;

// The picture made smaller: the average of each square of so many pixels.
struct Blurred {
    int cell, width, height;
    std::vector<float3> average;

    Blurred(const Picture& picture, int size, int threads)
        : cell(size), width((picture.width + size - 1) / size), height((picture.height + size - 1) / size), average(static_cast<size_t>(width) * height) {
        inParallel(height, threads, [&](int row) {
            for (int column = 0; column < width; ++column) {
                const int right = std::min((column + 1) * cell, picture.width), bottom = std::min((row + 1) * cell, picture.height);
                float3 sum = vec3(0);
                for (int y = row * cell; y < bottom; ++y) {
                    for (int x = column * cell; x < right; ++x) sum += picture.light[static_cast<size_t>(y) * picture.width + x];
                }
                average[static_cast<size_t>(row) * width + column] = sum / static_cast<float>((right - column * cell) * (bottom - row * cell));
            }
        });
    }

    float3 at(float x, float y) const {
        const float u = clamp(x / cell - 0.5f, 0, static_cast<float>(width - 1)), v = clamp(y / cell - 0.5f, 0, static_cast<float>(height - 1));
        const int left = static_cast<int>(u), top = static_cast<int>(v), right = std::min(left + 1, width - 1), bottom = std::min(top + 1, height - 1);
        auto cellAt = [&](int column, int row) { return average[static_cast<size_t>(row) * width + column]; };
        return mix(mix(cellAt(left, top), cellAt(right, top), u - left), mix(cellAt(left, bottom), cellAt(right, bottom), u - left), v - top);
    }
};

// Three independent random numbers, each the sum of two and so more often small than large.
float3 grainAt(uint32_t x, uint32_t y) {
    uint32_t a = x * 1664525u + 1013904223u, b = y * 1013904223u + 1013904223u, c = 7u * 2654435761u + 1013904223u;
    a += b * c, b += c * a, c += a * b;
    a ^= a >> 16, b ^= b >> 16, c ^= c >> 16;
    a += b * c, b += c * a, c += a * b;
    auto number = [](uint32_t v) { return static_cast<float>(v >> 16) / 65536.0f + static_cast<float>(v & 65535u) / 65536.0f - 1.0f; };
    return vec3(number(a), number(b), number(c));
}

}

float onFilm(float light) {
    const float bent = std::pow(max(light * kExposure, 0), 1.45f), print = bent / (bent + 0.60f);
    return print > 0.0031308f ? 1.055f * std::pow(print, 1 / 2.4f) - 0.055f : 12.92f * print;
}

std::vector<unsigned char> develop(const Picture& picture, int threads) {
    const int width = picture.width, height = picture.height;
    std::vector<unsigned char> out(static_cast<size_t>(width) * height * 3);
    if (out.empty()) return out;
    // Studio draws small windows at twice their size, and there the glow reaches half as far.
    const int scale = static_cast<long>(width) * height <= 1500000 ? 2 : 1;
    const Blurred near(picture, 32 / scale, threads), far(picture, 128 / scale, threads);
    inParallel(height, threads, [&](int y) {
        for (int x = 0; x < width; ++x) {
            const size_t pixel = static_cast<size_t>(y) * width + x;
            const float3 glow = 0.5f * (near.at(x + 0.5f, y + 0.5f) + far.at(x + 0.5f, y + 0.5f));
            float3 light = mix(picture.light[pixel], glow, 0.025f);
            const float offX = ((x + 0.5f) / width - 0.5f) * width / height, offY = (y + 0.5f) / height - 0.5f;
            light /= square(1 + 0.16f * (offX * offX + offY * offY));
            const float3 noise = grainAt(static_cast<uint32_t>(x), static_cast<uint32_t>(height - 1 - y));
            const float3 grain = vec3(noise.x) * 0.8f + noise.yzx * 0.45f;
            for (int channel = 0; channel < 3; ++channel) {
                const float value = onFilm(light[channel]) * 255 + grain[channel] * 0.9f;
                out[pixel * 3 + channel] = static_cast<unsigned char>(clamp(value + 0.5f, 0, 255));
            }
        }
    });
    return out;
}

bool writePfm(const std::string& path, const Picture& picture) {
    std::ofstream file(path, std::ios::binary);
    file << "PF\n" << picture.width << " " << picture.height << "\n-1.0\n";  // from the bottom row up, least significant byte first
    std::vector<float> row(static_cast<size_t>(picture.width) * 3);
    for (int y = picture.height - 1; y >= 0; --y) {
        for (int x = 0; x < picture.width; ++x) {
            const float3 light = picture.light[static_cast<size_t>(y) * picture.width + x];
            row[x * 3] = light.x, row[x * 3 + 1] = light.y, row[x * 3 + 2] = light.z;
        }
        file.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size() * sizeof(float)));
    }
    return static_cast<bool>(file);
}

}
