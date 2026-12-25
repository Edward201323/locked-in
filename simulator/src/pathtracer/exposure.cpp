#include "exposure.h"

#include <algorithm>
#include <cmath>

#include "parallel.h"

namespace pathtracer {

namespace {

const int kTile = 16;

// A picture is clean when the noise left in each tile is no more than the settings allow. The film's own grain is 0.5. The noise is guessed from the samples themselves, and from few of them the guess is poor.
const uint32_t kFewestSamples = 64, kMostSamples = 16384;

}

View viewOf(Vec3 eye, Vec3 target, double verticalFov, int width, int height) {
    const Vec3 forward = normalize(target - eye), right = normalize(cross(forward, {0, 0, 1})), up = cross(right, forward);
    const double reach = std::tan(verticalFov / 2);
    return {toFloat(eye), toFloat(forward), toFloat(right * (reach * width / height)), toFloat(up * reach), width, height, 0, 1};
}

Exposure::Exposure(std::shared_ptr<const World> world, const View& view, const Settings& settings)
    : world_(std::move(world)), view_(view), settings_(settings), pixels_(static_cast<size_t>(view.width) * view.height) {
    for (int y = 0; y < view.height; y += kTile) {
        for (int x = 0; x < view.width; x += kTile) {
            tiles_.push_back({x, y, std::min(kTile, view.width - x), std::min(kTile, view.height - y)});
        }
    }
    done_ = tiles_.empty();
}

void Exposure::exposeTile(const Tile& tile, int samples) {
    const float2* gloss = glossTable().data();
    const uint order = orderFor(settings_);
    for (int y = tile.y; y < tile.y + tile.height; ++y) {
        for (int x = tile.x; x < tile.x + tile.width; ++x) {
            Pixel& pixel = pixels_[static_cast<size_t>(y) * view_.width + x];
            for (int i = 0; i < samples; ++i) {
                Random random = settings_.evenly ? evenlyFor(static_cast<uint>(x), static_cast<uint>(y), pixel.samples, settings_.seed, order)
                                                 : randomFor(static_cast<uint>(x), static_cast<uint>(y), pixel.samples, settings_.seed);
                const Ray ray = cameraRay(view_, static_cast<uint>(x), static_cast<uint>(y), random);
                const Seen seen = tracePath(*world_, world_->room, gloss, ray, random, settings_.mostBounces);
                const float brightness = luminance(seen.light);
                ++pixel.samples;
                if (!isfinite(brightness)) {
                    ++lost_;
                    continue;
                }
                if (pixel.samples == 1) pixel.thing = seen.thing;
                pixel.color += seen.matte + seen.mirror, pixel.normal += seen.normal, pixel.nearness += 1 / seen.away;
                pixel.light += seen.light;
                pixel.squares += brightness * brightness;
            }
        }
    }
}

// The usual error of the tile's pixels in the finished picture, from how far their samples were apart.
float Exposure::noiseIn(const Tile& tile) const {
    double sum = 0;
    for (int y = tile.y; y < tile.y + tile.height; ++y) {
        for (int x = tile.x; x < tile.x + tile.width; ++x) {
            const Pixel& pixel = pixels_[static_cast<size_t>(y) * view_.width + x];
            const double count = pixel.samples;
            if (count < 2) return 255;
            const double mean = luminance(pixel.light) / count, variance = std::max(pixel.squares / count - mean * mean, 0.0) / (count - 1);
            const double slope = filmSlope(static_cast<float>(mean));
            sum += variance * slope * slope;
        }
    }
    return static_cast<float>(std::sqrt(sum / (tile.width * tile.height)));
}

bool Exposure::expose(int samples, const std::atomic<bool>* stop) {
    if (done_) return false;
    std::vector<int> unfinished;
    for (size_t i = 0; i < tiles_.size(); ++i) if (!tiles_[i].clean) unfinished.push_back(static_cast<int>(i));
    std::atomic<bool> stopped{false};
    inParallel(static_cast<int>(unfinished.size()), settings_.threads, [&](int i) {
        if (stopped || (stop && *stop)) {
            stopped = true;
            return;
        }
        Tile& tile = tiles_[unfinished[i]];
        const uint32_t before = pixels_[static_cast<size_t>(tile.y) * view_.width + tile.x].samples;
        const uint32_t most = settings_.samples > 0 ? static_cast<uint32_t>(settings_.samples) : kMostSamples;
        const uint32_t now = std::min(before + static_cast<uint32_t>(samples), most);
        exposeTile(tile, static_cast<int>(now - before));
        tile.noise = noiseIn(tile);
        tile.clean = now >= most || (settings_.samples <= 0 && now >= kFewestSamples && tile.noise <= settings_.noise);
    });
    noise_ = 0;
    for (const Tile& tile : tiles_) if (!tile.clean) noise_ = max(noise_, tile.noise);
    done_ = std::all_of(tiles_.begin(), tiles_.end(), [](const Tile& tile) { return tile.clean; });
    return !done_;
}

Picture Exposure::picture() const {
    Picture picture{view_.width, view_.height, std::vector<float3>(pixels_.size())};
    for (size_t i = 0; i < pixels_.size(); ++i) picture.light[i] = pixels_[i].light / static_cast<float>(std::max(pixels_[i].samples, 1u));
    return picture;
}

Features Exposure::features() const {
    Features features;
    for (const Pixel& pixel : pixels_) {
        const float count = static_cast<float>(std::max(pixel.samples, 1u));
        features.color.push_back(pixel.color / count);
        features.normal.push_back(length(pixel.normal) > 0 ? normalize(pixel.normal) : vec3(0));
        features.away.push_back(min(count / max(pixel.nearness, 1e-20f), kFar));
        features.thing.push_back(pixel.thing);
    }
    return features;
}

double Exposure::samplesPerPixel() const {
    double sum = 0;
    for (const Pixel& pixel : pixels_) sum += pixel.samples;
    return pixels_.empty() ? 0 : sum / static_cast<double>(pixels_.size());
}

}
