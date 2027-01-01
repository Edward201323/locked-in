#include "exposure.h"

#include <algorithm>
#include <cmath>

#include "automatic_exposure.h"
#include "camera_ray.h"
#include "parallel.h"
#include "path.h"
#include "shader_types.h"

namespace pathtracer {

namespace {

uint microseconds(double seconds) { return static_cast<uint>(std::llround(seconds * 1e6)); }

void describeSensor(View& view, const CameraLens& lens) {
    const CameraExposure& exposure = lens.exposure;
    const CameraNoise& noise = lens.noise;
    view.sensor.exposure = std::clamp(1.0f, static_cast<float>(exposure.leastTimes), static_cast<float>(exposure.mostTimes));
    view.sensor.electronsAtWhite = static_cast<float>(noise.electronsAtWhite);
    view.sensor.ownElectrons = static_cast<float>(noise.ownElectrons);
    view.sensor.gain = static_cast<float>(noise.gain);
    view.sensor.pixelsAcross = static_cast<float>(lens.width);
    view.sensor.noiseNumber = noise.seed * 2654435761u + view.worldMicroseconds;
    view.automatic = {static_cast<float>(exposure.leastTimes), static_cast<float>(exposure.mostTimes), static_cast<float>(exposure.aimsAtGrey),
                      static_cast<float>(exposure.settlesInSeconds)};
}

}

View viewOf(Vec3 eye, Vec3 target, double verticalFovRadians, int width, int height, Vec3 up) {
    const Vec3 forward = normalize(target - eye);
    const Vec3 right = normalize(cross(forward, up));
    const Vec3 above = cross(right, forward);
    const double halfHeightAtOneMetre = std::tan(verticalFovRadians / 2);
    View view;
    view.eye = toFloat(eye);
    view.forward = toFloat(forward);
    view.right = toFloat(right * (halfHeightAtOneMetre * width / height));
    view.up = toFloat(above * halfHeightAtOneMetre);
    view.width = width;
    view.height = height;
    return view;
}

View viewOf(const SceneView& scene, int width, int height) {
    View view = viewOf(scene.eye, scene.target, scene.verticalFovRadians, width, height, scene.up);
    if (!scene.lens) return view;
    const CameraLens& lens = *scene.lens;
    view.isBent = 1;
    view.lensRadiusMetres = static_cast<float>(lens.blur.apertureRadiusMetres);
    view.focusMetres = static_cast<float>(lens.blur.sharpAtMetres);
    view.shutterSeconds = static_cast<float>(lens.blur.shutterSeconds);
    view.worldMicroseconds = microseconds(scene.worldSeconds);
    view.cameraMicroseconds = microseconds(scene.cameraSeconds);
    view.cameraNumber = scene.cameraNumber;
    describeSensor(view, lens);
    view.right = normalize(view.right) * static_cast<float>(lens.width / (2 * lens.focalX));
    view.up = normalize(view.up) * static_cast<float>(lens.height / (2 * lens.focalY));
    view.middleOfLens = vec2(static_cast<float>(lens.middleX / lens.width), static_cast<float>(lens.middleY / lens.height));
    const double corner = cornerRadius(lens), cornerCosine = std::cos(std::atan(slopeAt(lens, corner)));
    view.cornerRadiusSquared = static_cast<float>(corner * corner);
    view.cornerCosine = static_cast<float>(cornerCosine);
    view.sinePerRadius[0] = view.radiusPerSine[0] = 1;
    for (int i = 1; i <= kLensSteps; ++i) {
        const double share = static_cast<double>(i) / kLensSteps, radius = corner * std::sqrt(share);
        const double angle = std::acos(1 - (1 - cornerCosine) * share);
        view.sinePerRadius[i] = static_cast<float>(std::sin(std::atan(slopeAt(lens, radius))) / radius);
        view.radiusPerSine[i] = static_cast<float>(radiusAt(lens, std::tan(angle)) / std::sin(angle));
    }
    return view;
}

Exposure::Exposure(std::shared_ptr<const World> world, const View& view, const Settings& settings)
    : world_(std::move(world)),
      view_(view),
      settings_(settings),
      log2OfRandomSequenceLength_(log2OfRandomSequenceLength(settings)),
      coatReflectance_(coatReflectanceTable().data()),
      pixels_(static_cast<size_t>(view.width) * view.height) {
    const int tilePixels = kTilePixels;
    for (int y = 0; y < view.height; y += tilePixels) {
        for (int x = 0; x < view.width; x += tilePixels) {
            tiles_.push_back({x, y, std::min(tilePixels, view.width - x), std::min(tilePixels, view.height - y)});
        }
    }
    done_ = tiles_.empty();
}

void Exposure::exposePixel(int x, int y, int samples) {
    const uint column = static_cast<uint>(x);
    const uint row = static_cast<uint>(y);
    Pixel& pixel = pixelAt(x, y);
    for (int i = 0; i < samples; ++i) {
        Random random =
            settings_.usesBlueNoise
                ? zOrderBlueNoiseRandomFor(column, row, pixel.samples, settings_.seed, log2OfRandomSequenceLength_)
                : randomFor(column, row, pixel.samples, settings_.seed);
        const Ray ray = cameraRay(view_, column, row, random);
        const float3 light =
            tracePath(*world_, world_->room, coatReflectance_, ray, random, settings_.mostBounces).light;
        const float brightness = luminance(light);
        ++pixel.samples;
        if (!isfinite(brightness)) {
            ++nonFiniteSamples_;
            continue;
        }
        pixel.lightSum += light;
        pixel.brightnessSquaredSum += brightness * brightness;
    }
}

float Exposure::estimateNoise(const Tile& tile) const {
    double varianceSum = 0;
    for (int y = tile.y; y < tile.y + tile.height; ++y) {
        for (int x = tile.x; x < tile.x + tile.width; ++x) {
            const Pixel& pixel = pixelAt(x, y);
            const double count = pixel.samples;
            if (count < 2) return 255;
            const double mean = luminance(pixel.lightSum) / count;
            const double sampleVariance = std::max(pixel.brightnessSquaredSum / count - mean * mean, 0.0);
            const double varianceOfMean = sampleVariance / (count - 1);
            const double slope = noiseOnFilmOutOf255(1, static_cast<float>(mean), view_.sensor.exposure);
            varianceSum += varianceOfMean * slope * slope;
        }
    }
    return static_cast<float>(std::sqrt(varianceSum / (tile.width * tile.height)));
}

void Exposure::exposeTile(Tile& tile, uint32_t samples) {
    const bool untilClean = rendersUntilClean(settings_);
    const uint32_t before = pixelAt(tile.x, tile.y).samples;
    const uint32_t maxSamples = untilClean ? kMaxSamplesPerPixel : static_cast<uint32_t>(settings_.samplesPerPixel);
    const uint32_t after = std::min(before + samples, maxSamples);
    for (int y = tile.y; y < tile.y + tile.height; ++y) {
        for (int x = tile.x; x < tile.x + tile.width; ++x) exposePixel(x, y, static_cast<int>(after - before));
    }
    tile.noise = estimateNoise(tile);
    const bool noiseIsLow = after >= kMinSamplesToEstimateNoise && tile.noise <= settings_.allowedNoiseOutOf255;
    tile.clean = after >= maxSamples || (untilClean && noiseIsLow);
}

bool Exposure::expose(int samples, const std::atomic<bool>* stop) {
    if (done_) return false;
    std::vector<Tile*> uncleanTiles;
    for (Tile& tile : tiles_) {
        if (!tile.clean) uncleanTiles.push_back(&tile);
    }
    std::atomic<bool> stopped{false};
    inParallel(static_cast<int>(uncleanTiles.size()), settings_.threads, [&](int i) {
        if (stop && *stop) stopped = true;
        if (!stopped) exposeTile(*uncleanTiles[i], static_cast<uint32_t>(samples));
    });
    worstNoiseOutOf255_ = 0;
    done_ = true;
    for (const Tile& tile : tiles_) {
        if (tile.clean) continue;
        worstNoiseOutOf255_ = max(worstNoiseOutOf255_, tile.noise);
        done_ = false;
    }
    return !done_;
}

Picture Exposure::picture() const {
    Picture picture{view_.width, view_.height, std::vector<float3>(pixels_.size())};
    for (size_t i = 0; i < pixels_.size(); ++i) {
        picture.light[i] = pixels_[i].lightSum / static_cast<float>(std::max(pixels_[i].samples, 1u));
    }
    return picture;
}

std::vector<unsigned char> Exposure::developedRgb() {
    const Picture seen = picture();
    Sensor sensor = view_.sensor;
    if (isAutomatic(view_.automatic)) {
        const std::vector<float4> cells = coarseLight(seen, settings_.threads);
        sensor.exposure = exposureFor({cells.data(), seen.width, seen.height, farBloomCellPixels(seen.width, seen.height)}, view_.automatic);
    }
    return develop(seen, settings_.threads, sensor);
}

double Exposure::samplesPerPixel() const {
    if (pixels_.empty()) return 0;
    double sum = 0;
    for (const Pixel& pixel : pixels_) sum += pixel.samples;
    return sum / static_cast<double>(pixels_.size());
}

}
