#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

#include "../scene.h"
#include "engine.h"

namespace pathtracer {

class Exposure : public Engine {
public:
    Exposure(std::shared_ptr<const World> world, const View& view, const Settings& settings);

    bool expose(int samples, const std::atomic<bool>* stop = nullptr) override;
    bool done() const override { return done_; }
    Picture picture() const override;
    std::vector<unsigned char> developedRgb() override { return develop(picture(), settings_.threads); }
    double samplesPerPixel() const override;
    float worstNoiseOutOf255() const override { return worstNoiseOutOf255_; }
    long long nonFiniteSamples() const override { return nonFiniteSamples_; }

private:
    struct Pixel {
        float3 lightSum = vec3(0);
        float brightnessSquaredSum = 0;
        uint32_t samples = 0;
    };
    struct Tile {
        int x, y, width, height;
        bool clean = false;
        float noise = 0;
    };

    void exposePixel(int x, int y, int samples);
    void exposeTile(Tile& tile, uint32_t samples);
    float estimateNoise(const Tile& tile) const;
    Pixel& pixelAt(int x, int y) { return pixels_[static_cast<size_t>(y) * view_.width + x]; }
    const Pixel& pixelAt(int x, int y) const { return pixels_[static_cast<size_t>(y) * view_.width + x]; }

    std::shared_ptr<const World> world_;
    View view_;
    Settings settings_;
    uint log2OfRandomSequenceLength_;
    const float2* coatReflectance_;
    std::vector<Pixel> pixels_;
    std::vector<Tile> tiles_;
    bool done_ = false;
    float worstNoiseOutOf255_ = 255;
    std::atomic<long long> nonFiniteSamples_{0};
};

View viewOf(Vec3 eye, Vec3 target, double verticalFovRadians, int width, int height, Vec3 up = {0, 0, 1});
View viewOf(const SceneView& scene, int width, int height);

}
