#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

#include "engine.h"

namespace pathtracer {

// What the camera sees first in each pixel, for a denoiser: averages over all samples, but for the thing, which is that of the
// first sample.
struct Features {
    std::vector<float3> color, normal;
    std::vector<float> away;  // kFar where there is nothing
    std::vector<int> thing;   // see Seen
};

// Takes a picture on the processor. The reference that every faster way of doing this is held against: it leaves nothing
// out and adds nothing that is not there.
//
//     Exposure exposure(world, view, settings);
//     while (exposure.expose(16)) {}
//     writePng(path, w, h, develop(exposure.picture()));
class Exposure : public Engine {
public:
    Exposure(std::shared_ptr<const World> world, const View& view, const Settings& settings);

    bool expose(int samples, const std::atomic<bool>* stop = nullptr) override;
    bool done() const override { return done_; }
    Picture picture() const override;  // the light as it was found: there is no filter here
    std::vector<unsigned char> print() override { return develop(picture(), settings_.threads); }
    double samplesPerPixel() const override;
    float noise() const override { return noise_; }
    long long lost() const override { return lost_; }
    Features features() const;

    int width() const { return view_.width; }
    int height() const { return view_.height; }

private:
    struct Pixel {
        float3 light = vec3(0), color = vec3(0), normal = vec3(0);
        float squares = 0, nearness = 0;
        uint32_t samples = 0;
        int thing = kNothing;
    };
    struct Tile {
        int x, y, width, height;
        bool clean = false;
        float noise = 0;
    };

    void exposeTile(const Tile& tile, int samples);
    float noiseIn(const Tile& tile) const;

    std::shared_ptr<const World> world_;
    View view_;
    Settings settings_;
    std::vector<Pixel> pixels_;
    std::vector<Tile> tiles_;
    bool done_ = false;
    float noise_ = 255;
    std::atomic<long long> lost_{0};
};

// The view from `eye` towards `target` with z up, like Studio's camera (cameraOf in gl_tools.h).
View viewOf(Vec3 eye, Vec3 target, double verticalFov, int width, int height);

}
