#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

#include "film.h"
#include "world.h"

namespace pathtracer {

struct Settings {
    int samples = 0;       // for every pixel; 0: until the picture is clean, see kCleanNoise in exposure.cpp
    uint32_t seed = 0;     // another seed makes another picture of the same scene, with other noise
    int mostBounces = 24;  // a path ends after this many surfaces, if chance did not end it before
    int threads = 0;       // 0: one for each processor
};

// What the camera sees first in each pixel, for a denoiser: averages over all samples, but for the thing, which is that of the
// first sample.
struct Features {
    std::vector<float3> color, normal;
    std::vector<float> away;  // kFar where there is nothing
    std::vector<int> thing;   // see Seen
};

// A picture being taken: the light of all samples so far, for as long as one likes to go on. The reference that every
// faster way of doing this is held against: it leaves nothing out and adds nothing that is not there.
//
//     Exposure exposure(world, view, settings);
//     while (exposure.expose(16)) {}
//     writePng(path, w, h, develop(exposure.picture()));
class Exposure {
public:
    Exposure(std::shared_ptr<const World> world, const View& view, const Settings& settings);

    // Up to so many samples more in each pixel that still needs them. False once there is nothing left to do. When `stop` turns
    // true it comes back early, and what it had not got to stays as it was.
    bool expose(int samples, const std::atomic<bool>* stop = nullptr);

    bool done() const { return done_; }
    Picture picture() const;
    Features features() const;
    double samplesPerPixel() const;       // on average: calm parts of the picture need fewer
    float noise() const { return noise_; }  // what is left of it in the finished picture, from 0 to 255, in the worst part not yet clean
    long long lost() const { return lost_; }  // samples left out because they were not a number: none, if all is right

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
