#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "film.h"
#include "world.h"

namespace pathtracer {

struct Settings {
    int samples = 0;       // for every pixel; 0: until the picture is clean
    float noise = 1.0f;    // how clean that is: the noise that may be left, in steps of the finished picture's 255
    uint32_t seed = 0;     // another seed makes another picture of the same scene, with other noise
    int mostBounces = 24;  // a path ends after this many surfaces, if chance did not end it before
    int threads = 0;       // 0: one for each processor
    bool raw = false;      // true: whatever noise is left stays in the picture
    bool evenly = true;    // samples that fill each other's gaps; false: independent ones, see evenlyFor() in kernel.h
};

// The order for evenlyFor(): for a number of samples known beforehand, so that all of them together lie evenly, and else for blocks
// of 64.
inline uint orderFor(const Settings& settings) {
    if (settings.samples <= 0) return 6;
    uint order = 0;
    while (order < 16 && (1 << order) < settings.samples) ++order;
    return order;
}

// A picture being taken: the light of all samples so far, for as long as one likes to go on. There are two of these: Exposure,
// on the processor, which is the reference, and MetalExposure on the graphics chip.
class Engine {
public:
    virtual ~Engine() = default;

    // Up to so many samples more in each pixel that still needs them. False once there is nothing left to do. When `stop` turns
    // true it comes back early, and what it had not got to stays as it was.
    virtual bool expose(int samples, const std::atomic<bool>* stop = nullptr) = 0;
    virtual bool done() const = 0;

    virtual Picture picture() const = 0;            // the light, before it is developed
    virtual std::vector<unsigned char> print() = 0; // the finished photograph of what there is so far, see develop()
    virtual double samplesPerPixel() const = 0;     // on average: calm parts of the picture need fewer
    virtual float noise() const = 0;                // what is left of it in the finished picture, from 0 to 255, in the worst part not yet clean
    virtual long long lost() const = 0;             // samples left out because they were not a number: none, if all is right
    // Why it cannot go on, or empty. Then there is no picture, however far it had got, and another engine has to take it.
    virtual std::string failure() const { return {}; }
};

}
