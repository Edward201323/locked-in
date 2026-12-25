#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "film.h"
#include "world.h"

namespace pathtracer {

struct Settings {
    int samplesPerPixel = 0;
    float allowedNoiseOutOf255 = 1.0f;
    uint32_t seed = 0;
    int mostBounces = 24;
    int threads = 0;
    bool skipsNoiseFilter = false;
    bool usesBlueNoise = true;
};

const uint32_t kMinSamplesToEstimateNoise = 64;
const uint32_t kMaxSamplesPerPixel = 16384;

inline bool rendersUntilClean(const Settings& settings) { return settings.samplesPerPixel <= 0; }

inline uint log2OfRandomSequenceLength(const Settings& settings) {
    const int kLengthIfSampleCountIsUnknown = 64;
    const int samples = rendersUntilClean(settings) ? kLengthIfSampleCountIsUnknown : settings.samplesPerPixel;
    uint log2Length = 0;
    while (log2Length < 16 && (1 << log2Length) < samples) ++log2Length;
    return log2Length;
}

class Engine {
public:
    virtual ~Engine() = default;

    virtual bool expose(int samples, const std::atomic<bool>* stop = nullptr) = 0;
    virtual bool done() const = 0;

    virtual Picture picture() const = 0;
    virtual std::vector<unsigned char> developedRgb() = 0;
    virtual double samplesPerPixel() const = 0;
    virtual float worstNoiseOutOf255() const = 0;
    virtual long long nonFiniteSamples() const = 0;
    virtual std::string failure() const { return {}; }
};

}
