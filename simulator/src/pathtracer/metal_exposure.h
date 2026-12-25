#pragma once

#include <memory>
#include <string>

#include "engine.h"

namespace pathtracer {

class MetalExposure : public Engine {
public:
    struct Times {
        double samples = 0, filter = 0, develop = 0;
    };
    struct RayHit {
        World::Hit hit;
        bool isBlocked;
    };

    static bool available(std::string* why = nullptr);
    static void loadShapes(const World& world);
    static void releaseMemory();
    static std::vector<RayHit> intersect(const World& world, const std::vector<Ray>& rays);

    MetalExposure(std::shared_ptr<const World> world, const View& view, const Settings& settings);
    ~MetalExposure() override;

    void setMaxExposeMilliseconds(double milliseconds);
    bool expose(int samples, const std::atomic<bool>* stop = nullptr) override;
    bool done() const override;
    Picture picture() const override;
    std::vector<unsigned char> developedRgb() override;
    bool developBgra(std::vector<unsigned char>& bgra);
    double samplesPerPixel() const override;
    std::string failure() const override;
    float worstNoiseOutOf255() const override;
    long long nonFiniteSamples() const override;
    Times times() const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> implementation_;
};

}
