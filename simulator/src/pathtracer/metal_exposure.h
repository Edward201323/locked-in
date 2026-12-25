#pragma once

#include <memory>
#include <string>

#include "engine.h"

namespace pathtracer {

// Takes a picture on the graphics chip, with its ray tracing hardware. It runs the same lines of kernel.h as Exposure and draws
// the same random numbers, so with the same settings both come to the same picture, noise and all.
//
// What only depends on the machine and the arm's shapes is made once and kept: the programs, and for each shape a structure
// that finds its triangles. For each picture there is only a small one more, of where the shapes stand.
class MetalExposure : public Engine {
public:
    // Whether this Mac can do it; if not, or if SO101_NO_METAL is set, `why` says so. The first call takes a moment: it
    // compiles the programs.
    static bool available(std::string* why = nullptr);
    // Makes the structures for a world's shapes ahead of time.
    static void prepare(const World& world);
    // The chip's memory for a picture is kept for the next one, a gigabyte for a large one. This gives it back.
    static void releaseMemory();

    MetalExposure(std::shared_ptr<const World> world, const View& view, const Settings& settings);
    ~MetalExposure() override;

    bool expose(int samples, const std::atomic<bool>* stop = nullptr) override;
    bool done() const override;
    Picture picture() const override;  // unless the settings say raw, without most of its noise; see "Taking out the noise" in trace.metal
    std::vector<unsigned char> print() override;
    // The same into memory that is there already, and in the order the screen has its colours: blue, green, red and one byte more.
    // False if there is no picture, see failure().
    bool print(std::vector<unsigned char>& forScreen);
    // From then on expose() comes back after about so many milliseconds, also in the middle of its samples, and goes on with them the next
    // time: some views need a quarter of a minute for them, and meanwhile there is something to show. The picture stays the same in the
    // end. It takes the first samples, the same for every pixel, in one go all the same.
    void comeBackAfter(double ms);
    double samplesPerPixel() const override;
    std::string failure() const override;
    float noise() const override;
    long long lost() const override;

    // How long the chip worked on it: all samples, and the last print's filter and developing. In milliseconds.
    struct Times {
        double samples = 0, filter = 0, develop = 0;
    };
    Times times() const;

    // The nearest thing each ray hits, and whether it hits any, as World says it; for checking one against the other.
    struct RayHit {
        World::Hit hit;
        bool blocked;
    };
    static std::vector<RayHit> intersect(const World& world, const std::vector<Ray>& rays);

private:
    struct Insides;
    std::unique_ptr<Insides> insides_;
};

}
