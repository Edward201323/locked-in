#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "engine.h"

namespace pathtracer {

// Quick pictures by the graphics chip, one after the other, of something that moves: small ones with few samples, each of which goes on
// from the light in the one before it. How large they are follows from how much time there is, and from how long the last ones took on
// this chip, of this scene, and beside whatever else is being drawn. For one thread at a time.
class MetalPreview {
public:
    MetalPreview();
    ~MetalPreview();

    // Takes one of `world`, as large as goes into `budget` milliseconds, but not larger than `view`. `hurry`: in one go, and it is not
    // stopped. Without that the chip has it in small pieces with room for the window between them, until `stop` turns true.
    // False if it was stopped, or if the chip gave up twice; then failure() says so.
    bool take(const std::shared_ptr<const World>& world, const View& view, const Settings& settings, double budget, bool hurry, const std::atomic<bool>* stop);
    const std::string& failure() const;
    // Gives back the chip's memory, 0.3 GB for a large view. The next picture begins anew, and there is none until then.
    void releaseMemory();

    // The last picture that was taken. Blue, green, red and one byte more for each pixel, from the top left.
    int width() const;
    int height() const;
    int samples() const;  // in each of its pixels, without what is left from the pictures before
    const unsigned char* forScreen() const;

    // How long it took in milliseconds: all of it, and the chip's part.
    struct Times {
        double all = 0, chip = 0, trace = 0, filter = 0;
    };
    const Times& times() const;

private:
    struct Insides;
    std::unique_ptr<Insides> insides_;
};

}
