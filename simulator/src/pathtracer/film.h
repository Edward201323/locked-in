#pragma once

#include <string>
#include <vector>

#include "kernel.h"

namespace pathtracer {

// Light, pixel by pixel, from the top left.
struct Picture {
    int width = 0, height = 0;
    std::vector<float3> light;
};

// Turns light into the finished photograph, see developed() in kernel.h. Three bytes for each pixel, from the top left. `threads` is
// as in parallel.h.
std::vector<unsigned char> develop(const Picture& picture, int threads = 0);

// The light itself, in the PFM format, for measuring.
bool writePfm(const std::string& path, const Picture& picture);

}
