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

// Turns light into the finished photograph: a little glow, darker corners, the film's curve and its grain, just as Studio
// does it (kDevelopFragment in shaders.h), down to the same grain in the same pixel. Three bytes for each pixel, from the
// top left. `threads` is as in parallel.h.
std::vector<unsigned char> develop(const Picture& picture, int threads = 0);

// How bright this much light comes out, from 0 to 1, without glow, corners and grain.
float onFilm(float light);

// The light itself, in the PFM format, for measuring.
bool writePfm(const std::string& path, const Picture& picture);

}
