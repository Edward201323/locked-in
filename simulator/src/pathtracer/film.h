#pragma once

#include <string>
#include <vector>

#include "film_curve.h"

namespace pathtracer {

struct Picture {
    int width = 0, height = 0;
    std::vector<float3> light;
};

inline int nearGlowCellPixels(int width, int height) {
    const long kMaxPixelsStudioDrawsAtTwiceTheSize = 1500000;
    return static_cast<long>(width) * height <= kMaxPixelsStudioDrawsAtTwiceTheSize ? 16 : 32;
}
const int kNearCellsPerFarCell = 4;

std::vector<unsigned char> develop(const Picture& picture, int threads = 0);

bool writePfm(const std::string& path, const Picture& picture);

}
