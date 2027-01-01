#pragma once

#include <string>
#include <vector>

#include "film_curve.h"

namespace pathtracer {

struct Picture {
    int width = 0, height = 0;
    std::vector<float3> light;
};

inline int cellsToCover(int pixels, int cellPixels) { return (pixels + cellPixels - 1) / cellPixels; }
inline size_t cellsToCover(int width, int height, int cellPixels) {
    return static_cast<size_t>(cellsToCover(width, cellPixels)) * cellsToCover(height, cellPixels);
}

const int kMinNearBloomCellPixels = 16;

inline int nearBloomCellPixels(int width, int height) {
    const long kMaxPixelsStudioDrawsAtTwiceTheSize = 1500000;
    const bool isSmall = static_cast<long>(width) * height <= kMaxPixelsStudioDrawsAtTwiceTheSize;
    return isSmall ? kMinNearBloomCellPixels : 2 * kMinNearBloomCellPixels;
}

int farBloomCellPixels(int width, int height);

std::vector<unsigned char> develop(const Picture& picture, int threads = 0, const Sensor& sensor = {});
std::vector<float4> coarseLight(const Picture& picture, int threads = 0);

bool writePfm(const std::string& path, const Picture& picture);

}
