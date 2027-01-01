#pragma once

#include <optional>
#include <string>
#include <vector>

#include "metal_compat.h"

namespace pathtracer {

struct HdrPicture {
    int width = 0, height = 0;
    std::vector<float3> colors;

    float3 at(int x, int y) const { return colors[static_cast<size_t>(y) * width + x]; }
};

std::optional<HdrPicture> readHdr(const std::string& path);

}
