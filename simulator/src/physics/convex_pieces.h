#pragma once

#include <atomic>
#include <cstdint>
#include <vector>

#include "hull.h"

namespace physics {

struct ConvexPieces {
    std::vector<Hull> hulls;
    double maxDeviationMetres = 0;
};

ConvexPieces convexPiecesOf(const std::vector<Vec3>& points, const std::vector<uint32_t>& corners,
                            const std::atomic<bool>& isCancelled);

}
