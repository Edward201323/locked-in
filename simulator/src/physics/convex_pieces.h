#pragma once

#include <atomic>
#include <cstdint>
#include <vector>

#include "hull.h"

namespace physics {

struct ConvexPieces {
    std::vector<Hull> hulls;
    double farthestOff = 0;  // How far one of them stands out of the mesh, at most. In metres.
};

// Cuts a mesh into convex pieces that leave its hollows free, at most 40 of them. It has to be closed, and its triangles go
// round to the left when seen from outside. `corners` has three points for each. One that is convex stays one piece. For
// a mesh of many triangles it takes seconds. Once it is called off it ends soon, with pieces that are no good.
ConvexPieces convexPiecesOf(const std::vector<Vec3>& points, const std::vector<uint32_t>& corners,
                            const std::atomic<bool>& isCalledOff);

}
