#pragma once

#include <cstdint>

#include "nearest.h"

namespace physics {

struct ContactPoint {
    uint32_t feature = 0;  // Which corner or edge makes it, so that it is known again in the next step.
    Vec3 onA, onB;
    double gap = 0;  // Along the normal. Negative inside each other.
};

struct ContactPoints {
    static constexpr int kMost = 8;

    Vec3 normal;  // From A to B.
    ContactPoint points[kMost];
    int count = 0;
};

// Where two shapes touch, or would touch if they came nearer by up to `farthestGap`. One point holds a ball, a flat side
// needs its corners.
ContactPoints contactPoints(const Placed& a, const Placed& b, const Nearest& nearest, double farthestGap);

// Whether a cylinder lies on its round side or stands on its rim there, rather than on an end.
bool isOnRoundSide(const Placed& placed, Vec3 normal);

}
