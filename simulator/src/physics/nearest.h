#pragma once

#include <optional>

#include "shape.h"

namespace physics {

struct Placed {
    const Shape* shape = nullptr;
    Vec3 position;
    Mat3 turn;

    Vec3 farthest(Vec3 direction) const { return position + turn * shape->farthest(intoAxesOf(turn, direction)); }
    Vec3 farthestOfCore(Vec3 direction) const {
        return position + turn * shape->farthestOfCore(intoAxesOf(turn, direction));
    }
};

struct Nearest {
    Vec3 normal;
    double gap = 0;
    Vec3 middle;
    bool isDeep = false;
};

struct StartingCorners {
    int count = 0;
    Vec3 ofA[3], ofB[3];
};

struct SearchLimits {
    double ignoredBeyond = 1e300;
    bool isLowerBoundEnough = false;
};

Nearest nearest(const Placed& a, const Placed& b, Vec3 guess, const SearchLimits& limits = {}, StartingCorners* corners = nullptr);

double gapAlong(const Placed& a, const Placed& b, Vec3 normal);

struct MovingShape {
    Placed placed;
    Vec3 centre;
    Vec3 velocity, spin;

    Placed after(double seconds) const;
    double maxCoreSpeedFromSpin() const;
    double maxCoreSpeedFromSpinAlong(Vec3 direction) const;
};

std::optional<double> timeUntilNearer(const MovingShape& a, const MovingShape& b, double gap, double seconds, const Nearest* atStart,
                                      StartingCorners* corners = nullptr);

double timeOfMeeting(const MovingShape& a, const MovingShape& b, double gap, double seconds, const Nearest& now, StartingCorners& corners);

}
