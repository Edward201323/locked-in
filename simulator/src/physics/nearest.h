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

struct Corners {
    int count = 0;
    Vec3 ofA[3], ofB[3];
};

struct Wanted {
    double ignoredBeyond = 1e300;
    bool isLowerBoundEnough = false;
};

Nearest nearest(const Placed& a, const Placed& b, Vec3 guess, const Wanted& wanted = {}, Corners* corners = nullptr);

double gapAlong(const Placed& a, const Placed& b, Vec3 normal);

struct Moving {
    Placed placed;
    Vec3 centre;
    Vec3 velocity, spin;

    Placed after(double seconds) const;
    double maxPointSpeedFromSpin() const;
    double maxPointSpeedFromSpinAlong(Vec3 direction) const;
};

std::optional<double> timeUntilNearer(const Moving& a, const Moving& b, double gap, double seconds, const Nearest* atStart,
                                      Corners* corners = nullptr);

double timeOfMeeting(const Moving& a, const Moving& b, double gap, double seconds, const Nearest& now, Corners& corners);

}
