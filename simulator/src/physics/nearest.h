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

// How two shapes stand to each other. The normal goes from A to B, and its length is 1.
struct Nearest {
    Vec3 normal;
    double gap = 0;     // Between the shapes with their edges rounded by their margins. Negative if inside each other.
    Vec3 middle;        // Halfway between the nearest points.
    bool isDeep = false;  // So far inside each other that `normal` is only a short way out, maybe not the shortest.
};

// Up to three points of each core, in its own axes, between which the nearest points were found. A moment later they are
// most likely still between the same ones.
struct Corners {
    int count = 0;
    Vec3 ofA[3], ofB[3];
};

// How well the nearest points must be known. Round shapes take many rounds of the search, so this is where time is saved.
struct Wanted {
    double ignoredBeyond = 1e300;  // If the gap is surely more than this, the search ends. Then `gap` is only the least it can be.
    bool isLowerBoundEnough = false;      // To a ten-thousandth of the way between the cores. `gap` is never more than the real one.
};

// `guess` is a normal to start from: the one these two had a moment ago, or {0, 0, 0}. With `corners` the search starts from
// those, if there are any, and leaves there the ones it ended with.
Nearest nearest(const Placed& a, const Placed& b, Vec3 guess, const Wanted& wanted = {}, Corners* corners = nullptr);

// How far apart the shapes are along a direction, with their real edges.
double gapAlong(const Placed& a, const Placed& b, Vec3 normal);

struct Moving {
    Placed placed;
    Vec3 centre;  // What it turns about.
    Vec3 velocity, spin;

    Placed after(double seconds) const;
    // No point of the core moves faster than this about the centre.
    double maxRotationSpeed() const;
    double maxRotationSpeedAlong(Vec3 direction) const;  // Nor faster than this in the direction, whose length is 1.
};

// When two shapes that move steadily come nearer to each other than `gap`, if they do within `seconds`. `now` is how they
// stand at first, if that is known.
std::optional<double> timeUntilNearer(const Moving& a, const Moving& b, double gap, double seconds, const Nearest* atStart,
                                      Corners* corners = nullptr);

// When two shapes that come nearer to each other come nearer than `gap`. If they never do within `seconds`, when they are
// nearest. `now` is how they stand at first, farther apart than `gap`. It is a little too early sooner than too late.
double timeOfMeeting(const Moving& a, const Moving& b, double gap, double seconds, const Nearest& now, Corners& corners);

}
