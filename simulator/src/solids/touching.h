#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "../math3d.h"
#include "solid.h"

// Whether things are inside each other, and how far one can move until it meets another. All with their real triangles.

struct PlacedSolid {
    PlacedSolid(std::shared_ptr<const Solid> solid, const Mat4& worldFromSolid);

    std::shared_ptr<const Solid> solid;
    Mat4 worldFromSolid;  // Without any stretching.
    Vec3 low, high;       // Around it, in the world.
};

// One thing, which can have several solids: an SO-101 has 17.
struct Body {
    std::vector<PlacedSolid> solids;
    Vec3 low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300};

    void add(PlacedSolid solid);
    Body movedBy(Vec3 way) const;
};

// For two things at the very same place it does not matter which comes first, only that it is always the same one.
bool areInsideEachOther(const Body& a, const Body& b);
bool isDeeperThan(double metres, const Body& a, const Body& b);

struct Contact {
    double shareOfWay = 0;  // From 0 to 1.
    Vec3 away;              // From the thing that stands still, straight out of its surface. Its length is 1.
};
// Where `moving` first meets `still` on a straight way, if it does. Only for things that are not inside each other yet.
std::optional<Contact> firstContact(const Body& moving, Vec3 way, const Body& still);
bool meetsOnTheWay(const Body& moving, Vec3 way, const Body& still);

// How far `body` would have to go in a direction, whose length is 1, until it is out of `other` and past it.
double metresUntilPast(const Body& body, const Body& other, Vec3 direction);
