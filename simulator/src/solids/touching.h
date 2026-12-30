#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "../math3d.h"
#include "solid.h"

struct PlacedSolid {
    PlacedSolid(std::shared_ptr<const Solid> solid, const Mat4& worldFromSolidWithoutStretch);

    std::shared_ptr<const Solid> solid;
    Mat4 worldFromSolid;
    Vec3 low, high;
};

struct Body {
    std::vector<PlacedSolid> solids;
    Vec3 low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300};

    void add(PlacedSolid solid);
    Body movedBy(Vec3 way) const;
};

// Ask about a pair always in the same order: where two just touch, the other order can give the other answer.
bool areInsideEachOther(const Body& a, const Body& b);
bool isDeeperThan(double metres, const Body& a, const Body& b);

struct Contact {
    double shareOfWay = 0;
    Vec3 away;
};
std::optional<Contact> firstContact(const Body& movingFromOutside, Vec3 way, const Body& still);
bool meetsOnTheWay(const Body& movingFromOutside, Vec3 way, const Body& still);

double metresUntilPast(const Body& body, const Body& other, Vec3 unitDirection);
