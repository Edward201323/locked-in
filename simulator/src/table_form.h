#pragma once

#include <vector>

#include "math3d.h"

// The measures of a table. A low one is a slab. One that is high enough to use the room under it is a top on four legs,
// with a frame below the top, and open between them. What it weighs, how it touches and how it is drawn all come from here.
// In the table's own axes, with its middle at the origin.
struct TableForm {
    struct Block {
        Vec3 size, middle;
    };
    Block top;                 // Its corners are round.
    std::vector<Block> stand;  // The four legs and then the four sides of the frame. A slab has none.

    bool isOpenBelow() const { return !stand.empty(); }
    double undersideZ() const { return top.middle.z - top.size.z / 2; }
};

constexpr double kLowestOpenTableMetres = 0.40;

TableForm tableFormOf(Vec3 size);

double tableCornerRadiusMetres(Vec3 size);
double volumeOf(const TableForm& form);

// The outline of a table seen from above in its own axes. Negative over the table.
double distanceFromTableOutline(Vec3 tableSize, double x, double y);

// How deep a point in the table's axes is in it. Minus how far it is from the table if it is outside.
double depthInTop(const TableForm& form, Vec3 point);
double depthInStand(const TableForm& form, Vec3 point);
