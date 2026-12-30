#pragma once

#include <array>
#include <vector>

#include "mass.h"
#include "shape.h"

namespace physics {

// What a thin film pulled tight around some points would make: flat sides, and none of them hollow.
struct Hull {
    Vec3 middle;               // Inside it, in the axes of the points.
    std::vector<Plane> sides;  // Around the middle.
    Mass massPerDensity;       // In the axes of the points, as if it was full.
};

// All of the points are in it. It has so few sides that `polytope` is quick. So a thing with many flat sides keeps the
// large ones, and where it is round its hull stands out a little. Points in one plane or on one line get a millimetre of
// thickness.
Hull hullAround(std::vector<Vec3> points);

// The film itself, as triangles that go round to the left when seen from outside. What stands out by less than 0.02 % of
// the size is left out.
using Triangle = std::array<Vec3, 3>;
std::vector<Triangle> hullTrianglesAround(std::vector<Vec3> points);

// Around the middle of the hull, which moves to middle times stretch.
ShapePtr shapeOf(const Hull& hull, Vec3 stretch = {1, 1, 1});

}
