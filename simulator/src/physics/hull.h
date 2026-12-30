#pragma once

#include <array>
#include <vector>

#include "mass.h"
#include "shape.h"

namespace physics {

struct Hull {
    Vec3 middle;
    std::vector<Plane> sides;
    Mass massPerDensity;
};

Hull hullAround(std::vector<Vec3> points);

using Triangle = std::array<Vec3, 3>;
std::vector<Triangle> hullTrianglesAround(std::vector<Vec3> points);

ShapePtr shapeOf(const Hull& hull, Vec3 stretch = {1, 1, 1});

}
