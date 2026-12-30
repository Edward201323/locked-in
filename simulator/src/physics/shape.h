#pragma once

#include <memory>
#include <vector>

#include "rigid.h"

namespace physics {

struct Plane {
    Vec3 normal;
    double offset = 0;
};

struct Shape {
    enum class Kind { Floor, Ball, Cylinder, Box, Polytope };

    struct Face {
        Plane plane;
        int first = 0, count = 0;
    };

    Kind kind = Kind::Box;
    Vec3 half, coreHalf;
    double margin = 0;
    double smallestSide = 0;
    double coreReach = 0;
    double reach = 0;

    std::vector<Vec3> corners, coreCorners;
    std::vector<Face> faces;
    std::vector<int> faceCorners;
    std::vector<Plane> faceSides;

    double volume = 0;
    Vec3 centreOfMass;
    Mat3 inertiaPerDensity;

    bool isRoundBall() const { return kind == Kind::Ball && half.x == half.y && half.y == half.z; }

    Vec3 farthest(Vec3 direction) const { return farthestOf(half, corners, direction); }
    Vec3 farthestOfCore(Vec3 direction) const { return farthestOf(coreHalf, coreCorners, direction); }

private:
    Vec3 farthestOf(Vec3 halves, const std::vector<Vec3>& points, Vec3 direction) const;
};

using ShapePtr = std::shared_ptr<const Shape>;

ShapePtr box(Vec3 size);
ShapePtr ball(Vec3 size);
ShapePtr cylinder(Vec3 size);
ShapePtr table(Vec3 size, double cornerRadius);
ShapePtr floorBelow();

ShapePtr polytope(const std::vector<Plane>& planes);

}
