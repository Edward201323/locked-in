#pragma once

#include <memory>
#include <vector>

#include "rigid.h"

namespace physics {

struct Plane {
    Vec3 normal;  // Its length is 1. Inside is where dot(normal, point) <= offset.
    double offset = 0;
};

// A convex shape in its own axes, with its middle at the origin. Sizes are whole sides, as in a scene.
//
// For the search for the nearest points each shape has a core: itself, drawn in by its margin on all sides. Shapes that
// touch or are a little inside each other still have cores that are apart, and only for those is the search exact.
struct Shape {
    enum class Kind { Floor, Ball, Cylinder, Box, Polytope };

    struct Face {
        Plane plane;
        int first = 0, count = 0;  // Its corners in faceCorners. Side k goes from corner k to the next, in faceSides.
    };

    Kind kind = Kind::Box;
    Vec3 half, coreHalf;  // From the middle to the sides.
    double margin = 0;
    double smallestSide = 0;
    double coreReach = 0;  // How far the core goes from the origin.
    double reach = 0;      // And how far the shape itself does.

    // Only for boxes and polytopes.
    std::vector<Vec3> corners, coreCorners;
    std::vector<Face> faces;
    std::vector<int> faceCorners;
    std::vector<Plane> faceSides;  // They stand on the face and look away from it.

    double volume = 0;
    Vec3 centreOfMass;
    Mat3 inertiaPerDensity;  // About the centre of mass.

    bool isRoundBall() const { return kind == Kind::Ball && half.x == half.y && half.y == half.z; }

    // The point that is farthest in a direction in the shape's own axes. Not for the floor, which has no end.
    Vec3 farthest(Vec3 direction) const { return farthestOf(half, corners, direction); }
    Vec3 farthestOfCore(Vec3 direction) const { return farthestOf(coreHalf, coreCorners, direction); }

private:
    Vec3 farthestOf(Vec3 halves, const std::vector<Vec3>& points, Vec3 direction) const;
};

using ShapePtr = std::shared_ptr<const Shape>;

ShapePtr box(Vec3 size);
ShapePtr ball(Vec3 size);      // Not round if its sides differ: the Build page allows that.
ShapePtr cylinder(Vec3 size);  // Its axis is z. Its ends are ellipses if x and y differ.
ShapePtr table(Vec3 size, double cornerRadius);
ShapePtr floorBelow();  // Everything below z = 0.

// The space inside all of the planes, which must have an end and hold the origin. This is where the convex pieces of an
// STL part go in: one plane for each flat side. The time it takes grows with the cube of their number.
ShapePtr polytope(const std::vector<Plane>& planes);

}
