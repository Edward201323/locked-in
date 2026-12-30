#include "hollow.h"

#include <array>
#include <cmath>

namespace physics {

namespace {

Mass massPerDensityOf(const Shape& shape) { return {shape.volume, shape.centreOfMass, shape.inertiaPerDensity}; }

// What is left of a shape when the one that fills its hollow is taken out.
Mass massWithoutHollow(const Shape& whole, const Shape& hollow, double hollowHeight, double density) {
    return together(ofDensity(density, massPerDensityOf(whole)), ofDensity(-density, movedBy(massPerDensityOf(hollow), {{0, 0, hollowHeight}, {}})));
}

// A post between two heights. Its outline goes round to the left when seen from above.
Piece wallPostOn(const std::array<Vec3, 4>& outline, double low, double high, const Material& material) {
    Vec3 middle = (outline[0] + outline[1] + outline[2] + outline[3]) * 0.25;
    middle.z = (low + high) / 2;
    std::vector<Plane> planes = {{{0, 0, 1}, (high - low) / 2}, {{0, 0, -1}, (high - low) / 2}};
    for (size_t k = 0; k < outline.size(); ++k) {
        const Vec3 way = outline[(k + 1) % outline.size()] - outline[k], across = normalize(cross(way, {0, 0, 1}));
        planes.push_back({across, dot(across, outline[k] - middle)});
    }
    return {polytope(planes), {middle, {}}, material};
}

}

BodyPlan cup(Vec3 size, double wall, const Material& material) {
    const int kSides = 32;
    const auto onOutline = [&](double inwards, int side) {
        const double angle = 2 * M_PI * side / kSides;
        return Vec3{(size.x / 2 - inwards) * std::cos(angle), (size.y / 2 - inwards) * std::sin(angle), 0};
    };
    const double bottom = -size.z / 2;
    BodyPlan plan;
    // One round disc below all of it, so that a cup that stands touches at one place and one that lies can roll.
    plan.pieces.push_back({cylinder({size.x, size.y, wall}), {{0, 0, bottom + wall / 2}, {}}, material});
    for (int side = 0; side < kSides; ++side) {
        plan.pieces.push_back(wallPostOn({onOutline(0, side), onOutline(0, side + 1), onOutline(wall, side + 1), onOutline(wall, side)},
                                     bottom + wall, size.z / 2, material));
    }
    const Vec3 inside{size.x - 2 * wall, size.y - 2 * wall, size.z - wall};
    plan.mass = massWithoutHollow(*cylinder(size), *cylinder(inside), wall / 2, material.density);
    return plan;
}

BodyPlan bin(Vec3 size, double wall, const Material& material) {
    const double bottom = -size.z / 2, high = size.z - wall;
    BodyPlan plan;
    const auto add = [&](Vec3 sides, Vec3 middle) { plan.pieces.push_back({box(sides), {middle, {}}, material}); };
    add({size.x, size.y, wall}, {0, 0, bottom + wall / 2});
    for (const int side : {-1, 1}) {
        add({size.x, wall, high}, {0, side * (size.y - wall) / 2, wall / 2});
        add({wall, size.y - 2 * wall, high}, {side * (size.x - wall) / 2, 0, wall / 2});
    }
    const Vec3 inside{size.x - 2 * wall, size.y - 2 * wall, high};
    plan.mass = massWithoutHollow(*box(size), *box(inside), wall / 2, material.density);
    return plan;
}

}
