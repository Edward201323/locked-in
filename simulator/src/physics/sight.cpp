#include "sight.h"

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

// The part of a line that is inside a shape. It goes from 0 at its beginning to 1 at its end.
struct Within {
    double from, to;

    bool isNothing() const { return from >= to; }
    // Where it is on the side of 0 and below of something that begins at `start` and changes by `change` along the line.
    void keepBelowZero(double start, double change) {
        if (change > 0) to = std::min(to, -start / change);
        if (change < 0) from = std::max(from, -start / change);
        if (change == 0 && start > 0) to = from;
    }
    // Inside of a round thing, as if its half sides were all 1.
    void keepInRound(Vec3 start, Vec3 change) {
        const double a = dot(change, change), b = dot(start, change), c = dot(start, start) - 1;
        const double root = b * b - a * c;
        if (a == 0 ? c > 0 : root <= 0) to = from;
        if (a == 0 || root <= 0) return;
        from = std::max(from, (-b - std::sqrt(root)) / a);
        to = std::min(to, (-b + std::sqrt(root)) / a);
    }
};

bool goesThrough(const Shape& shape, Vec3 start, Vec3 way, Within within) {
    const Vec3 half = shape.half;
    switch (shape.kind) {
        case Shape::Kind::Floor:
            within.keepBelowZero(start.z, way.z);
            break;
        case Shape::Kind::Ball:
            within.keepInRound({start.x / half.x, start.y / half.y, start.z / half.z}, {way.x / half.x, way.y / half.y, way.z / half.z});
            break;
        case Shape::Kind::Cylinder:
            within.keepBelowZero(start.z - half.z, way.z);
            within.keepBelowZero(-start.z - half.z, -way.z);
            within.keepInRound({start.x / half.x, start.y / half.y, 0}, {way.x / half.x, way.y / half.y, 0});
            break;
        case Shape::Kind::Box:
        case Shape::Kind::Polytope:
            for (const Shape::Face& face : shape.faces) {
                if (within.isNothing()) return false;
                within.keepBelowZero(dot(face.plane.normal, start) - face.plane.offset, dot(face.plane.normal, way));
            }
            break;
    }
    return !within.isNothing();
}

}

Sight::Sight(const World& world, Vec3 eye) : eye_(eye) {
    seen_.reserve(world.pieceCount());
    for (int piece = 0; piece < world.pieceCount(); ++piece) {
        const Placed placed = world.placed(piece);
        const bool hasEnd = placed.shape->kind != Shape::Kind::Floor;
        const Vec3 middle = placed.position - eye;
        seen_.push_back({world.bodyOfPiece(piece), placed.shape, placed.turn, intoAxesOf(placed.turn, middle * -1), middle,
                         hasEnd ? placed.shape->coreReach + 2 * placed.shape->margin : INFINITY});
    }
}

bool Sight::isHidden(Vec3 point, int bodyA, int bodyB) const {
    const double kLeftOutMetres = 0.001;  // At the point. What only touches there as well does not hide it.
    const Vec3 way = point - eye_;
    const double square = dot(way, way), far = std::sqrt(square);
    if (far <= kLeftOutMetres) return false;
    const double end = 1 - kLeftOutMetres / far;
    return std::any_of(seen_.begin(), seen_.end(), [&](const Seen& piece) {
        if (piece.body == bodyA || piece.body == bodyB) return false;
        const Vec3 aside = way * std::clamp(dot(piece.middle, way) / square, 0.0, 1.0) - piece.middle;
        if (dot(aside, aside) > piece.reach * piece.reach) return false;
        return goesThrough(*piece.shape, piece.eye, intoAxesOf(piece.turn, way), {0, end});
    });
}

}
