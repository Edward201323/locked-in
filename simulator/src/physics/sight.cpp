#include "sight.h"

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

// The part of a line that is inside a shape. It goes from 0 at its beginning to 1 at its end.
struct Interval {
    double from, to;

    bool isEmpty() const { return from >= to; }
    // Where it is on the side of 0 and below of something that begins at `start` and changes by `change` along the line.
    void clipToBelowZero(double start, double change) {
        if (change > 0) to = std::min(to, -start / change);
        if (change < 0) from = std::max(from, -start / change);
        if (change == 0 && start > 0) to = from;
    }
    // Inside of a round thing, as if its half sides were all 1.
    void clipToUnitCircle(Vec3 start, Vec3 change) {
        const double a = dot(change, change), b = dot(start, change), c = dot(start, start) - 1;
        const double root = b * b - a * c;
        if (a == 0 ? c > 0 : root <= 0) to = from;
        if (a == 0 || root <= 0) return;
        from = std::max(from, (-b - std::sqrt(root)) / a);
        to = std::min(to, (-b + std::sqrt(root)) / a);
    }
};

bool hitsShape(const Shape& shape, Vec3 start, Vec3 direction, Interval interval) {
    const Vec3 half = shape.half;
    switch (shape.kind) {
        case Shape::Kind::Floor:
            interval.clipToBelowZero(start.z, direction.z);
            break;
        case Shape::Kind::Ball:
            interval.clipToUnitCircle({start.x / half.x, start.y / half.y, start.z / half.z}, {direction.x / half.x, direction.y / half.y, direction.z / half.z});
            break;
        case Shape::Kind::Cylinder:
            interval.clipToBelowZero(start.z - half.z, direction.z);
            interval.clipToBelowZero(-start.z - half.z, -direction.z);
            interval.clipToUnitCircle({start.x / half.x, start.y / half.y, 0}, {direction.x / half.x, direction.y / half.y, 0});
            break;
        case Shape::Kind::Box:
        case Shape::Kind::Polytope:
            for (const Shape::Face& face : shape.faces) {
                if (interval.isEmpty()) return false;
                interval.clipToBelowZero(dot(face.plane.normal, start) - face.plane.offset, dot(face.plane.normal, direction));
            }
            break;
    }
    return !interval.isEmpty();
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
    const double kIgnoredMetresAtPoint = 0.001;  // At the point. What only touches there as well does not hide it.
    const Vec3 direction = point - eye_;
    const double square = dot(direction, direction), far = std::sqrt(square);
    if (far <= kIgnoredMetresAtPoint) return false;
    const double end = 1 - kIgnoredMetresAtPoint / far;
    return std::any_of(seen_.begin(), seen_.end(), [&](const Seen& piece) {
        if (piece.body == bodyA || piece.body == bodyB) return false;
        const Vec3 aside = direction * std::clamp(dot(piece.middle, direction) / square, 0.0, 1.0) - piece.middle;
        if (dot(aside, aside) > piece.reach * piece.reach) return false;
        return hitsShape(*piece.shape, piece.eye, intoAxesOf(piece.turn, direction), {0, end});
    });
}

}
