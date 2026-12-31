#include "grab_shapes.h"

#include <algorithm>
#include <cmath>

int zeroThenOutwards(int i) { return (i % 2 ? 1 : -1) * ((i + 1) / 2); }

double secondsAlong(double metres) {
    const double kMetresPerSecond = 0.06;
    return std::max(0.25, std::fabs(metres) / kMetresPerSecond);
}

double gapBetween(const std::vector<physics::Placed>& some, const std::vector<physics::Placed>& others, double enough) {
    double least = enough;
    for (const physics::Placed& a : some) {
        for (const physics::Placed& b : others) {
            const bool isFloor = b.shape->kind == physics::Shape::Kind::Floor;
            if (!isFloor && length(a.position - b.position) - a.shape->reach - b.shape->reach > least) continue;
            least = std::min(least, physics::nearest(a, b, {0, 0, 0}, {least, false}).gap);
        }
    }
    return least;
}

double farthest(const std::vector<physics::Placed>& pieces, Vec3 direction) {
    double most = -1e9;
    for (const physics::Placed& piece : pieces) most = std::max(most, dot(piece.farthest(direction), direction));
    return most;
}

std::vector<physics::Placed> moved(std::vector<physics::Placed> pieces, const physics::Pose& by) {
    const physics::Mat3 turn = mat3Of(by.turn);
    for (physics::Placed& piece : pieces) piece = {piece.shape, by.position + turn * piece.position, turn * piece.turn};
    return pieces;
}

physics::Mat3 pointingDown(Vec3 across) { return {across, cross(kUp, across), kUp}; }

Vec3 lowestOf(const std::vector<physics::Placed>& pieces) {
    Vec3 lowest{0, 0, 1e9};
    for (const physics::Placed& piece : pieces) {
        const Vec3 point = piece.farthest(kUp * -1);
        if (point.z < lowest.z) lowest = point;
    }
    return lowest;
}

bool isRound(const std::vector<physics::Placed>& thing) {
    using Kind = physics::Shape::Kind;
    return std::any_of(thing.begin(), thing.end(), [](const physics::Placed& piece) {
        return piece.shape->kind == Kind::Ball || (piece.shape->kind == Kind::Cylinder && std::fabs(piece.turn.z.z) < 0.7);
    });
}

double headingOf(const physics::Pose& hand) {
    const double kLeastLevelShare = 0.2;
    const Vec3 sideways = mat3Of(hand.turn).x;
    return std::hypot(sideways.x, sideways.y) > kLeastLevelShare ? std::atan2(sideways.y, sideways.x) : 0;
}
