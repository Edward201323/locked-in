#include "nearest.h"

#include <algorithm>

namespace physics {

namespace {

// A point of the space of differences: one of A's core less one of B's.
struct SupportPoint {
    Vec3 difference, onA, onB;
};

// Where a point, a segment or a triangle of such corners is nearest to the origin: a mix of up to three of them.
struct ConvexMix {
    int count = 0;
    int indices[3]{};  // Their indices go up.
    double weights[3]{};
};

ConvexMix nearestOfSegment(const SupportPoint* corners, int i, int j) {
    const Vec3 a = corners[i].difference, along = corners[j].difference - a;
    const double size = dot(along, along), share = size > 0 ? -dot(a, along) / size : 0;
    if (share <= 0) return {1, {i}, {1}};
    if (share >= 1) return {1, {j}, {1}};
    return {2, {i, j}, {1 - share, share}};
}

ConvexMix nearestOfTriangle(const SupportPoint* corners, int i, int j, int k) {
    const Vec3 a = corners[i].difference, b = corners[j].difference, c = corners[k].difference;
    const Vec3 ab = b - a, ac = c - a;
    const double d1 = -dot(ab, a), d2 = -dot(ac, a);
    if (d1 <= 0 && d2 <= 0) return {1, {i}, {1}};
    const double d3 = -dot(ab, b), d4 = -dot(ac, b);
    if (d3 >= 0 && d4 <= d3) return {1, {j}, {1}};
    const double shareC = d1 * d4 - d3 * d2;
    if (shareC <= 0 && d1 >= 0 && d3 <= 0) return nearestOfSegment(corners, i, j);
    const double d5 = -dot(ab, c), d6 = -dot(ac, c);
    if (d6 >= 0 && d5 <= d6) return {1, {k}, {1}};
    const double shareB = d5 * d2 - d1 * d6;
    if (shareB <= 0 && d2 >= 0 && d6 <= 0) return nearestOfSegment(corners, i, k);
    const double shareA = d3 * d6 - d5 * d4;
    if (shareA <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return nearestOfSegment(corners, j, k);
    const double sum = shareA + shareB + shareC;
    if (!(sum > 0)) return nearestOfSegment(corners, i, j);
    return {3, {i, j, k}, {shareA / sum, shareB / sum, shareC / sum}};
}

ConvexMix nearestOfUpToThree(const SupportPoint* corners, int count) {
    if (count == 1) return {1, {0}, {1}};
    return count == 2 ? nearestOfSegment(corners, 0, 1) : nearestOfTriangle(corners, 0, 1, 2);
}

template <typename Pick>
Vec3 mixed(const SupportPoint* corners, const ConvexMix& mix, Pick pick) {
    Vec3 sum;
    for (int i = 0; i < mix.count; ++i) sum = sum + pick(corners[mix.indices[i]]) * mix.weights[i];
    return sum;
}
Vec3 pointOf(const SupportPoint* corners, const ConvexMix& mix) {
    return mixed(corners, mix, [](const SupportPoint& corner) { return corner.difference; });
}

// An empty mix if the origin is inside.
ConvexMix nearestOfTetrahedron(const SupportPoint* corners) {
    const int faces[4][4] = {{0, 1, 2, 3}, {0, 1, 3, 2}, {0, 2, 3, 1}, {1, 2, 3, 0}};
    const auto at = [&](int i) { return corners[i].difference; };
    ConvexMix best;
    double least = 1e300;
    for (const auto& [i, j, k, opposite] : faces) {
        const Vec3 normal = cross(at(j) - at(i), at(k) - at(i));
        const double origin = -dot(normal, at(i)), inner = dot(normal, at(opposite) - at(i));
        const bool isFlat = std::fabs(inner) <= 1e-12 * length(normal) * length(at(opposite) - at(i));
        if (!isFlat && origin * inner > 0) continue;
        const ConvexMix mix = nearestOfTriangle(corners, i, j, k);
        const Vec3 nearestPoint = pointOf(corners, mix);
        if (dot(nearestPoint, nearestPoint) < least) {
            least = dot(nearestPoint, nearestPoint);
            best = mix;
        }
    }
    return best;
}

struct CoreGap {
    bool areSeparate = false;
    Vec3 fromBToA;  // Between the nearest points.
    double distance = 0;
    Vec3 onA, onB;
};

bool isRoundCylinder(const Shape& shape) { return shape.kind == Shape::Kind::Cylinder && shape.half.x == shape.half.y; }
// Its core is a point or has flat sides.
bool hasPointOrFlatCore(const Shape& shape) {
    return shape.kind == Shape::Kind::Box || shape.kind == Shape::Kind::Polytope || shape.isRoundBall();
}
bool isSame(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

// The point of a cylinder's core that is nearest to a point.
Vec3 nearestOnCylinder(const Placed& placed, Vec3 point) {
    const Vec3 half = placed.shape->coreHalf, local = intoAxesOf(placed.turn, point - placed.position);
    const double around = std::sqrt(local.x * local.x + local.y * local.y), share = around > half.x ? half.x / around : 1;
    return placed.position + placed.turn * Vec3{local.x * share, local.y * share, std::clamp(local.z, -half.z, half.z)};
}

// The point of a cylinder's core that is nearest to a straight edge, which is nearest to it at about `share` of its length.
Vec3 nearestOnCylinderToEdge(const Placed& cylinder, Vec3 from, Vec3 to, double share, double tolerance) {
    const double around = cylinder.shape->coreHalf.x, end = cylinder.shape->coreHalf.z;
    const Vec3 first = intoAxesOf(cylinder.turn, from - cylinder.position), along = intoAxesOf(cylinder.turn, to - from);
    const double across = along.x * along.x + along.y * along.y;
    double low = 0, high = 1, at = std::clamp(share, 0.0, 1.0);
    Vec3 on;
    const int kMost = 12;
    for (int i = 0; i < kMost; ++i) {
        const Vec3 point = first + along * at;
        const double out = std::sqrt(point.x * point.x + point.y * point.y);
        // The slope of half the squared distance, and how fast that grows. It only ever does.
        double slope = 0, growth = 0;
        on = point;
        if (out > around) {
            const double kept = around / out, outward = (point.x * along.x + point.y * along.y) / out;
            on.x *= kept;
            on.y *= kept;
            slope += (1 - kept) * out * outward;
            growth += (1 - kept) * across + kept * outward * outward;
        }
        if (std::fabs(point.z) > end) {
            on.z = std::copysign(end, point.z);
            slope += (point.z - on.z) * along.z;
            growth += along.z * along.z;
        }
        const Vec3 apart = point - on;
        if (slope * slope <= tolerance * growth * dot(apart, apart)) break;
        if ((slope < 0 && at == 1) || (slope > 0 && at == 0)) break;
        (slope < 0 ? low : high) = at;
        const double next = at - slope / growth;
        const bool isPastEnd = next <= low || next >= high;
        at = !isPastEnd ? next : slope < 0 ? (high == 1 ? 1 : (low + high) / 2) : (low == 0 ? 0 : (low + high) / 2);
    }
    return cylinder.position + cylinder.turn * on;
}

// Where the rim of one cylinder's core is nearest to the core of another, from the point of the rim beside `near` on. It may
// be nearest there only among its neighbours. False if `near` is not beside the rim.
bool nearestBetweenRimAndCylinder(const Placed& rim, const Placed& other, Vec3 near, double tolerance, Vec3& onRim, Vec3& onOther) {
    const double radius = rim.shape->coreHalf.x, top = rim.shape->coreHalf.z;
    const Vec3 local = intoAxesOf(rim.turn, near - rim.position);
    const double out = std::sqrt(local.x * local.x + local.y * local.y);
    if (!(out > 0.9 * radius) || std::fabs(local.z) < top) return false;
    // In the axes of the other one.
    const Vec3 middle = intoAxesOf(other.turn, rim.position + rim.turn.z * std::copysign(top, local.z) - other.position);
    const Vec3 axisX = intoAxesOf(other.turn, rim.turn.x * radius), axisY = intoAxesOf(other.turn, rim.turn.y * radius);
    const double around = other.shape->coreHalf.x, end = other.shape->coreHalf.z;
    double cosine = local.x / out, sine = local.y / out;
    Vec3 point, on;
    const int kMost = 10;
    for (int i = 0; i < kMost; ++i) {
        const Vec3 fromMiddle = axisX * cosine + axisY * sine, along = axisY * cosine - axisX * sine;
        point = middle + fromMiddle;
        on = point;
        const double beside = std::sqrt(point.x * point.x + point.y * point.y);
        double growth = 0;
        if (beside > around) {
            const double kept = around / beside, outward = (point.x * along.x + point.y * along.y) / beside;
            on.x *= kept;
            on.y *= kept;
            growth += (1 - kept) * (along.x * along.x + along.y * along.y) + kept * outward * outward;
        }
        if (std::fabs(point.z) > end) {
            on.z = std::copysign(end, point.z);
            growth += along.z * along.z;
        }
        const Vec3 apart = point - on;
        const double slope = dot(apart, along);
        growth -= dot(apart, fromMiddle);
        const double kFarthest = 0.4;
        double step = growth > 0 ? -slope / growth : -std::copysign(kFarthest, slope);
        if (growth > 0 && slope * slope <= tolerance * growth * dot(apart, apart)) break;
        step = std::clamp(step, -kFarthest, kFarthest);
        const double x = cosine - sine * step, y = sine + cosine * step, size = std::sqrt(x * x + y * y);
        cosine = x / size;
        sine = y / size;
    }
    onRim = other.position + other.turn * point;
    onOther = other.position + other.turn * on;
    return true;
}

// Between the round sides of two, if they are nearest there.
bool nearestBetweenRoundSides(const Placed& a, const Placed& b, Vec3& onA, Vec3& onB) {
    const Vec3 between = b.position - a.position;
    const double cosine = dot(a.turn.z, b.turn.z), across = 1 - cosine * cosine;
    if (across < 1e-6) return false;
    const double alongA = dot(between, a.turn.z), alongB = dot(between, b.turn.z);
    const double atA = (alongA - cosine * alongB) / across, atB = (cosine * alongA - alongB) / across;
    if (std::fabs(atA) > a.shape->coreHalf.z || std::fabs(atB) > b.shape->coreHalf.z) return false;
    const Vec3 betweenAxes = between + b.turn.z * atB - a.turn.z * atA;
    const double size = length(betweenAxes);
    if (!(size > a.shape->coreHalf.x + b.shape->coreHalf.x)) return false;
    onA = a.position + a.turn.z * atA + betweenAxes * (a.shape->coreHalf.x / size);
    onB = b.position + b.turn.z * atB - betweenAxes * (b.shape->coreHalf.x / size);
    return true;
}

// The search closes in on something round corner by corner, which takes many rounds. But once it knows which corner, edge or side of
// the other shape is in play, the nearest point of a cylinder follows from a formula. These offer the search such corners instead of
// its own. It takes them only if they are nearer, and its end test is the same, so they cannot make it wrong.

// The corners of one of the two that the search has, each once, with its share.
struct ActiveCorners {
    Vec3 ends[3];
    double shares[3]{};
    int count = 0;
};
ActiveCorners activeCornersOf(const SupportPoint* corners, const ConvexMix& mix, bool ofB) {
    ActiveCorners found;
    for (int i = 0; i < mix.count; ++i) {
        const Vec3 end = ofB ? corners[i].onB : corners[i].onA;
        int k = 0;
        while (k < found.count && !isSame(found.ends[k], end)) ++k;
        if (k == found.count) found.ends[found.count++] = end;
        found.shares[k] += mix.weights[i];
    }
    return found;
}
Vec3 nearestOnCylinderToCorners(const Placed& cylinder, const ActiveCorners& other, double tolerance) {
    if (other.count == 1) return nearestOnCylinder(cylinder, other.ends[0]);
    if (other.count == 2) return nearestOnCylinderToEdge(cylinder, other.ends[0], other.ends[1], other.shares[1], tolerance);
    const Vec3 normal = cross(other.ends[1] - other.ends[0], other.ends[2] - other.ends[0]);
    return cylinder.farthestOfCore(dot(normal, cylinder.position - other.ends[0]) > 0 ? normal * -1 : normal);
}

// Between two round cylinders, from about the points `nearA` and `nearB` on. False if it has nothing to offer.
bool nearestBetweenCylinders(const Placed& a, const Placed& b, Vec3 nearA, Vec3 nearB, double tolerance, SupportPoint& found) {
    if (!nearestBetweenRoundSides(a, b, found.onA, found.onB) && !nearestBetweenRimAndCylinder(a, b, nearB, tolerance, found.onA, found.onB) &&
        !nearestBetweenRimAndCylinder(b, a, nearA, tolerance, found.onB, found.onA)) {
        return false;
    }
    found.difference = found.onA - found.onB;
    return true;
}

// The search of Gilbert, Johnson and Keerthi. It ends once no point can be much nearer. If it gets stuck before that and began
// with `known` corners, it starts again from nothing.
CoreGap nearestOfCores(const Placed& a, const Placed& b, Vec3 direction, double farEnough, bool isRough, Corners* known) {
    const double kFineShareOfSquaredDistance = 1e-9, kRoughShareOfSquaredDistance = 1e-4;  // Of the distance squared.
    const double kTouchingMetres = 1e-9;
    const int kMostRounds = 64;
    SupportPoint corners[4];
    ConvexMix mix;  // Of the corners so far. All of them are in it.
    Vec3 nearestPoint = direction;
    double squaredDistance = 1e300, lowerBound = 0;
    const auto keepOnly = [&](const ConvexMix& next) {
        mix = next;
        for (int i = 0; i < mix.count; ++i) {
            if (mix.indices[i] != i) corners[i] = corners[mix.indices[i]];
            mix.indices[i] = i;
        }
    };
    bool startedFromKnown = false, hasConverged = false;
    if (known && known->count > 0) {
        for (int i = 0; i < known->count; ++i) {
            const Vec3 onA = a.position + a.turn * known->ofA[i], onB = b.position + b.turn * known->ofB[i];
            corners[i] = {onA - onB, onA, onB};
        }
        const ConvexMix next = nearestOfUpToThree(corners, known->count);
        const Vec3 found = pointOf(corners, next);
        startedFromKnown = dot(found, found) > kTouchingMetres * kTouchingMetres;
        if (startedFromKnown) {
            keepOnly(next);
            nearestPoint = found;
            squaredDistance = dot(found, found);
        }
        known->count = 0;
    }
    const auto replaceIfNearer = [&](const SupportPoint* offered, int count) {
        const ConvexMix next = nearestOfUpToThree(offered, count);
        const Vec3 nearer = pointOf(offered, next);
        const double nearerSquared = dot(nearer, nearer);
        if (!(nearerSquared < squaredDistance) || nearerSquared <= kTouchingMetres * kTouchingMetres) return;
        std::copy(offered, offered + count, corners);
        keepOnly(next);
        nearestPoint = nearer;
        squaredDistance = nearerSquared;
    };
    const bool aIsRound = isRoundCylinder(*a.shape), bIsRound = isRoundCylinder(*b.shape);
    const bool isOneRound = (aIsRound && hasPointOrFlatCore(*b.shape)) || (bIsRound && hasPointOrFlatCore(*a.shape));
    const double fineOnRound = (isRough ? kRoughShareOfSquaredDistance : kFineShareOfSquaredDistance) / 10;
    const int kRoundsForTwoRound = 4;
    ActiveCorners last;
    const auto offerPointOnCylinder = [&] {
        const ActiveCorners now = activeCornersOf(corners, mix, aIsRound);
        if (now.count == last.count && std::equal(now.ends, now.ends + now.count, last.ends, isSame)) return;
        last = now;
        const Vec3 on = nearestOnCylinderToCorners(aIsRound ? a : b, now, fineOnRound);
        SupportPoint offered[3];
        for (int i = 0; i < now.count; ++i) {
            const Vec3 onA = aIsRound ? on : now.ends[i], onB = aIsRound ? now.ends[i] : on;
            offered[i] = {onA - onB, onA, onB};
        }
        replaceIfNearer(offered, now.count);
    };
    const auto offerPointsOnBothCylinders = [&] {
        const Vec3 onA = mixed(corners, mix, [](const SupportPoint& corner) { return corner.onA; });
        const Vec3 onB = mixed(corners, mix, [](const SupportPoint& corner) { return corner.onB; });
        SupportPoint offered;
        if (nearestBetweenCylinders(a, b, onA, onB, fineOnRound, offered)) replaceIfNearer(&offered, 1);
    };
    for (int round = 0; round < kMostRounds; ++round) {
        if (mix.count > 0 && isOneRound) offerPointOnCylinder();
        if (mix.count > 0 && aIsRound && bIsRound && round < kRoundsForTwoRound) offerPointsOnBothCylinders();
        SupportPoint& corner = corners[mix.count];
        corner.onA = a.farthestOfCore(nearestPoint * -1);
        corner.onB = b.farthestOfCore(nearestPoint);
        corner.difference = corner.onA - corner.onB;
        if (mix.count > 0) {
            // No point of the one is nearer to any of the other than the planes through these two.
            const double along = dot(nearestPoint, corner.difference);
            lowerBound = std::max(along, 0.0) / std::sqrt(squaredDistance);
            hasConverged = lowerBound > farEnough || squaredDistance - along <= (isRough ? kRoughShareOfSquaredDistance : kFineShareOfSquaredDistance) * squaredDistance;
            if (hasConverged) break;
            bool isKnown = false;
            for (int i = 0; i < mix.count; ++i) isKnown |= isSame(corners[i].difference, corner.difference);
            if (isKnown) break;
        }
        const ConvexMix next = mix.count == 3 ? nearestOfTetrahedron(corners) : nearestOfUpToThree(corners, mix.count + 1);
        if (next.count == 0 && lowerBound > kTouchingMetres) break;  // A plane is between them. It only looks so, as those four are nearly flat.
        if (next.count == 0) return {};
        const Vec3 nearer = pointOf(corners, next);
        const double nearerSquared = dot(nearer, nearer);
        if (nearerSquared >= squaredDistance) break;  // As near as rounding lets it come.
        keepOnly(next);
        nearestPoint = nearer;
        squaredDistance = nearerSquared;
        if (squaredDistance <= kTouchingMetres * kTouchingMetres) return {};
    }
    if (startedFromKnown && !hasConverged) return nearestOfCores(a, b, direction, farEnough, isRough, known);
    if (known) {
        known->count = mix.count;
        for (int i = 0; i < mix.count; ++i) {
            known->ofA[i] = intoAxesOf(a.turn, corners[i].onA - a.position);
            known->ofB[i] = intoAxesOf(b.turn, corners[i].onB - b.position);
        }
    }
    const bool isOnlyBound = isRough || lowerBound > farEnough;
    return {true, nearestPoint, isOnlyBound ? lowerBound : std::sqrt(squaredDistance),
            mixed(corners, mix, [](const SupportPoint& corner) { return corner.onA; }),
            mixed(corners, mix, [](const SupportPoint& corner) { return corner.onB; })};
}

// Tries the directions in which one is most likely to get out of the other the shortest way.
class ShallowestExit {
public:
    ShallowestExit(const Placed& a, const Placed& b) : a_(a), b_(b) {}

    void tryBothWays(Vec3 direction) {
        const double size = length(direction);
        if (!(size > 1e-9)) return;
        tryNormal(direction * (1 / size));
        tryNormal(direction * (-1 / size));
    }
    void tryNormal(Vec3 normal, double preference = 0) {
        const double gap = gapAlong(a_, b_, normal);
        if (gap + preference > best_ + 1e-12) {
            best_ = gap + preference;
            gap_ = gap;
            normal_ = normal;
        }
    }
    void tryFaceNormals(const Placed& placed, double sign) {
        const Shape& shape = *placed.shape;
        for (const Shape::Face& face : shape.faces) tryNormal(placed.turn * face.plane.normal * sign);
        if (shape.kind == Shape::Kind::Ball && shape.isRoundBall()) return;
        for (Vec3 axis : {placed.turn.x, placed.turn.y, placed.turn.z}) tryBothWays(axis);
    }
    Vec3 normal() const { return normal_; }
    double gap() const { return gap_; }

private:
    const Placed& a_;
    const Placed& b_;
    double best_ = -1e300, gap_ = 0;
    Vec3 normal_{0, 0, 1};
};

Vec3 perpendicularPart(Vec3 v, Vec3 axis) { return v - axis * dot(v, axis); }

Nearest nearestOfOverlapping(const Placed& a, const Placed& b, Vec3 guess) {
    ShallowestExit exit(a, b);
    const double smallerSide = std::min(a.shape->smallestSide, b.shape->smallestSide);
    // Of two ways that are as short, the one they are on already.
    if (dot(guess, guess) > 0.5) exit.tryNormal(guess, 0.02 * smallerSide);
    exit.tryFaceNormals(a, 1);
    exit.tryFaceNormals(b, -1);
    const Vec3 between = b.position - a.position;
    exit.tryBothWays(between);
    const bool aIsLong = a.shape->kind == Shape::Kind::Cylinder, bIsLong = b.shape->kind == Shape::Kind::Cylinder;
    if (aIsLong) exit.tryBothWays(perpendicularPart(between, a.turn.z));
    if (bIsLong) exit.tryBothWays(perpendicularPart(between, b.turn.z));
    if (aIsLong && bIsLong) exit.tryBothWays(cross(a.turn.z, b.turn.z));
    Nearest found;
    found.normal = exit.normal();
    found.gap = exit.gap();
    // Beside the middles of both, so that they do not start to spin while they get apart.
    const Vec3 centres = (a.position + b.position) * 0.5;
    const double surfaces = dot(found.normal, a.farthest(found.normal) + b.farthest(found.normal * -1)) / 2;
    found.middle = centres + found.normal * (surfaces - dot(found.normal, centres));
    found.isDeep = true;
    return found;
}

}

double gapAlong(const Placed& a, const Placed& b, Vec3 normal) {
    if (a.shape->kind == Shape::Kind::Floor) return dot(normal, b.farthest(normal * -1) - a.position);
    if (b.shape->kind == Shape::Kind::Floor) return dot(normal, b.position - a.farthest(normal));
    return dot(normal, b.farthest(normal * -1) - a.farthest(normal));
}

Nearest nearest(const Placed& a, const Placed& b, Vec3 guess, const Wanted& wanted, Corners* corners) {
    const bool aIsFloor = a.shape->kind == Shape::Kind::Floor;
    if (aIsFloor || b.shape->kind == Shape::Kind::Floor) {
        Nearest found;
        found.normal = aIsFloor ? a.turn.z : b.turn.z * -1;
        found.gap = gapAlong(a, b, found.normal);
        const Vec3 lowest = aIsFloor ? b.farthest(found.normal * -1) : a.farthest(found.normal);
        found.middle = lowest + found.normal * (aIsFloor ? -found.gap / 2 : found.gap / 2);
        return found;
    }
    // Near the origin the numbers are finest.
    const Placed here{a.shape, {}, a.turn}, there{b.shape, b.position - a.position, b.turn};
    Vec3 direction = dot(guess, guess) > 0.5 ? guess * -1 : there.position * -1;
    if (!(length(direction) > 0)) direction = {0, 0, 1};
    const double margins = a.shape->margin + b.shape->margin;
    const double betweenBalls = length(there.position) - a.shape->coreReach - b.shape->coreReach - margins;
    if (betweenBalls > wanted.ignoredBeyond) return {normalize(there.position), betweenBalls, {}, false};
    const CoreGap cores = nearestOfCores(here, there, direction, wanted.ignoredBeyond + margins, wanted.isLowerBoundEnough, corners);
    if (!cores.areSeparate) {
        Nearest deep = nearestOfOverlapping(here, there, guess);
        deep.middle = deep.middle + a.position;
        return deep;
    }
    Nearest found;
    found.normal = normalize(cores.fromBToA) * -1;
    found.gap = cores.distance - margins;
    found.middle = a.position + (cores.onA + cores.onB + found.normal * (a.shape->margin - b.shape->margin)) * 0.5;
    return found;
}

Placed Moving::after(double seconds) const {
    if (dot(spin, spin) == 0) return {placed.shape, placed.position + velocity * seconds, placed.turn};
    const Mat3 turned = mat3Of(turnAlong(spin * seconds));
    return {placed.shape, centre + velocity * seconds + turned * (placed.position - centre), turned * placed.turn};
}

double Moving::maxRotationSpeed() const {
    return length(spin) * (length(placed.position - centre) + placed.shape->coreReach);
}

double Moving::maxRotationSpeedAlong(Vec3 direction) const {
    return length(cross(spin, direction)) * (length(placed.position - centre) + placed.shape->coreReach);
}

std::optional<double> timeUntilNearer(const Moving& a, const Moving& b, double gap, double seconds, const Nearest* now,
                                      Corners* corners) {
    const int kMostRounds = 40;
    const double closeEnough = 0.1 * std::fabs(gap);
    const double fastest = length(a.velocity - b.velocity) + a.maxRotationSpeed() + b.maxRotationSpeed();
    double time = 0;
    Vec3 guess;
    for (int round = 0; round < kMostRounds; ++round) {
        const double tooFar = gap + closeEnough + fastest * (seconds - time);
        const Nearest found = round == 0 && now ? *now : nearest(a.after(time), b.after(time), guess, {tooFar, true}, corners);
        if (found.gap > tooFar) return std::nullopt;
        const double left = found.gap - gap;
        if (left <= closeEnough) return time;
        // The plane between them holds, so they cannot meet sooner than this.
        const double closing = dot(found.normal, a.velocity - b.velocity) + a.maxRotationSpeedAlong(found.normal) +
                               b.maxRotationSpeedAlong(found.normal);
        if (closing <= 0) return std::nullopt;
        time += left / closing;
        if (time >= seconds) return std::nullopt;
        guess = found.normal;
    }
    return time;
}

// The gap of two convex shapes that move steadily falls until they are nearest, and then rises. So where it is and how fast it
// opens at two times says a lot about what is between them.
double timeOfMeeting(const Moving& a, const Moving& b, double gap, double seconds, const Nearest& now, Corners& corners) {
    struct Moment {
        double time, gap, openingSpeed;
        Vec3 normal;
    };
    const auto momentAt = [&](double time, const Nearest& found) {
        const Vec3 atA = a.velocity + cross(a.spin, found.middle - a.centre - a.velocity * time);
        const Vec3 atB = b.velocity + cross(b.spin, found.middle - b.centre - b.velocity * time);
        return Moment{time, found.gap, dot(found.normal, atB - atA), found.normal};
    };
    const auto look = [&](double time, Vec3 guess) {
        return momentAt(time, nearest(a.after(time), b.after(time), guess, {1e300, true}, &corners));
    };
    const double closeEnough = 0.25 * std::fabs(gap), targetGap = gap + 0.1 * std::fabs(gap), minInterval = seconds / 32;
    const int kMostRounds = 16;
    // They have not met by `early`, and have met or are past each other by `late`.
    Moment early = momentAt(0, now), late = look(seconds, now.normal);
    if (late.gap >= gap && late.openingSpeed <= 0) return seconds;
    for (int round = 0; round < kMostRounds; ++round) {
        const bool haveMet = late.gap < gap;
        const double between = late.time - early.time;
        // Where the two straight lines on which the gap falls and rises would meet. It is never less than there.
        const double openingChange = late.openingSpeed - early.openingSpeed;
        const double whereTangentsMeet = openingChange > 0 ? (early.gap - late.gap + late.openingSpeed * between) / openingChange : between / 2;
        const bool mayMeet = haveMet || early.gap + early.openingSpeed * whereTangentsMeet < gap;
        if (mayMeet ? early.gap - gap <= closeEnough : between <= minInterval) break;
        double time = early.time + between / 2;
        if (haveMet && round < kMostRounds / 2) {
            const Moment& nearer = early.gap - targetGap < targetGap - late.gap ? early : late;
            if (nearer.openingSpeed < 0) time = nearer.time + (targetGap - nearer.gap) / nearer.openingSpeed;
        } else if (!haveMet && openingChange > 0) {
            // Something round goes by as on a parabola, and a corner that passes an edge as on those lines.
            time = early.time + (round % 2 == 0 ? -early.openingSpeed * between / openingChange : whereTangentsMeet);
        }
        const double least = mayMeet ? between / 64 : minInterval / 4;
        time = std::clamp(time, early.time + least, late.time - least);
        const Moment middle = look(time, early.normal);
        (middle.gap >= gap && middle.openingSpeed <= 0 ? early : late) = middle;
    }
    return early.time;
}

}
