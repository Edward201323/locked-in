#include "nearest.h"

#include <algorithm>

namespace physics {

namespace {

struct SupportPoint {
    Vec3 difference, onA, onB;
};

struct ConvexMix {
    int count = 0;
    int indices[3]{};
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
    Vec3 fromBToA;
    double distance = 0;
    Vec3 onA, onB;
};

bool isRoundCylinder(const Shape& shape) { return shape.kind == Shape::Kind::Cylinder && shape.half.x == shape.half.y; }
bool hasPointOrFlatCore(const Shape& shape) {
    return shape.kind == Shape::Kind::Box || shape.kind == Shape::Kind::Polytope || shape.isRoundBall();
}
bool isSame(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

Vec3 nearestOnCylinder(const Placed& placed, Vec3 point) {
    const Vec3 half = placed.shape->coreHalf, local = intoAxesOf(placed.turn, point - placed.position);
    const double around = std::sqrt(local.x * local.x + local.y * local.y), share = around > half.x ? half.x / around : 1;
    return placed.position + placed.turn * Vec3{local.x * share, local.y * share, std::clamp(local.z, -half.z, half.z)};
}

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

bool nearestBetweenRimAndCylinder(const Placed& rim, const Placed& other, Vec3 near, double tolerance, Vec3& onRim, Vec3& onOther) {
    const double radius = rim.shape->coreHalf.x, top = rim.shape->coreHalf.z;
    const Vec3 local = intoAxesOf(rim.turn, near - rim.position);
    const double out = std::sqrt(local.x * local.x + local.y * local.y);
    if (!(out > 0.9 * radius) || std::fabs(local.z) < top) return false;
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

bool nearestBetweenCylinders(const Placed& a, const Placed& b, Vec3 nearA, Vec3 nearB, double tolerance, SupportPoint& found) {
    if (!nearestBetweenRoundSides(a, b, found.onA, found.onB) &&
        !nearestBetweenRimAndCylinder(a, b, nearB, tolerance, found.onA, found.onB) &&
        !nearestBetweenRimAndCylinder(b, a, nearA, tolerance, found.onB, found.onA)) {
        return false;
    }
    found.difference = found.onA - found.onB;
    return true;
}

bool haveSameEnds(const ActiveCorners& a, const ActiveCorners& b) {
    return a.count == b.count && std::equal(a.ends, a.ends + a.count, b.ends, isSame);
}
void pairWithNearestOnCylinder(const Placed& cylinder, bool isCylinderA, const ActiveCorners& other, double tolerance,
                               SupportPoint* pairs) {
    const Vec3 on = nearestOnCylinderToCorners(cylinder, other, tolerance);
    for (int i = 0; i < other.count; ++i) {
        const Vec3 onA = isCylinderA ? on : other.ends[i], onB = isCylinderA ? other.ends[i] : on;
        pairs[i] = {onA - onB, onA, onB};
    }
}

Vec3 pointOnA(const SupportPoint* corners, const ConvexMix& mix) {
    return mixed(corners, mix, [](const SupportPoint& corner) { return corner.onA; });
}
Vec3 pointOnB(const SupportPoint* corners, const ConvexMix& mix) {
    return mixed(corners, mix, [](const SupportPoint& corner) { return corner.onB; });
}
void keepOnly(const ConvexMix& kept, SupportPoint* corners, ConvexMix& mix) {
    mix = kept;
    for (int i = 0; i < mix.count; ++i) {
        if (mix.indices[i] != i) corners[i] = corners[mix.indices[i]];
        mix.indices[i] = i;
    }
}
void placeCorners(const StartingCorners& known, const Placed& a, const Placed& b, SupportPoint* corners) {
    for (int i = 0; i < known.count; ++i) {
        const Vec3 onA = a.position + a.turn * known.ofA[i], onB = b.position + b.turn * known.ofB[i];
        corners[i] = {onA - onB, onA, onB};
    }
}
void saveCorners(const SupportPoint* corners, int count, const Placed& a, const Placed& b, StartingCorners& known) {
    known.count = count;
    for (int i = 0; i < count; ++i) {
        known.ofA[i] = intoAxesOf(a.turn, corners[i].onA - a.position);
        known.ofB[i] = intoAxesOf(b.turn, corners[i].onB - b.position);
    }
}

CoreGap nearestOfCores(const Placed& a, const Placed& b, Vec3 direction, double farEnough, bool isRough, StartingCorners* known) {
    const double kFineShareOfSquaredDistance = 1e-9, kRoughShareOfSquaredDistance = 1e-4, kTouchingMetres = 1e-9;
    const int kMostRounds = 64, kRoundsForTwoRound = 4;
    const double tolerance = isRough ? kRoughShareOfSquaredDistance : kFineShareOfSquaredDistance;
    const bool isARound = isRoundCylinder(*a.shape), isBRound = isRoundCylinder(*b.shape);
    const bool isOneRound = (isARound && hasPointOrFlatCore(*b.shape)) || (isBRound && hasPointOrFlatCore(*a.shape));

    SupportPoint corners[4];
    ConvexMix mix;
    Vec3 nearestPoint = direction;
    double squaredDistance = 1e300, lowerBound = 0;
    const auto moveTo = [&](const ConvexMix& next, Vec3 nearer) {
        keepOnly(next, corners, mix);
        nearestPoint = nearer;
        squaredDistance = dot(nearer, nearer);
    };

    if (known && known->count > 0) {
        placeCorners(*known, a, b, corners);
        const ConvexMix next = nearestOfUpToThree(corners, known->count);
        const Vec3 found = pointOf(corners, next);
        if (dot(found, found) > kTouchingMetres * kTouchingMetres) moveTo(next, found);
        known->count = 0;
    }
    const bool startedFromKnown = mix.count > 0;

    const auto replaceIfNearer = [&](const SupportPoint* offered, int count) {
        const ConvexMix next = nearestOfUpToThree(offered, count);
        const Vec3 nearer = pointOf(offered, next);
        const double nearerSquared = dot(nearer, nearer);
        if (!(nearerSquared < squaredDistance) || nearerSquared <= kTouchingMetres * kTouchingMetres) return;
        std::copy(offered, offered + count, corners);
        moveTo(next, nearer);
    };
    ActiveCorners lastOffered;
    const auto offerPointOnCylinder = [&] {
        const ActiveCorners now = activeCornersOf(corners, mix, isARound);
        if (haveSameEnds(now, lastOffered)) return;
        lastOffered = now;
        SupportPoint offered[3];
        pairWithNearestOnCylinder(isARound ? a : b, isARound, now, tolerance / 10, offered);
        replaceIfNearer(offered, now.count);
    };
    const auto offerPointsOnBothCylinders = [&] {
        SupportPoint offered;
        const Vec3 onA = pointOnA(corners, mix), onB = pointOnB(corners, mix);
        if (nearestBetweenCylinders(a, b, onA, onB, tolerance / 10, offered)) replaceIfNearer(&offered, 1);
    };

    bool isGoodEnough = false;
    for (int round = 0; round < kMostRounds; ++round) {
        if (mix.count > 0 && isOneRound) offerPointOnCylinder();
        if (mix.count > 0 && isARound && isBRound && round < kRoundsForTwoRound) offerPointsOnBothCylinders();

        SupportPoint& farthest = corners[mix.count];
        farthest.onA = a.farthestOfCore(nearestPoint * -1);
        farthest.onB = b.farthestOfCore(nearestPoint);
        farthest.difference = farthest.onA - farthest.onB;
        if (mix.count > 0) {
            const double along = dot(nearestPoint, farthest.difference);
            lowerBound = std::max(along, 0.0) / std::sqrt(squaredDistance);
            isGoodEnough = lowerBound > farEnough || squaredDistance - along <= tolerance * squaredDistance;
            if (isGoodEnough) break;
            bool isAlreadyCorner = false;
            for (int i = 0; i < mix.count; ++i) isAlreadyCorner |= isSame(corners[i].difference, farthest.difference);
            if (isAlreadyCorner) break;
        }

        const ConvexMix next = mix.count == 3 ? nearestOfTetrahedron(corners) : nearestOfUpToThree(corners, mix.count + 1);
        const bool isOriginInside = next.count == 0;
        if (isOriginInside && lowerBound > kTouchingMetres) break;
        if (isOriginInside) return {};
        const Vec3 nearer = pointOf(corners, next);
        if (dot(nearer, nearer) >= squaredDistance) break;
        moveTo(next, nearer);
        if (squaredDistance <= kTouchingMetres * kTouchingMetres) return {};
    }

    if (startedFromKnown && !isGoodEnough) return nearestOfCores(a, b, direction, farEnough, isRough, known);
    if (known) saveCorners(corners, mix.count, a, b, *known);
    const bool isOnlyBound = isRough || lowerBound > farEnough;
    return {true, nearestPoint, isOnlyBound ? lowerBound : std::sqrt(squaredDistance), pointOnA(corners, mix), pointOnB(corners, mix)};
}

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

Nearest nearest(const Placed& a, const Placed& b, Vec3 guess, const SearchLimits& limits, StartingCorners* corners) {
    const bool aIsFloor = a.shape->kind == Shape::Kind::Floor;
    if (aIsFloor || b.shape->kind == Shape::Kind::Floor) {
        Nearest found;
        found.normal = aIsFloor ? a.turn.z : b.turn.z * -1;
        found.gap = gapAlong(a, b, found.normal);
        const Vec3 lowest = aIsFloor ? b.farthest(found.normal * -1) : a.farthest(found.normal);
        found.middle = lowest + found.normal * (aIsFloor ? -found.gap / 2 : found.gap / 2);
        return found;
    }
    const Placed here{a.shape, {}, a.turn}, there{b.shape, b.position - a.position, b.turn};
    Vec3 direction = dot(guess, guess) > 0.5 ? guess * -1 : there.position * -1;
    if (!(length(direction) > 0)) direction = {0, 0, 1};
    const double margins = a.shape->margin + b.shape->margin;
    const double betweenBalls = length(there.position) - a.shape->coreReach - b.shape->coreReach - margins;
    if (betweenBalls > limits.ignoredBeyond) return {normalize(there.position), betweenBalls, {}, false};
    const CoreGap cores = nearestOfCores(here, there, direction, limits.ignoredBeyond + margins, limits.isLowerBoundEnough, corners);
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

Placed MovingShape::after(double seconds) const {
    if (dot(spin, spin) == 0) return {placed.shape, placed.position + velocity * seconds, placed.turn};
    const Mat3 turned = mat3Of(turnAlong(spin * seconds));
    return {placed.shape, centre + velocity * seconds + turned * (placed.position - centre), turned * placed.turn};
}

double MovingShape::maxCoreSpeedFromSpin() const {
    return length(spin) * (length(placed.position - centre) + placed.shape->coreReach);
}

double MovingShape::maxCoreSpeedFromSpinAlong(Vec3 direction) const {
    return length(cross(spin, direction)) * (length(placed.position - centre) + placed.shape->coreReach);
}

std::optional<double> timeUntilNearer(const MovingShape& a, const MovingShape& b, double gap, double seconds, const Nearest* now,
                                      StartingCorners* corners) {
    const int kMostRounds = 40;
    const double closeEnough = 0.1 * std::fabs(gap);
    const double fastest = length(a.velocity - b.velocity) + a.maxCoreSpeedFromSpin() + b.maxCoreSpeedFromSpin();
    double time = 0;
    Vec3 guess;
    for (int round = 0; round < kMostRounds; ++round) {
        const double tooFar = gap + closeEnough + fastest * (seconds - time);
        const Nearest found = round == 0 && now ? *now : nearest(a.after(time), b.after(time), guess, {tooFar, true}, corners);
        if (found.gap > tooFar) return std::nullopt;
        const double left = found.gap - gap;
        if (left <= closeEnough) return time;
        const double closing = dot(found.normal, a.velocity - b.velocity) + a.maxCoreSpeedFromSpinAlong(found.normal) +
                               b.maxCoreSpeedFromSpinAlong(found.normal);
        if (closing <= 0) return std::nullopt;
        time += left / closing;
        if (time >= seconds) return std::nullopt;
        guess = found.normal;
    }
    return time;
}

double timeOfMeeting(const MovingShape& a, const MovingShape& b, double gap, double seconds, const Nearest& now, StartingCorners& corners) {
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
    Moment early = momentAt(0, now), late = look(seconds, now.normal);
    if (late.gap >= gap && late.openingSpeed <= 0) return seconds;
    for (int round = 0; round < kMostRounds; ++round) {
        const bool haveMet = late.gap < gap;
        const double between = late.time - early.time;
        const double openingChange = late.openingSpeed - early.openingSpeed;
        const double whereTangentsMeet =
            openingChange > 0 ? (early.gap - late.gap + late.openingSpeed * between) / openingChange : between / 2;
        const bool mayMeet = haveMet || early.gap + early.openingSpeed * whereTangentsMeet < gap;
        if (mayMeet ? early.gap - gap <= closeEnough : between <= minInterval) break;
        double time = early.time + between / 2;
        if (haveMet && round < kMostRounds / 2) {
            const Moment& nearer = early.gap - targetGap < targetGap - late.gap ? early : late;
            if (nearer.openingSpeed < 0) time = nearer.time + (targetGap - nearer.gap) / nearer.openingSpeed;
        } else if (!haveMet && openingChange > 0) {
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
