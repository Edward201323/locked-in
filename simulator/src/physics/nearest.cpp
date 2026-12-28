#include "nearest.h"

#include <algorithm>

namespace physics {

namespace {

// A point of the space of differences: one of A's core less one of B's.
struct Corner {
    Vec3 difference, onA, onB;
};

// Where a point, a segment or a triangle of such corners is nearest to the origin: a mix of up to three of them.
struct Mix {
    int count = 0;
    int corner[3]{};  // Their indices go up.
    double share[3]{};
};

Mix nearestOfSegment(const Corner* corners, int i, int j) {
    const Vec3 a = corners[i].difference, along = corners[j].difference - a;
    const double size = dot(along, along), share = size > 0 ? -dot(a, along) / size : 0;
    if (share <= 0) return {1, {i}, {1}};
    if (share >= 1) return {1, {j}, {1}};
    return {2, {i, j}, {1 - share, share}};
}

Mix nearestOfTriangle(const Corner* corners, int i, int j, int k) {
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

Mix nearestOfUpToThree(const Corner* corners, int count) {
    if (count == 1) return {1, {0}, {1}};
    return count == 2 ? nearestOfSegment(corners, 0, 1) : nearestOfTriangle(corners, 0, 1, 2);
}

template <typename Pick>
Vec3 mixed(const Corner* corners, const Mix& mix, Pick pick) {
    Vec3 sum;
    for (int i = 0; i < mix.count; ++i) sum = sum + pick(corners[mix.corner[i]]) * mix.share[i];
    return sum;
}
Vec3 pointOf(const Corner* corners, const Mix& mix) {
    return mixed(corners, mix, [](const Corner& corner) { return corner.difference; });
}

// An empty mix if the origin is inside.
Mix nearestOfTetrahedron(const Corner* corners) {
    const int faces[4][4] = {{0, 1, 2, 3}, {0, 1, 3, 2}, {0, 2, 3, 1}, {1, 2, 3, 0}};
    const auto at = [&](int i) { return corners[i].difference; };
    Mix best;
    double least = 1e300;
    for (const auto& [i, j, k, opposite] : faces) {
        const Vec3 normal = cross(at(j) - at(i), at(k) - at(i));
        const double origin = -dot(normal, at(i)), inner = dot(normal, at(opposite) - at(i));
        const bool isFlat = std::fabs(inner) <= 1e-12 * length(normal) * length(at(opposite) - at(i));
        if (!isFlat && origin * inner > 0) continue;
        const Mix mix = nearestOfTriangle(corners, i, j, k);
        const Vec3 nearestPoint = pointOf(corners, mix);
        if (dot(nearestPoint, nearestPoint) < least) least = dot(nearestPoint, nearestPoint), best = mix;
    }
    return best;
}

struct Cores {
    bool areApart = false;
    Vec3 fromBToA;  // Between the nearest points.
    double apart = 0;
    Vec3 onA, onB;
};

// The search of Gilbert, Johnson and Keerthi. It ends once no point can be much nearer. If it gets stuck before that and began
// with `known` corners, it starts again from nothing.
Cores nearestOfCores(const Placed& a, const Placed& b, Vec3 direction, double farEnough, bool isRough, Corners* known) {
    const double kFine = 1e-9, kRough = 1e-4;  // Of the distance squared.
    const double kTouchingMetres = 1e-9;
    const int kMostRounds = 64;
    Corner corners[4];
    Mix mix;  // Of the corners so far. All of them are in it.
    Vec3 nearestPoint = direction;
    double squared = 1e300, atLeast = 0;
    const auto keepOnly = [&](const Mix& next) {
        mix = next;
        for (int i = 0; i < mix.count; ++i) {
            if (mix.corner[i] != i) corners[i] = corners[mix.corner[i]];
            mix.corner[i] = i;
        }
    };
    bool isFromKnown = false, isSettled = false;
    if (known && known->count > 0) {
        for (int i = 0; i < known->count; ++i) {
            const Vec3 onA = a.position + a.turn * known->ofA[i], onB = b.position + b.turn * known->ofB[i];
            corners[i] = {onA - onB, onA, onB};
        }
        const Mix next = nearestOfUpToThree(corners, known->count);
        const Vec3 found = pointOf(corners, next);
        isFromKnown = dot(found, found) > kTouchingMetres * kTouchingMetres;
        if (isFromKnown) keepOnly(next), nearestPoint = found, squared = dot(found, found);
        known->count = 0;
    }
    for (int round = 0; round < kMostRounds; ++round) {
        Corner& corner = corners[mix.count];
        corner.onA = a.farthestOfCore(nearestPoint * -1);
        corner.onB = b.farthestOfCore(nearestPoint);
        corner.difference = corner.onA - corner.onB;
        if (mix.count > 0) {
            // No point of the one is nearer to any of the other than the planes through these two.
            const double along = dot(nearestPoint, corner.difference);
            atLeast = std::max(along, 0.0) / std::sqrt(squared);
            isSettled = atLeast > farEnough || squared - along <= (isRough ? kRough : kFine) * squared;
            if (isSettled) break;
            bool isKnown = false;
            for (int i = 0; i < mix.count; ++i) {
                const Vec3 between = corners[i].difference - corner.difference;
                isKnown |= dot(between, between) == 0;
            }
            if (isKnown) break;
        }
        const Mix next = mix.count == 3 ? nearestOfTetrahedron(corners) : nearestOfUpToThree(corners, mix.count + 1);
        if (next.count == 0 && atLeast > kTouchingMetres) break;  // A plane is between them. It only looks so, as those four are nearly flat.
        if (next.count == 0) return {};
        const Vec3 nearer = pointOf(corners, next);
        const double nearerSquared = dot(nearer, nearer);
        if (nearerSquared >= squared) break;  // As near as rounding lets it come.
        keepOnly(next);
        nearestPoint = nearer;
        squared = nearerSquared;
        if (squared <= kTouchingMetres * kTouchingMetres) return {};
    }
    if (isFromKnown && !isSettled) return nearestOfCores(a, b, direction, farEnough, isRough, known);
    if (known) {
        known->count = mix.count;
        for (int i = 0; i < mix.count; ++i) {
            known->ofA[i] = intoAxesOf(a.turn, corners[i].onA - a.position);
            known->ofB[i] = intoAxesOf(b.turn, corners[i].onB - b.position);
        }
    }
    const bool isOnlyBound = isRough || atLeast > farEnough;
    return {true, nearestPoint, isOnlyBound ? atLeast : std::sqrt(squared),
            mixed(corners, mix, [](const Corner& corner) { return corner.onA; }),
            mixed(corners, mix, [](const Corner& corner) { return corner.onB; })};
}

// Tries the directions in which one is most likely to get out of the other the shortest way.
class WayOut {
public:
    WayOut(const Placed& a, const Placed& b) : a_(a), b_(b) {}

    void tryBothWays(Vec3 direction) {
        const double size = length(direction);
        if (!(size > 1e-9)) return;
        tryNormal(direction * (1 / size));
        tryNormal(direction * (-1 / size));
    }
    void tryNormal(Vec3 normal, double headStart = 0) {
        const double gap = gapAlong(a_, b_, normal);
        if (gap + headStart > best_ + 1e-12) best_ = gap + headStart, gap_ = gap, normal_ = normal;
    }
    void trySides(const Placed& placed, double sign) {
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

Vec3 across(Vec3 v, Vec3 axis) { return v - axis * dot(v, axis); }

Nearest nearestDeep(const Placed& a, const Placed& b, Vec3 guess) {
    WayOut way(a, b);
    const double smallerSide = std::min(a.shape->smallestSide, b.shape->smallestSide);
    // Of two ways that are as short, the one they are on already.
    if (dot(guess, guess) > 0.5) way.tryNormal(guess, 0.02 * smallerSide);
    way.trySides(a, 1);
    way.trySides(b, -1);
    const Vec3 between = b.position - a.position;
    way.tryBothWays(between);
    const bool aIsLong = a.shape->kind == Shape::Kind::Cylinder, bIsLong = b.shape->kind == Shape::Kind::Cylinder;
    if (aIsLong) way.tryBothWays(across(between, a.turn.z));
    if (bIsLong) way.tryBothWays(across(between, b.turn.z));
    if (aIsLong && bIsLong) way.tryBothWays(cross(a.turn.z, b.turn.z));
    Nearest found;
    found.normal = way.normal();
    found.gap = way.gap();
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
    if (betweenBalls > wanted.farEnough) return {normalize(there.position), betweenBalls, {}, false};
    const Cores cores = nearestOfCores(here, there, direction, wanted.farEnough + margins, wanted.isRough, corners);
    if (!cores.areApart) {
        Nearest deep = nearestDeep(here, there, guess);
        deep.middle = deep.middle + a.position;
        return deep;
    }
    Nearest found;
    found.normal = normalize(cores.fromBToA) * -1;
    found.gap = cores.apart - margins;
    found.middle = a.position + (cores.onA + cores.onB + found.normal * (a.shape->margin - b.shape->margin)) * 0.5;
    return found;
}

Placed Moving::after(double seconds) const {
    if (dot(spin, spin) == 0) return {placed.shape, placed.position + velocity * seconds, placed.turn};
    const Mat3 turned = mat3Of(turnAlong(spin * seconds));
    return {placed.shape, centre + velocity * seconds + turned * (placed.position - centre), turned * placed.turn};
}

double Moving::turningSpeed() const {
    return length(spin) * (length(placed.position - centre) + placed.shape->coreReach);
}

double Moving::turningSpeedAlong(Vec3 direction) const {
    return length(cross(spin, direction)) * (length(placed.position - centre) + placed.shape->coreReach);
}

std::optional<double> timeUntilNearer(const Moving& a, const Moving& b, double gap, double seconds, const Nearest* now,
                                      Corners* corners) {
    const int kMostRounds = 40;
    const double closeEnough = 0.1 * std::fabs(gap);
    const double fastest = length(a.velocity - b.velocity) + a.turningSpeed() + b.turningSpeed();
    double time = 0;
    Vec3 guess;
    for (int round = 0; round < kMostRounds; ++round) {
        const double tooFar = gap + closeEnough + fastest * (seconds - time);
        const Nearest found = round == 0 && now ? *now : nearest(a.after(time), b.after(time), guess, {tooFar, true}, corners);
        if (found.gap > tooFar) return std::nullopt;
        const double left = found.gap - gap;
        if (left <= closeEnough) return time;
        // The plane between them holds, so they cannot meet sooner than this.
        const double closing = dot(found.normal, a.velocity - b.velocity) + a.turningSpeedAlong(found.normal) +
                               b.turningSpeedAlong(found.normal);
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
        double time, gap, opening;
        Vec3 normal;
    };
    const auto momentOf = [&](double time, const Nearest& found) {
        const Vec3 atA = a.velocity + cross(a.spin, found.middle - a.centre - a.velocity * time);
        const Vec3 atB = b.velocity + cross(b.spin, found.middle - b.centre - b.velocity * time);
        return Moment{time, found.gap, dot(found.normal, atB - atA), found.normal};
    };
    const auto look = [&](double time, Vec3 guess) {
        return momentOf(time, nearest(a.after(time), b.after(time), guess, {1e300, true}, &corners));
    };
    const double closeEnough = 0.25 * std::fabs(gap), aim = gap + 0.1 * std::fabs(gap), fine = seconds / 32;
    const int kMostRounds = 16;
    // They have not met by `early`, and have met or are past each other by `late`.
    Moment early = momentOf(0, now), late = look(seconds, now.normal);
    if (late.gap >= gap && late.opening <= 0) return seconds;
    for (int round = 0; round < kMostRounds; ++round) {
        const bool haveMet = late.gap < gap;
        const double between = late.time - early.time;
        // Where the two straight lines on which the gap falls and rises would meet. It is never less than there.
        const double steeper = late.opening - early.opening;
        const double onLines = steeper > 0 ? (early.gap - late.gap + late.opening * between) / steeper : between / 2;
        const bool mayMeet = haveMet || early.gap + early.opening * onLines < gap;
        if (mayMeet ? early.gap - gap <= closeEnough : between <= fine) break;
        double time = early.time + between / 2;
        if (haveMet && round < kMostRounds / 2) {
            const Moment& nearer = early.gap - aim < aim - late.gap ? early : late;
            if (nearer.opening < 0) time = nearer.time + (aim - nearer.gap) / nearer.opening;
        } else if (!haveMet && steeper > 0) {
            // Something round goes by as on a parabola, and a corner that passes an edge as on those lines.
            time = early.time + (round % 2 == 0 ? -early.opening * between / steeper : onLines);
        }
        const double least = mayMeet ? between / 64 : fine / 4;
        time = std::clamp(time, early.time + least, late.time - least);
        const Moment middle = look(time, early.normal);
        (middle.gap >= gap && middle.opening <= 0 ? early : late) = middle;
    }
    return early.time;
}

}
