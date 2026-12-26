#include "nearest.h"

#include <algorithm>

namespace physics {

namespace {

// Up to four points of the space of differences: a point of A's core less one of B's.
struct Simplex {
    struct Corner {
        Vec3 difference, onA, onB;
        double share = 0;
    };
    Corner corners[4];
    int count = 0;

    void keep(std::initializer_list<std::pair<int, double>> kept) {
        Corner chosen[4];
        int size = 0;
        for (const auto& [index, share] : kept) {
            chosen[size] = corners[index];
            chosen[size++].share = share;
        }
        std::copy(chosen, chosen + size, corners);
        count = size;
    }
    template <typename Pick>
    Vec3 mixed(Pick pick) const {
        Vec3 sum;
        for (int i = 0; i < count; ++i) sum = sum + pick(corners[i]) * corners[i].share;
        return sum;
    }
    Vec3 nearestToOrigin() const {
        return mixed([](const Corner& corner) { return corner.difference; });
    }
};

void keepNearestOfSegment(Simplex& s, int i, int j) {
    const Vec3 a = s.corners[i].difference, along = s.corners[j].difference - a;
    const double size = dot(along, along), share = size > 0 ? -dot(a, along) / size : 0;
    if (share <= 0) return s.keep({{i, 1}});
    if (share >= 1) return s.keep({{j, 1}});
    s.keep({{i, 1 - share}, {j, share}});
}

void keepNearestOfTriangle(Simplex& s, int i, int j, int k) {
    const Vec3 a = s.corners[i].difference, b = s.corners[j].difference, c = s.corners[k].difference;
    const Vec3 ab = b - a, ac = c - a;
    const double d1 = -dot(ab, a), d2 = -dot(ac, a);
    if (d1 <= 0 && d2 <= 0) return s.keep({{i, 1}});
    const double d3 = -dot(ab, b), d4 = -dot(ac, b);
    if (d3 >= 0 && d4 <= d3) return s.keep({{j, 1}});
    const double shareC = d1 * d4 - d3 * d2;
    if (shareC <= 0 && d1 >= 0 && d3 <= 0) return keepNearestOfSegment(s, i, j);
    const double d5 = -dot(ab, c), d6 = -dot(ac, c);
    if (d6 >= 0 && d5 <= d6) return s.keep({{k, 1}});
    const double shareB = d5 * d2 - d1 * d6;
    if (shareB <= 0 && d2 >= 0 && d6 <= 0) return keepNearestOfSegment(s, i, k);
    const double shareA = d3 * d6 - d5 * d4;
    if (shareA <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return keepNearestOfSegment(s, j, k);
    const double sum = shareA + shareB + shareC;
    if (!(sum > 0)) return keepNearestOfSegment(s, i, j);
    s.keep({{i, shareA / sum}, {j, shareB / sum}, {k, shareC / sum}});
}

// True if the origin is inside.
bool keepNearestOfTetrahedron(Simplex& s) {
    const int faces[4][4] = {{0, 1, 2, 3}, {0, 1, 3, 2}, {0, 2, 3, 1}, {1, 2, 3, 0}};
    const auto at = [&](int i) { return s.corners[i].difference; };
    bool isInside = true;
    Simplex best;
    double least = 1e300;
    for (const auto& [i, j, k, opposite] : faces) {
        const Vec3 normal = cross(at(j) - at(i), at(k) - at(i));
        const double origin = -dot(normal, at(i)), inner = dot(normal, at(opposite) - at(i));
        const bool isFlat = std::fabs(inner) <= 1e-12 * length(normal) * length(at(opposite) - at(i));
        if (!isFlat && origin * inner > 0) continue;
        isInside = false;
        Simplex candidate = s;
        keepNearestOfTriangle(candidate, i, j, k);
        const Vec3 nearestPoint = candidate.nearestToOrigin();
        if (dot(nearestPoint, nearestPoint) < least) least = dot(nearestPoint, nearestPoint), best = candidate;
    }
    if (!isInside) s = best;
    return isInside;
}

struct Cores {
    bool areApart = false;
    Vec3 fromBToA;  // Between the nearest points.
    Vec3 onA, onB;
};

// The search of Gilbert, Johnson and Keerthi.
Cores nearestOfCores(const Placed& a, const Placed& b, Vec3 direction) {
    const double kTouchingMetres = 1e-9;
    const int kMostRounds = 64;
    Simplex simplex;
    Vec3 nearestPoint = direction;
    double squared = 1e300;
    for (int round = 0; round < kMostRounds; ++round) {
        Simplex::Corner corner;
        corner.onA = a.farthestOfCore(nearestPoint * -1);
        corner.onB = b.farthestOfCore(nearestPoint);
        corner.difference = corner.onA - corner.onB;
        if (simplex.count > 0) {
            if (squared - dot(nearestPoint, corner.difference) <= 1e-12 * squared) break;
            bool isKnown = false;
            for (int i = 0; i < simplex.count; ++i) {
                isKnown |= length(simplex.corners[i].difference - corner.difference) == 0;
            }
            if (isKnown) break;
        }
        Simplex next = simplex;
        corner.share = 1;
        next.corners[next.count++] = corner;
        if (next.count == 2) keepNearestOfSegment(next, 0, 1);
        else if (next.count == 3) keepNearestOfTriangle(next, 0, 1, 2);
        else if (next.count == 4 && keepNearestOfTetrahedron(next)) return {};
        const Vec3 nearer = next.nearestToOrigin();
        const double nearerSquared = dot(nearer, nearer);
        if (nearerSquared >= squared) break;  // As near as rounding lets it come.
        simplex = next;
        nearestPoint = nearer;
        squared = nearerSquared;
        if (squared <= kTouchingMetres * kTouchingMetres) return {};
    }
    return {true, nearestPoint, simplex.mixed([](const Simplex::Corner& corner) { return corner.onA; }),
            simplex.mixed([](const Simplex::Corner& corner) { return corner.onB; })};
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

Nearest nearest(const Placed& a, const Placed& b, Vec3 guess) {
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
    const Cores cores = nearestOfCores(here, there, direction);
    if (!cores.areApart) {
        Nearest deep = nearestDeep(here, there, guess);
        deep.middle = deep.middle + a.position;
        return deep;
    }
    const double apart = length(cores.fromBToA);
    Nearest found;
    found.normal = cores.fromBToA * (-1 / apart);
    found.gap = apart - a.shape->margin - b.shape->margin;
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

std::optional<double> timeUntilNearer(const Moving& a, const Moving& b, double gap, double seconds, Vec3 guess) {
    const int kMostRounds = 40;
    const double closeEnough = 0.1 * std::fabs(gap);
    const double turning = a.turningSpeed() + b.turningSpeed();
    double time = 0;
    for (int round = 0; round < kMostRounds; ++round) {
        const Nearest found = nearest(a.after(time), b.after(time), guess);
        const double left = found.gap - gap;
        if (left <= closeEnough) return time;
        // The plane between them holds, so they cannot meet sooner than this.
        const double closing = dot(found.normal, a.velocity - b.velocity) + turning;
        if (closing <= 0) return std::nullopt;
        time += left / closing;
        if (time >= seconds) return std::nullopt;
        guess = found.normal;
    }
    return time;
}

double timeNearest(const Moving& a, const Moving& b, double seconds, Vec3 guess) {
    const auto comeNearer = [&](double time) {
        const Nearest found = nearest(a.after(time), b.after(time), guess);
        const Vec3 atA = a.velocity + cross(a.spin, found.middle - a.centre - a.velocity * time);
        const Vec3 atB = b.velocity + cross(b.spin, found.middle - b.centre - b.velocity * time);
        return dot(found.normal, atA - atB) > 0;
    };
    if (comeNearer(seconds)) return seconds;
    const int kHalvings = 8;
    double early = 0, late = seconds;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = (early + late) / 2;
        (comeNearer(middle) ? early : late) = middle;
    }
    return (early + late) / 2;
}

}
