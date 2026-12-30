#include "nearest_tests.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "physics/nearest.h"
#include "physics/world.h"
#include "unit_testing.h"

namespace {

using namespace physics;

const double kStep = World::kStepSeconds;
const double kToleranceMetres = 1e-8;
const double kHowEverFar = 1e300;
const SearchLimits kRough{kHowEverFar, true};

enum class Side { Any, Flat, Edge, Round };

struct NamedShape {
    std::string name;
    ShapePtr shape;
};

NamedShape randomShape(Random& random) {
    const double size = 0.01 * std::pow(20, random.next());
    const auto kind = static_cast<int>(random.next() * 8);
    const double thin = random.between(0.02, 0.1) * size, length = random.between(5, 20) * size;
    switch (kind) {
        case 0: return {"box", box({size, 1.3 * size, 0.7 * size})};
        case 1: return {"flat box", box({size, 0.8 * size, thin})};
        case 2: return {"long box", box({size, 0.7 * size, length})};
        case 3: return {"ball", ball({size, size, size})};
        case 4: return {"cylinder", cylinder({size, size, 1.4 * size})};
        case 5: return {"disc", cylinder({size, size, thin})};
        case 6: return {"long cylinder", cylinder({size, size, length})};
        default: return {"stretched cylinder", cylinder({size, 0.8 * size, 1.2 * size})};
    }
}

Vec3 directionTowards(Side side, const Shape& shape, Random& random) {
    const auto sign = [&] { return random.next() < 0.5 ? -1.0 : 1.0; };
    const double angle = random.between(0, 2 * M_PI), lean = random.between(0.05, 0.45) * M_PI;
    const bool isRound = shape.kind == Shape::Kind::Cylinder;
    if (side == Side::Flat) return isRound || random.next() < 0.5 ? Vec3{0, 0, sign()} : Vec3{sign(), 0, 0};
    if (side == Side::Edge && isRound) {
        return {std::sin(lean) * std::cos(angle), std::sin(lean) * std::sin(angle), std::cos(lean) * sign()};
    }
    if (side == Side::Edge) return {std::sin(lean) * sign(), std::cos(lean) * sign(), 0};
    if (side == Side::Round && isRound) return {std::cos(angle), std::sin(angle), 0};
    return random.direction();
}

Mat3 axesWithZ(Vec3 z) {
    const Vec3 x = normalize(cross(z, std::fabs(z.x) < 0.6 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
    return {x, cross(z, x), z};
}
Mat3 rotationFromTo(Vec3 from, Vec3 to, double angle) {
    return axesWithZ(to) * mat3Of(turnAlong({0, 0, angle})) * transposed(axesWithZ(from));
}

struct Pair {
    NamedShape formA, formB;
    Side sideA, sideB;
    Placed a, b;
    Vec3 normal;
    double gap;

    std::string name() const {
        const char* const kSides[] = {"any", "flat", "edge", "round"};
        return formA.name + " (" + kSides[static_cast<int>(sideA)] + ") and " + formB.name + " (" +
               kSides[static_cast<int>(sideB)] + ")";
    }
};

Pair randomPair(Random& random) {
    const auto randomSide = [&] { return static_cast<Side>(static_cast<int>(random.next() * 4)); };
    Pair pair{randomShape(random), randomShape(random), randomSide(), randomSide(), {}, {}, random.direction(), 0};
    const Shape &shapeA = *pair.formA.shape, &shapeB = *pair.formB.shape;
    const double around = random.between(0, 2 * M_PI);
    const Vec3 at = random.direction() * random.between(0, 0.5);
    pair.a = {&shapeA, at, rotationFromTo(directionTowards(pair.sideA, shapeA, random), pair.normal, 0)};
    pair.b = {&shapeB, {}, rotationFromTo(directionTowards(pair.sideB, shapeB, random), pair.normal * -1, around)};
    const double margins = shapeA.margin + shapeB.margin;
    pair.gap = random.next() < 0.2 ? -0.5 * margins : 1e-5 * std::pow(3000, random.next());
    const Vec3 onA = pair.a.farthestOfCore(pair.normal), onB = pair.b.farthestOfCore(pair.normal * -1);
    pair.b.position = onA + pair.normal * (margins + pair.gap) - onB;
    return pair;
}

struct WorstCase {
    double off = 0;
    std::string where;
    void take(double by, const Pair& pair) {
        if (!(by > off)) return;
        off = by;
        where = pair.name();
    }
    std::string text() const { return number(off * 1e9) + " nm, " + where; }
};

void testPairsWithKnownGap() {
    test("nearest: how far two are apart, for pairs that are put together so that this is known");
    Random random(17);
    WorstCase gapOff, roughOff, roughTooFar, normalOff;
    for (int i = 0; i < 100000; ++i) {
        const Pair pair = randomPair(random);
        const Nearest found = nearest(pair.a, pair.b, {}), roughly = nearest(pair.a, pair.b, {}, kRough);
        const double apart = pair.gap + pair.a.shape->margin + pair.b.shape->margin;
        gapOff.take(std::fabs(found.gap - pair.gap), pair);
        roughOff.take((pair.gap - roughly.gap) / apart, pair);
        roughTooFar.take(roughly.gap - pair.gap, pair);
        normalOff.take(length(found.normal - pair.normal), pair);
    }
    std::printf("      off by at most %s; the normal by %.2g; a rough one by %.2g of the way, "
                "and at most %.2g nm too far\n",
                gapOff.text().c_str(), normalOff.off, roughOff.off, roughTooFar.off * 1e9);
    CHECK_MSG(gapOff.off < kToleranceMetres, gapOff.text());
    CHECK_MSG(normalOff.off < 1e-3, number(normalOff.off) + ", " + normalOff.where);
    CHECK_MSG(roughOff.off < 1.1e-4, number(roughOff.off) + ", " + roughOff.where);
    CHECK_MSG(roughTooFar.off < 1e-12, roughTooFar.text());
}

MovingShape thrown(const Placed& placed, Random& random, double speed, double spin) {
    return {placed, placed.position, random.direction() * random.between(0, speed),
            random.direction() * random.between(0, spin)};
}

void testReusedCorners() {
    test("nearest: a search that starts from the corners of a moment ago finds the same as one that starts from nothing");
    Random random(18);
    WorstCase gapOff, roughTooFar, roughOff;
    for (int i = 0; i < 100000; ++i) {
        Pair pair = randomPair(random);
        StartingCorners corners;
        const Nearest before = nearest(pair.a, pair.b, {}, {kHowEverFar, i % 2 == 0}, &corners);
        const double seconds = kStep * random.next(), speed = i % 3 ? 2 : 20, spin = i % 5 ? 20 : 400;
        pair.a = thrown(pair.a, random, speed, spin).after(seconds);
        pair.b = thrown(pair.b, random, speed, spin).after(seconds);
        const Nearest fresh = nearest(pair.a, pair.b, before.normal);
        StartingCorners again = corners;
        const Nearest roughly = nearest(pair.a, pair.b, before.normal, kRough, &again);
        const Nearest found = nearest(pair.a, pair.b, before.normal, {}, &corners);
        gapOff.take(std::fabs(found.gap - fresh.gap), pair);
        if (fresh.isDeep || roughly.isDeep) continue;
        const double apart = fresh.gap + pair.a.shape->margin + pair.b.shape->margin;
        roughTooFar.take(roughly.gap - fresh.gap, pair);
        roughOff.take((fresh.gap - roughly.gap) / apart, pair);
    }
    std::printf("      off by at most %s; a rough one by %.2g of the way\n", gapOff.text().c_str(), roughOff.off);
    CHECK_MSG(gapOff.off < 2 * kToleranceMetres, gapOff.text());
    CHECK_MSG(roughTooFar.off < kToleranceMetres, roughTooFar.text());
    CHECK_MSG(roughOff.off < 1.1e-4, number(roughOff.off) + ", " + roughOff.where);
}

struct Approaching {
    NamedShape formA, formB;
    MovingShape a, b;
    double allowedDepth;
};

Approaching randomApproaching(Random& random, double speed, double spin) {
    const NamedShape formA = randomShape(random), formB = randomShape(random);
    const Vec3 way = random.direction();
    const double reach = formA.shape->coreReach + formB.shape->coreReach;
    const auto randomTurn = [&] { return mat3Of(turnAlong(random.direction() * 3)); };
    const Placed placedA{formA.shape.get(), {}, randomTurn()};
    const MovingShape a = thrown(placedA, random, speed / 4, spin);
    const Vec3 atB = way * (reach * random.between(0.2, 1) + speed * kStep * random.next());
    const Placed placedB{formB.shape.get(), atB, randomTurn()};
    MovingShape b = thrown(placedB, random, speed / 4, spin);
    b.velocity = b.velocity - way * speed;
    const double smallestSide = std::min(formA.shape->smallestSide, formB.shape->smallestSide);
    return {formA, formB, a, b, std::min(1e-4, 0.01 * smallestSide)};
}

template <class GapAt>
std::optional<double> firstMeetingByHalving(GapAt&& gapAt, double meetingGap) {
    const int kLooks = 200, kHalvings = 30;
    int look = 1;
    while (look <= kLooks && gapAt(kStep * look / kLooks) >= meetingGap) ++look;
    if (look > kLooks) return {};
    double before = kStep * (look - 1) / kLooks, after = kStep * look / kLooks;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = (before + after) / 2;
        (gapAt(middle) >= meetingGap ? before : after) = middle;
    }
    return before;
}

void testMeeting() {
    test("nearest: the time of meeting is never so late that two are deeper in each other than they should be then");
    const int kPairs = 4000;
    for (const auto& [speed, spin] : {std::pair(2.0, 30.0), std::pair(20.0, 5.0), std::pair(20.0, 400.0)}) {
        Random random(19);
        int unsettled = 0;
        double deepest = 0;
        std::vector<double> secondsEarly, metresLeft;
        for (int i = 0; i < kPairs;) {
            const Approaching pair = randomApproaching(random, speed, spin);
            const Nearest first = nearest(pair.a.placed, pair.b.placed, {}, kRough);
            if (first.isDeep || first.gap < 0) continue;
            ++i;
            const auto gapAt = [&](double time) {
                return nearest(pair.a.after(time), pair.b.after(time), first.normal).gap;
            };
            StartingCorners corners;
            const double foundSeconds = timeOfMeeting(pair.a, pair.b, -pair.allowedDepth, kStep, first, corners);
            const double gap = gapAt(foundSeconds);
            deepest = std::max(deepest, -pair.allowedDepth - gap);
            const std::optional<double> meetingSeconds = firstMeetingByHalving(gapAt, -pair.allowedDepth);
            if (!meetingSeconds) continue;
            secondsEarly.push_back(std::max(*meetingSeconds - foundSeconds, 0.0));
            metresLeft.push_back(gap + pair.allowedDepth);
            unsettled += gap + pair.allowedDepth > 0.3 * pair.allowedDepth;
        }
        const int met = static_cast<int>(secondsEarly.size());
        std::sort(secondsEarly.begin(), secondsEarly.end());
        std::sort(metresLeft.begin(), metresLeft.end());
        const auto millionthsAt = [](const std::vector<double>& sorted, double share) {
            return sorted[static_cast<size_t>(share * (sorted.size() - 1))] * 1e6;
        };
        std::printf("      %g m/s, %g radians/s: %d of %d meet; too early by %.2g us (middle), %.2g (99 of 100), "
                    "%.2g (most), when they are still %.2g, %.2g and %.2g um apart; %d not settled\n",
                    speed, spin, met, kPairs, millionthsAt(secondsEarly, 0.5), millionthsAt(secondsEarly, 0.99),
                    millionthsAt(secondsEarly, 1), millionthsAt(metresLeft, 0.5), millionthsAt(metresLeft, 0.99),
                    millionthsAt(metresLeft, 1), unsettled);
        CHECK(met > kPairs / 10);
        CHECK_MSG(deepest < kToleranceMetres, "deeper by " + number(deepest * 1e6) + " um");
    }
}

}

void testNearest() {
    testPairsWithKnownGap();
    testReusedCorners();
    testMeeting();
}
