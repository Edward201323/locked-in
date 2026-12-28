// Where two shapes are nearest, and when two that move will meet.
#include "nearest_tests.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "physics/nearest.h"
#include "physics/world.h"
#include "unit_testing.h"

namespace {

using namespace physics;

const double kStep = World::kStepSeconds;
const double kExact = 1e-8;  // Metres.

enum class Side { Any, Flat, Edge, Round };  // What of a shape is turned to the other one.

struct Form {
    std::string name;
    ShapePtr shape;
};

// From stubby to very flat and very long.
Form someForm(Random& random) {
    const double size = 0.01 * std::pow(20, random.next());
    const auto pick = static_cast<int>(random.next() * 8);
    const double thin = random.between(0.02, 0.1) * size, long_ = random.between(5, 20) * size;
    switch (pick) {
        case 0: return {"box", box({size, 1.3 * size, 0.7 * size})};
        case 1: return {"flat box", box({size, 0.8 * size, thin})};
        case 2: return {"long box", box({size, 0.7 * size, long_})};
        case 3: return {"ball", ball({size, size, size})};
        case 4: return {"cylinder", cylinder({size, size, 1.4 * size})};
        case 5: return {"disc", cylinder({size, size, thin})};
        case 6: return {"long cylinder", cylinder({size, size, long_})};
        default: return {"stretched cylinder", cylinder({size, 0.8 * size, 1.2 * size})};
    }
}

// A direction in the axes of a shape in which that side of it is the outermost.
Vec3 directionOf(Side side, const Shape& shape, Random& random) {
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
Mat3 turnFromTo(Vec3 from, Vec3 to, double angle) {
    return axesWithZ(to) * mat3Of(turnAlong({0, 0, angle})) * transposed(axesWithZ(from));
}

// Two that are put together from the answer. The outermost points of both along the normal are held `gap` apart on it. All of the
// one is then on one side of a slab as thick as that and all of the other beyond it, so no other two points are nearer.
struct Pair {
    Form formA, formB;
    Side sideA, sideB;
    Placed a, b;
    Vec3 normal;
    double gap;

    std::string name() const {
        const char* const kSides[] = {"any", "flat", "edge", "round"};
        return formA.name + " (" + kSides[static_cast<int>(sideA)] + ") and " + formB.name + " (" + kSides[static_cast<int>(sideB)] + ")";
    }
};

Pair somePair(Random& random) {
    const auto someSide = [&] { return static_cast<Side>(static_cast<int>(random.next() * 4)); };
    Pair pair{someForm(random), someForm(random), someSide(), someSide(), {}, {}, random.direction(), 0};
    const Shape &shapeA = *pair.formA.shape, &shapeB = *pair.formB.shape;
    const double around = random.between(0, 2 * M_PI);
    const Vec3 at = random.direction() * random.between(0, 0.5);
    pair.a = {&shapeA, at, turnFromTo(directionOf(pair.sideA, shapeA, random), pair.normal, 0)};
    pair.b = {&shapeB, {}, turnFromTo(directionOf(pair.sideB, shapeB, random), pair.normal * -1, around)};
    const double margins = shapeA.margin + shapeB.margin;
    pair.gap = random.next() < 0.2 ? -0.5 * margins : 1e-5 * std::pow(3000, random.next());
    const Vec3 onA = pair.a.farthestOfCore(pair.normal), onB = pair.b.farthestOfCore(pair.normal * -1);
    pair.b.position = onA + pair.normal * (margins + pair.gap) - onB;
    return pair;
}

struct Worst {
    double off = 0;
    std::string where;
    void take(double by, const Pair& pair) {
        if (by > off) off = by, where = pair.name();
    }
    std::string text() const { return number(off * 1e9) + " nm, " + where; }
};

void testAgainstTheAnswer() {
    test("nearest: how far two are apart, for pairs that are put together so that this is known");
    Random random(17);
    Worst fine, rough, tooFar, askew;
    for (int i = 0; i < 100000; ++i) {
        const Pair pair = somePair(random);
        const Nearest found = nearest(pair.a, pair.b, {}), about = nearest(pair.a, pair.b, {}, {1e300, true});
        const double apart = pair.gap + pair.a.shape->margin + pair.b.shape->margin;
        fine.take(std::fabs(found.gap - pair.gap), pair);
        rough.take((pair.gap - about.gap) / apart, pair);
        tooFar.take(about.gap - pair.gap, pair);
        askew.take(length(found.normal - pair.normal), pair);
    }
    std::printf("      off by at most %s; the normal by %.2g; a rough one by %.2g of the way, and at most %.2g nm too far\n",
                fine.text().c_str(), askew.off, rough.off, tooFar.off * 1e9);
    CHECK_MSG(fine.off < kExact, fine.text());
    CHECK_MSG(askew.off < 1e-3, number(askew.off) + ", " + askew.where);
    CHECK_MSG(rough.off < 1.1e-4, number(rough.off) + ", " + rough.where);
    CHECK_MSG(tooFar.off < 1e-12, tooFar.text());
}

Moving thrown(const Placed& placed, Random& random, double speed, double spin) {
    return {placed, placed.position, random.direction() * random.between(0, speed), random.direction() * random.between(0, spin)};
}

void testKeptCorners() {
    test("nearest: a search that starts from the corners of a moment ago finds the same as one that starts from nothing");
    Random random(18);
    Worst fine, tooFar, rough;
    for (int i = 0; i < 100000; ++i) {
        Pair pair = somePair(random);
        Corners corners;
        const Nearest before = nearest(pair.a, pair.b, {}, {1e300, i % 2 == 0}, &corners);
        const double seconds = kStep * random.next(), speed = i % 3 ? 2 : 20, spin = i % 5 ? 20 : 400;
        pair.a = thrown(pair.a, random, speed, spin).after(seconds), pair.b = thrown(pair.b, random, speed, spin).after(seconds);
        const Nearest fresh = nearest(pair.a, pair.b, before.normal);
        Corners again = corners;
        const Nearest about = nearest(pair.a, pair.b, before.normal, {1e300, true}, &again);
        const Nearest found = nearest(pair.a, pair.b, before.normal, {}, &corners);
        fine.take(std::fabs(found.gap - fresh.gap), pair);
        if (fresh.isDeep || about.isDeep) continue;
        const double apart = fresh.gap + pair.a.shape->margin + pair.b.shape->margin;
        tooFar.take(about.gap - fresh.gap, pair);
        rough.take((fresh.gap - about.gap) / apart, pair);
    }
    std::printf("      off by at most %s; a rough one by %.2g of the way\n", fine.text().c_str(), rough.off);
    CHECK_MSG(fine.off < 2 * kExact, fine.text());
    CHECK_MSG(tooFar.off < kExact, tooFar.text());
    CHECK_MSG(rough.off < 1.1e-4, number(rough.off) + ", " + rough.where);
}

// Against the first moment at which they are nearer than that, found by looking often and halving.
void testMeeting() {
    test("nearest: the time of meeting is never so late that two are deeper in each other than they should be then");
    const int kPairs = 4000, kLooks = 200;
    for (const auto& [speed, spin] : {std::pair(2.0, 30.0), std::pair(20.0, 5.0), std::pair(20.0, 400.0)}) {
        Random random(19);
        int met = 0, unsettled = 0;
        double deepest = 0;
        std::vector<double> early, left;
        for (int i = 0; i < kPairs;) {
            const Form formA = someForm(random), formB = someForm(random);
            const Vec3 way = random.direction();
            const double reach = formA.shape->coreReach + formB.shape->coreReach;
            const Moving a = thrown({formA.shape.get(), {}, mat3Of(turnAlong(random.direction() * 3))}, random, speed / 4, spin);
            Moving b = thrown({formB.shape.get(), way * (reach * random.between(0.2, 1) + speed * kStep * random.next()),
                               mat3Of(turnAlong(random.direction() * 3))}, random, speed / 4, spin);
            b.velocity = b.velocity - way * speed;
            const double touching = std::min(1e-4, 0.01 * std::min(formA.shape->smallestSide, formB.shape->smallestSide));
            const Nearest first = nearest(a.placed, b.placed, {}, {1e300, true});
            if (first.isDeep || first.gap < 0) continue;
            ++i;
            const auto gapAt = [&](double time) { return nearest(a.after(time), b.after(time), first.normal).gap; };
            Corners corners;
            const double found = timeOfMeeting(a, b, -touching, kStep, first, corners);
            const double gap = gapAt(found);
            deepest = std::max(deepest, -touching - gap);
            for (int k = 1; k <= kLooks; ++k) {
                if (gapAt(kStep * k / kLooks) >= -touching) continue;
                double before = kStep * (k - 1) / kLooks, after = kStep * k / kLooks;
                for (int half = 0; half < 30; ++half) {
                    const double middle = (before + after) / 2;
                    (gapAt(middle) >= -touching ? before : after) = middle;
                }
                ++met;
                early.push_back(std::max(before - found, 0.0)), left.push_back(gap + touching);
                unsettled += gap + touching > 0.3 * touching;
                break;
            }
        }
        std::sort(early.begin(), early.end()), std::sort(left.begin(), left.end());
        const auto at = [](const std::vector<double>& sorted, double share) { return sorted[static_cast<size_t>(share * (sorted.size() - 1))] * 1e6; };
        std::printf("      %g m/s, %g radians/s: %d of %d meet; too early by %.2g us (middle), %.2g (99 of 100), %.2g (most), when they are"
                    " still %.2g, %.2g and %.2g um apart; %d not settled\n", speed, spin, met, kPairs, at(early, 0.5), at(early, 0.99),
                    at(early, 1), at(left, 0.5), at(left, 0.99), at(left, 1), unsettled);
        CHECK(met > kPairs / 10);
        CHECK_MSG(deepest < kExact, "deeper by " + number(deepest * 1e6) + " um");
    }
}

}

void testNearest() {
    testAgainstTheAnswer();
    testKeptCorners();
    testMeeting();
}
