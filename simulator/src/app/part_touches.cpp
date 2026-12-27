#include "part_touches.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <tuple>

namespace {

using Points = std::vector<physics::PressedPoint>::iterator;

struct Range {
    Points first, last;  // Those of one touch.
};

// What friction has to do between two things, as a share of what it could do at most. They can slide away from each other and turn on
// the spot, and each takes a share. The two shares add up nearly as the sides of a right angle do.
class Friction {
public:
    // `sign` is -1 where the points push the first of the two things and not the second.
    void add(Range touch, double sign) { parts_.push_back({touch, sign}); }
    double share() const {
        Vec3 middle, rubs;
        double pushes = 0, most = 0, hardest = 0;
        Vec3 axis;
        forEach([&](const physics::PressedPoint& point, double sign) {
            middle = middle + point.point * point.pushNewtons;
            rubs = rubs + point.rubNewtons * sign;
            pushes += point.pushNewtons, most += point.friction * point.pushNewtons;
            if (point.pushNewtons > hardest) hardest = point.pushNewtons, axis = point.normal;
        });
        middle = middle * (1 / pushes);
        double turning = 0, mostTurning = 0;
        forEach([&](const physics::PressedPoint& point, double sign) {
            const Vec3 arm = cross(axis, point.point - middle);  // As long as the way from the axis.
            turning += dot(arm, point.rubNewtons) * sign;
            mostTurning += length(arm) * point.friction * point.pushNewtons;
        });
        return std::min(std::hypot(most > 0 ? length(rubs) / most : 1, mostTurning > 0 ? turning / mostTurning : 0), 1.0);
    }

private:
    template <typename Do>
    void forEach(const Do& what) const {
        for (const auto& [touch, sign] : parts_) {
            for (Points point = touch.first; point != touch.last; ++point) what(*point, sign);
        }
    }
    std::vector<std::pair<Range, double>> parts_;
};

const double kNearly = 0.8;

bool isSliding(Range touch) {
    const double kMetresPerSecond = 0.002;  // Things that settle or give way creep more slowly than this.
    double way = 0, pushes = 0;
    for (Points point = touch.first; point != touch.last; ++point) {
        way += length(point->slides) * point->pushNewtons, pushes += point->pushNewtons;
    }
    Friction own;
    own.add(touch, 1);
    return way > kMetresPerSecond * pushes && own.share() > kNearly;
}

// Whether two parts slide along each other everywhere or nowhere. A robot has joints: on a table one of its fingers can slide while its
// base stands. What it holds slides out of its gripper as a whole.
bool slideAsOne(const BodyOwner& a, const BodyOwner& b) {
    using Kind = BodyOwner::Kind;
    return (a.kind != Kind::Robot || b.kind == Kind::Loose) && (b.kind != Kind::Robot || a.kind == Kind::Loose);
}

bool isPresser(const BodyOwner& one, const BodyOwner& other, Vec3 pushOnOther) {
    if (one.kind != other.kind) return one.kind < other.kind;
    const double kSideways = 0.2;
    // Of two things side by side it is always the same one, or it would change with every breath.
    return pushOnOther.z < kSideways * length(pushOnOther);
}

PartTouch oneOf(Range range, const std::vector<BodyOwner>& ownerOfBody) {
    PartTouch touch;
    Vec3 middle, push;
    for (Points point = range.first; point != range.last; ++point) {
        touch.pressNewtons += point->pushNewtons;
        middle = middle + point->point * point->pushNewtons;
        push = push + point->normal * point->pushNewtons + point->rubNewtons;
    }
    touch.at = middle * (1 / touch.pressNewtons);
    const BodyOwner &a = ownerOfBody[range.first->bodyA], &b = ownerOfBody[range.first->bodyB];
    const bool isByA = isPresser(a, b, push);
    touch.presser = isByA ? a.partId : b.partId, touch.pressed = isByA ? b.partId : a.partId;
    touch.pushNewtons = push * (isByA ? 1 : -1);
    return touch;
}

}

std::vector<PartTouch> touchesOf(const physics::World& world, const std::vector<BodyOwner>& ownerOfBody, const physics::Sight& sight) {
    const double kSameWay = 0.9;
    std::vector<physics::PressedPoint> points = world.pressedPoints();
    const auto bodies = [](const physics::PressedPoint& point) { return std::tie(point.bodyA, point.bodyB); };
    std::stable_sort(points.begin(), points.end(), [&](const auto& a, const auto& b) { return bodies(a) < bodies(b); });
    std::vector<PartTouch> touches;
    std::vector<Range> ranges;
    for (Points first = points.begin(); first != points.end();) {
        const Points lastOfBodies = std::find_if(first, points.end(), [&](const auto& point) { return bodies(point) != bodies(*first); });
        const Points last = std::stable_partition(first, lastOfBodies, [&, normal = first->normal](const auto& point) {
            return dot(point.normal, normal) > kSameWay;
        });
        ranges.push_back({first, last});
        touches.push_back(oneOf(ranges.back(), ownerOfBody));
        touches.back().isBehind = sight.isHidden(touches.back().at, first->bodyA, first->bodyB);
        first = last;
    }
    std::map<std::pair<int, int>, Friction> frictionOf;  // Between two parts that slide as one, by their ids, the smaller first.
    std::vector<const Friction*> asOne(touches.size());
    for (size_t i = 0; i < touches.size(); ++i) {
        const BodyOwner &a = ownerOfBody[ranges[i].first->bodyA], &b = ownerOfBody[ranges[i].first->bodyB];
        if (!slideAsOne(a, b)) continue;
        Friction& friction = frictionOf[std::minmax(a.partId, b.partId)];
        friction.add(ranges[i], a.partId < b.partId ? 1 : -1);
        asOne[i] = &friction;
    }
    for (size_t i = 0; i < touches.size(); ++i) {
        Friction own;
        own.add(ranges[i], 1);
        touches[i].nearSliding = (asOne[i] ? *asOne[i] : own).share();
        touches[i].hold = isSliding(ranges[i]) ? Hold::Slides : touches[i].nearSliding > kNearly ? Hold::NearlySlides : Hold::Holds;
    }
    return touches;
}

std::vector<Presser> pressersOf(int partId, const std::vector<PartTouch>& touches) {
    std::vector<Presser> pressers;
    for (const PartTouch& touch : touches) {
        if (touch.presser != partId && touch.pressed != partId) continue;
        const int other = touch.presser == partId ? touch.pressed : touch.presser;
        auto known = std::find_if(pressers.begin(), pressers.end(), [&](const Presser& presser) { return presser.partId == other; });
        if (known == pressers.end()) known = pressers.insert(known, {other});
        known->newtons += touch.pressNewtons;
        known->hold = std::max(known->hold, touch.hold);
    }
    std::stable_sort(pressers.begin(), pressers.end(), [](const Presser& a, const Presser& b) { return a.newtons > b.newtons; });
    return pressers;
}

const char* wordsFor(Hold hold) {
    switch (hold) {
        case Hold::Holds:
            return "holds";
        case Hold::NearlySlides:
            return "nearly slides";
        case Hold::Slides:
            return "slides";
    }
}

std::string newtonWords(double newtons) {
    if (newtons < 0.01) return "under 0.01 N";
    char words[32];
    std::snprintf(words, sizeof words, newtons < 9.95 ? "%.2g N" : "%.0f N", newtons);
    return words;
}
