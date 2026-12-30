#include "part_touches.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <tuple>

namespace {

using Points = std::vector<physics::PressedPoint>::iterator;

struct PointsOfTouch {
    Points first, last;
};

class Friction {
public:
    void add(PointsOfTouch touch, double signOnSecond) { parts_.push_back({touch, signOnSecond}); }
    double shareOfMost() const {
        Vec3 middle, frictionNewtons;
        double pushes = 0, most = 0, hardest = 0;
        Vec3 axis;
        forEach([&](const physics::PressedPoint& point, double signOnSecond) {
            middle = middle + point.point * point.normalNewtons;
            frictionNewtons = frictionNewtons + point.frictionNewtons * signOnSecond;
            pushes += point.normalNewtons;
            most += point.friction * point.normalNewtons;
            if (point.normalNewtons > hardest) {
                hardest = point.normalNewtons;
                axis = point.normal;
            }
        });
        middle = middle * (1 / pushes);
        double turning = 0, mostTurning = 0;
        forEach([&](const physics::PressedPoint& point, double signOnSecond) {
            const Vec3 leverArm = cross(axis, point.point - middle);
            turning += dot(leverArm, point.frictionNewtons) * signOnSecond;
            mostTurning += length(leverArm) * point.friction * point.normalNewtons;
        });
        return std::min(std::hypot(most > 0 ? length(frictionNewtons) / most : 1, mostTurning > 0 ? turning / mostTurning : 0), 1.0);
    }

private:
    template <typename Do>
    void forEach(const Do& what) const {
        for (const auto& [touch, signOnSecond] : parts_) {
            for (Points point = touch.first; point != touch.last; ++point) what(*point, signOnSecond);
        }
    }
    std::vector<std::pair<PointsOfTouch, double>> parts_;
};

const double kNearlySlidingShare = 0.8;

bool isSliding(PointsOfTouch touch) {
    const double kFastestCreepMetresPerSecond = 0.002;
    double way = 0, pushes = 0;
    for (Points point = touch.first; point != touch.last; ++point) {
        way += length(point->slidingVelocity) * point->normalNewtons;
        pushes += point->normalNewtons;
    }
    Friction own;
    own.add(touch, 1);
    return way > kFastestCreepMetresPerSecond * pushes && own.shareOfMost() > kNearlySlidingShare;
}

bool slideEverywhereOrNowhere(const BodyOwner& a, const BodyOwner& b) {
    using Kind = BodyOwner::Kind;
    return (a.kind != Kind::Robot || b.kind == Kind::Loose) && (b.kind != Kind::Robot || a.kind == Kind::Loose);
}

bool isPresser(const BodyOwner& one, const BodyOwner& other, Vec3 pushOnOther) {
    if (one.kind != other.kind) return one.kind < other.kind;
    const double kSidewaysShare = 0.2;
    const bool otherIsBelowOrBeside = pushOnOther.z < kSidewaysShare * length(pushOnOther);
    return otherIsBelowOrBeside;
}

PartTouch touchFrom(PointsOfTouch range, const std::vector<BodyOwner>& ownerOfBody) {
    PartTouch touch;
    Vec3 middle, push;
    for (Points point = range.first; point != range.last; ++point) {
        touch.pressNewtons += point->normalNewtons;
        middle = middle + point->point * point->normalNewtons;
        push = push + point->normal * point->normalNewtons + point->frictionNewtons;
    }
    touch.at = middle * (1 / touch.pressNewtons);
    const BodyOwner &a = ownerOfBody[range.first->bodyA], &b = ownerOfBody[range.first->bodyB];
    const bool isByA = isPresser(a, b, push);
    touch.presser = isByA ? a.partId : b.partId;
    touch.pressed = isByA ? b.partId : a.partId;
    touch.pushNewtons = push * (isByA ? 1 : -1);
    return touch;
}

}

std::vector<PartTouch> touchesOf(const physics::World& world, const std::vector<BodyOwner>& ownerOfBody, const physics::Sight& sight) {
    const double kSameDirectionCosine = 0.9;
    std::vector<physics::PressedPoint> points = world.pressedPoints();
    const auto bodies = [](const physics::PressedPoint& point) { return std::tie(point.bodyA, point.bodyB); };
    std::stable_sort(points.begin(), points.end(), [&](const auto& a, const auto& b) { return bodies(a) < bodies(b); });
    std::vector<PartTouch> touches;
    std::vector<PointsOfTouch> ranges;
    for (Points first = points.begin(); first != points.end();) {
        const Points lastOfBodies = std::find_if(first, points.end(), [&](const auto& point) { return bodies(point) != bodies(*first); });
        const Points last = std::stable_partition(first, lastOfBodies, [&, normal = first->normal](const auto& point) {
            return dot(point.normal, normal) > kSameDirectionCosine;
        });
        ranges.push_back({first, last});
        touches.push_back(touchFrom(ranges.back(), ownerOfBody));
        touches.back().isBehind = sight.isHidden(touches.back().at, first->bodyA, first->bodyB);
        first = last;
    }
    std::map<std::pair<int, int>, Friction> frictionOfPartPair;
    std::vector<const Friction*> sharedFriction(touches.size());
    for (size_t i = 0; i < touches.size(); ++i) {
        const BodyOwner &a = ownerOfBody[ranges[i].first->bodyA], &b = ownerOfBody[ranges[i].first->bodyB];
        if (!slideEverywhereOrNowhere(a, b)) continue;
        Friction& friction = frictionOfPartPair[std::minmax(a.partId, b.partId)];
        friction.add(ranges[i], a.partId < b.partId ? 1 : -1);
        sharedFriction[i] = &friction;
    }
    for (size_t i = 0; i < touches.size(); ++i) {
        Friction own;
        own.add(ranges[i], 1);
        touches[i].nearSliding = (sharedFriction[i] ? *sharedFriction[i] : own).shareOfMost();
        touches[i].hold = isSliding(ranges[i]) ? Hold::Slides : touches[i].nearSliding > kNearlySlidingShare ? Hold::NearlySlides : Hold::Holds;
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
