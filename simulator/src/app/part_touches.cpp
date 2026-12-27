#include "part_touches.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <tuple>

namespace {

using Points = std::vector<physics::PressedPoint>::iterator;

Hold holdOf(double nearSliding, double metresPerSecond) {
    const double kSlides = 0.002;  // Things that settle or give way creep more slowly than this.
    const double kNearly = 0.8;
    if (metresPerSecond > kSlides && nearSliding > kNearly) return Hold::Slides;
    return nearSliding > kNearly ? Hold::NearlySlides : Hold::Holds;
}

// A touch can slide away and it can turn on the spot, and each takes a share of its friction. The two shares add up nearly as the
// sides of a right angle do.
double shareOf(double friction, double most, double turning, double mostTurning) {
    return std::min(std::hypot(most > 0 ? friction / most : 1, mostTurning > 0 ? turning / mostTurning : 0), 1.0);
}

bool isPresser(const BodyOwner& one, const BodyOwner& other, Vec3 pushOnOther) {
    if (one.kind != other.kind) return one.kind < other.kind;
    const double kSideways = 0.2;
    // Of two things side by side it is always the same one, or it would change with every breath.
    return pushOnOther.z < kSideways * length(pushOnOther);
}

PartTouch oneOf(Points first, Points last, const std::vector<BodyOwner>& ownerOfBody) {
    PartTouch touch;
    Vec3 middle, rubs, pushes;
    double most = 0, slides = 0;
    for (Points point = first; point != last; ++point) {
        touch.pressNewtons += point->pushNewtons;
        middle = middle + point->point * point->pushNewtons;
        pushes = pushes + point->normal * point->pushNewtons;
        rubs = rubs + point->rubNewtons;
        most += point->friction * point->pushNewtons;
        slides += length(point->slides) * point->pushNewtons;
    }
    touch.at = middle * (1 / touch.pressNewtons);
    const BodyOwner &a = ownerOfBody[first->bodyA], &b = ownerOfBody[first->bodyB];
    touch.presser = a.partId, touch.pressed = b.partId;
    touch.pushNewtons = pushes + rubs;
    if (!isPresser(a, b, touch.pushNewtons)) {
        std::swap(touch.presser, touch.pressed);
        touch.pushNewtons = touch.pushNewtons * -1;
    }
    double turning = 0, mostTurning = 0;
    for (Points point = first; point != last; ++point) {
        const Vec3 arm = point->point - touch.at;
        turning += dot(cross(arm, point->rubNewtons), point->normal);
        mostTurning += length(arm) * point->friction * point->pushNewtons;
    }
    touch.nearSliding = shareOf(length(rubs), most, std::fabs(turning), mostTurning);
    touch.hold = holdOf(touch.nearSliding, slides / touch.pressNewtons);
    return touch;
}

}

std::vector<PartTouch> touchesOf(const physics::World& world, const std::vector<BodyOwner>& ownerOfBody, const physics::Sight& sight) {
    const double kSameWay = 0.9;
    std::vector<physics::PressedPoint> points = world.pressedPoints();
    const auto bodies = [](const physics::PressedPoint& point) { return std::tie(point.bodyA, point.bodyB); };
    std::stable_sort(points.begin(), points.end(), [&](const auto& a, const auto& b) { return bodies(a) < bodies(b); });
    std::vector<PartTouch> touches;
    for (Points first = points.begin(); first != points.end();) {
        const Points lastOfBodies = std::find_if(first, points.end(), [&](const auto& point) { return bodies(point) != bodies(*first); });
        const Points last = std::stable_partition(first, lastOfBodies, [&, normal = first->normal](const auto& point) {
            return dot(point.normal, normal) > kSameWay;
        });
        touches.push_back(oneOf(first, last, ownerOfBody));
        touches.back().isBehind = sight.isHidden(touches.back().at, first->bodyA, first->bodyB);
        first = last;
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
