#include <algorithm>

#include "solver_limits.h"
#include "world.h"

namespace physics {

namespace {

std::optional<double> timeUntilDeep(const Moving& a, const Moving& b, Vec3 normal) {
    const double depth = allowedDepth(std::min(a.placed.shape->smallestSide, b.placed.shape->smallestSide));
    const auto gapAfter = [&](double seconds) {
        return nearest(a.after(seconds), b.after(seconds), normal, {0, true}).gap;
    };
    double early = 0, late = World::kStepSeconds;
    const double last = gapAfter(late);
    if (last >= -depth) return std::nullopt;
    const double allowedGap = std::min(gapAfter(0), 0.0) - depth;
    if (last >= allowedGap) return std::nullopt;
    const int kHalvings = 6;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = (early + late) / 2;
        (gapAfter(middle) >= allowedGap ? early : late) = middle;
    }
    return early;
}

std::optional<double> timeUntilPassing(const Moving& a, const Moving& b) {
    const double depth = allowedDepth(std::min(a.placed.shape->smallestSide, b.placed.shape->smallestSide));
    const Nearest now = nearest(a.placed, b.placed, {}, {1e300, true});
    const double allowedGap = std::min(now.gap, 0.0) - 2 * depth;
    const std::optional<double> time = timeUntilNearer(a, b, allowedGap, World::kStepSeconds, &now);
    if (!time || nearest(a.after(*time), b.after(*time), now.normal, {1e300, true}).gap > allowedGap + depth) return std::nullopt;
    return time;
}

}

void World::stopWhatPassedThrough(std::vector<NearPair>& pairs, const std::vector<double>& expectedTravels) {
    struct Travel {
        Mat3 turnBefore;
        Vec3 moved, turned;
    };
    const auto travelOf = [&](const Body& body) {
        return Travel{mat3Of(body.turnBefore), body.position - body.positionBefore, wayBetween(body.turnBefore, body.turn)};
    };
    std::vector<Travel> travels;
    travels.reserve(bodies_.size());
    std::vector<double> travelMetres(bodies_.size());
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const Body& body = bodies_[i];
        travels.push_back(travelOf(body));
        if (isMoving(body)) travelMetres[i] = length(travels[i].moved) + length(travels[i].turned) * body.reach;
    }
    const auto canBeStopped = [&](int body) { return bodies_[body].motion == Motion::Free && !isInTree(bodies_[body]); };
    std::vector<bool> wentTooFar(bodies_.size());
    bool didAnyGoTooFar = false;
    for (size_t i = 0; i < bodies_.size(); ++i) {
        wentTooFar[i] = canBeStopped(static_cast<int>(i)) && travelMetres[i] > std::max(expectedTravels[i], allowedDepth(bodies_[i].smallestSide));
        didAnyGoTooFar |= wentTooFar[i];
    }
    if (didAnyGoTooFar) {
        const auto comesFirst = [](const NearPair& a, const NearPair& b) { return a.pair < b.pair; };
        const auto count = static_cast<long>(pairs.size());
        for (const NearPair& near : pairsThatAreNear(movingPieces())) {
            if (!wentTooFar[pieces_[near.pair >> 32].body] && !wentTooFar[pieces_[near.pair & 0xffffffffu].body]) continue;
            if (!std::binary_search(pairs.begin(), pairs.begin() + count, near, comesFirst)) pairs.push_back(near);
        }
        std::inplace_merge(pairs.begin(), pairs.begin() + count, pairs.end(), comesFirst);
    }
    const auto isRewindableTree = [&](int body) {
        if (!isInTree(bodies_[body])) return false;
        const int tree = treeOf(body);
        return bodies_[tree].motion != Motion::OnPath && std::none_of(hinges_.begin(), hinges_.end(), [&](const Hinge& hinge) {
            return hinge.isOnPath && treeOf(hinge.body) == tree;
        });
    };
    const auto rewindTree = [&](int tree, double share, bool isStuck) {
        Body& base = bodies_[tree];
        std::vector<int> treeHinges;
        for (int i = 0; i < hingeCount(); ++i) {
            if (treeOf(hinges_[i].body) == tree) treeHinges.push_back(i);
        }
        std::vector<double> energyBefore;
        for (const Linkage& linkage : linkagesOf(treeHinges)) energyBefore.push_back(linkage.isDriven() ? 0 : linkage.energy());
        if (base.motion == Motion::Free) {
            const Pose rewound = between({base.positionBefore, base.turnBefore}, {base.position, base.turn}, share);
            base.position = rewound.position;
            base.turn = rewound.turn;
            travels[tree] = travelOf(base);
        }
        for (int i : treeHinges) {
            hinges_[i].angle = hinges_[i].angleBefore + (hinges_[i].angle - hinges_[i].angleBefore) * share;
            if (isStuck) hinges_[i].speed *= share;
        }
        std::vector<Linkage> linkages = linkagesOf(treeHinges);
        for (size_t i = 0; i < linkages.size(); ++i) {
            const double gained = linkages[i].isDriven() ? 0 : linkages[i].energy() - energyBefore[i];
            if (gained <= 0) continue;
            linkages[i].removeEnergy(gained, true);
            if (!linkages[i].isLoose()) continue;
            const Twist twist = linkages[i].twist(linkages[i].firstLinkWithBody());
            base.velocity = twist.velocity;
            base.spin = twist.spin;
        }
        std::vector<Pose> before;
        for (int hinge : treeHinges) before.push_back({bodies_[hinges_[hinge].body].positionBefore, bodies_[hinges_[hinge].body].turnBefore});
        placeOnHinges(treeHinges);
        for (size_t i = 0; i < treeHinges.size(); ++i) {
            Body& body = bodies_[hinges_[treeHinges[i]].body];
            body.positionBefore = before[i].position;
            body.turnBefore = before[i].turn;
            travels[&body - bodies_.data()] = travelOf(body);
        }
    };
    const auto wentFarEnoughToCheck = [&](int body, bool isKnown, bool mayRewindTree) {
        const double smallestSide = bodies_[body].smallestSide;
        return (canBeStopped(body) || (mayRewindTree && isRewindableTree(body))) && travelMetres[body] > (isKnown ? 0.2 * smallestSide : allowedDepth(smallestSide));
    };
    const auto motionOf = [&](const PlacedPiece& piece) {
        const Vec3 before = bodies_[piece.body].positionBefore;
        const auto& [turn, moved, turned] = travels[piece.body];
        return Moving{{piece.shape.get(), before + turn * piece.position, turn * piece.turn}, before,
                      moved * kStepsPerSecond, turned * kStepsPerSecond};
    };
    const auto mayHavePassed = [&](const PlacedPiece& pieceA, const PlacedPiece& pieceB) {
        const double least = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide);
        if (travelMetres[pieceA.body] + travelMetres[pieceB.body] <= least) return false;
        double distance = 0;
        for (int number : {pieceA.body, pieceB.body}) {
            const Body& body = bodies_[number];
            const Vec3 turned = travels[number].turned;
            const double about = isSlender(body) ? dot(turned, travels[number].turnBefore * body.longAxis) : 0;
            distance += length(travels[number].moved) + std::sqrt(std::max(dot(turned, turned) - about * about, 0.0)) * body.reach;
        }
        return distance > least;
    };
    for (const auto& [pair, gap, waysThen, hasParted, partedAlong] : pairs) {
        const PlacedPiece& pieceA = pieces_[pair >> 32];
        const PlacedPiece& pieceB = pieces_[pair & 0xffffffffu];
        const double travel = travelMetres[pieceA.body] + travelMetres[pieceB.body];
        if (gap - waysThen > travel || (gap > travel && !mayHavePassed(pieceA, pieceB))) continue;
        Body& bodyA = bodies_[pieceA.body];
        Body& bodyB = bodies_[pieceB.body];
        const auto known = std::lower_bound(contacts_.begin(), contacts_.end(), pair,
                                            [](const Contact& contact, uint64_t wanted) { return contact.pair < wanted; });
        const bool isKnown = known != contacts_.end() && known->pair == pair;
        const bool mayRewindTree = !isInTree(bodyA) || !isInTree(bodyB);
        if (!wentFarEnoughToCheck(pieceA.body, isKnown, mayRewindTree) && !wentFarEnoughToCheck(pieceB.body, isKnown, mayRewindTree)) continue;
        const Moving a = motionOf(pieceA), b = motionOf(pieceB);
        std::optional<double> time;
        if (!isKnown && !hasParted) {
            time = timeUntilNearer(a, b, -touchingGap(*pieceA.shape, *pieceB.shape), kStepSeconds, nullptr);
        } else if (mayRewindTree && (!isLed(bodyA) || isRewindableTree(pieceA.body)) && (!isLed(bodyB) || isRewindableTree(pieceB.body))) {
            const int kMaxInterruptedSteps = 8;
            const Vec3 along = isKnown ? known->normal : partedAlong;
            const double depth = allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide));
            const bool endsApart = gapAlong(moving(pieceA).placed, moving(pieceB).placed, along) > -depth;
            if (isKnown && !endsApart && known->interruptedSteps < kMaxInterruptedSteps) time = timeUntilDeep(a, b, along);
            if (isKnown) known->interruptedSteps = time ? known->interruptedSteps + 1 : 0;
            if (!time && mayHavePassed(pieceA, pieceB) && !(endsApart && gapAlong(a.placed, b.placed, along) > -depth)) {
                time = timeUntilPassing(a, b);
            }
        }
        if (!time) continue;
        for (int body : {pieceA.body, pieceB.body}) {
            if (mayRewindTree && isRewindableTree(body)) rewindTree(treeOf(body), *time * kStepsPerSecond, isKnown && known->interruptedSteps > 1);
        }
        for (Body* body : {&bodyA, &bodyB}) {
            if (body->motion != Motion::Free || body->isAsleep || isInTree(*body)) continue;
            const Pose there = between({body->positionBefore, body->turnBefore}, {body->position, body->turn},
                                       *time * kStepsPerSecond);
            body->spin = mat3Of(there.turn * opposite(body->turn)) * body->spin;
            body->velocity = body->velocity - settings_.gravity * (kStepSeconds - *time);
            body->position = there.position;
            body->turn = there.turn;
            travels[body - bodies_.data()] = travelOf(*body);
        }
    }
}

}
