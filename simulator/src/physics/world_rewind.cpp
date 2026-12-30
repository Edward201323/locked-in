#include <algorithm>

#include "solver_limits.h"
#include "world.h"

namespace physics {

namespace {

std::optional<double> timeUntilDeep(const MovingShape& a, const MovingShape& b, Vec3 normal) {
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

std::optional<double> timeUntilPassing(const MovingShape& a, const MovingShape& b) {
    const double depth = allowedDepth(std::min(a.placed.shape->smallestSide, b.placed.shape->smallestSide));
    const Nearest now = nearest(a.placed, b.placed, {}, {1e300, true});
    const double allowedGap = std::min(now.gap, 0.0) - 2 * depth;
    const std::optional<double> time = timeUntilNearer(a, b, allowedGap, World::kStepSeconds, &now);
    if (!time || nearest(a.after(*time), b.after(*time), now.normal, {1e300, true}).gap > allowedGap + depth) return std::nullopt;
    return time;
}

}

class StepRewinder {
public:
    StepRewinder(World& world, const std::vector<double>& expectedTravels);

    void addPairsOfBodiesThatWentTooFar(std::vector<World::NearPair>& pairs) const;
    void rewindIfPassedThrough(const World::NearPair& near);

private:
    using Body = World::Body;
    using PlacedPiece = World::PlacedPiece;

    struct Travel {
        Mat3 turnBefore;
        Vec3 moved, turned;
    };

    static Travel travelOf(const Body& body);
    MovingShape motionOf(const PlacedPiece& piece) const;
    bool canStopAlone(int body) const;
    bool isRewindableTree(int body) const;
    bool wentFarEnoughToCheck(int body, bool wereInContact, bool mayRewindTree) const;
    bool mayHavePassed(const PlacedPiece& pieceA, const PlacedPiece& pieceB) const;
    World::Contact* contactOf(uint64_t pair) const;
    std::optional<double> timeUntilTooDeepOrPassing(const World::NearPair& near, World::Contact* contact, const MovingShape& a,
                                                    const MovingShape& b) const;
    void rewindTree(int tree, double share, bool isStuck);
    void rewindBody(Body& body, double seconds);

    World& world_;
    std::vector<Body>& bodies_;
    const std::vector<double>& expectedTravels_;
    std::vector<Travel> travels_;
    std::vector<double> travelMetres_;
};

StepRewinder::StepRewinder(World& world, const std::vector<double>& expectedTravels)
    : world_(world), bodies_(world.bodies_), expectedTravels_(expectedTravels), travelMetres_(bodies_.size()) {
    travels_.reserve(bodies_.size());
    for (size_t i = 0; i < bodies_.size(); ++i) {
        travels_.push_back(travelOf(bodies_[i]));
        if (world_.isMoving(bodies_[i])) travelMetres_[i] = length(travels_[i].moved) + length(travels_[i].turned) * bodies_[i].reach;
    }
}

StepRewinder::Travel StepRewinder::travelOf(const Body& body) {
    return {mat3Of(body.turnBefore), body.position - body.positionBefore, rotationVectorBetween(body.turnBefore, body.turn)};
}

MovingShape StepRewinder::motionOf(const PlacedPiece& piece) const {
    const Vec3 before = bodies_[piece.body].positionBefore;
    const auto& [turn, moved, turned] = travels_[piece.body];
    return {{piece.shape.get(), before + turn * piece.position, turn * piece.turn}, before,
            moved * World::kStepsPerSecond, turned * World::kStepsPerSecond};
}

bool StepRewinder::canStopAlone(int body) const {
    return bodies_[body].motion == Motion::Free && !World::isInTree(bodies_[body]);
}

bool StepRewinder::isRewindableTree(int body) const {
    if (!World::isInTree(bodies_[body])) return false;
    const int tree = world_.treeOf(body);
    const auto isLedOnTree = [&](const Hinge& hinge) { return hinge.isOnPath && world_.treeOf(hinge.body) == tree; };
    return bodies_[tree].motion != Motion::OnPath && std::none_of(world_.hinges_.begin(), world_.hinges_.end(), isLedOnTree);
}

void StepRewinder::addPairsOfBodiesThatWentTooFar(std::vector<World::NearPair>& pairs) const {
    std::vector<bool> wentTooFar(bodies_.size());
    bool didAnyGoTooFar = false;
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const double maxMetres = std::max(expectedTravels_[i], allowedDepth(bodies_[i].smallestSide));
        wentTooFar[i] = canStopAlone(static_cast<int>(i)) && travelMetres_[i] > maxMetres;
        didAnyGoTooFar |= wentTooFar[i];
    }
    if (!didAnyGoTooFar) return;
    const auto comesFirst = [](const World::NearPair& a, const World::NearPair& b) { return a.pair < b.pair; };
    const auto count = static_cast<long>(pairs.size());
    for (const World::NearPair& near : world_.pairsThatAreNear(world_.movingPieces())) {
        const int bodyA = world_.pieces_[near.pair >> 32].body, bodyB = world_.pieces_[near.pair & 0xffffffffu].body;
        if (!wentTooFar[bodyA] && !wentTooFar[bodyB]) continue;
        if (!std::binary_search(pairs.begin(), pairs.begin() + count, near, comesFirst)) pairs.push_back(near);
    }
    std::inplace_merge(pairs.begin(), pairs.begin() + count, pairs.end(), comesFirst);
}

bool StepRewinder::wentFarEnoughToCheck(int body, bool wereInContact, bool mayRewindTree) const {
    if (!canStopAlone(body) && !(mayRewindTree && isRewindableTree(body))) return false;
    const double smallestSide = bodies_[body].smallestSide;
    return travelMetres_[body] > (wereInContact ? 0.2 * smallestSide : allowedDepth(smallestSide));
}

bool StepRewinder::mayHavePassed(const PlacedPiece& pieceA, const PlacedPiece& pieceB) const {
    const double thinnestSide = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide);
    if (travelMetres_[pieceA.body] + travelMetres_[pieceB.body] <= thinnestSide) return false;
    double distance = 0;
    for (int number : {pieceA.body, pieceB.body}) {
        const Body& body = bodies_[number];
        const Vec3 turned = travels_[number].turned;
        const double aboutLongAxis = World::isSlender(body) ? dot(turned, travels_[number].turnBefore * body.longAxis) : 0;
        const double swung = std::sqrt(std::max(dot(turned, turned) - aboutLongAxis * aboutLongAxis, 0.0));
        distance += length(travels_[number].moved) + swung * body.reach;
    }
    return distance > thinnestSide;
}

World::Contact* StepRewinder::contactOf(uint64_t pair) const {
    std::vector<World::Contact>& contacts = world_.contacts_;
    const auto found = std::lower_bound(contacts.begin(), contacts.end(), pair,
                                        [](const World::Contact& contact, uint64_t wanted) { return contact.pair < wanted; });
    return found != contacts.end() && found->pair == pair ? &*found : nullptr;
}

void StepRewinder::rewindIfPassedThrough(const World::NearPair& near) {
    const PlacedPiece& pieceA = world_.pieces_[near.pair >> 32];
    const PlacedPiece& pieceB = world_.pieces_[near.pair & 0xffffffffu];
    const double travel = travelMetres_[pieceA.body] + travelMetres_[pieceB.body];
    if (near.gap - near.travelAtSearch > travel || (near.gap > travel && !mayHavePassed(pieceA, pieceB))) return;

    Body& bodyA = bodies_[pieceA.body];
    Body& bodyB = bodies_[pieceB.body];
    World::Contact* const contact = contactOf(near.pair);
    const bool mayRewindTree = !World::isInTree(bodyA) || !World::isInTree(bodyB);
    if (!wentFarEnoughToCheck(pieceA.body, contact, mayRewindTree) && !wentFarEnoughToCheck(pieceB.body, contact, mayRewindTree)) return;

    const auto canRewind = [&](int body) { return !world_.isOnPathOrHinged(bodies_[body]) || isRewindableTree(body); };
    const MovingShape a = motionOf(pieceA), b = motionOf(pieceB);
    std::optional<double> time;
    if (!contact && !near.hasSeparated) {
        time = timeUntilNearer(a, b, -touchingGap(*pieceA.shape, *pieceB.shape), World::kStepSeconds, nullptr);
    } else if (mayRewindTree && canRewind(pieceA.body) && canRewind(pieceB.body)) {
        time = timeUntilTooDeepOrPassing(near, contact, a, b);
    }
    if (!time) return;

    const bool isStuck = contact && contact->interruptedSteps > 1;
    for (int body : {pieceA.body, pieceB.body}) {
        if (mayRewindTree && isRewindableTree(body)) rewindTree(world_.treeOf(body), *time * World::kStepsPerSecond, isStuck);
    }
    for (Body* body : {&bodyA, &bodyB}) {
        if (body->motion == Motion::Free && !body->isAsleep && !World::isInTree(*body)) rewindBody(*body, *time);
    }
}

std::optional<double> StepRewinder::timeUntilTooDeepOrPassing(const World::NearPair& near, World::Contact* contact, const MovingShape& a,
                                                              const MovingShape& b) const {
    const int kMaxInterruptedSteps = 8;
    const PlacedPiece& pieceA = world_.pieces_[near.pair >> 32];
    const PlacedPiece& pieceB = world_.pieces_[near.pair & 0xffffffffu];
    const Vec3 along = contact ? contact->normal : near.separatedNormal;
    const double depth = allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide));
    const bool endsApart = gapAlong(world_.moving(pieceA).placed, world_.moving(pieceB).placed, along) > -depth;
    std::optional<double> time;
    if (contact) {
        if (!endsApart && contact->interruptedSteps < kMaxInterruptedSteps) time = timeUntilDeep(a, b, along);
        contact->interruptedSteps = time ? contact->interruptedSteps + 1 : 0;
    }
    if (time || !mayHavePassed(pieceA, pieceB)) return time;
    const bool stayedApart = endsApart && gapAlong(a.placed, b.placed, along) > -depth;
    return stayedApart ? std::nullopt : timeUntilPassing(a, b);
}

void StepRewinder::rewindTree(int tree, double share, bool isStuck) {
    std::vector<Hinge>& hinges = world_.hinges_;
    Body& base = bodies_[tree];
    std::vector<int> treeHinges;
    for (int i = 0; i < world_.hingeCount(); ++i) {
        if (world_.treeOf(hinges[i].body) == tree) treeHinges.push_back(i);
    }
    std::vector<double> energyBefore;
    for (const Linkage& linkage : world_.linkagesOf(treeHinges)) energyBefore.push_back(linkage.isDriven() ? 0 : linkage.energy());

    if (base.motion == Motion::Free) {
        const Pose rewound = between({base.positionBefore, base.turnBefore}, {base.position, base.turn}, share);
        base.position = rewound.position;
        base.turn = rewound.turn;
        travels_[tree] = travelOf(base);
    }
    for (int i : treeHinges) {
        hinges[i].angle = hinges[i].angleBefore + (hinges[i].angle - hinges[i].angleBefore) * share;
        if (isStuck) hinges[i].speed *= share;
    }

    std::vector<Linkage> linkages = world_.linkagesOf(treeHinges);
    for (size_t i = 0; i < linkages.size(); ++i) {
        const double gained = linkages[i].isDriven() ? 0 : linkages[i].energy() - energyBefore[i];
        if (gained <= 0) continue;
        linkages[i].removeEnergy(gained, true);
        if (!linkages[i].isLoose()) continue;
        const Twist twist = linkages[i].twist(linkages[i].firstLinkWithBody());
        base.velocity = twist.velocity;
        base.spin = twist.spin;
    }

    std::vector<Pose> posesBefore;
    for (int i : treeHinges) posesBefore.push_back({bodies_[hinges[i].body].positionBefore, bodies_[hinges[i].body].turnBefore});
    world_.placeOnHinges(treeHinges);
    for (size_t i = 0; i < treeHinges.size(); ++i) {
        const int moved = hinges[treeHinges[i]].body;
        bodies_[moved].positionBefore = posesBefore[i].position;
        bodies_[moved].turnBefore = posesBefore[i].turn;
        travels_[moved] = travelOf(bodies_[moved]);
    }
}

void StepRewinder::rewindBody(Body& body, double seconds) {
    const Pose rewound = between({body.positionBefore, body.turnBefore}, {body.position, body.turn}, seconds * World::kStepsPerSecond);
    body.spin = mat3Of(rewound.turn * inverseOf(body.turn)) * body.spin;
    body.velocity = body.velocity - world_.settings_.gravity * (World::kStepSeconds - seconds);
    body.position = rewound.position;
    body.turn = rewound.turn;
    travels_[&body - bodies_.data()] = travelOf(body);
}

void World::stopWhatPassedThrough(std::vector<NearPair>& pairs, const std::vector<double>& expectedTravels) {
    StepRewinder rewinder(*this, expectedTravels);
    rewinder.addPairsOfBodiesThatWentTooFar(pairs);
    for (const NearPair& near : pairs) rewinder.rewindIfPassedThrough(near);
}

}
