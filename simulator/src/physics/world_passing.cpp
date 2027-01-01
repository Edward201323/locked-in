#include <algorithm>

#include "solver_limits.h"
#include "world.h"

namespace physics {

namespace {

const double kWedgedMetresAtStart = 0.0001;
const double kSeparationAcceleration = 20;
const double kTrialSeconds = 1.5;
const double kCalmSpeed = 0.005;
const int kMaxFastStepsOfThing = 3;
const int kCalmStepsToPass = 24;
const double kThrownThingSpeed = 1.1;
const double kThrownArmSpeed = 0.5;

}

void World::letPass(int bodyA, int pieceA, int bodyB, int pieceB) {
    const uint64_t pair = pairOf(bodies_[bodyA].firstPiece + pieceA, bodies_[bodyB].firstPiece + pieceB);
    passing_.insert(std::lower_bound(passing_.begin(), passing_.end(), pair), pair);
}

void World::letPassUntilApart(int baseOfTree) {
    const int count = static_cast<int>(bodies_.size());
    std::vector<int> things;
    for (int other = 0; other < count; ++other) {
        if (other == baseOfTree || bodies_[other].parentBody >= 0 || !areInsideEachOther({baseOfTree, other}, kInterlockedMetres)) continue;
        const bool hasHinges = std::any_of(hinges_.begin(), hinges_.end(), [&](const Hinge& hinge) { return treeOf(hinge.body) == other; });
        if (!hasHinges && carries(other, baseOfTree)) continue;
        if (!hasHinges) things.push_back(other);
        letTreesPass(baseOfTree, other);
    }
    for (int body = 0; body < count; ++body) {
        if (treeOf(body) != baseOfTree) continue;
        for (int other = 0; other < count; ++other) {
            const Body &link = bodies_[body], &thing = bodies_[other];
            const bool isLoose = thing.motion == Motion::Free && !isInTree(thing);
            const std::pair<int, int> both = std::minmax({body, other});
            if (isLoose || body == other || link.parentBody == other || thing.parentBody == body) continue;
            if (std::count(wedgedBodies_.begin(), wedgedBodies_.end(), both) > 0) continue;
            if (nearestOf(body, other).gap < -kWedgedMetresAtStart) wedgedBodies_.push_back(both);
        }
    }
    if (things.empty()) return;
    const auto touchAgain = [&](int thing) {
        const std::pair<int, int> both = std::minmax({baseOfTree, thing});
        passingTrees_.erase(std::find(passingTrees_.begin(), passingTrees_.end(), both));
    };
    for (int thing : things) touchAgain(thing);
    if (!wouldThrow(baseOfTree, things, true)) return;
    for (int thing : things) letTreesPass(baseOfTree, thing);
    const bool fallsAnyway = wouldThrow(baseOfTree, {}, true);
    for (int thing : things) {
        touchAgain(thing);
        const bool isAlone = things.size() == 1;
        if ((!isAlone && !wouldThrow(baseOfTree, {thing}, true)) || (fallsAnyway && !wouldThrow(baseOfTree, {thing}, false))) continue;
        letTreesPass(baseOfTree, thing);
    }
}

World World::without(int baseOfTree) const {
    World rest = *this;
    const auto isLeaving = [&](int body) { return treeOf(body) == baseOfTree; };
    const auto isOfLeaving = [&](const Contact& contact) { return isLeaving(contact.bodyA) || isLeaving(contact.bodyB); };
    for (const Contact& contact : contacts_) {
        if (isOfLeaving(contact)) rest.wake(isLeaving(contact.bodyA) ? contact.bodyB : contact.bodyA);
    }
    rest.contacts_.erase(std::remove_if(rest.contacts_.begin(), rest.contacts_.end(), isOfLeaving), rest.contacts_.end());
    const auto hasLeaving = [&](const std::pair<int, int>& trees) { return trees.first == baseOfTree || trees.second == baseOfTree; };
    rest.passingTrees_.erase(std::remove_if(rest.passingTrees_.begin(), rest.passingTrees_.end(), hasLeaving), rest.passingTrees_.end());
    for (int body = 0; body < bodyCount(); ++body) {
        if (!isLeaving(body)) continue;
        Body& gone = rest.bodies_[body];
        gone.motion = Motion::Still;
        gone.isLeftOut = true;
        gone.velocity = gone.spin = {};
    }
    return rest;
}

void World::keepOnlyTouching(int baseOfTree, const std::vector<int>& things) {
    std::vector<int> bodiesToKeep = things;
    for (int body = 0; body < bodyCount(); ++body) {
        if (treeOf(body) == baseOfTree) bodiesToKeep.push_back(body);
    }
    std::vector<char> stays(bodies_.size());
    for (int body = 0; body < bodyCount(); ++body) {
        const int tree = treeOf(body);
        if (bodies_[body].motion != Motion::Free || stays[tree]) continue;
        stays[tree] = std::count(bodiesToKeep.begin(), bodiesToKeep.end(), body) > 0 ||
                      std::any_of(bodiesToKeep.begin(), bodiesToKeep.end(), [&](int each) {
                          const std::pair<int, int> trees = std::minmax({tree, treeOf(each)});
                          return std::count(passingTrees_.begin(), passingTrees_.end(), trees) == 0 &&
                                 nearestOf(each, body).gap < kInterlockedMetres;
                      });
    }
    const auto isLeftOutPair = [&](const std::pair<int, int>& trees) {
        const bool staysFirst = stays[trees.first], staysSecond = stays[trees.second];
        if (staysFirst != staysSecond) bodies_[staysFirst ? trees.second : trees.first].isLeftOut = true;
        return !staysFirst || !staysSecond;
    };
    passingTrees_.erase(std::remove_if(passingTrees_.begin(), passingTrees_.end(), isLeftOutPair), passingTrees_.end());
    for (int body = 0; body < bodyCount(); ++body) {
        const int tree = treeOf(body);
        if (bodies_[body].motion == Motion::Free && !stays[tree]) bodies_[body].motion = Motion::Still;
        bodies_[body].isLeftOut = bodies_[tree].isLeftOut;
    }
}

bool World::wouldThrow(int baseOfTree, const std::vector<int>& things, bool hasWeight) const {
    World trial = *this;
    trial.keepOnlyTouching(baseOfTree, things);
    if (!hasWeight) trial.settings_.gravity = {};
    for (Hinge& hinge : trial.hinges_) {
        hinge.goal = {hinge.angle, 0};
        hinge.speed = 0;
    }
    for (Body& body : trial.bodies_) body.velocity = body.spin = {};
    const auto speedOf = [](const Body& body) {
        const double travel = length(body.position - body.positionBefore) +
                              length(rotationVectorBetween(body.turnBefore, body.turn)) * body.reach;
        return std::max(travel * kStepsPerSecond, length(body.velocity) + length(body.spin) * body.reach);
    };
    std::vector<double> highestPotential(things.size(), -INFINITY);
    std::vector<int> fastSteps(things.size());
    int calmSteps = 0;
    for (int step = 0; step < kTrialSeconds * kStepsPerSecond && calmSteps < kCalmStepsToPass; ++step) {
        trial.step();
        double fastest = 0;
        for (int body = 0; body < bodyCount(); ++body) {
            if (treeOf(body) == baseOfTree) fastest = std::max(fastest, speedOf(trial.bodies_[body]));
        }
        if (fastest > kThrownArmSpeed) return true;
        for (size_t i = 0; i < things.size(); ++i) {
            const Body& thing = trial.bodies_[things[i]];
            const double speed = length(thing.position - thing.positionBefore) * kStepsPerSecond;
            const double potential = -dot(trial.settings_.gravity, thing.position + thing.positionBefore) / 2;
            highestPotential[i] = std::max(highestPotential[i], potential);
            const double squaredSpeedFromPushes = speed * speed - 2 * (highestPotential[i] - potential);
            fastSteps[i] = squaredSpeedFromPushes > kThrownArmSpeed * kThrownArmSpeed ? fastSteps[i] + 1 : 0;
            if (squaredSpeedFromPushes > kThrownThingSpeed * kThrownThingSpeed || fastSteps[i] > kMaxFastStepsOfThing) return true;
            fastest = std::max(fastest, speedOf(thing));
        }
        calmSteps = fastest < kCalmSpeed ? calmSteps + 1 : 0;
    }
    return false;
}

Nearest World::nearestOf(int bodyA, int bodyB) const {
    Nearest closest;
    closest.gap = INFINITY;
    const auto reachOf = [](const Shape& shape) {
        return shape.kind == Shape::Kind::Floor ? INFINITY : shape.coreReach + 2 * shape.margin;
    };
    for (int a = bodies_[bodyA].firstPiece; a < pieceCount() && pieces_[a].body == bodyA; ++a) {
        const Placed placedA = moving(pieces_[a]).placed;
        for (int b = bodies_[bodyB].firstPiece; b < pieceCount() && pieces_[b].body == bodyB; ++b) {
            if (std::binary_search(passing_.begin(), passing_.end(), pairOf(std::min(a, b), std::max(a, b)))) continue;
            const Placed placedB = moving(pieces_[b]).placed;
            const double maxDistance = reachOf(*placedA.shape) + reachOf(*placedB.shape) + kInterlockedMetres;
            if (length(placedA.position - placedB.position) > maxDistance) continue;
            const Nearest now = nearest(placedA, placedB, {}, {kInterlockedMetres, true});
            if (now.gap < closest.gap) closest = now;
        }
    }
    return closest;
}

bool World::carries(int body, int base) const {
    const bool isLoose = bodies_[body].motion == Motion::Free;
    if (isInTree(bodies_[body]) || (isLoose && bodies_[base].motion != Motion::Free)) return false;
    const Nearest near = nearestOf(body, base);
    if (isLoose && near.gap < -kInterlockedMetres) return false;
    return near.gap < kInterlockedMetres && dot(near.normal, settings_.gravity) < -0.7 * length(settings_.gravity);
}

void World::pushPassingThingsApart() {
    for (const auto& [first, second] : passingTrees_) {
        const auto isLoose = [this](int body) { return bodies_[body].motion == Motion::Free && !isInTree(bodies_[body]); };
        if (!isLoose(first) && !isLoose(second)) continue;
        const int body = isLoose(first) ? first : second, otherTree = body == first ? second : first;
        Body& thing = bodies_[body];
        Vec3 direction, awayFromPieces;
        double totalDepth = 0;
        for (const PlacedPiece& piece : pieces_) {
            if (treeOf(piece.body) != otherTree) continue;
            const Placed otherPlaced = moving(piece).placed;
            for (int ownPiece = thing.firstPiece; ownPiece < pieceCount() && pieces_[ownPiece].body == body; ++ownPiece) {
                const Nearest near = nearest(otherPlaced, moving(pieces_[ownPiece]).placed, {}, {0, true});
                if (near.gap >= 0) continue;
                totalDepth -= near.gap;
                direction = direction - near.normal * near.gap;
                awayFromPieces = awayFromPieces - (thing.position - otherPlaced.position) * near.gap;
            }
        }
        if (length(direction) < totalDepth / 2) direction = awayFromPieces;
        const Vec3 up = normalize(settings_.gravity * -1);
        direction = normalize(direction - up * std::min(dot(direction, up), 0.0));
        if (totalDepth == 0 || dot(direction, direction) == 0) continue;
        const double speedAlong = dot(thing.velocity, direction);
        const Vec3 sideways = thing.velocity - direction * speedAlong, unwanted = sideways - up * std::min(dot(sideways, up), 0.0);
        const double excessShare = std::max(1 - kMaxSeparationSpeed / std::max(length(unwanted), 1e-9), 0.0);
        const Vec3 wantedChange = direction * std::max(kMaxSeparationSpeed - speedAlong, 0.0) - unwanted * excessShare;
        wake(body);
        thing.velocity =
            thing.velocity +
            wantedChange * std::min(kSeparationAcceleration * kStepSeconds / std::max(length(wantedChange), 1e-9), 1.0);
    }
}

int World::bodyInWayOfArmOnPath(int bodyA, int bodyB) const {
    const Body &a = bodies_[bodyA], &b = bodies_[bodyB];
    const bool isLedA = a.isOnPath || givesWay(a), isLedB = b.isOnPath || givesWay(b);
    if (isLedA == isLedB || !isInTree(a) || !isInTree(b)) return -1;
    return isLedA ? bodyB : bodyA;
}

void World::letPassCrushedArms() {
    for (const Contact& contact : contacts_) {
        if (bodyInWayOfArmOnPath(contact.bodyA, contact.bodyB) < 0) continue;
        const bool isDeep = std::any_of(contact.points.begin(), contact.points.end(),
                                        [](const TouchPoint& push) { return push.gap < -kInterlockedMetres; });
        if (isDeep) letTreesPass(treeOf(contact.bodyA), treeOf(contact.bodyB));
    }
}

void World::letTreesPass(int treeA, int treeB) {
    const std::pair<int, int> both = std::minmax({treeA, treeB});
    if (std::count(passingTrees_.begin(), passingTrees_.end(), both) == 0) passingTrees_.push_back(both);
}

bool World::areInsideEachOther(const std::pair<int, int>& trees, double metres) const {
    std::vector<const PlacedPiece*> ofA, ofB;
    for (const PlacedPiece& piece : pieces_) {
        const int tree = treeOf(piece.body);
        if (tree == trees.first) ofA.push_back(&piece);
        if (tree == trees.second) ofB.push_back(&piece);
    }
    const auto reachOf = [](const Shape& shape) { return shape.coreReach + 2 * shape.margin; };
    for (const PlacedPiece* a : ofA) {
        const Placed placedA = moving(*a).placed;
        for (const PlacedPiece* b : ofB) {
            const Placed placedB = moving(*b).placed;
            if (length(placedA.position - placedB.position) > reachOf(*a->shape) + reachOf(*b->shape)) continue;
            if (nearest(placedA, placedB, {}, {0, true}).gap < -metres) return true;
        }
    }
    return false;
}

void World::endPassingOnceApart() {
    const auto areApart = [this](const std::pair<int, int>& both) { return !areInsideEachOther(both, 0); };
    passingTrees_.erase(std::remove_if(passingTrees_.begin(), passingTrees_.end(), areApart), passingTrees_.end());
    const auto isNoLongerWedged = [this](const std::pair<int, int>& both) {
        const std::pair<int, int> trees = std::minmax({treeOf(both.first), treeOf(both.second)});
        const bool arePassing = std::count(passingTrees_.begin(), passingTrees_.end(), trees) > 0;
        return !arePassing && nearestOf(both.first, both.second).gap >= 0;
    };
    wedgedBodies_.erase(std::remove_if(wedgedBodies_.begin(), wedgedBodies_.end(), isNoLongerWedged), wedgedBodies_.end());
}

}
