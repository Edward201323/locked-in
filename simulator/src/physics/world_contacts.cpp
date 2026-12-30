#include <algorithm>
#include <cmath>

#include "solver_limits.h"
#include "world.h"

namespace physics {

namespace {

const double kGapSearchSafetyFactor = 1.01;
const double kSharpCornerOvershootPerMargin = std::sqrt(3) - 1;

struct Bounds {
    Vec3 low, high;
    int piece;
    Vec3 middle;
    double reach;
};

Bounds boundsOf(int piece, const Placed& at, double maxTravel) {
    const Shape& shape = *at.shape;
    if (shape.kind == Shape::Kind::Floor) return {{-1e300, -1e300, -1e300}, {1e300, 1e300, 1e300}, piece, {}, 1e100};
    const double margin = maxTravel + 2 * touchingGap(shape, shape);
    const Vec3 marginOnAllAxes{margin, margin, margin};
    const Vec3 high = Vec3{at.farthest({1, 0, 0}).x, at.farthest({0, 1, 0}).y, at.farthest({0, 0, 1}).z} + marginOnAllAxes;
    const bool isSymmetric = shape.kind != Shape::Kind::Polytope;
    const Vec3 low = isSymmetric ? at.position * 2 - high
                                 : Vec3{at.farthest({-1, 0, 0}).x, at.farthest({0, -1, 0}).y, at.farthest({0, 0, -1}).z} - marginOnAllAxes;
    return {low, high, piece, at.position, shape.reach + margin};
}

bool overlapAcrossX(const Bounds& a, const Bounds& b) {
    if (a.low.y > b.high.y || b.low.y > a.high.y || a.low.z > b.high.z || b.low.z > a.high.z) return false;
    const Vec3 between = b.middle - a.middle;
    const double reach = a.reach + b.reach;
    return dot(between, between) <= reach * reach;
}

double allowedDepthOf(const Placed& a, const Placed& b) {
    return allowedDepth(std::min(a.shape->smallestSide, b.shape->smallestSide));
}

double separationSpeedAt(Vec3 normal, const MovingShape& a, Vec3 armA, const MovingShape& b, Vec3 armB) {
    return dot(normal, b.velocity + cross(b.spin, armB) - a.velocity - cross(a.spin, armA));
}

double rollingRadius(const Placed& placed, Vec3 normal) {
    const Vec3 half = placed.shape->half;
    if (placed.shape->kind == Shape::Kind::Ball) return (half.x + half.y + half.z) / 3;
    return touchesWithRoundSide(placed, normal) ? (half.x + half.y) / 2 : 0;
}

bool rollsUnevenly(const Shape& shape) {
    if (shape.kind == Shape::Kind::Ball) return !shape.isRoundBall();
    return shape.kind == Shape::Kind::Cylinder && shape.half.x != shape.half.y;
}

}

bool World::mayMeet(const PlacedPiece& pieceA, const PlacedPiece& pieceB) const {
    const Body &a = bodies_[pieceA.body], &b = bodies_[pieceB.body];
    if (a.parentBody == pieceB.body || b.parentBody == pieceA.body) return false;
    if (&a == &b || (!canBePushed(a) && !canBePushed(b))) return false;
    if (givesWay(a) || givesWay(b)) {
        const bool isAnyStill = a.motion == Motion::Still || b.motion == Motion::Still;
        if (isAnyStill || treeOf(pieceA.body) == treeOf(pieceB.body)) return false;
    }
    return isMoving(a) || isMoving(b);
}

bool World::arePassing(int pieceA, int pieceB) const {
    if (std::binary_search(passing_.begin(), passing_.end(), pairOf(pieceA, pieceB))) return true;
    if (passingTrees_.empty()) return false;
    const std::pair<int, int> trees = std::minmax({treeOf(pieces_[pieceA].body), treeOf(pieces_[pieceB].body)});
    return std::count(passingTrees_.begin(), passingTrees_.end(), trees) > 0;
}

std::vector<World::NearPair> World::pairsThatAreNear(const std::vector<MovingShape>& pieces) const {
    std::vector<Bounds> all;
    all.reserve(pieces_.size());
    for (size_t i = 0; i < pieces_.size(); ++i) {
        const Body& body = bodies_[pieces_[i].body];
        if (!body.isLeftOut) all.push_back(boundsOf(static_cast<int>(i), pieces[i].placed, maxTravelInStep(body)));
    }
    std::sort(all.begin(), all.end(), [](const Bounds& a, const Bounds& b) {
        return a.low.x != b.low.x ? a.low.x < b.low.x : a.piece < b.piece;
    });
    std::vector<uint64_t> found;
    found.reserve(8 * all.size());
    for (size_t i = 0; i < all.size(); ++i) {
        for (size_t j = i + 1; j < all.size() && all[j].low.x <= all[i].high.x; ++j) {
            const int pieceA = all[i].piece, pieceB = all[j].piece;
            if (!overlapAcrossX(all[i], all[j]) || !mayMeet(pieces_[pieceA], pieces_[pieceB]) || arePassing(pieceA, pieceB)) continue;
            found.push_back(pairOf(pieceA, pieceB));
        }
    }
    std::sort(found.begin(), found.end());
    std::vector<NearPair> pairs(found.size());
    for (size_t i = 0; i < found.size(); ++i) pairs[i].pair = found[i];
    return pairs;
}

void World::findContacts(std::vector<NearPair>& pairs, const std::vector<MovingShape>& pieces, std::vector<SearchState>& searches,
                         int substep) {
    thread_local std::vector<Contact> reusedContacts;
    std::vector<Contact>& newContacts = reusedContacts;
    newContacts.clear();
    auto nextOld = contacts_.begin();
    const auto keepOldContactsBefore = [&](uint64_t pair) {
        for (; nextOld != contacts_.end() && nextOld->pair < pair; ++nextOld) {
            if (substep > 0 || (!isMoving(bodies_[nextOld->bodyA]) && !isMoving(bodies_[nextOld->bodyB]))) newContacts.push_back(*nextOld);
        }
    };
    for (NearPair& nearPair : pairs) {
        keepOldContactsBefore(nearPair.pair);
        const bool isKnown = nextOld != contacts_.end() && nextOld->pair == nearPair.pair;
        const Contact* const oldContact = isKnown ? &*nextOld++ : nullptr;
        const PlacedPiece& pieceA = pieces_[nearPair.pair >> 32];
        const PlacedPiece& pieceB = pieces_[nearPair.pair & 0xffffffffu];
        const SearchState &searchA = searches[pieceA.body], &searchB = searches[pieceB.body];
        if (!searchA.isDue && !searchB.isDue) {
            if (oldContact) newContacts.push_back(*oldContact);
            continue;
        }
        const double seconds = (kSubsteps - substep) * kSubstepSeconds, travel = searchA.maxTravel + searchB.maxTravel;
        const double maxGap = maxGapToMeet(pieceA, pieceB, seconds) +
                                 kSharpCornerOvershootPerMargin * (pieceA.shape->margin + pieceB.shape->margin);
        const bool isSurelyFar = substep > 0 && nearPair.gap - (travel - nearPair.travelAtSearch) > kGapSearchSafetyFactor * maxGap;
        if (!isSurelyFar) {
            nearPair.travelAtSearch = travel;
            newContacts.emplace_back();
            if (findContact(nearPair, pieces[nearPair.pair >> 32], pieces[nearPair.pair & 0xffffffffu], oldContact, seconds,
                            newContacts.back())) {
                newContacts.back().presses = substep > 0 && oldContact && oldContact->presses;
                continue;
            }
            newContacts.pop_back();
        }
        if (substep > 0 && oldContact) {
            nearPair.hasSeparated = true;
            nearPair.separatedNormal = oldContact->normal;
        }
    }
    keepOldContactsBefore(UINT64_MAX);
    contacts_.swap(newContacts);
    for (SearchState& search : searches) {
        if (search.isDue) {
            search.isDue = false;
            search.turnedRadians = 0;
        }
    }
}

double World::maxGapToMeet(const PlacedPiece& pieceA, const PlacedPiece& pieceB, double seconds) const {
    const Body &a = bodies_[pieceA.body], &b = bodies_[pieceB.body];
    const double fallMetres = length(settings_.gravity) * seconds * seconds;
    const double surfaceSpeed = length(a.spin) * a.reach + length(b.spin) * b.reach;
    return 2 * touchingGap(*pieceA.shape, *pieceB.shape) + fallMetres + (length(a.velocity - b.velocity) + surfaceSpeed) * seconds;
}

void World::carryOverImpulses(const Contact& before, Contact& contact) {
    contact.rollingImpulse = before.rollingImpulse;
    bool isCopied[ContactPoints::kMost]{}, hasImpulse[ContactPoints::kMost]{};
    const auto copyImpulses = [&](int from, int to) {
        contact.points[to].normalImpulse = before.points[from].normalImpulse;
        contact.points[to].frictionImpulse = before.points[from].frictionImpulse;
        isCopied[from] = hasImpulse[to] = true;
    };
    for (int i = 0; i < contact.points.count; ++i) {
        for (int k = 0; k < before.points.count; ++k) {
            if (!isCopied[k] && !hasImpulse[i] && before.points[k].feature == contact.points[i].feature) copyImpulses(k, i);
        }
    }
    for (int k = 0; k < before.points.count; ++k) {
        int closest = -1;
        double least = 1e300;
        for (int i = 0; i < contact.points.count; ++i) {
            const double distance = length(contact.points[i].armA - before.points[k].armA);
            if (!hasImpulse[i] && distance < least) {
                least = distance;
                closest = i;
            }
        }
        if (!isCopied[k] && closest >= 0) copyImpulses(k, closest);
    }
}

double World::secondsUntilBestSample(const MovingShape& a, const MovingShape& b, const Body& bodyA, const Body& bodyB, bool wasPressing,
                                     double seconds, const Nearest& closest, StartingCorners& corners) {
    const Shape &shapeA = *a.placed.shape, &shapeB = *b.placed.shape;
    const double touchDistance = touchingGap(shapeA, shapeB);
    const double closingMetres = (dot(closest.normal, a.velocity - b.velocity) + a.maxCoreSpeedFromSpinAlong(closest.normal) +
                                  b.maxCoreSpeedFromSpinAlong(closest.normal)) * seconds;
    if (!wasPressing && closest.gap > -touchDistance / 2 && closingMetres > std::max(closest.gap, touchDistance / 10)) {
        const double turnRadians = std::max(length(a.spin), length(b.spin)) * seconds;
        const double arcHeight = std::max(bodyA.reach, bodyB.reach) * turnRadians * turnRadians / 8;
        std::optional<double> time;
        if (arcHeight > allowedDepthOf(a.placed, b.placed)) time = timeUntilNearer(a, b, -touchDistance, seconds, &closest, &corners);
        return time ? *time : timeOfMeeting(a, b, -touchDistance, seconds, closest, corners);
    }
    if (!rollsUnevenly(shapeA) && !rollsUnevenly(shapeB) && !isSlender(bodyA) && !isSlender(bodyB)) return 0;
    const auto swingSpeed = [&](const Body& body) {
        const Vec3 across = cross(closest.normal, body.spin);
        return body.reach * (isSlender(body) ? std::fabs(dot(across, mat3Of(body.turn) * body.longAxis)) : length(across));
    };
    const double normalSpeed = std::fabs(dot(closest.normal, a.velocity - b.velocity)) + swingSpeed(bodyA) + swingSpeed(bodyB);
    const double maxTravel = std::min(shapeA.smallestSide, shapeB.smallestSide) / 2;
    return seconds / 2 * normalSpeed > maxTravel ? maxTravel / normalSpeed : seconds / 2;
}

bool World::findContact(NearPair& pair, const MovingShape& a, const MovingShape& b, const Contact* before, double seconds,
                        Contact& contact) const {
    contact.pair = pair.pair;
    contact.pieceA = static_cast<int>(pair.pair >> 32);
    contact.pieceB = static_cast<int>(pair.pair & 0xffffffffu);
    const PlacedPiece& pieceA = pieces_[contact.pieceA];
    const PlacedPiece& pieceB = pieces_[contact.pieceB];
    contact.bodyA = pieceA.body;
    contact.bodyB = pieceB.body;

    const double touchDistance = touchingGap(*pieceA.shape, *pieceB.shape);
    const double fallMetres = length(settings_.gravity) * seconds * seconds;
    const double gapToMeet = maxGapToMeet(pieceA, pieceB, seconds);
    const double maxGap = gapToMeet + kSharpCornerOvershootPerMargin * (pieceA.shape->margin + pieceB.shape->margin);
    const bool wasPressing = before && before->presses;
    StartingCorners corners;
    Nearest closest = nearest(a.placed, b.placed, before ? before->normal : Vec3{0, 0, 0}, {maxGap, !wasPressing}, &corners);
    pair.gap = closest.gap;
    if (closest.gap > maxGap) return false;

    double meetingSeconds =
        secondsUntilBestSample(a, b, bodies_[contact.bodyA], bodies_[contact.bodyB], wasPressing, seconds, closest, corners);
    Placed placedA = a.after(meetingSeconds), placedB = b.after(meetingSeconds);
    if (meetingSeconds > 0 || !wasPressing) closest = nearest(placedA, placedB, closest.normal, {}, &corners);
    ContactPoints points = contactPoints(placedA, placedB, closest, gapToMeet);
    const auto onlyGrazes = [&](const ContactPoint& point) {
        const Vec3 armA = point.onA - a.centre - a.velocity * meetingSeconds, armB = point.onB - b.centre - b.velocity * meetingSeconds;
        const double gapNow = point.gap - separationSpeedAt(points.normal, a, armA, b, armB) * meetingSeconds;
        return gapNow < std::min(pair.gap, 0.0) - allowedDepthOf(a.placed, b.placed);
    };
    if (meetingSeconds > 0 && points.count > 0 && std::all_of(points.points, points.points + points.count, onlyGrazes)) {
        meetingSeconds = 0;
        placedA = a.placed;
        placedB = b.placed;
        closest = nearest(placedA, placedB, closest.normal, {}, &corners);
        points = contactPoints(placedA, placedB, closest, gapToMeet);
    }
    if (points.count == 0) return false;

    contact.normal = points.normal;
    contact.friction = frictionBetween(pieceA.material, pieceB.material);
    contact.restitution = restitutionBetween(pieceA.material, pieceB.material);
    const double radiusA = rollingRadius(placedA, points.normal), radiusB = rollingRadius(placedB, points.normal);
    double radius = radiusA > 0 && radiusB > 0 ? std::min(radiusA, radiusB) : std::max(radiusA, radiusB);
    if (radius == 0 && !isInTree(bodies_[contact.bodyA]) && !isInTree(bodies_[contact.bodyB])) {
        radius = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide) / 2;
        contact.isOnEdge = true;
    }
    contact.rollingLeverMetres = radius * rollingResistanceBetween(pieceA.material, pieceB.material);
    if (before) {
        contact.sinceSeconds = before->sinceSeconds;
        contact.interruptedSteps = before->interruptedSteps;
    }

    const Vec3 centreA = a.centre + a.velocity * meetingSeconds, centreB = b.centre + b.velocity * meetingSeconds;
    for (int i = 0; i < points.count; ++i) {
        const ContactPoint& point = points.points[i];
        TouchPoint push;
        push.feature = point.feature;
        push.armA = point.onA - centreA;
        push.armB = point.onB - centreB;
        const double separationSpeed = separationSpeedAt(contact.normal, a, push.armA, b, push.armB);
        push.gap = point.gap - separationSpeed * meetingSeconds;
        contact.touches |= push.gap + std::min(separationSpeed, 0.0) * seconds - fallMetres <= touchDistance;
        contact.points.add(push);
    }
    const double kSameSide = 0.7;
    if (before && dot(before->normal, contact.normal) > kSameSide) carryOverImpulses(*before, contact);
    return true;
}

}
