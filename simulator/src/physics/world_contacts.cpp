#include <algorithm>
#include <cmath>

#include "solver_limits.h"
#include "world.h"

namespace physics {

namespace {

const double kGapSearchSafetyFactor = 1.01;
const double kSharpCornerOvershootPerMargin = std::sqrt(3) - 1;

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

std::vector<World::NearPair> World::pairsThatAreNear(const std::vector<Moving>& pieces) const {
    struct Bounds {
        Vec3 low, high;
        int piece;
        Vec3 middle;
        double reach;
    };
    std::vector<Bounds> all;
    all.reserve(pieces_.size());
    for (size_t i = 0; i < pieces_.size(); ++i) {
        const PlacedPiece& piece = pieces_[i];
        const Body& body = bodies_[piece.body];
        if (body.isLeftOut) continue;
        Bounds bounds{{-1e300, -1e300, -1e300}, {1e300, 1e300, 1e300}, static_cast<int>(i), {}, 1e100};
        if (piece.shape->kind != Shape::Kind::Floor) {
            const Placed& at = pieces[i].placed;
            const double margin = maxTravelInStep(body) + 2 * touchingGap(*piece.shape, *piece.shape);
            const Vec3 marginOnAllAxes{margin, margin, margin};
            bounds.middle = at.position;
            bounds.reach = piece.shape->reach + margin;
            bounds.high = Vec3{at.farthest({1, 0, 0}).x, at.farthest({0, 1, 0}).y, at.farthest({0, 0, 1}).z} + marginOnAllAxes;
            const bool isSymmetric = piece.shape->kind != Shape::Kind::Polytope;
            if (!isSymmetric) {
                bounds.low = Vec3{at.farthest({-1, 0, 0}).x, at.farthest({0, -1, 0}).y, at.farthest({0, 0, -1}).z} - marginOnAllAxes;
            } else {
                bounds.low = at.position * 2 - bounds.high;
            }
        }
        all.push_back(bounds);
    }
    std::sort(all.begin(), all.end(), [](const Bounds& a, const Bounds& b) {
        return a.low.x != b.low.x ? a.low.x < b.low.x : a.piece < b.piece;
    });
    const auto areTangled = [this](int bodyA, int bodyB) {
        const std::pair<int, int> trees = std::minmax({treeOf(bodyA), treeOf(bodyB)});
        return std::count(passingTrees_.begin(), passingTrees_.end(), trees) > 0;
    };
    std::vector<uint64_t> found;
    found.reserve(8 * all.size());
    for (size_t i = 0; i < all.size(); ++i) {
        const Body& body = bodies_[pieces_[all[i].piece].body];
        for (size_t j = i + 1; j < all.size() && all[j].low.x <= all[i].high.x; ++j) {
            if (all[i].low.y > all[j].high.y || all[j].low.y > all[i].high.y || all[i].low.z > all[j].high.z ||
                all[j].low.z > all[i].high.z) {
                continue;
            }
            const Vec3 between = all[j].middle - all[i].middle;
            const double reach = all[i].reach + all[j].reach;
            if (dot(between, between) > reach * reach) continue;
            const Body& other = bodies_[pieces_[all[j].piece].body];
            if (body.parentBody == pieces_[all[j].piece].body || other.parentBody == pieces_[all[i].piece].body) continue;
            if (&body == &other || (!canBePushed(body) && !canBePushed(other))) continue;
            const bool isYieldingJaw = givesWay(body) || givesWay(other);
            const auto isStillOrOwnArm = [&] {
                return body.motion == Motion::Still || other.motion == Motion::Still ||
                       treeOf(pieces_[all[i].piece].body) == treeOf(pieces_[all[j].piece].body);
            };
            if (isYieldingJaw && isStillOrOwnArm()) continue;
            if (!isMoving(body) && !isMoving(other)) continue;
            const uint64_t pair = pairOf(all[i].piece, all[j].piece);
            if (std::binary_search(passing_.begin(), passing_.end(), pair)) continue;
            if (!passingTrees_.empty() && areTangled(pieces_[all[i].piece].body, pieces_[all[j].piece].body)) continue;
            found.push_back(pair);
        }
    }
    std::sort(found.begin(), found.end());
    std::vector<NearPair> pairs(found.size());
    for (size_t i = 0; i < found.size(); ++i) pairs[i].pair = found[i];
    return pairs;
}

void World::findContacts(std::vector<NearPair>& pairs, const std::vector<Moving>& pieces, std::vector<SearchState>& searches, int substep) {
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
            if (findContact(nearPair, pieces[nearPair.pair >> 32], pieces[nearPair.pair & 0xffffffffu], oldContact, seconds, newContacts.back())) {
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

bool World::findContact(NearPair& pair, const Moving& a, const Moving& b, const Contact* before, double seconds,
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
    Corners corners;
    Nearest closest = nearest(a.placed, b.placed, before ? before->normal : Vec3{0, 0, 0}, {maxGap, !wasPressing}, &corners);
    pair.gap = closest.gap;
    if (closest.gap > maxGap) return false;

    double meetingSeconds = 0;
    const double closingMetres = (dot(closest.normal, a.velocity - b.velocity) + a.maxRotationSpeedAlong(closest.normal) +
                            b.maxRotationSpeedAlong(closest.normal)) * seconds;
    if (!wasPressing && closest.gap > -touchDistance / 2 && closingMetres > std::max(closest.gap, touchDistance / 10)) {
        const double turnRadians = std::max(length(a.spin), length(b.spin)) * seconds;
        const double reach = std::max(bodies_[contact.bodyA].reach, bodies_[contact.bodyB].reach);
        std::optional<double> time;
        if (reach * turnRadians * turnRadians / 8 > allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide))) {
            time = timeUntilNearer(a, b, -touchDistance, seconds, &closest, &corners);
        }
        meetingSeconds = time ? *time : timeOfMeeting(a, b, -touchDistance, seconds, closest, corners);
    } else if (rollsUnevenly(*pieceA.shape) || rollsUnevenly(*pieceB.shape) || isSlender(bodies_[contact.bodyA]) ||
               isSlender(bodies_[contact.bodyB])) {
        const auto swingSpeed = [&](const Body& body) {
            const Vec3 across = cross(closest.normal, body.spin);
            return body.reach * (isSlender(body) ? std::fabs(dot(across, mat3Of(body.turn) * body.longAxis)) : length(across));
        };
        const double normalSpeed = std::fabs(dot(closest.normal, a.velocity - b.velocity)) + swingSpeed(bodies_[contact.bodyA]) +
                               swingSpeed(bodies_[contact.bodyB]);
        const double maxTravel = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide) / 2;
        meetingSeconds = seconds / 2 * normalSpeed > maxTravel ? maxTravel / normalSpeed : seconds / 2;
    }
    Placed placedA = a.after(meetingSeconds), placedB = b.after(meetingSeconds);
    if (meetingSeconds > 0 || !wasPressing) closest = nearest(placedA, placedB, closest.normal, {}, &corners);
    ContactPoints points = contactPoints(placedA, placedB, closest, gapToMeet);
    const auto onlyGrazes = [&](const ContactPoint& point) {
        const Vec3 armA = point.onA - a.centre - a.velocity * meetingSeconds, armB = point.onB - b.centre - b.velocity * meetingSeconds;
        const double separationSpeed = dot(points.normal, b.velocity + cross(b.spin, armB) - a.velocity - cross(a.spin, armA));
        const double depth = allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide));
        return point.gap - separationSpeed * meetingSeconds < std::min(pair.gap, 0.0) - depth;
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
        const double separationSpeed = dot(contact.normal, b.velocity + cross(b.spin, push.armB) - a.velocity - cross(a.spin, push.armA));
        push.gap = point.gap - separationSpeed * meetingSeconds;
        contact.touches |= push.gap + std::min(separationSpeed, 0.0) * seconds - fallMetres <= touchDistance;
        contact.points.add(push);
    }
    const double kSameSide = 0.7;
    if (before && dot(before->normal, contact.normal) > kSameSide) carryOverImpulses(*before, contact);
    return true;
}

}
