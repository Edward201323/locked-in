#include <algorithm>
#include <cmath>

#include "../kinematics.h"
#include "grab.h"
#include "grab_shapes.h"

namespace {

const double kBesideMetres = kFreeOnTheWayMetres + 0.001;
const double kLeastDownMetres = 0.0003;
const double kMayOpenHigherMetres = 0.0015;
const double kUprightShare = 0.7;
const double kMostTiltDegrees = 60, kMostTiltWithLoadDegrees = 30;
const double kPressedInMetres = 0.001;
const int kTurnsTried = 12;

physics::Mat3 aboutUp(double radians) { return pointingDown({std::cos(radians), std::sin(radians), 0}); }

double turnedAboutUp(const physics::Mat3& turn, const physics::Mat3& from) {
    const physics::Mat3 between = turn * physics::transposed(from);
    return std::atan2(between.x.y - between.y.x, between.x.x + between.y.y);
}

physics::Mat3 levelled(const physics::Mat3& leaning) {
    const Vec3 upInThing = physics::intoAxesOf(leaning, kUp);
    const Vec3 shares{std::fabs(upInThing.x), std::fabs(upInThing.y), std::fabs(upInThing.z)};
    Vec3 nearly = shares.x > shares.y && shares.x > shares.z ? leaning.x : shares.y > shares.z ? leaning.y : leaning.z;
    if (nearly.z < 0) nearly = nearly * -1;
    const Vec3 axis = cross(nearly, kUp);
    const double sine = length(axis);
    if (sine < 1e-9) return leaning;
    return mat3Of(physics::turnAlong(axis * (std::atan2(sine, nearly.z) / sine))) * leaning;
}

physics::Mat3 standingLike(const physics::Mat3& leaning, const physics::Mat3& before) {
    const bool isUpAsBefore = dot(physics::intoAxesOf(leaning, kUp), physics::intoAxesOf(before, kUp)) > kUprightShare;
    return isUpAsBefore ? aboutUp(turnedAboutUp(leaning, before)) * before : levelled(leaning);
}

struct Closest {
    physics::Nearest near;
    int other = -1;
};

Closest closestOf(const std::vector<physics::Placed>& some, const std::vector<physics::Placed>& others, double within) {
    Closest closest;
    closest.near.gap = within;
    for (const physics::Placed& a : some) {
        for (size_t i = 0; i < others.size(); ++i) {
            const physics::Placed& b = others[i];
            const bool isFloor = b.shape->kind == physics::Shape::Kind::Floor;
            if (!isFloor && length(a.position - b.position) - a.shape->reach - b.shape->reach > closest.near.gap) continue;
            const physics::Nearest here = physics::nearest(a, b, {0, 0, 0}, {closest.near.gap, false});
            if (here.gap < closest.near.gap) closest = {here, static_cast<int>(i)};
        }
    }
    return closest;
}

struct Fall {
    double metres = 0;
    int onto = -1;
};

Fall fallOf(const std::vector<physics::Placed>& thing, const std::vector<physics::Placed>& others, double most) {
    Fall fall{most, -1};
    const double bottom = -farthest(thing, kUp * -1);
    for (const physics::Placed& piece : thing) {
        const physics::MovingShape falling{piece, piece.position, kUp * -1, {0, 0, 0}};
        for (size_t i = 0; i < others.size(); ++i) {
            const physics::Placed& other = others[i];
            const bool isFloor = other.shape->kind == physics::Shape::Kind::Floor;
            const Vec3 between = other.position - piece.position;
            if (!isFloor && std::hypot(between.x, between.y) > piece.shape->reach + other.shape->reach) continue;
            if (!isFloor && other.position.z + other.shape->reach < bottom - fall.metres) continue;
            const physics::MovingShape still{other, other.position, {0, 0, 0}, {0, 0, 0}};
            const std::optional<double> after = physics::timeUntilNearer(falling, still, kLeastDownMetres, fall.metres, nullptr);
            if (after && *after < fall.metres) fall = {*after, static_cast<int>(i)};
        }
    }
    return fall;
}

struct Landing {
    Vec3 by;
    bool fits = false;
    int inTheWay = -1, onto = -1;
};

Landing landingOf(const std::vector<physics::Placed>& thing, const std::vector<physics::Placed>& others) {
    const int kMostPushes = 16;
    const double kFarthestFallMetres = 2, kMostRaisedMetres = 0.03, kSidewaysShare = 0.5, kSameMetres = 0.0001;
    Landing landing;
    for (int i = 0; i < kMostPushes; ++i) {
        const std::vector<physics::Placed> there = moved(thing, {landing.by, {}});
        const Closest closest = closestOf(there, others, kBesideMetres - kSameMetres);
        if (closest.other < 0) {
            const Fall fall = fallOf(there, others, kFarthestFallMetres);
            landing.by.z -= fall.metres;
            landing.onto = fall.onto;
            landing.fits = fall.onto >= 0;
            return landing;
        }
        landing.inTheWay = closest.other;
        const Vec3 normal = closest.near.normal;
        if (normal.z > kSidewaysShare) return landing;
        if (normal.z < -kSidewaysShare) {
            landing.by.z += (kBesideMetres - closest.near.gap) / -normal.z;
            if (landing.by.z > kMostRaisedMetres) return landing;
            continue;
        }
        const Vec3 level{normal.x, normal.y, 0};
        const Vec3 aside = level * (-1 / length(level));
        landing.by = landing.by + aside * ((kBesideMetres - closest.near.gap) / length(level));
        const Vec3 shift{landing.by.x, landing.by.y, 0};
        const double far = length(shift);
        const Vec3 way = far > 0 ? shift * (1 / far) : aside;
        const double wide = (farthest(thing, way) + farthest(thing, way * -1)) / 2;
        if (far > wide + 2 * kBesideMetres) return landing;
    }
    return landing;
}

}

struct Grab::Hanging {
    std::vector<double> joints;
    Pieces thing, withLoad, others, obstacles, ofBase;
    std::vector<int> bodyOfObstacle, bodyOfOther;
    physics::Pose at, inHand, hand;
    double heading = 0;
};

Grab::Hanging Grab::hangingNow(const GrabScene& scene, const std::vector<double>& told) const {
    Hanging held;
    held.joints = whereArmHangs(scene, told);
    held.joints[jaw_] = jawAngle(scene);
    const std::vector<int> bodies = loadOf(scene).bodies;
    held.thing = piecesOf(scene, true);
    held.withLoad = piecesOf(scene, bodies, true);
    held.others = piecesOf(scene, bodies, false);
    for (int piece = 0; piece < scene.world.pieceCount(); ++piece) {
        const int body = scene.world.bodyOfPiece(piece);
        const bool isBase = body == scene.arm.base;
        if (isBase) held.ofBase.push_back(scene.world.placed(piece));
        if ((!isBase && isOfArm(scene, body)) || std::find(bodies.begin(), bodies.end(), body) != bodies.end()) continue;
        held.obstacles.push_back(scene.world.placed(piece));
        held.bodyOfObstacle.push_back(body);
        if (!isBase) held.bodyOfOther.push_back(body);
    }
    held.at = scene.world.pose(scene.thing);
    held.hand = gripperAt(scene, held.joints);
    held.inHand = inverseOf(held.hand) * held.at;
    held.heading = headingOf(held.hand);
    return held;
}

Vec3 Grab::whereToOpen(const Hanging& held, const physics::Pose& standing, const physics::Mat3& leaning) const {
    const auto reachesDown = [&](physics::Quat turn) { return farthest(moved(held.thing, physics::Pose{{0, 0, 0}, turn} * inverseOf(held.at)), kUp * -1); };
    return standing.position + kUp * (reachesDown(physics::quatOf(leaning)) - reachesDown(standing.turn));
}

GrabPlace Grab::standsAt(const GrabScene& scene, const Hanging& held, Vec3 pointedAt, double angle, bool& fits) const {
    const Vec3 across{std::cos(angle), std::sin(angle), 0};
    const physics::Mat3 leaning = pointingDown(across) * mat3Of(held.inHand.turn);
    const physics::Quat turn = physics::quatOf(standingLike(leaning, standing_));
    const Pieces turned = moved(held.thing, physics::Pose{{0, 0, 0}, turn} * inverseOf(held.at));
    const Vec3 from = pointedAt + kUp * (kBesideMetres + farthest(turned, kUp * -1));
    const Landing landing = landingOf(moved(turned, {from, {}}), held.obstacles);
    GrabPlace place;
    place.thing = {from + landing.by, turn};
    place.across = across;
    fits = landing.fits;
    place.body = fits ? held.bodyOfObstacle[landing.onto] : landing.inTheWay >= 0 ? held.bodyOfObstacle[landing.inTheWay] : -1;
    if (!fits) place.why = GrabPlace::Why::DoesNotFit;
    if (fits && place.body == scene.arm.base) place.why = GrabPlace::Why::OnTheArm;
    return place;
}

bool Grab::canLeave(const GrabScene& scene, const Hanging& held, std::vector<double> joints, Vec3 at, Vec3 across, const Pieces& standing) const {
    const double kEvery = 0.01, kTouches = 0.0003;
    const int kRounds = 12;
    const Vec3 aside = at - across * kAsideMetres;
    const WayUp wayUp = wayUpFrom(standing, at);
    const double up = metresUpInReach(scene, joints, aside, across, wayUp.wanted);
    if (up < wayUp.least) return false;
    const int samples = std::max(1, static_cast<int>(std::ceil(up / kEvery)));
    for (int i = 0; i <= samples; ++i) {
        turnTo(scene, joints, aside + kUp * (up * i / samples), across, kRounds);
        if (gapBetween(armPieces(scene, linksAt(scene, joints)), held.others, kTouches) < kTouches) return false;
    }
    return true;
}

bool Grab::isThingFreeAbove(const Hanging& held, const Pieces& leaning, double height) const {
    const double kEvery = 0.005, kTouches = 0.0005;
    const int samples = std::max(1, static_cast<int>(std::ceil(height / kEvery)));
    for (int i = 0; i <= samples; ++i) {
        const double up = height * i / samples;
        const double least = up < kBesideMetres ? -kPressedInMetres : kTouches;
        if (gapBetween(moved(leaning, {kUp * up, {}}), held.obstacles, least + kTouches) < least) return false;
    }
    return true;
}

void Grab::findWay(const GrabScene& scene, const Hanging& held, double higher, bool isQuick, Lifts& lifts, GrabPlace& place) const {
    const double kHeights[] = {0.03, 0.06, 0.10, 0.15, 0.015}, kSame = 2 * kRadiansPerDegree;
    const double kRoomToCorrectDegrees = 4;
    const int kRounds = 30;
    place.why = GrabPlace::Why::DoesNotFit;
    const auto reached = [&](GrabPlace::Why stage) { place.why = std::max(place.why, stage); };
    std::optional<std::vector<double>> blocked;
    const physics::Pose down{{0, 0, 0}, physics::quatOf(pointingDown(place.across))};
    const physics::Mat3 leaning = mat3Of((down * held.inHand).turn);
    const Vec3 thingAt = whereToOpen(held, place.thing, leaning) + kUp * higher;
    const Vec3 to = thingAt - (down * held.inHand).position;
    const Pieces hanging = moved(held.withLoad, physics::Pose{to, down.turn} * inverseOf(held.hand));
    const Pieces standing = moved(held.thing, place.thing * inverseOf(held.at));
    std::vector<std::vector<double>> poses = posesFor(scene, to, place.across, held.joints);
    const auto isTooFar = [&](const std::vector<double>& joints) { return !isWithinLimits(joints, kRoomToCorrectDegrees); };
    poses.erase(std::remove_if(poses.begin(), poses.end(), isTooFar), poses.end());
    reached(poses.empty() ? GrabPlace::Why::OutOfReach : GrabPlace::Why::NoRoomForGripper);
    for (size_t i = 0; i < poses.size(); ++i) {
        const auto isSame = [&](const std::vector<double>& other) {
            return std::all_of(chain_.begin(), chain_.end(), [&](const IkJoint& joint) { return std::fabs(other[joint.jointIndex] - poses[i][joint.jointIndex]) < kSame; });
        };
        if (std::any_of(poses.begin(), poses.begin() + i, isSame)) continue;
        std::vector<double> there = poses[i];
        there[jaw_] = held.joints[jaw_] + kOpensRadians;
        const bool hitsOwnArm = gapBetween(hanging, piecesBehindGripper(scene, linksAt(scene, poses[i])), kFreeBesideThingMetres) < kFreeBesideThingMetres;
        if (hitsOwnArm || !isFree(scene, there, {held.others, {}, kFreeBesideThingMetres})) {
            if (!blocked) blocked = there;
            continue;
        }
        if (isQuick) {
            place.why = GrabPlace::Why::Nothing;
            return;
        }
        if (!canLeave(scene, held, there, to, place.across, standing)) continue;
        for (const double height : kHeights) {
            std::vector<double> over = poses[i];
            const Vec3 from = to + kUp * height;
            if (!turnTo(scene, over, from, place.across, kRounds) || !isWithinLimits(over)) continue;
            over[jaw_] = held.joints[jaw_];
            if (!isThingFreeAbove(held, hanging, height)) continue;
            if (!isLineFree(scene, {from, to, place.across}, held.joints[jaw_], over, {held.others, {}, kFreeBesideThingMetres})) continue;
            reached(GrabPlace::Why::NoWay);
            const auto way = wayTo(scene, held.joints, over, {held.others, held.withLoad, kFreeOnTheWayMetres, &held.ofBase, held.withLoad.size() > held.thing.size() ? kMostTiltWithLoadDegrees : kMostTiltDegrees}, true, lifts);
            if (!way) continue;
            place.why = GrabPlace::Why::Nothing;
            place.way = *way;
            return;
        }
    }
    if (place.why == GrabPlace::Why::NoRoomForGripper) place.body = -1;
    if (blocked && place.why == GrabPlace::Why::NoRoomForGripper) {
        const Closest closest = closestOf(armPieces(scene, linksAt(scene, *blocked)), held.others, kFreeBesideThingMetres);
        if (closest.other >= 0) place.body = held.bodyOfOther[closest.other];
    }
}

GrabPlace Grab::lookAtPlace(const GrabScene& scene, const std::vector<double>& joints, const PlaceWish& wish, bool isQuick) const {
    const Hanging held = hangingNow(scene, joints);
    GrabPlace best;
    Lifts lifts;
    const auto isPossible = [&](double angle, double higher) {
        bool fits = false;
        GrabPlace place = standsAt(scene, held, wish.at, angle, fits);
        if (place.why == GrabPlace::Why::Nothing) findWay(scene, held, higher, isQuick, lifts, place);
        const bool isBetter = best.across.x == 0 && best.across.y == 0;
        if (isBetter || place.why == GrabPlace::Why::Nothing || (best.why != GrabPlace::Why::Nothing && place.why > best.why)) best = place;
        return place.why == GrabPlace::Why::Nothing;
    };
    const auto isOneOfThemPossible = [&](const std::vector<double>& angles) {
        best = {};
        const auto at = [&](double higher) { return std::any_of(angles.begin(), angles.end(), [&](double angle) { return isPossible(angle, higher); }); };
        return at(0) || (best.why == GrabPlace::Why::NoRoomForGripper && at(kMayOpenHigherMetres));
    };
    if (wish.heading) {
        if (isOneOfThemPossible({*wish.heading}) || isQuick) return best;
        const GrabPlace asWished = best;
        const auto wouldGo = [&](int quarters) { return isOneOfThemPossible({*wish.heading + quarters * M_PI / 2}); };
        const bool isAboutTheTurn = wouldGo(1) || wouldGo(2) || wouldGo(3);
        best = asWished;
        if (isAboutTheTurn) best.why = GrabPlace::Why::NotThatTurn;
        return best;
    }
    std::vector<double> allAround;
    for (int turn = 0; turn < kTurnsTried; ++turn) allAround.push_back(held.heading + zeroThenOutwards(turn) * 2 * M_PI / kTurnsTried);
    isOneOfThemPossible(allAround);
    return best;
}

void Grab::putAt(const GrabScene& scene, const std::vector<double>& joints, const GrabPlace& place) {
    const std::vector<double> now = whereArmHangs(scene, joints);
    beginFrom(now, joints);
    wasStopped_ = false;
    whatWentWrong_.clear();
    const double jaw = joints[jaw_];
    wanted_[jaw_] = jaw;
    std::vector<std::vector<double>> way = place.way;
    for (std::vector<double>& pose : way) pose[jaw_] = jaw;
    add(Doing::Carrying, way);
    grasp_.down.across = place.across;
    goesTo_ = place.thing;
    isPlaceChosen_ = true;
    corrections_ = 0;
}

void Grab::beginLowering(const GrabScene& scene) {
    const double kStillFreeMetres = 0.002, kStillThereMetres = 0.006, kOverPlaceMetres = 0.001;
    const int kMostCorrections = 3, kRounds = 30;
    const Hanging held = hangingNow(scene, wanted_);
    const physics::Pose place = *goesTo_;
    const Pieces standing = moved(held.thing, place * inverseOf(held.at));
    const bool isFree = gapBetween(standing, held.obstacles, 0) > -kStillFreeMetres;
    if (!isFree || gapBetween(standing, held.obstacles, 2 * kStillThereMetres) > kStillThereMetres) {
        standStill(scene);
        whatWentWrong_ = "can't be put there any more: something has moved.";
        return;
    }
    const Vec3 by = whereToOpen(held, place, mat3Of(held.at.turn)) - held.at.position;
    const Vec3 from = gripperAt(scene, wanted_).position, aside{by.x, by.y, 0};
    std::vector<double> there = wanted_;
    const bool canCorrect = turnTo(scene, there, from + aside, grasp_.down.across, kRounds) && isWithinLimits(there);
    if (length(aside) > kOverPlaceMetres && corrections_ < kMostCorrections && canCorrect) {
        ++corrections_;
        begin({Doing::Carrying, wanted_, Line{from, from + aside, grasp_.down.across}, wanted_[jaw_], secondsAlong(length(aside))});
        return;
    }
    lowerFrom(from, wanted_, grasp_.down.across, std::max(0.0, -by.z), wanted_[jaw_]);
}
