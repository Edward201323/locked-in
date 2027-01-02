#include "grab.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "../arm_motors.h"
#include "../kinematics.h"
#include "arm_session.h"
#include "grab_shapes.h"

namespace {

const double kStep = physics::World::kStepSeconds;

const double kStillFingerXInGripperMetres = -0.0079;
const double kTipsOffTableMetres = 0.0025;
const double kHoldsBelowTopMetres[] = {0.025, 0.015};
const double kHoldsRoundBelowMiddleMetres = 0.006;
const std::vector<double> kBesideThingMetres{0.012, 0.009, 0.006, 0.003}, kPushedMetres{0.006, 0.003};
const double kLeastBesideJawMetres = 0.003, kNarrowMetres = 0.012, kMostBesideNarrowMetres = 0.006;
const double kAboveThingMetres[] = {0.03, 0.015, 0.008};
const double kFingerHalfWidthMetres = 0.007;
const double kTestLiftMetres = 0.04, kSurelyUpMetres = 0.005;
const double kMostSagRadians = 12 * kRadiansPerDegree;
const double kDegreesPerSecond = 40;
const double kJawDegreesPerSecond = 60;
const double kSlowMetresPerSecond = 0.015;
const double kLongestWaitSeconds = 1.2;
const double kSureAfterSeconds = 0.25;
const double kSettlesSeconds = 1;
const double kLeastNewtons = 0.05;
const double kSlippedAwayMetres = 0.002;
const double kRounding = 1e-6;
const double kNoWall = 1e9;
const double kFingerHeightMetres = 0.02;

double smooth(double share) {
    share = std::clamp(share, 0.0, 1.0);
    return share * share * (3 - 2 * share);
}

double angleOf(const GrabScene& scene, int joint) { return scene.world.angle(scene.arm.hingeOfJoint[joint]); }

Vec3 pushBetween(const std::vector<physics::Placed>& some, const std::vector<physics::Placed>& others) {
    physics::Nearest closest;
    closest.gap = 1e9;
    for (const physics::Placed& a : some) {
        for (const physics::Placed& b : others) {
            if (length(a.position - b.position) - a.shape->reach - b.shape->reach > closest.gap) continue;
            const physics::Nearest here = physics::nearest(a, b, {0, 0, 0}, {closest.gap, false});
            if (here.gap < closest.gap) closest = here;
        }
    }
    return closest.normal;
}

bool isHeldByCurvedSides(const std::vector<physics::Placed>& thing, Vec3 across, double wideMetres) {
    const double kTurn = 10 * kRadiansPerDegree, kMostWiderMetres = 0.005;
    const Vec3 along{-across.y, across.x, 0};
    const auto wideAt = [&](double turn) {
        const Vec3 direction = across * std::cos(turn) + along * std::sin(turn);
        return farthest(thing, direction) + farthest(thing, direction * -1);
    };
    return (wideAt(kTurn) + wideAt(-kTurn)) / 2 - wideMetres < kMostWiderMetres;
}

bool isAlikeAllAround(const std::vector<physics::Placed>& thing) {
    using Kind = physics::Shape::Kind;
    return std::all_of(thing.begin(), thing.end(), [](const physics::Placed& piece) {
        const physics::Shape& shape = *piece.shape;
        if (shape.kind == Kind::Polytope || shape.isRoundBall()) return true;
        return shape.kind == Kind::Cylinder && shape.half.x == shape.half.y && std::fabs(piece.turn.z.z) > 0.99;
    });
}

std::vector<Vec3> directionsAcross(const std::vector<physics::Placed>& thing, const physics::Mat3& turn) {
    const double kLevel = 0.94, kSame = 0.9998;
    const int kAllAround = 16;
    std::vector<Vec3> found;
    const auto add = [&](Vec3 way) {
        for (const Vec3 each : {way, way * -1}) {
            const bool isKnown = std::any_of(found.begin(), found.end(), [&](Vec3 known) { return dot(known, each) > kSame; });
            if (!isKnown) found.push_back(each);
        }
    };
    for (const Vec3 axis : {turn.x, turn.y, turn.z}) {
        const Vec3 level{axis.x, axis.y, 0};
        if (length(level) < kLevel) continue;
        add(normalize(level));
        add(normalize(cross(kUp, level)));
    }
    if (found.empty() || isAlikeAllAround(thing)) {
        for (int i = 0; i < kAllAround / 2; ++i) add({std::cos(2 * M_PI * i / kAllAround), std::sin(2 * M_PI * i / kAllAround), 0});
    }
    return found;
}

}

const char* wordsFor(Grab::Doing doing) {
    switch (doing) {
        case Grab::Doing::Nothing: return "nothing";
        case Grab::Doing::GoingThere: return "going there";
        case Grab::Doing::ComingDown: return "coming down";
        case Grab::Doing::ComingClose:
        case Grab::Doing::Closing: return "closing";
        case Grab::Doing::Lifting: return "lifting";
        case Grab::Doing::Holding: return "holding";
        case Grab::Doing::Carrying: return "carrying";
        case Grab::Doing::TurningDown: return "turning down";
        case Grab::Doing::PuttingDown: return "putting down";
        case Grab::Doing::Opening: return "opening";
        case Grab::Doing::Leaving: return "leaving";
    }
}

Grab::Grab(const Arm& arm, const ArmPieces& pieces, SelfDepth selfDepth) : arm_(arm), pieces_(pieces), selfDepth_(std::move(selfDepth)) {
    const std::vector<double> atLow = modelJointsFor(arm, arm.lowestTold), atHigh = modelJointsFor(arm, arm.highestTold);
    for (int k = 0; k < kJointCount; ++k) {
        const int joint = arm.jointMaps[k].modelJoint;
        const auto [lower, upper] = std::minmax(atLow[joint], atHigh[joint]);
        if (k == kGripper) {
            jawLimits_ = {joint, lower, upper};
        } else {
            const Stops stops = stopsOf(arm.robot.joints[joint]);
            chain_.push_back({joint, std::max(lower, stops.lowest), std::min(upper, stops.highest)});
            mayBeTold_.push_back({joint, lower, upper});
        }
    }
    jaw_ = jawLimits_.jointIndex;
}

std::vector<Mat4> Grab::linksAt(const GrabScene& scene, const std::vector<double>& joints) const {
    std::vector<Mat4> links = forwardKinematics(arm_.robot, joints);
    const Mat4 base = physics::matrixOf(scene.world.pose(scene.arm.base));
    for (Mat4& link : links) link = base * link;
    return links;
}

physics::Pose Grab::gripperAt(const GrabScene& scene, const std::vector<double>& joints) const {
    return physics::poseOf(linksAt(scene, joints)[arm_.gripperLink]);
}

Grab::Pieces Grab::armPieces(const GrabScene& scene, const std::vector<Mat4>& links, int onlyLink) const {
    Pieces placed;
    for (size_t link = 0; link < links.size(); ++link) {
        if (scene.arm.bodyOfLink[link] == scene.arm.base || (onlyLink >= 0 && static_cast<int>(link) != onlyLink)) continue;
        const physics::Pose at = physics::poseOf(links[link]);
        for (const physics::Piece& piece : pieces_.ofLink[link]) {
            const physics::Pose there = at * piece.pose;
            placed.push_back({piece.shape.get(), there.position, mat3Of(there.turn)});
        }
    }
    return placed;
}

Grab::Pieces Grab::piecesBehindGripper(const GrabScene& scene, const std::vector<Mat4>& links) const {
    Pieces behind;
    for (int link = 0; link < static_cast<int>(links.size()); ++link) {
        if (link == arm_.gripperLink || link == jawLink()) continue;
        const Pieces ofLink = armPieces(scene, links, link);
        behind.insert(behind.end(), ofLink.begin(), ofLink.end());
    }
    return behind;
}

bool Grab::isOfArm(const GrabScene& scene, int body) const {
    const std::vector<int>& bodies = scene.arm.bodyOfLink;
    return std::find(bodies.begin(), bodies.end(), body) != bodies.end();
}

Grab::Pieces Grab::piecesOf(const GrabScene& scene, bool ofThing) const { return piecesOf(scene, {scene.thing}, ofThing); }

Grab::Pieces Grab::piecesOf(const GrabScene& scene, const std::vector<int>& bodies, bool areWanted) const {
    Pieces placed;
    for (int piece = 0; piece < scene.world.pieceCount(); ++piece) {
        const int body = scene.world.bodyOfPiece(piece);
        const bool isAmong = std::find(bodies.begin(), bodies.end(), body) != bodies.end();
        if (isAmong == areWanted && !isOfArm(scene, body)) placed.push_back(scene.world.placed(piece));
    }
    return placed;
}

Grab::Pieces Grab::handleOf(const GrabScene& scene) const {
    if (scene.handle.empty()) return piecesOf(scene, true);
    Pieces handle;
    for (const int piece : scene.handle) handle.push_back(scene.world.placed(piece));
    return handle;
}

Grab::Pieces Grab::besideHandleOf(const GrabScene& scene) const {
    Pieces beside;
    for (int piece = 0; piece < scene.world.pieceCount() && !scene.handle.empty(); ++piece) {
        const bool isOfHandle = std::find(scene.handle.begin(), scene.handle.end(), piece) != scene.handle.end();
        if (scene.world.bodyOfPiece(piece) == scene.thing && !isOfHandle) beside.push_back(scene.world.placed(piece));
    }
    return beside;
}

bool Grab::isWithinLimits(const std::vector<double>& joints, double leastDegrees) const {
    const double kLeast = leastDegrees * kRadiansPerDegree;
    return std::all_of(chain_.begin(), chain_.end(), [&](const IkJoint& joint) {
        return joints[joint.jointIndex] > joint.lower + kLeast && joints[joint.jointIndex] < joint.upper - kLeast;
    });
}

double Grab::secondsBetween(const std::vector<double>& from, const std::vector<double>& to) const {
    double most = 0;
    for (const IkJoint& joint : chain_) most = std::max(most, std::fabs(to[joint.jointIndex] - from[joint.jointIndex]));
    const double jaw = std::fabs(to[jaw_] - from[jaw_]) / kJawDegreesPerSecond;
    return std::max(0.3, std::max(most / kDegreesPerSecond, jaw) / kRadiansPerDegree);
}

bool Grab::turnTo(const GrabScene& scene, std::vector<double>& joints, Vec3 at, Vec3 across, int rounds) const {
    const double kThereMetres = 0.0005, kThereRadians = 4 * kRadiansPerDegree;
    const physics::Pose base = scene.world.pose(scene.arm.base);
    const physics::Pose wanted = inverseOf(base) * physics::Pose{at, physics::quatOf(pointingDown(across))};
    const PoseMiss miss = solveIkForPose(arm_.robot, joints, chain_, arm_.gripperLink, physics::matrixOf(wanted), rounds);
    return miss.metres < kThereMetres && miss.radians < kThereRadians;
}

std::vector<std::vector<double>> Grab::posesFor(const GrabScene& scene, Vec3 at, Vec3 across, const std::vector<double>& near) const {
    const double kSeeds[][2] = {{-70, 100}, {-40, 80}, {-10, 45}, {20, 20}, {45, -10}};
    const int kRolls = 8, kRounds = 40;
    const physics::Pose base = scene.world.pose(scene.arm.base);
    const Mat4 shoulder = forwardKinematics(arm_.robot, near)[arm_.robot.joints[chain_[0].jointIndex].child];
    const Vec3 inBase = (inverseOf(base) * physics::Pose{at, {}}).position;
    const double pan = -std::atan2(inBase.y - shoulder.at(1, 3), inBase.x - shoulder.at(0, 3));
    std::vector<std::vector<double>> found;
    for (const auto& [lift, elbow] : kSeeds) {
        std::vector<double> joints = near;
        joints[chain_[0].jointIndex] = pan;
        joints[chain_[1].jointIndex] = lift * kRadiansPerDegree;
        joints[chain_[2].jointIndex] = elbow * kRadiansPerDegree;
        joints[chain_[3].jointIndex] = (90 - lift - elbow) * kRadiansPerDegree;
        double best = -2, roll = 0;
        for (int i = 0; i < kRolls; ++i) {
            joints[chain_[4].jointIndex] = 2 * M_PI * i / kRolls - M_PI;
            const double along = dot(mat3Of(gripperAt(scene, joints).turn).x, across);
            if (along > best) {
                best = along;
                roll = joints[chain_[4].jointIndex];
            }
        }
        joints[chain_[4].jointIndex] = roll;
        if (!turnTo(scene, joints, at, across, kRounds)) continue;
        for (const IkJoint& joint : chain_) {
            double& angle = joints[joint.jointIndex];
            angle -= 2 * M_PI * std::round(angle / (2 * M_PI));
            if (angle > joint.upper && angle - 2 * M_PI > joint.lower) angle -= 2 * M_PI;
            if (angle < joint.lower && angle + 2 * M_PI < joint.upper) angle += 2 * M_PI;
        }
        if (isWithinLimits(joints)) found.push_back(std::move(joints));
    }
    std::sort(found.begin(), found.end(), [&](const auto& a, const auto& b) { return secondsBetween(near, a) < secondsBetween(near, b); });
    return found;
}

bool Grab::isFree(const GrabScene& scene, const std::vector<double>& joints, const Free& free) const {
    const std::vector<Mat4> links = linksAt(scene, joints);
    const Pieces arm = armPieces(scene, links);
    return gapBetween(arm, free.others, free.metres) >= free.metres && gapBetween(arm, free.thing, free.metres) >= free.metres &&
           selfDepth_(forwardKinematics(arm_.robot, joints)) <= 0;
}

bool Grab::isLineFree(const GrabScene& scene, const Line& line, double jaw, std::vector<double> joints, const Free& free) const {
    const double kEvery = 0.005;
    const int kRounds = 12;
    const int samples = std::max(1, static_cast<int>(std::ceil(length(line.to - line.from) / kEvery)));
    joints[jaw_] = jaw;
    for (int i = 0; i <= samples; ++i) {
        const bool isThere = turnTo(scene, joints, line.at(static_cast<double>(i) / samples), line.across, kRounds);
        if (!isThere || !isWithinLimits(joints) || !isFree(scene, joints, free)) return false;
    }
    return true;
}

bool Grab::fitJaw(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, const Grip& grip, double beside, double& jaw) const {
    const double kEvery = 1.5 * kRadiansPerDegree;
    std::vector<double> open = joints;
    for (open[jaw_] = jawLimits_.lower; open[jaw_] < jawLimits_.upper; open[jaw_] += kEvery) {
        const Pieces finger = armPieces(scene, linksAt(scene, open), jawLink());
        const double jawAt = dot(lowestOf(finger), grip.across);
        if (jawAt < grip.right) continue;
        if (jawAt > grip.nextWall) return false;
        if (gapBetween(finger, thing, beside) < beside) continue;
        jaw = open[jaw_];
        return true;
    }
    return false;
}

std::vector<Grab::Grip> Grab::aroundOutside(const Pieces& thing, const std::vector<Vec3>& directions, double belowTop) const {
    const double top = farthest(thing, kUp), bottom = -farthest(thing, kUp * -1);
    const double holdsAt = isRound(thing) ? (top + bottom) / 2 - kHoldsRoundBelowMiddleMetres : top - belowTop;
    const double tips = std::max(holdsAt, bottom + kTipsOffTableMetres);
    std::vector<Grip> grips;
    for (const Vec3 across : directions) {
        const Vec3 along = cross(kUp, across);
        const double right = farthest(thing, across), left = -farthest(thing, across * -1);
        if (right - left > kWidestMetres + kRounding) continue;
        grips.push_back({across, left, right, (farthest(thing, along) - farthest(thing, along * -1)) / 2, tips, kNoWall});
    }
    return grips;
}

std::vector<Grab::Grip> Grab::byWall(const Pieces& thing, const std::vector<Vec3>& directions) const {
    const double top = farthest(thing, kUp), bottom = -farthest(thing, kUp * -1);
    std::vector<Grip> grips;
    for (const double below : {0.022, 0.015, 0.010, 0.007}) {
        const double tips = top - below;
        if (tips < bottom + kTipsOffTableMetres) continue;
        for (const Vec3 across : directions) {
            const Vec3 along = cross(kUp, across);
            const double middle = (farthest(thing, along) - farthest(thing, along * -1)) / 2;
            std::vector<std::pair<double, double>> walls;
            for (const physics::Placed& piece : thing) {
                const auto isBeyond = [&](Vec3 way, double limit) { return dot(piece.farthest(way), way) < limit; };
                if (isBeyond(kUp, tips) || isBeyond(kUp * -1, -top)) continue;
                if (isBeyond(along, middle - kFingerHalfWidthMetres) || isBeyond(along * -1, -(middle + kFingerHalfWidthMetres))) continue;
                walls.push_back({-dot(piece.farthest(across * -1), across * -1), dot(piece.farthest(across), across)});
            }
            std::sort(walls.begin(), walls.end());
            std::vector<std::pair<double, double>> apart;
            for (const auto& wall : walls) {
                if (apart.empty() || wall.first > apart.back().second + kFreeBesideThingMetres) apart.push_back(wall);
                else apart.back().second = std::max(apart.back().second, wall.second);
            }
            if (apart.size() < 2) continue;
            for (size_t i = 0; i < apart.size(); ++i) {
                const auto [left, right] = apart[i];
                if (right - left > kWidestMetres + kRounding) continue;
                grips.push_back({across, left, right, middle, tips, i + 1 < apart.size() ? apart[i + 1].first : kNoWall});
            }
        }
        if (!grips.empty()) break;
    }
    return grips;
}

std::vector<Grab::Reach> Grab::reachesFor(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, const std::vector<Grip>& grips, const std::vector<double>& rooms, bool opensWide) const {
    const int kRounds = 30;
    const physics::Pose at = scene.world.pose(scene.thing);
    const double top = farthest(thing, kUp);
    std::vector<Reach> reaches;
    for (const Grip& grip : grips) {
        const bool isNarrow = grip.right - grip.left < kNarrowMetres;
        for (const double beside : rooms) {
            if (isNarrow && beside > kMostBesideNarrowMetres) continue;
            Vec3 to = grip.across * (grip.left - beside - kStillFingerXInGripperMetres) + cross(kUp, grip.across) * grip.middleAlong;
            to.z = grip.tips - kTipsZInGripperMetres;
            for (const std::vector<double>& there : posesFor(scene, to, grip.across, joints)) {
                for (const double above : kAboveThingMetres) {
                    std::vector<double> over = there;
                    const Vec3 from = to + kUp * (top - grip.tips + above);
                    if (!turnTo(scene, over, from, grip.across, kRounds) || !isWithinLimits(over)) continue;
                    const Grasp grasp{{from, to, grip.across}, beside, 0, 0, 0, 0, at.position, over, {}};
                    reaches.push_back({grasp, there, grip, kLeastBesideJawMetres, secondsBetween(joints, over)});
                    if (opensWide && beside > kLeastBesideJawMetres) reaches.push_back({grasp, there, grip, beside, secondsBetween(joints, over)});
                    break;
                }
            }
        }
    }
    std::sort(reaches.begin(), reaches.end(), [](const Reach& a, const Reach& b) { return a.besideJaw != b.besideJaw ? a.besideJaw > b.besideJaw : a.seconds < b.seconds; });
    return reaches;
}

bool Grab::canComeClose(const GrabScene& scene, const Reach& reach, const Pieces& others) const {
    const int kSamples = 3, kRounds = 12;
    const Grasp& grasp = reach.grasp;
    std::vector<double> joints = reach.there;
    for (int i = 1; i <= kSamples; ++i) {
        const double share = static_cast<double>(i) / kSamples;
        joints[jaw_] = grasp.jaw + (grasp.touches - grasp.jaw) * share;
        const bool isThere = turnTo(scene, joints, grasp.down.to + grasp.down.across * (grasp.beside * share), grasp.down.across, kRounds);
        if (!isThere || !isWithinLimits(joints) || !isFree(scene, joints, {others, {}, kFreeBesideThingMetres})) return false;
    }
    return canLiftFrom(scene, joints, grasp.down.to + grasp.down.across * grasp.beside, grasp.down.across);
}

bool Grab::canLiftFrom(const GrabScene& scene, const std::vector<double>& joints, Vec3 hand, Vec3 across) const {
    return metresUpInReach(scene, joints, hand, across, kTestLiftMetres) >= kTestLiftMetres;
}

Grab::Load Grab::loadOf(const GrabScene& scene) const {
    const physics::World& world = scene.world;
    const Pieces thing = piecesOf(scene, true);
    const double bottom = -farthest(thing, kUp * -1), kFloorOfTubMetres = 0.0005, kNearMetres = 0.002;
    const auto liesInIt = [&](int body) {
        const Vec3 at = world.centre(body);
        const auto isWithin = [&](Vec3 way) { return dot(at, way) < farthest(thing, way); };
        return -farthest(piecesOf(scene, {body}, true), kUp * -1) > bottom + kFloorOfTubMetres && isWithin({1, 0, 0}) && isWithin({-1, 0, 0}) && isWithin({0, 1, 0}) && isWithin({0, -1, 0});
    };
    Load load;
    std::vector<int>& bodies = load.bodies;
    bodies = {scene.thing};
    std::vector<int> within;
    for (int body = 0; body < world.bodyCount(); ++body) {
        if (body != scene.thing && world.massKg(body) > 0 && !isOfArm(scene, body) && liesInIt(body)) within.push_back(body);
    }
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Pieces reached = piecesOf(scene, {bodies[i]}, true);
        for (const int body : within) {
            if (std::find(bodies.begin(), bodies.end(), body) != bodies.end()) continue;
            if (gapBetween(piecesOf(scene, {body}, true), reached, kNearMetres) < kNearMetres) bodies.push_back(body);
        }
    }
    for (const int body : bodies) {
        load.kg += world.massKg(body);
        load.centre = load.centre + world.centre(body) * world.massKg(body);
    }
    load.centre = load.centre * (1 / load.kg);
    const int jawBody = scene.arm.bodyOfLink[arm_.robot.joints[jaw_].child];
    physics::Material ofThing, ofJaw;
    for (int piece = 0; piece < world.pieceCount(); ++piece) {
        const bool isGripped = scene.handle.empty() ? world.bodyOfPiece(piece) == scene.thing : piece == scene.handle.front();
        if (isGripped) ofThing = world.materialOf(piece);
        if (world.bodyOfPiece(piece) == jawBody) ofJaw = world.materialOf(piece);
    }
    load.friction = physics::frictionBetween(ofThing, ofJaw);
    return load;
}

Grab::Squeeze Grab::squeezeAt(const GrabScene& scene, const Reach& reach, const Pieces& handle) const {
    const int kHalvings = 7;
    const double kEvery = 2 * kRadiansPerDegree, kThinnest = 15 * kRadiansPerDegree;
    const Pieces atFinger = moved(handle, {reach.grip.across * -reach.grasp.beside, {}});
    std::vector<double> joints = reach.there;
    const auto touchesAt = [&](double jaw) {
        joints[jaw_] = jaw;
        return gapBetween(armPieces(scene, linksAt(scene, joints), jawLink()), atFinger, 0.0001) <= 0;
    };
    double isFree = reach.grasp.jaw;
    while (isFree > jawLimits_.lower - kThinnest && !touchesAt(isFree - kEvery)) isFree -= kEvery;
    double touches = isFree - kEvery;
    for (int i = 0; i < kHalvings; ++i) (touchesAt((touches + isFree) / 2) ? touches : isFree) = joints[jaw_];
    joints[jaw_] = isFree;
    const std::vector<Mat4> links = linksAt(scene, joints);
    const Vec3 byJaw = pushBetween(armPieces(scene, links, jawLink()), atFinger);
    const Vec3 byFinger = pushBetween(armPieces(scene, links, arm_.gripperLink), atFinger);
    return {isFree, std::acos(std::clamp(-dot(byJaw, byFinger), -1.0, 1.0))};
}

std::string Grab::whyItWouldSlip(const GrabScene& scene, const Reach& reach, const Pieces& handle, const Load& load, double leanRadians, double& holdDegrees, bool& isTight) const {
    const double kUsualFriction = 0.4, kSlippery = 0.3, kMostByCurvedSides = 0.75, kMostByFlatSides = 0.6, kReserveAgainstPull = 1.4, kReserveOfLean = 1.05;
    const double kLeaningRadians = 10 * kRadiansPerDegree, kMostGentlyLeaning = 0.35, kHarderByDegrees = 0.5, kHardestHoldDegrees = 1.05 * kFullVoltageDegrees;
    const Grip& grip = reach.grip;
    const double overlap = std::min(farthest(handle, kUp) - grip.tips, kFingerHeightMetres);
    const double hingeAt = linksAt(scene, reach.there)[arm_.robot.joints[jaw_].child].at(2, 3);
    const double weight = load.kg * length(scene.world.settings().gravity);
    const double aside = std::fabs(dot(load.centre, grip.across) - (grip.left + grip.right) / 2);
    const double most = isHeldByCurvedSides(handle, grip.across, grip.right - grip.left) ? kMostByCurvedSides : kMostByFlatSides;
    const auto holds = [&](double friction, double weight, double most, double degrees = kFullVoltageDegrees) {
        const double newtons = scene.world.torqueAtStandstill(scene.arm.hingeOfJoint[jaw_], degrees / kFullVoltageDegrees) / (hingeAt - grip.tips - overlap / 2);
        const double liftPerNewton = 2 * friction * std::cos(leanRadians) - (1 - friction * friction) * std::sin(leanRadians);
        return leanRadians * kReserveOfLean <= 2 * std::atan(friction) && weight <= most * newtons * liftPerNewton &&
               weight * aside / overlap * kReserveAgainstPull <= newtons;
    };
    isTight = !holds(load.friction, weight, kMostByFlatSides);
    if (holds(load.friction, weight, most)) {
        const double mostGently = leanRadians > kLeaningRadians ? kMostGentlyLeaning : most;
        holdDegrees = hasSlipped_ ? kHardestHoldDegrees : kGentleHoldDegrees;
        while (holdDegrees < kFullVoltageDegrees && !holds(load.friction, weight, mostGently, holdDegrees)) holdDegrees += kHarderByDegrees;
        if (holdDegrees >= kFullVoltageDegrees) holdDegrees = kHardestHoldDegrees;
        return "";
    }
    const bool isTooSlippery = !holds(load.friction, 0, most) || (load.friction < kSlippery && holds(kUsualFriction, weight, most));
    return isTooSlippery ? "is too slippery to hold." : "is too heavy for this grip.";
}

std::string Grab::findGrasp(const GrabScene& scene, const std::vector<double>& joints, Grasp& found) const {
    const int kMostWaysTried = 25;
    const double kTipsBelowWidthMetres = 0.05, kNarrowerMetres = 0.005;
    const double kLeastSqueezeDegrees = 1.7, kSqueezeDegreesPerKg = 850, kTouchesLaterRadians = 2 * kRadiansPerDegree;
    const Pieces thing = piecesOf(scene, true), others = piecesOf(scene, false), handle = handleOf(scene);
    Pieces besideHandle = besideHandleOf(scene);
    besideHandle.insert(besideHandle.end(), others.begin(), others.end());
    const std::vector<Vec3> directions = directionsAcross(handle, mat3Of(scene.world.pose(scene.thing).turn));
    const std::vector<Grip> deep = aroundOutside(handle, directions, kHoldsBelowTopMetres[0]);
    const std::vector<Grip> byWalls = byWall(handle, directions);
    std::vector<Grip> shallow = aroundOutside(handle, directions, kHoldsBelowTopMetres[1]);
    if (deep.empty() && byWalls.empty()) return "is too wide: the gripper takes up to " + std::to_string(std::lround(kWidestMetres * 100)) + " cm.";
    const Load load = loadOf(scene);
    std::string whyNone;
    Lifts lifts;
    bool isInReach = false, canHold = false, hasRoom = false;
    std::optional<double> tightMetres;
    const auto firstDeep = std::stable_partition(shallow.begin(), shallow.end(), [&](const Grip& grip) {
        return deep.front().tips < load.centre.z && grip.right - grip.left < kTipsBelowWidthMetres;
    });
    const std::vector<Grip> aboveCentre(shallow.begin(), firstDeep);
    shallow.erase(shallow.begin(), firstDeep);
    const size_t kRooms = kBesideThingMetres.size();
    std::vector<int> waysAround(kRooms + 1), waysByWall(kRooms + 1);
    for (const std::vector<Grip>* grips : std::initializer_list<const std::vector<Grip>*>{&aboveCentre, &deep, &shallow, &byWalls}) {
        auto& waysTried = grips == &byWalls ? waysByWall : waysAround;
        for (size_t room = 0; room <= kRooms; ++room) {
            const bool isPushed = room == kRooms;
            if (waysTried[room] == kMostWaysTried) continue;
            std::vector<Reach> reaches = reachesFor(scene, joints, handle, *grips, isPushed ? kPushedMetres : std::vector<double>{kBesideThingMetres[room]}, !isPushed);
            isInReach |= isPushed && !reaches.empty();
            for (Reach& reach : reaches) {
                Grasp& grasp = reach.grasp;
                const double wide = reach.grip.right - reach.grip.left;
                if (tightMetres && wide > *tightMetres - kNarrowerMetres) continue;
                if (!fitJaw(scene, reach.there, handle, reach.grip, reach.besideJaw, grasp.jaw)) continue;
                const Squeeze touch = squeezeAt(scene, reach, handle);
                grasp.touches = touch.jaw;
                bool isTight = false;
                if (const std::string why = whyItWouldSlip(scene, reach, handle, load, touch.leanRadians, grasp.holdDegrees, isTight); !why.empty()) {
                    whyNone = why;
                    continue;
                }
                canHold = true;
                if (!isPushed && (isTight || grasp.holdDegrees > kGentleHoldDegrees)) continue;
                grasp.above[jaw_] = grasp.jaw;
                if (!isLineFree(scene, grasp.down, grasp.jaw, grasp.above, {others, thing, kFreeBesideThingMetres})) continue;
                if (!isPushed && !canComeClose(scene, reach, besideHandle)) continue;
                grasp.comesCloserBy = isPushed ? 0 : grasp.beside;
                isInReach = hasRoom = true;
                const auto way = wayTo(scene, joints, grasp.above, {others, thing, kFreeOnTheWayMetres}, false, lifts);
                if (way) {
                    const double squeeze = std::min(grasp.holdDegrees, kLeastSqueezeDegrees + kSqueezeDegreesPerKg * load.kg);
                    grasp.shut = touch.jaw - squeeze * kRadiansPerDegree;
                    if (squeeze == grasp.holdDegrees) grasp.shut = std::min(grasp.shut - kTouchesLaterRadians, jawLimits_.lower);
                    found = grasp;
                    found.way = *way;
                    found.isTight = isTight;
                    if (!isTight) return "";
                    tightMetres = wide;
                    continue;
                }
                if (++waysTried[room] == kMostWaysTried) break;
            }
        }
    }
    if (tightMetres) return "";
    if (!isInReach) return "is out of reach of a gripper that points down.";
    if (hasRoom) return "can't be reached: something is in the way.";
    return canHold || whyNone.empty() ? "has no room beside it for the gripper." : whyNone;
}

std::optional<std::vector<std::vector<double>>> Grab::wayTo(const GrabScene& scene, const std::vector<double>& from,
                                                            const std::vector<double>& to, const Free& free,
                                                            bool holdsThing, Lifts& lifts) const {
    const double kEvery = 2.5 * kRadiansPerDegree, kNearer = 0.0003;
    const physics::Pose hand = gripperAt(scene, from);
    struct Room {
        double gap, selfDepth, fromOwnArm = 1;
    };
    const auto roomAt = [&](const std::vector<double>& joints) {
        const std::vector<Mat4> links = linksAt(scene, joints);
        Pieces arm = armPieces(scene, links);
        double gap = 1, fromOwnArm = 1;
        if (!holdsThing) gap = gapBetween(arm, free.thing, free.metres);
        if (holdsThing) {
            const Pieces along = moved(free.thing, physics::poseOf(links[arm_.gripperLink]) * inverseOf(hand));
            if (free.ofBase) fromOwnArm = std::min(gapBetween(along, *free.ofBase, free.metres), gapBetween(along, piecesBehindGripper(scene, links), free.metres));
            arm.insert(arm.end(), along.begin(), along.end());
        }
        return Room{std::min(gap, gapBetween(arm, free.others, free.metres)), selfDepth_(forwardKinematics(arm_.robot, joints)), fromOwnArm};
    };
    const auto isLegFree = [&](const std::vector<double>& start, const std::vector<double>& end) {
        double most = 0;
        for (size_t i = 0; i < end.size(); ++i) most = std::max(most, std::fabs(end[i] - start[i]));
        const int samples = std::max(1, static_cast<int>(std::ceil(most / kEvery)));
        const auto roomAfter = [&](int i) {
            std::vector<double> joints = start;
            for (size_t k = 0; k < joints.size(); ++k) joints[k] += (end[k] - start[k]) * i / samples;
            return roomAt(joints);
        };
        Room after = roomAfter(samples);
        for (int i = samples - 1; i >= 0; --i) {
            const Room now = roomAfter(i);
            if (after.gap < free.metres && after.gap < now.gap - kNearer) return false;
            if (after.fromOwnArm < free.metres && after.fromOwnArm < now.fromOwnArm - kNearer) return false;
            if (after.selfDepth > 0 && after.selfDepth > now.selfDepth + kNearer) return false;
            after = now;
        }
        return true;
    };
    if (isLegFree(from, to)) return std::vector<std::vector<double>>{to};
    size_t each = 0;
    const auto throughAir = [&](const std::vector<double>& up, const std::vector<double>& over) {
        std::optional<bool>& isUpFree = lifts[each - 1];
        if (!isUpFree) isUpFree = isLegFree(from, up);
        return *isUpFree && isLegFree(over, to) && isLegFree(up, over);
    };
    for (const double tilt : kTiltsWhileCarrying) {
        for (const double lift : kLiftsWhileCarrying) {
            ++each;
            if (!holdsThing || tilt > free.mostTiltDegrees) continue;
            const auto raised = [&](std::vector<double> joints) {
                const double kWristDegrees = 92;
                joints[chain_[1].jointIndex] = lift * kRadiansPerDegree;
                joints[chain_[2].jointIndex] = (90 - kWristDegrees - tilt - lift) * kRadiansPerDegree;
                joints[chain_[3].jointIndex] = kWristDegrees * kRadiansPerDegree;
                return joints;
            };
            const std::vector<double> up = raised(from), over = raised(to);
            if (isWithinLimits(up) && throughAir(up, over)) return std::vector<std::vector<double>>{up, over, to};
        }
    }
    if (free.mostTiltDegrees < kAnyTiltDegrees) return std::nullopt;
    for (const double shoulder : {-60, -30, 0}) {
        for (const double elbow : {30, 0, 60}) {
            const auto lifted = [&](const std::vector<double>& joints) {
                Pose pose;
                for (int k = 0; k < kJointCount; ++k) pose[k] = poseValueFor(arm_, k, joints);
                pose[1] = shoulder * kRadiansPerDegree;
                pose[2] = elbow * kRadiansPerDegree;
                pose[3] = 0;
                return modelJointsFor(arm_, pose);
            };
            const std::vector<double> up = lifted(from), over = lifted(to);
            ++each;
            if (throughAir(up, over)) return std::vector<std::vector<double>>{up, over, to};
        }
    }
    return std::nullopt;
}

void Grab::add(Doing doing, const std::vector<std::vector<double>>& way) {
    std::vector<double> from = legs_.empty() ? wanted_ : legs_.back().to;
    for (const std::vector<double>& to : way) {
        begin({doing, to, std::nullopt, to[jaw_], secondsBetween(from, to)});
        from = to;
    }
}

void Grab::begin(Leg leg) {
    if (legs_.empty()) {
        doing_ = leg.doing;
        legSeconds_ = 0;
        waited_ = 0;
        began_ = wanted_;
    }
    legs_.push_back(std::move(leg));
}

std::string Grab::planTake(const GrabScene& scene, const std::vector<double>& joints) {
    Grasp grasp;
    if (const std::string why = findGrasp(scene, joints, grasp); !why.empty()) return why;
    grasp_ = grasp;
    standing_ = mat3Of(scene.world.pose(scene.thing).turn);
    goesTo_.reset();
    cameCloserBy_ = 0;
    add(Doing::GoingThere, grasp.way);
    return "";
}

std::vector<double> Grab::whereArmHangs(const GrabScene& scene, const std::vector<double>& told) const {
    std::vector<double> now = told;
    for (const IkJoint& joint : chain_) now[joint.jointIndex] = angleOf(scene, joint.jointIndex);
    return now;
}

void Grab::beginFrom(const std::vector<double>& now, const std::vector<double>& told) {
    legs_.clear();
    wanted_ = now;
    lead_ = told;
    sag_.assign(told.size(), 0);
    for (const IkJoint& joint : chain_) sag_[joint.jointIndex] = std::clamp(told[joint.jointIndex] - now[joint.jointIndex], -kMostSagRadians, kMostSagRadians);
    freeSag_ = sag_;
}

std::string Grab::take(const GrabScene& scene, const std::vector<double>& joints) {
    const std::vector<double> now = whereArmHangs(scene, joints);
    beginFrom(now, joints);
    doing_ = Doing::Nothing;
    whatWentWrong_.clear();
    wasStopped_ = false;
    tries_ = 0;
    hasSlipped_ = false;
    return planTake(scene, now);
}

void Grab::lowerFrom(Vec3 from, const std::vector<double>& over, Vec3 across, double down, double jaw) {
    const double kSlowMetres = 0.004, kPastTouchMetres = 0.02;
    const double fast = std::max(0.0, down - kSlowMetres);
    if (fast > 0) begin({Doing::PuttingDown, over, Line{from, from - kUp * fast, across}, jaw, secondsAlong(fast)});
    const Line slowly{from - kUp * fast, from - kUp * (down + kPastTouchMetres), across};
    begin({Doing::PuttingDown, over, slowly, jaw, length(slowly.to - slowly.from) / kSlowMetresPerSecond, true});
    grasp_.down = {from, slowly.to, across};
}

double Grab::jawAngle(const GrabScene& scene) const { return angleOf(scene, jaw_); }

Grab::Pressed Grab::pressedNow(const GrabScene& scene) const {
    const int jawBody = scene.arm.bodyOfLink[arm_.robot.joints[jaw_].child], handBody = scene.arm.bodyOfLink[arm_.gripperLink];
    Pressed pressed;
    for (const physics::PressedPoint& point : scene.world.pressedPoints()) {
        if (point.bodyA != scene.thing && point.bodyB != scene.thing) continue;
        const int other = point.bodyA == scene.thing ? point.bodyB : point.bodyA;
        if (other == jawBody) pressed.byJawNewtons += point.normalNewtons;
        if (other == handBody) pressed.byHandNewtons += point.normalNewtons;
    }
    return pressed;
}

bool Grab::isPressedByFingers(const GrabScene& scene) const {
    const Pressed pressed = pressedNow(scene);
    return pressed.byJawNewtons > kLeastNewtons && pressed.byHandNewtons > kLeastNewtons;
}

bool Grab::isCarriedFromBelow(const GrabScene& scene) const {
    const std::vector<int> bodies = loadOf(scene).bodies;
    const auto isLoad = [&](int body) { return std::find(bodies.begin(), bodies.end(), body) != bodies.end(); };
    const auto isCarriedAlong = [&](int body) { return isOfArm(scene, body) || isLoad(body); };
    const int jawBody = scene.arm.bodyOfLink[arm_.robot.joints[jaw_].child], handBody = scene.arm.bodyOfLink[arm_.gripperLink];
    const Pieces load = piecesOf(scene, bodies, true);
    const double lowest = -farthest(load, kUp * -1);
    double byThing = 0, byFingers = 0;
    for (const physics::PressedPoint& point : scene.world.pressedPoints()) {
        if (isCarriedAlong(point.bodyA) == isCarriedAlong(point.bodyB)) continue;
        const int own = isCarriedAlong(point.bodyA) ? point.bodyA : point.bodyB;
        const double upwards = (own == point.bodyB ? point.normal.z : -point.normal.z) * point.normalNewtons;
        if (isLoad(own)) byThing += upwards;
        if ((own == jawBody || own == handBody) && point.point.z < lowest) byFingers += upwards;
    }
    if (byThing > kLeastNewtons) return true;
    return byFingers > kLeastNewtons && gapBetween(load, piecesOf(scene, bodies, false), kMayDropMetres) < kMayDropMetres;
}

bool Grab::isHeldFromBelow(const GrabScene& scene) const {
    bool isHeld = false;
    for (const physics::PressedPoint& point : scene.world.pressedPoints()) {
        const bool isArmA = isOfArm(scene, point.bodyA), isArmB = isOfArm(scene, point.bodyB);
        if (isArmA == isArmB || point.bodyA == scene.arm.base || point.bodyB == scene.arm.base) continue;
        const double upwards = isArmB ? point.normal.z : -point.normal.z;
        if (upwards < 0) return false;
        isHeld = true;
    }
    return isHeld;
}

bool Grab::hangsFree(const GrabScene& scene) const {
    const double kClearMetres = 0.0003;
    const std::vector<int> bodies = loadOf(scene).bodies;
    return gapBetween(piecesOf(scene, bodies, true), piecesOf(scene, bodies, false), kClearMetres) >= kClearMetres;
}

bool Grab::isCarried(const GrabScene& scene) const {
    return isPressedByFingers(scene) && hangsFree(scene);
}

void Grab::learnSag(const GrabScene& scene, const std::vector<double>& before) {
    const double kSeconds = 0.15, kSlowRadiansPerSecond = 16 * kRadiansPerDegree;
    if (doing_ == Doing::Closing || doing_ == Doing::Opening) return;
    if (doing_ == Doing::Leaving) {
        const bool isStillBesideTheThing = legs_.size() > 2;
        if (isStillBesideTheThing) return;
        for (const IkJoint& joint : chain_) sag_[joint.jointIndex] += (freeSag_[joint.jointIndex] - sag_[joint.jointIndex]) * kStep / kSeconds;
        return;
    }
    for (const IkJoint& joint : chain_) {
        const int k = joint.jointIndex;
        const double speed = (wanted_[k] - before[k]) / kStep / kSlowRadiansPerSecond;
        const double behind = before[k] - angleOf(scene, k);
        sag_[k] = std::clamp(sag_[k] + behind * kStep / kSeconds / (1 + speed * speed), -kMostSagRadians, kMostSagRadians);
    }
    if (!legs_.front().endsAtTouch) freeSag_ = sag_;
}

bool Grab::isWhereItShould(const GrabScene& scene) const {
    const double kNear = 0.3 * kRadiansPerDegree;
    return std::all_of(chain_.begin(), chain_.end(), [&](const IkJoint& joint) {
        return std::fabs(wanted_[joint.jointIndex] - angleOf(scene, joint.jointIndex)) < kNear;
    });
}

void Grab::stop(const GrabScene& scene) {
    if (!isMoving()) return;
    wasStopped_ = true;
    whatWentWrong_.clear();
    standStill(scene);
}

void Grab::standStill(const GrabScene& scene) {
    legs_.clear();
    doing_ = isCarried(scene) ? Doing::Holding : Doing::Nothing;
    settlesFor_ = kSettlesSeconds;
    heldAt_ = thingInGripper(scene).position;
    otherwiseSeconds_ = 0;
}

physics::Pose Grab::thingInGripper(const GrabScene& scene) const {
    const physics::Pose gripper = scene.world.pose(scene.arm.bodyOfLink[arm_.gripperLink]);
    return physics::inverseOf(gripper) * scene.world.pose(scene.thing);
}

void Grab::noticeWhetherItIsHeld(const GrabScene& scene) {
    const bool isPutDown = doing_ == Doing::Carrying || doing_ == Doing::TurningDown || doing_ == Doing::PuttingDown;
    const bool shouldBeHeld = doing_ == Doing::Holding || isPutDown;
    if (!shouldBeHeld && isMoving()) return;
    settlesFor_ = std::max(0.0, settlesFor_ - kStep);
    if (doing_ == Doing::Holding && settlesFor_ > 0 && !hangsFree(scene)) {
        doing_ = Doing::Nothing;
        otherwiseSeconds_ = 0;
        return;
    }
    const bool isAsSaid = shouldBeHeld ? isPressedByFingers(scene) : !isCarried(scene);
    otherwiseSeconds_ = isAsSaid ? 0 : otherwiseSeconds_ + kStep;
    if (shouldBeHeld && isAsSaid) heldAt_ = thingInGripper(scene).position;
    const bool hasSlippedAway = shouldBeHeld && !isAsSaid && length(thingInGripper(scene).position - heldAt_) > kSlippedAwayMetres;
    if (!hasSlippedAway && otherwiseSeconds_ <= kSureAfterSeconds) return;
    otherwiseSeconds_ = 0;
    legs_.clear();
    doing_ = shouldBeHeld ? Doing::Nothing : Doing::Holding;
    settlesFor_ = shouldBeHeld ? 0 : kSettlesSeconds;
    whatWentWrong_ = shouldBeHeld ? "fell out of the gripper." : "";
}

void Grab::step(const GrabScene& scene) {
    noticeWhetherItIsHeld(scene);
    if (legs_.empty()) return;
    const Leg& leg = legs_.front();
    const std::vector<double> before = wanted_;
    legSeconds_ += kStep;
    const double share = smooth(legSeconds_ / leg.seconds);
    if (leg.line) {
        turnTo(scene, wanted_, leg.line->at(share), leg.line->across, 2);
    } else {
        for (const IkJoint& joint : chain_) wanted_[joint.jointIndex] = began_[joint.jointIndex] + (leg.to[joint.jointIndex] - began_[joint.jointIndex]) * share;
    }
    wanted_[jaw_] = began_[jaw_] + (leg.jaw - began_[jaw_]) * share;
    if (leg.doing == Doing::ComingClose || leg.doing == Doing::Closing) wanted_[jaw_] = std::max(wanted_[jaw_], jawAngle(scene) - grasp_.holdDegrees * kRadiansPerDegree);
    learnSag(scene, before);
    lead_ = wanted_;
    for (const IkJoint& joint : mayBeTold_) lead_[joint.jointIndex] = std::clamp(wanted_[joint.jointIndex] + sag_[joint.jointIndex], joint.lower, joint.upper);

    if (leg.endsAtTouch && isCarriedFromBelow(scene)) return legIsDone(scene);
    if (leg.endsWhenFree) {
        const double kComesOffSeconds = 0.1;
        waited_ = isHeldFromBelow(scene) ? 0 : waited_ + kStep;
        const bool wasNeverHeld = waited_ == legSeconds_;
        if (wasNeverHeld || waited_ > kComesOffSeconds || legSeconds_ > leg.seconds + kLongestWaitSeconds) legIsDone(scene);
        return;
    }
    if (legSeconds_ < leg.seconds) return;
    if (leg.doing == Doing::ComingClose) return legIsDone(scene);
    waited_ += kStep;
    const double kJawStill = 1 * kRadiansPerDegree, kJawWaits = 0.15;
    const bool isJawAtWork = leg.doing == Doing::Closing || leg.doing == Doing::Opening;
    const bool isDone = isJawAtWork ? waited_ > kJawWaits && std::fabs(scene.world.turningSpeed(scene.arm.hingeOfJoint[jaw_])) < kJawStill
                                    : isWhereItShould(scene);
    if (isDone || waited_ > kLongestWaitSeconds) legIsDone(scene);
}

Grab::WayUp Grab::wayUpFrom(const Pieces& thing, Vec3 hand) const {
    const double kJustAboveMetres = 0.004;
    const double top = farthest(thing, kUp) - (hand.z + kTipsZInGripperMetres);
    return {top + kJustAboveMetres, std::max(0.02, top + kAboveThingMetres[0])};
}

double Grab::metresUpInReach(const GrabScene& scene, std::vector<double> joints, Vec3 from, Vec3 across, double most) const {
    const double kEvery = 0.005;
    const int kRounds = 12;
    double inReach = 0;
    for (double up = kEvery; inReach < most; up += kEvery) {
        const double next = std::min(up, most);
        if (!turnTo(scene, joints, from + kUp * next, across, kRounds) || !isWithinLimits(joints)) break;
        inReach = next;
    }
    return inReach;
}

bool Grab::isWhereItWasPut(const GrabScene& scene) const {
    const double kAwayMetres = 0.01, kStillUpright = std::cos(8 * kRadiansPerDegree);
    const physics::Pose now = scene.world.pose(scene.thing);
    const Vec3 up = physics::intoAxesOf(mat3Of(now.turn), kUp), upBefore = physics::intoAxesOf(mat3Of(goesTo_->turn), kUp);
    return length(now.position - goesTo_->position) < kAwayMetres && (isRound(piecesOf(scene, true)) || dot(up, upBefore) > kStillUpright);
}

void Grab::tryAgainOrGiveUp(const GrabScene& scene, const std::string& why) {
    ++tries_;
    whatWentWrong_ = why;
    const Vec3 from = gripperAt(scene, wanted_).position, across = grasp_.down.across;
    const std::optional<Line> back = cameCloserBy_ > 0 ? std::optional(Line{from, from - across * cameCloserBy_, across}) : std::nullopt;
    begin({Doing::Opening, wanted_, back, std::max(grasp_.jaw, jawAngle(scene)), 0.6});
}

void Grab::beginOpening(const GrabScene& scene) {
    const double kLeastSeconds = 0.5;
    const double jaw = jawAngle(scene) + kOpensRadians;
    begin({Doing::Opening, wanted_, std::nullopt, jaw, std::max(kLeastSeconds, (jaw - wanted_[jaw_]) / kRadiansPerDegree / kJawDegreesPerSecond)});
}

void Grab::legIsDone(const GrabScene& scene) {
    const Doing done = legs_.front().doing;
    legs_.pop_front();
    legSeconds_ = 0;
    waited_ = 0;
    began_ = wanted_;
    if (!legs_.empty()) {
        doing_ = legs_.front().doing;
        return;
    }
    const auto lineFromHere = [&](Vec3 by) {
        const Vec3 from = gripperAt(scene, wanted_).position;
        return Line{from, from + by, grasp_.down.across};
    };
    const double jawNow = wanted_[jaw_];
    switch (done) {
        case Doing::GoingThere: {
            const double kGoneTooFar = 0.02;
            const Vec3 gone = scene.world.pose(scene.thing).position - grasp_.thingAt;
            if (length(gone) > kGoneTooFar) return tryAgainOrGiveUp(scene, "moved away before the gripper got there.");
            grasp_.down.to = grasp_.down.to + Vec3{gone.x, gone.y, 0};
            begin({Doing::ComingDown, wanted_, grasp_.down, jawNow, secondsAlong(grasp_.down.from.z - grasp_.down.to.z)});
            return;
        }
        case Doing::ComingDown: {
            const Line closer = lineFromHere(grasp_.down.across * grasp_.comesCloserBy);
            const double withAPush = std::max(0.0, grasp_.comesCloserBy - kPushedMetres.front());
            cameCloserBy_ = canLiftFrom(scene, wanted_, closer.to, closer.across) ? grasp_.comesCloserBy : withAPush;
            begin({Doing::ComingClose, wanted_, lineFromHere(grasp_.down.across * cameCloserBy_), grasp_.touches, grasp_.beside / kSlowMetresPerSecond});
            return;
        }
        case Doing::ComingClose:
            begin({Doing::Closing, wanted_, std::nullopt, grasp_.shut, std::max(0.1, (jawNow - grasp_.shut) / kRadiansPerDegree / kJawDegreesPerSecond)});
            return;
        case Doing::Closing: {
            const double kGentler = 2;
            if (!isPressedByFingers(scene)) return tryAgainOrGiveUp(scene, "was not caught by both fingers.");
            thingWasAt_ = scene.world.pose(scene.thing).position.z;
            liftMetres_ = metresUpInReach(scene, wanted_, gripperAt(scene, wanted_).position, grasp_.down.across, kTestLiftMetres);
            begin({Doing::Lifting, wanted_, lineFromHere(kUp * liftMetres_), jawNow, secondsAlong(liftMetres_) * (grasp_.isTight ? kGentler : 1)});
            return;
        }
        case Doing::Lifting: {
            const bool isUp = scene.world.pose(scene.thing).position.z > thingWasAt_ + std::max(kSurelyUpMetres, liftMetres_ / 2);
            hasSlipped_ = !isUp || !isPressedByFingers(scene);
            if (hasSlipped_) return tryAgainOrGiveUp(scene, "slipped out of the gripper.");
            doing_ = Doing::Holding;
            settlesFor_ = 0;
            whatWentWrong_.clear();
            otherwiseSeconds_ = 0;
            heldAt_ = thingInGripper(scene).position;
            return;
        }
        case Doing::Carrying:
        case Doing::TurningDown:
            return goesTo_ ? beginLowering(scene, done) : standStill(scene);
        case Doing::PuttingDown:
            return isCarriedFromBelow(scene) && wouldStay(scene) ? beginOpening(scene) : goOnHolding(scene);
        case Doing::Opening: {
            const double kMostFurtherUp = 0.04;
            const WayUp wayUp = wayUpFrom(piecesOf(scene, true), gripperAt(scene, wanted_).position);
            const double asideBy = goesTo_ ? kAsideMetres : std::max(0.0, kAsideMetres - cameCloserBy_);
            const Line aside = lineFromHere(grasp_.down.across * -asideBy);
            const double up = std::max(metresUpInReach(scene, wanted_, aside.to, aside.across, wayUp.wanted), wayUp.least);
            const Line rise{aside.to, aside.to + kUp * up, aside.across};
            const Line further{rise.to, rise.to + kUp * kMostFurtherUp, aside.across};
            begin({Doing::Leaving, wanted_, aside, jawNow, secondsAlong(asideBy)});
            begin({Doing::Leaving, wanted_, rise, jawNow, secondsAlong(up)});
            begin({Doing::Leaving, wanted_, further, jawNow, secondsAlong(kMostFurtherUp), false, true});
            return;
        }
        case Doing::Leaving:
            doing_ = Doing::Nothing;
            hasStayed_ = !goesTo_ || isWhereItWasPut(scene);
            if (goesTo_) {
                const Vec3 now = scene.world.pose(scene.thing).position;
                awayMetres_ = length(now - goesTo_->position);
                besideMetres_ = std::hypot(now.x - askedAt_.x, now.y - askedAt_.y);
            }
            if (!triesAgain()) return;
            if (const std::string why = planTake(scene, wanted_); !why.empty()) whatWentWrong_ = why;
            return;
        case Doing::Nothing:
        case Doing::Holding:
            return;
    }
}
