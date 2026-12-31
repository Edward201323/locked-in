#include "grab.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "../kinematics.h"
#include "../physics/nearest.h"
#include "arm_session.h"

namespace {

const double kStep = physics::World::kStepSeconds;
const Vec3 kUp{0, 0, 1};

const double kStillFingerXInGripperMetres = -0.0079;
const double kTipsZInGripperMetres = -0.1055;
const double kTipsOffTableMetres = 0.0025;
const double kHoldsBelowTopMetres = 0.015;
const double kHoldsRoundBelowMiddleMetres = 0.006;
const double kBesideThingMetres[] = {0.006, 0.003};
const double kAboveThingMetres[] = {0.03, 0.015, 0.008};
const double kFreeOnTheWayMetres = 0.004;
const double kFreeBesideThingMetres = 0.0012;
const double kTestLiftMetres = 0.04;
const double kMostSagRadians = 12 * kRadiansPerDegree;
const double kDegreesPerSecond = 40;
const double kJawDegreesPerSecond = 60;
const double kMetresPerSecond = 0.06;
const double kLongestWaitSeconds = 1.2;
const double kSureAfterSeconds = 0.25;
const double kLeastNewtons = 0.05;
const double kSlippedAwayMetres = 0.002;

double smooth(double share) {
    share = std::clamp(share, 0.0, 1.0);
    return share * share * (3 - 2 * share);
}

double angleOf(const GrabScene& scene, int joint) { return scene.world.angle(scene.arm.hingeOfJoint[joint]); }

int zeroThenOutwards(int i) { return (i % 2 ? 1 : -1) * ((i + 1) / 2); }

double secondsAlong(double metres) { return std::max(0.25, std::fabs(metres) / kMetresPerSecond); }

double gapBetween(const std::vector<physics::Placed>& some, const std::vector<physics::Placed>& others, double enough) {
    double least = enough;
    for (const physics::Placed& a : some) {
        for (const physics::Placed& b : others) {
            const bool isFloor = b.shape->kind == physics::Shape::Kind::Floor;
            if (!isFloor && length(a.position - b.position) - a.shape->reach - b.shape->reach > least) continue;
            least = std::min(least, physics::nearest(a, b, {0, 0, 0}, {least, false}).gap);
        }
    }
    return least;
}

double farthest(const std::vector<physics::Placed>& pieces, Vec3 direction) {
    double most = -1e9;
    for (const physics::Placed& piece : pieces) most = std::max(most, dot(piece.farthest(direction), direction));
    return most;
}

std::vector<physics::Placed> moved(std::vector<physics::Placed> pieces, const physics::Pose& by) {
    const physics::Mat3 turn = mat3Of(by.turn);
    for (physics::Placed& piece : pieces) piece = {piece.shape, by.position + turn * piece.position, turn * piece.turn};
    return pieces;
}

bool isRound(const std::vector<physics::Placed>& thing) {
    using Kind = physics::Shape::Kind;
    if (thing.size() != 1) return false;
    return thing[0].shape->kind == Kind::Ball || (thing[0].shape->kind == Kind::Cylinder && std::fabs(thing[0].turn.z.z) < 0.7);
}

bool isAlikeAllAround(const std::vector<physics::Placed>& thing) {
    using Kind = physics::Shape::Kind;
    if (thing.size() != 1) return true;
    const physics::Shape& shape = *thing[0].shape;
    if (shape.kind == Kind::Polytope || shape.isRoundBall()) return true;
    return shape.kind == Kind::Cylinder && shape.half.x == shape.half.y && std::fabs(thing[0].turn.z.z) > 0.99;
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

physics::Mat3 pointingDown(Vec3 across) { return {across, cross(kUp, across), kUp}; }

}

const char* wordsFor(Grab::Doing doing) {
    switch (doing) {
        case Grab::Doing::Nothing: return "nothing";
        case Grab::Doing::GoingThere: return "going there";
        case Grab::Doing::ComingDown: return "coming down";
        case Grab::Doing::Closing: return "closing";
        case Grab::Doing::Lifting: return "lifting";
        case Grab::Doing::Holding: return "holding";
        case Grab::Doing::TurningDown: return "turning down";
        case Grab::Doing::PuttingDown: return "putting down";
        case Grab::Doing::Opening: return "opening";
        case Grab::Doing::Leaving: return "leaving";
    }
}

Grab::Grab(const Arm& arm, const ArmPieces& pieces, SelfDepth selfDepth) : arm_(arm), pieces_(pieces), selfDepth_(std::move(selfDepth)) {
    const Sliders sliders;
    const std::vector<double> atLow = modelJointsFor(arm, sliders.low), atHigh = modelJointsFor(arm, sliders.high);
    for (int k = 0; k < kJointCount; ++k) {
        const int joint = arm.jointMaps[k].modelJoint;
        const auto [lower, upper] = std::minmax(atLow[joint], atHigh[joint]);
        if (k == kGripper) {
            jawLimits_ = {joint, lower, upper};
        } else {
            chain_.push_back({joint, lower, upper});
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

Grab::Pieces Grab::armPieces(const GrabScene& scene, const std::vector<Mat4>& links, bool onlyJaw) const {
    Pieces placed;
    const int jawLink = arm_.robot.joints[jaw_].child;
    for (size_t link = 0; link < links.size(); ++link) {
        if (scene.arm.bodyOfLink[link] == scene.arm.base || (onlyJaw && static_cast<int>(link) != jawLink)) continue;
        const physics::Pose at = physics::poseOf(links[link]);
        for (const physics::Piece& piece : pieces_.ofLink[link]) {
            const physics::Pose there = at * piece.pose;
            placed.push_back({piece.shape.get(), there.position, mat3Of(there.turn)});
        }
    }
    return placed;
}

bool Grab::isOfArm(const GrabScene& scene, int body) const {
    const std::vector<int>& bodies = scene.arm.bodyOfLink;
    return std::find(bodies.begin(), bodies.end(), body) != bodies.end();
}

Grab::Pieces Grab::piecesOf(const GrabScene& scene, bool ofThing) const {
    Pieces placed;
    for (int piece = 0; piece < scene.world.pieceCount(); ++piece) {
        const int body = scene.world.bodyOfPiece(piece);
        if (ofThing ? body == scene.thing : body != scene.thing && !isOfArm(scene, body)) placed.push_back(scene.world.placed(piece));
    }
    return placed;
}

bool Grab::isWithinLimits(const std::vector<double>& joints) const {
    const double kLeast = 1 * kRadiansPerDegree;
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

bool Grab::fitJaw(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, double& jaw) const {
    const double kEvery = 1.5 * kRadiansPerDegree;
    std::vector<double> open = joints;
    for (open[jaw_] = jawLimits_.lower; open[jaw_] < jawLimits_.upper; open[jaw_] += kEvery) {
        const double beside = kBesideThingMetres[1];
        if (gapBetween(armPieces(scene, linksAt(scene, open), true), thing, beside) < beside) continue;
        jaw = open[jaw_];
        return true;
    }
    return false;
}

std::vector<Grab::Reach> Grab::reachesFor(const GrabScene& scene, const std::vector<double>& joints, const Pieces& thing, bool& fitsBetween) const {
    const int kRounds = 30;
    const physics::Pose at = scene.world.pose(scene.thing);
    const double top = farthest(thing, kUp), bottom = -farthest(thing, kUp * -1);
    const double holdsAt = isRound(thing) ? (top + bottom) / 2 - kHoldsRoundBelowMiddleMetres : top - kHoldsBelowTopMetres;
    const double tips = std::max(holdsAt, bottom + kTipsOffTableMetres);
    std::vector<Reach> reaches;
    fitsBetween = false;
    for (const Vec3 across : directionsAcross(thing, mat3Of(at.turn))) {
        const Vec3 along = cross(kUp, across);
        const double right = farthest(thing, across), left = -farthest(thing, across * -1);
        const double middleAlong = (farthest(thing, along) - farthest(thing, along * -1)) / 2;
        const double wide = right - left;
        if (wide > kWidestMetres) continue;
        fitsBetween = true;
        for (const double beside : kBesideThingMetres) {
            Vec3 to = across * (left - beside - kStillFingerXInGripperMetres) + along * middleAlong;
            to.z = tips - kTipsZInGripperMetres;
            for (const std::vector<double>& there : posesFor(scene, to, across, joints)) {
                for (const double above : kAboveThingMetres) {
                    std::vector<double> over = there;
                    const Vec3 from = to + kUp * (top - tips + above);
                    if (!turnTo(scene, over, from, across, kRounds) || !isWithinLimits(over)) continue;
                    reaches.push_back({{{from, to, across}, 0, at.position, over}, there, secondsBetween(joints, over)});
                    break;
                }
            }
        }
    }
    return reaches;
}

std::string Grab::findGrasp(const GrabScene& scene, const std::vector<double>& joints, Grasp& found) const {
    const Pieces thing = piecesOf(scene, true), others = piecesOf(scene, false);
    bool fitsBetween = false;
    std::vector<Reach> reaches = reachesFor(scene, joints, thing, fitsBetween);
    if (!fitsBetween) return "is too wide: the gripper takes up to " + std::to_string(std::lround(kWidestMetres * 100)) + " cm.";
    if (reaches.empty()) return "is out of reach of a gripper that points down.";
    std::sort(reaches.begin(), reaches.end(), [](const Reach& a, const Reach& b) { return a.seconds < b.seconds; });
    for (Reach& reach : reaches) {
        Grasp& grasp = reach.grasp;
        if (!fitJaw(scene, reach.there, thing, grasp.jaw)) continue;
        if (!isLineFree(scene, grasp.down, grasp.jaw, grasp.above, {others, thing, kFreeBesideThingMetres})) continue;
        grasp.above[jaw_] = grasp.jaw;
        found = grasp;
        return "";
    }
    return "has no room beside it for the gripper.";
}

std::optional<std::vector<std::vector<double>>> Grab::wayTo(const GrabScene& scene, const std::vector<double>& from,
                                                            const std::vector<double>& to, const Free& free,
                                                            bool holdsThing) const {
    const double kEvery = 2.5 * kRadiansPerDegree, kNearer = 0.0003;
    const physics::Pose hand = gripperAt(scene, from);
    struct Room {
        double gap, selfDepth;
    };
    const auto roomAt = [&](const std::vector<double>& joints) {
        const std::vector<Mat4> links = linksAt(scene, joints);
        Pieces arm = armPieces(scene, links);
        double gap = 1;
        if (!holdsThing) gap = gapBetween(arm, free.thing, free.metres);
        if (holdsThing) {
            const Pieces along = moved(free.thing, physics::poseOf(links[arm_.gripperLink]) * inverseOf(hand));
            arm.insert(arm.end(), along.begin(), along.end());
        }
        return Room{std::min(gap, gapBetween(arm, free.others, free.metres)), selfDepth_(forwardKinematics(arm_.robot, joints))};
    };
    const Room atFirst = roomAt(from);
    const auto isWayFree = [&](const std::vector<std::vector<double>>& way) {
        std::vector<double> last = from;
        Room before = atFirst;
        for (const std::vector<double>& next : way) {
            double most = 0;
            for (size_t i = 0; i < next.size(); ++i) most = std::max(most, std::fabs(next[i] - last[i]));
            const int samples = std::max(1, static_cast<int>(std::ceil(most / kEvery)));
            for (int i = 1; i <= samples; ++i) {
                std::vector<double> joints = last;
                for (size_t k = 0; k < joints.size(); ++k) joints[k] += (next[k] - last[k]) * i / samples;
                const Room now = roomAt(joints);
                if (now.gap < free.metres && now.gap < before.gap - kNearer) return false;
                if (now.selfDepth > 0 && now.selfDepth > before.selfDepth + kNearer) return false;
                before = now;
            }
            last = next;
        }
        return true;
    };
    std::vector<std::vector<double>> way{to};
    if (isWayFree(way)) return way;
    for (const double shoulder : {-60, -30, 0}) {
        for (const double elbow : {30, 0, 60}) {
            const auto lifted = [&](std::vector<double> joints) {
                Pose pose;
                for (int k = 0; k < kJointCount; ++k) pose[k] = poseValueFor(arm_, k, joints);
                pose[1] = shoulder * kRadiansPerDegree;
                pose[2] = elbow * kRadiansPerDegree;
                pose[3] = 0;
                return modelJointsFor(arm_, pose);
            };
            way = {lifted(from), lifted(to), to};
            if (isWayFree(way)) return way;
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
    const Pieces thing = piecesOf(scene, true), others = piecesOf(scene, false);
    const auto way = wayTo(scene, joints, grasp.above, {others, thing, kFreeOnTheWayMetres}, false);
    if (!way) return "can't be reached: something is in the way.";
    grasp_ = grasp;
    add(Doing::GoingThere, *way);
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
}

std::string Grab::take(const GrabScene& scene, const std::vector<double>& joints) {
    const std::vector<double> now = whereArmHangs(scene, joints);
    beginFrom(now, joints);
    doing_ = Doing::Nothing;
    whatWentWrong_.clear();
    wasStopped_ = false;
    tries_ = 0;
    return planTake(scene, now);
}

std::optional<double> Grab::metresDownToTouch(const GrabScene& scene, const Held& held, Vec3 from, Vec3 across, std::vector<double> joints) const {
    const double kDeepestMetres = 0.7, kEveryMetres = 0.0025;
    const int kRounds = 12;
    for (double down = 0; down < kDeepestMetres; down += kEveryMetres) {
        if (!turnTo(scene, joints, from - kUp * down, across, kRounds) || !isWithinLimits(joints)) return std::nullopt;
        const Pieces thing = moved(held.thing, gripperAt(scene, joints) * inverseOf(held.hand));
        const bool thingTouches = gapBetween(thing, held.others, kEveryMetres) < kEveryMetres;
        if (thingTouches || gapBetween(armPieces(scene, linksAt(scene, joints)), held.others, kFreeBesideThingMetres) < kFreeBesideThingMetres) return down;
    }
    return std::nullopt;
}

void Grab::beginPuttingDown(const std::vector<double>& now, const std::vector<double>& told, std::vector<std::vector<double>> way, Vec3 from,
                            Vec3 across, double down) {
    const double kSlowMetres = 0.004, kPastTouchMetres = 0.006, kSlowMetresPerSecond = 0.015;
    const double jaw = told[jaw_];
    beginFrom(now, told);
    wasStopped_ = false;
    wanted_[jaw_] = jaw;
    const std::vector<double> over = way.back();
    for (std::vector<double>& pose : way) pose[jaw_] = jaw;
    add(Doing::TurningDown, way);
    const double fast = std::max(0.0, down - kSlowMetres);
    if (fast > 0) begin({Doing::PuttingDown, over, Line{from, from - kUp * fast, across}, jaw, secondsAlong(fast)});
    const Line slowly{from - kUp * fast, from - kUp * (down + kPastTouchMetres), across};
    begin({Doing::PuttingDown, over, slowly, jaw, length(slowly.to - slowly.from) / kSlowMetresPerSecond, true});
    grasp_.down = {from, slowly.to, across};
}

std::string Grab::letGo(const GrabScene& scene, const std::vector<double>& joints) {
    const double kHeightStepMetres = 0.02, kLeastLevelShare = 0.2;
    const int kHeights = 15, kTurns = 12;
    std::vector<double> now = whereArmHangs(scene, joints);
    now[jaw_] = jawAngle(scene);
    const Pieces thing = piecesOf(scene, true), others = piecesOf(scene, false);
    const physics::Pose hand = gripperAt(scene, now), thingAt = scene.world.pose(scene.thing);
    const Vec3 inHand = (inverseOf(hand) * thingAt).position, sideways = mat3Of(hand.turn).x;
    const double heading = std::hypot(sideways.x, sideways.y) > kLeastLevelShare ? std::atan2(sideways.y, sideways.x) : 0;
    for (int turn = 0; turn < kTurns; ++turn) {
        const double angle = heading + zeroThenOutwards(turn) * 2 * M_PI / kTurns;
        const Vec3 across{std::cos(angle), std::sin(angle), 0};
        for (int height = 0; height < kHeights; ++height) {
            const double higher = zeroThenOutwards(height) * kHeightStepMetres;
            const Vec3 from = thingAt.position + kUp * higher - pointingDown(across) * inHand;
            const std::vector<std::vector<double>> poses = posesFor(scene, from, across, now);
            if (poses.empty()) continue;
            std::vector<double> over = poses.front();
            over[jaw_] = now[jaw_];
            const std::optional<double> down = metresDownToTouch(scene, {thing, others, hand}, from, across, over);
            if (!down) continue;
            const auto way = wayTo(scene, now, over, {others, thing, kFreeBesideThingMetres}, true);
            if (!way) continue;
            beginPuttingDown(now, joints, *way, from, across, *down);
            return "";
        }
    }
    return "can't be put down here. Take it to where the gripper can point down.";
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
        if (!isOfArm(scene, other)) pressed.byOthersNewtons += point.normalNewtons;
    }
    return pressed;
}

bool Grab::isPressedByFingers(const GrabScene& scene) const {
    const Pressed pressed = pressedNow(scene);
    return pressed.byJawNewtons > kLeastNewtons && pressed.byHandNewtons > kLeastNewtons;
}

bool Grab::isOnSomething(const GrabScene& scene) const { return pressedNow(scene).byOthersNewtons > kLeastNewtons; }

bool Grab::isCarried(const GrabScene& scene) const {
    return isPressedByFingers(scene) && pressedNow(scene).byOthersNewtons <= 0;
}

void Grab::learnSag(const GrabScene& scene, const std::vector<double>& before) {
    const double kSeconds = 0.15, kSlowRadiansPerSecond = 4 * kRadiansPerDegree;
    if (doing_ == Doing::Closing || doing_ == Doing::Opening) return;
    for (const IkJoint& joint : chain_) {
        const int k = joint.jointIndex;
        const double speed = (wanted_[k] - before[k]) / kStep / kSlowRadiansPerSecond;
        const double behind = before[k] - angleOf(scene, k);
        sag_[k] = std::clamp(sag_[k] + behind * kStep / kSeconds / (1 + speed * speed), -kMostSagRadians, kMostSagRadians);
    }
}

bool Grab::isWhereItShould(const GrabScene& scene) const {
    const double kNear = 0.3 * kRadiansPerDegree;
    return std::all_of(chain_.begin(), chain_.end(), [&](const IkJoint& joint) {
        return std::fabs(wanted_[joint.jointIndex] - angleOf(scene, joint.jointIndex)) < kNear;
    });
}

void Grab::stop(const GrabScene& scene) {
    if (!isMoving()) return;
    legs_.clear();
    wasStopped_ = true;
    whatWentWrong_.clear();
    doing_ = isCarried(scene) ? Doing::Holding : Doing::Nothing;
    heldAt_ = thingSeenFromGripper(scene);
    otherwiseSeconds_ = 0;
}

Vec3 Grab::thingSeenFromGripper(const GrabScene& scene) const {
    const physics::Pose gripper = scene.world.pose(scene.arm.bodyOfLink[arm_.gripperLink]);
    return (physics::inverseOf(gripper) * scene.world.pose(scene.thing)).position;
}

void Grab::noticeWhetherItIsHeld(const GrabScene& scene) {
    const bool isPutDown = doing_ == Doing::TurningDown || doing_ == Doing::PuttingDown;
    const bool shouldBeHeld = doing_ == Doing::Holding || isPutDown;
    if (!shouldBeHeld && !(wasStopped_ && legs_.empty())) return;
    const bool isAsSaid = shouldBeHeld ? isPressedByFingers(scene) : !isCarried(scene);
    otherwiseSeconds_ = isAsSaid ? 0 : otherwiseSeconds_ + kStep;
    if (shouldBeHeld && isAsSaid) heldAt_ = thingSeenFromGripper(scene);
    const bool hasSlippedAway = shouldBeHeld && !isAsSaid && length(thingSeenFromGripper(scene) - heldAt_) > kSlippedAwayMetres;
    if (!hasSlippedAway && otherwiseSeconds_ <= kSureAfterSeconds) return;
    otherwiseSeconds_ = 0;
    legs_.clear();
    doing_ = shouldBeHeld ? Doing::Nothing : Doing::Holding;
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
    learnSag(scene, before);
    lead_ = wanted_;
    for (const IkJoint& joint : chain_) lead_[joint.jointIndex] = std::clamp(wanted_[joint.jointIndex] + sag_[joint.jointIndex], joint.lower, joint.upper);

    if (leg.endsAtTouch && isOnSomething(scene)) return legIsDone(scene);
    if (legSeconds_ < leg.seconds) return;
    waited_ += kStep;
    const double kJawStill = 1 * kRadiansPerDegree, kJawWaits = 0.15;
    const bool isJawAtWork = leg.doing == Doing::Closing || leg.doing == Doing::Opening;
    const bool isDone = isJawAtWork ? waited_ > kJawWaits && std::fabs(scene.world.turningSpeed(scene.arm.hingeOfJoint[jaw_])) < kJawStill
                                    : isWhereItShould(scene);
    if (isDone || waited_ > kLongestWaitSeconds) legIsDone(scene);
}

void Grab::tryAgainOrGiveUp(const GrabScene& scene, const std::string& why) {
    ++tries_;
    whatWentWrong_ = why;
    begin({Doing::Opening, wanted_, std::nullopt, std::max(grasp_.jaw, jawAngle(scene)), 0.6});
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
        case Doing::ComingDown:
            begin({Doing::Closing, wanted_, std::nullopt, jawLimits_.lower, (jawNow - jawLimits_.lower) / kRadiansPerDegree / kJawDegreesPerSecond});
            return;
        case Doing::Closing:
            if (!isPressedByFingers(scene)) return tryAgainOrGiveUp(scene, "was not caught by both fingers.");
            thingWasAt_ = scene.world.pose(scene.thing).position.z;
            begin({Doing::Lifting, wanted_, lineFromHere(kUp * kTestLiftMetres), jawNow, secondsAlong(kTestLiftMetres)});
            return;
        case Doing::Lifting: {
            const bool isUp = scene.world.pose(scene.thing).position.z > thingWasAt_ + kTestLiftMetres / 2;
            if (!isUp || !isPressedByFingers(scene)) return tryAgainOrGiveUp(scene, "slipped out of the gripper.");
            doing_ = Doing::Holding;
            whatWentWrong_.clear();
            otherwiseSeconds_ = 0;
            heldAt_ = thingSeenFromGripper(scene);
            return;
        }
        case Doing::TurningDown:
        case Doing::PuttingDown:
            wanted_[jaw_] = jawAngle(scene);
            began_[jaw_] = wanted_[jaw_];
            begin({Doing::Opening, wanted_, std::nullopt, jawAngle(scene) + 9 * kRadiansPerDegree, 0.5});
            return;
        case Doing::Opening: {
            const double kAside = 0.004;
            const double up = farthest(piecesOf(scene, true), kUp) - (gripperAt(scene, wanted_).position.z + kTipsZInGripperMetres) + kAboveThingMetres[0];
            Line aside = lineFromHere(grasp_.down.across * -kAside);
            begin({Doing::Leaving, wanted_, aside, jawNow, secondsAlong(kAside)});
            begin({Doing::Leaving, wanted_, Line{aside.to, aside.to + kUp * std::max(0.02, up), aside.across}, jawNow, secondsAlong(up)});
            return;
        }
        case Doing::Leaving:
            doing_ = Doing::Nothing;
            if (!triesAgain()) return;
            if (const std::string why = planTake(scene, wanted_); !why.empty()) whatWentWrong_ = why;
            return;
        case Doing::Nothing:
        case Doing::Holding:
            return;
    }
}
