#include "grab_tests.h"

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <random>
#include <set>
#include <thread>

#include "app/arm_session.h"
#include "app/place_chooser.h"
#include "app/scene_physics.h"
#include "ik.h"
#include "kinematics.h"
#include "scene_with_arm.h"
#include "simulated_arm.h"
#include "solids/placement.h"

namespace {
const double kPictureSeconds = 1.0 / 60;
const int kArmId = 1, kThingId = 20;
const int kLift = 1, kElbow = 2, kFlex = 3;

const SceneWithArm& startScene() {
    static const SceneWithArm scene(true);
    return scene;
}

struct Trial {
    Part thing;
    bool isPossible = true;
    std::string what;
};

struct Outcome {
    std::string said;
    bool isHeld = false;
    double liftedMetres = 0;
    double seconds = 0;
    double armMovedDegrees = 0;
};

Vec3 shoulderInRoom() {
    const Arm& arm = startScene().arm;
    const std::vector<Mat4> links = forwardKinematics(arm.robot, modelJointsFor(arm, kFoldedPose));
    const Mat4 at = worldFromPart(*startScene().layout.arm(), startScene().layout.floorZ) *
                    links[arm.robot.joints[arm.jointMaps[0].modelJoint].child];
    return {at.at(0, 3), at.at(1, 3), at.at(2, 3)};
}

struct Reach {
    double nearestMetres = 1, farthestMetres = 0;
};

bool isWithinSliders(const Pose& pose) {
    const double kMarginRadians = 0.02;
    const Arm& arm = startScene().arm;
    for (int k = kLift; k <= kFlex; ++k) {
        if (!(pose[k] > arm.lowestTold[k] + kMarginRadians && pose[k] < arm.highestTold[k] - kMarginRadians)) return false;
    }
    return true;
}

Reach reachPointingDown(double tipsAboveTable) {
    const Arm& arm = startScene().arm;
    const Part& armPart = *startScene().layout.arm();
    const double floorZ = startScene().layout.floorZ;
    const Mat4 base = worldFromPart(armPart, floorZ);
    const Vec3 shoulder = shoulderInRoom();
    const double kEveryDegrees = 1, kGripperToTipsMetres = 0.1055, kToleranceMetres = 0.003;
    Reach reach;
    for (double lift = -100; lift <= 100; lift += kEveryDegrees) {
        for (double elbow = -96; elbow <= 96; elbow += kEveryDegrees) {
            Pose pose{};
            pose[kLift] = lift * kRadiansPerDegree;
            pose[kElbow] = elbow * kRadiansPerDegree;
            std::vector<double> joints = modelJointsFor(arm, pose);
            const double lowerArmLeans =
                joints[arm.jointMaps[kLift].modelJoint] + joints[arm.jointMaps[kElbow].modelJoint];
            joints[arm.jointMaps[kFlex].modelJoint] = M_PI / 2 - lowerArmLeans;
            pose[kFlex] = poseValueFor(arm, kFlex, joints);
            if (!isWithinSliders(pose)) continue;
            const Mat4 gripper = base * forwardKinematics(arm.robot, joints)[arm.gripperLink];
            const double tipsTooHigh =
                gripper.at(2, 3) - kGripperToTipsMetres - tipsAboveTable - armPart.upMetres - floorZ;
            if (std::fabs(tipsTooHigh) > kToleranceMetres) continue;
            const double away = std::hypot(gripper.at(0, 3) - shoulder.x, gripper.at(1, 3) - shoulder.y);
            reach.nearestMetres = std::min(reach.nearestMetres, away);
            reach.farthestMetres = std::max(reach.farthestMetres, away);
        }
    }
    return reach;
}

const Reach& reachOver(double heightMetres) {
    static const std::vector<Reach> byCentimetre = [] {
        std::vector<Reach> all;
        for (int centimetres = 0; centimetres <= 7; ++centimetres) {
            all.push_back(reachPointingDown(centimetres / 100.0 + 0.01));
        }
        return all;
    }();
    return byCentimetre[static_cast<size_t>(std::ceil(heightMetres * 100 - 1e-9))];
}

double between(std::mt19937& random, double low, double high) {
    const double kRandomValues = 4294967296.0;
    return low + (high - low) * (random() / kRandomValues);
}

bool touchesTheFoldedArm(const Part& thing) {
    const double kFreeMetres = 0.002;
    static thread_local Placement placement;
    placement.setArmJoints(modelJointsFor(startScene().arm, kFoldedPose));
    SceneLayout both = startScene().layout;
    both.parts = {*startScene().layout.arm(), thing};
    Part& nearly = both.parts.back();
    nearly.sizeMetres = nearly.sizeMetres + Vec3{1, 1, 1} * (2 * kFreeMetres);
    nearly.upMetres = std::max(0.0, nearly.upMetres - kFreeMetres);
    return !placement.insideEachOther(both).empty();
}

Part randomThing(std::mt19937& random) {
    Part thing;
    thing.id = kThingId;
    const PartShape shapes[] = {PartShape::Box, PartShape::Ball, PartShape::Cylinder, PartShape::Cup, PartShape::Bin};
    const char* const names[] = {"Block", "Ball", "Cylinder", "Cup", "Bin"};
    const int which = random() % 5;
    thing.shape = shapes[which];
    thing.name = names[which];
    const double side = between(random, 0.02, 0.05);
    thing.sizeMetres = {side, side, side};
    if (thing.shape != PartShape::Ball) {
        thing.sizeMetres = {between(random, 0.02, 0.05), between(random, 0.02, 0.05), between(random, 0.02, 0.05)};
        if (thing.shape == PartShape::Cylinder) thing.sizeMetres.y = thing.sizeMetres.x;
    }
    if (thing.shape == PartShape::Cup) thing.sizeMetres = {between(random, 0.02, 0.1), 0, between(random, 0.02, 0.06)};
    if (thing.shape == PartShape::Cup) thing.sizeMetres.y = thing.sizeMetres.x;
    if (thing.shape == PartShape::Bin) thing.sizeMetres = {between(random, 0.05, 0.16), between(random, 0.05, 0.16), between(random, 0.03, 0.06)};
    giveUsualMaterial(thing);
    thing.upMetres = startScene().layout.arm()->upMetres;
    const bool liesOnItsSide = which < 3 && thing.shape != PartShape::Ball && random() % 3 == 0;
    if (liesOnItsSide) thing.turnDegrees = {90, 0, 0};
    thing.turnDegrees.z = between(random, -180, 180);
    return thing;
}

std::string millimetres(double metres) { return number(std::round(1000 * metres)); }

std::string putInReach(Part& thing, std::mt19937& random) {
    const double high = thing.turnDegrees.x == 0 ? thing.sizeMetres.z : thing.sizeMetres.y;
    const Reach& reach = reachOver(high);
    const Vec3 shoulder = shoulderInRoom();
    double away = 0, aside = 0;
    do {
        away = std::sqrt(
            between(random, reach.nearestMetres * reach.nearestMetres, reach.farthestMetres * reach.farthestMetres));
        aside = between(random, -100, 100) * kRadiansPerDegree;
        thing.xMetres = shoulder.x + away * std::cos(aside);
        thing.yMetres = shoulder.y + away * std::sin(aside);
    } while (touchesTheFoldedArm(thing));
    return thing.name + " " + millimetres(thing.sizeMetres.x) + " x " + millimetres(thing.sizeMetres.y) + " x " +
                 millimetres(thing.sizeMetres.z) + " mm, " + millimetres(away) + " mm away at " +
                 number(std::round(aside / kRadiansPerDegree)) + " deg, turned " +
                 number(std::round(thing.turnDegrees.x)) + ", " + number(std::round(thing.turnDegrees.z));
}

Trial possibleTrial(unsigned seed) {
    std::mt19937 random(seed);
    Trial trial;
    trial.thing = randomThing(random);
    trial.what = putInReach(trial.thing, random);
    return trial;
}

Trial impossibleTrial(unsigned seed) {
    Trial trial = possibleTrial(seed + 100000);
    std::mt19937 random(seed + 200000);
    Part& thing = trial.thing;
    trial.isPossible = false;
    if (random() % 2) {
        if (thing.shape == PartShape::Cup || thing.shape == PartShape::Bin) thing.shape = PartShape::Box;
        const double side = between(random, 0.075, 0.12);
        thing.sizeMetres = {side, thing.shape == PartShape::Box ? between(random, 0.075, 0.12) : side, side};
        while (touchesTheFoldedArm(thing)) thing.xMetres += 0.01;
        trial.what = "too wide, " + trial.what;
    } else {
        const Vec3 shoulder = shoulderInRoom();
        const double away = between(random, reachPointingDown(0.01).farthestMetres + 0.03, 0.55);
        const double aside = std::atan2(thing.yMetres - shoulder.y, thing.xMetres - shoulder.x);
        thing.xMetres = shoulder.x + away * std::cos(aside);
        thing.yMetres = shoulder.y + away * std::sin(aside);
        trial.what = "too far, " + millimetres(away) + " mm, " + trial.what;
    }
    return trial;
}

SceneLayout sceneWith(const Part& thing, const std::vector<Part>& more = {}) {
    SceneLayout layout = startScene().layout;
    for (Part& part : layout.parts) {
        if (part.shape == PartShape::Table) {
            part.sizeMetres.x = 1.2;
            part.xMetres = 0.25;
        }
    }
    layout.parts.push_back(thing);
    layout.parts.insert(layout.parts.end(), more.begin(), more.end());
    return layout;
}

double degreesApart(const std::vector<double>& a, const std::vector<double>& b) {
    double most = 0;
    for (size_t i = 0; i < a.size(); ++i) most = std::max(most, std::fabs(a[i] - b[i]) / kRadiansPerDegree);
    return most;
}

void liftAsWithTheBall(ScenePhysics& physics, const ArmCollision& collision, double metres, double seconds) {
    const Arm& arm = startScene().arm;
    std::vector<double> joints = *physics.jobs.jointsOf(kArmId);
    SimulatedArm moved;
    for (int k = 0; k < kJointCount; ++k) moved.pose[k] = poseValueFor(arm, k, joints);
    const std::vector<double> atLow = modelJointsFor(arm, arm.lowestTold), atHigh = modelJointsFor(arm, arm.highestTold);
    std::vector<IkJoint> chain;
    for (int k = 0; k < kIkJointCount; ++k) {
        const int joint = arm.jointMaps[k].modelJoint;
        chain.push_back({joint, std::min(atLow[joint], atHigh[joint]), std::max(atLow[joint], atHigh[joint])});
    }
    const int kIkSteps = 200;
    const auto depth = [&](const std::vector<double>& at) { return collision.penetrationWithMarginMetres(at); };
    const Vec3 tip = tipPosition(arm, forwardKinematics(arm.robot, joints));
    std::vector<double> goalJoints = joints;
    solveIk(arm.robot, goalJoints, chain, arm.tipLink, tip + Vec3{0, 0, metres}, kIkSteps, depth);
    Pose goal = moved.pose;
    for (int k = 0; k < kIkJointCount; ++k) goal[k] = poseValueFor(arm, k, goalJoints);
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) {
        stepToward(moved, goal, kPictureSeconds, [&](const Pose& pose) { return depth(modelJointsFor(arm, pose)); });
        physics.jobs.lead(kArmId, modelJointsFor(arm, moved.pose));
        physics.letTimePass(kPictureSeconds);
    }
}

void letTimePass(ScenePhysics& physics, double seconds) {
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) {
        physics.letTimePass(kPictureSeconds);
    }
}

double heightOfThing(const ScenePhysics& physics) { return physics.moved().at(kThingId).at(2, 3); }

Outcome run(const Trial& trial) {
    const double kLongestSeconds = 40, kLiftMetres = 0.115;
    const SceneWithArm& scene = startScene();
    const SceneLayout layout = sceneWith(trial.thing);
    const ArmCollision collision(scene.arm, scene.meshes, layout);
    const std::vector<double> folded = modelJointsFor(scene.arm, kFoldedPose);
    ArmCollision withoutOwnContacts = collision;
    withoutOwnContacts.ignoreContactsAlreadyIn(forwardKinematics(scene.arm.robot, folded));
    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(layout);
    letTimePass(physics, 0.5);
    const std::vector<double> before = *physics.armJoints();
    const double heightBefore = heightOfThing(physics);
    const auto selfDepth = [&](const std::vector<Mat4>& links) {
        return withoutOwnContacts.selfPenetrationWithMarginMetres(links);
    };
    Outcome outcome;
    outcome.said = physics.grab(*layout.arm(), kThingId, scene.arm, selfDepth);
    const double began = physics.seconds();
    const auto isGrabbing = [&] { return physics.grabbingOf(kArmId) && physics.grabbingOf(kArmId)->grab.isMoving(); };
    while (isGrabbing() && physics.seconds() < began + kLongestSeconds) physics.letTimePass(kPictureSeconds);
    outcome.seconds = physics.seconds() - began;
    const Grabbing* const grabbing = physics.grabbingOf(kArmId);
    if (grabbing && outcome.said.empty()) outcome.said = grabbing->grab.whatWentWrong();
    const bool isHeld = grabbing && grabbing->grab.doing() == Grab::Doing::Holding;
    if (isHeld) {
        liftAsWithTheBall(physics, withoutOwnContacts, heightBefore + kLiftMetres - heightOfThing(physics), 3);
        letTimePass(physics, 3);
        outcome.isHeld = physics.grabbingOf(kArmId)->grab.doing() == Grab::Doing::Holding;
    } else if (!trial.isPossible) {
        letTimePass(physics, 1);
    }
    outcome.liftedMetres = heightOfThing(physics) - heightBefore;
    outcome.armMovedDegrees = degreesApart(before, *physics.armJoints());
    return outcome;
}

double lowestPointAboveTable(const Part& thing, const Mat4& at) {
    const Vec3 half = thing.sizeMetres * 0.5;
    const auto up = [&](int axis) { return std::fabs(at.at(2, axis)); };
    const double table = startScene().layout.floorZ + startScene().layout.arm()->upMetres;
    double below = up(0) * half.x + up(1) * half.y + up(2) * half.z;
    if (thing.shape == PartShape::Ball) below = half.x;
    if (thing.shape == PartShape::Cylinder || thing.shape == PartShape::Cup) below = std::hypot(up(0), up(1)) * half.x + up(2) * half.z;
    return at.at(2, 3) - below - table;
}

bool liesOnTheTable(const Part& thing, const Mat4& at) {
    const double kTouchesMetres = 0.0002, kFlat = std::sin(3 * kRadiansPerDegree);
    if (lowestPointAboveTable(thing, at) > kTouchesMetres) return false;
    const auto isLevel = [&](int axis) { return std::fabs(at.at(2, axis)) < kFlat; };
    const bool standsOnAFace = (isLevel(0) && isLevel(1)) || (isLevel(1) && isLevel(2)) || (isLevel(0) && isLevel(2));
    const bool isOnItsRoundSide = (thing.shape == PartShape::Cylinder || thing.shape == PartShape::Cup) && isLevel(2);
    return thing.shape == PartShape::Ball || standsOnAFace || isOnItsRoundSide;
}

struct Stopped {
    std::string during;
    bool isRefused = false;
    bool saysItHolds = false, liesOnTheTable = false;
    double metresAboveTable = 0;
    std::string wrongOnTheWay;
};

Stopped runAndStop(const Trial& trial, double afterSeconds) {
    const SceneWithArm& scene = startScene();
    const SceneLayout layout = sceneWith(trial.thing);
    const std::vector<double> folded = modelJointsFor(scene.arm, kFoldedPose);
    ArmCollision collision(scene.arm, scene.meshes, layout);
    collision.ignoreContactsAlreadyIn(forwardKinematics(scene.arm.robot, folded));
    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(layout);
    letTimePass(physics, 0.5);
    Stopped stopped;
    const auto selfDepth = [&](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); };
    if (!physics.grab(*layout.arm(), kThingId, scene.arm, selfDepth).empty()) {
        stopped.isRefused = true;
        return stopped;
    }
    const auto doing = [&] { return physics.grabbingOf(kArmId)->grab.doing(); };
    const auto aboveTable = [&] { return lowestPointAboveTable(trial.thing, physics.moved().at(kThingId)); };
    const double kSurelyUpMetres = 0.001, kSettlesSeconds = 0.6;
    const double until = physics.seconds() + afterSeconds;
    while (physics.seconds() < until) {
        physics.letTimePass(kPictureSeconds);
        if (doing() == Grab::Doing::Holding && aboveTable() < kSurelyUpMetres) stopped.wrongOnTheWay = "said on its way that it holds";
        if (doing() == Grab::Doing::Holding && !physics.grabbingOf(kArmId)->grab.isMoving()) physics.letGo(kArmId);
    }
    stopped.during = wordsFor(doing());
    physics.stopGrabbing(kArmId);
    letTimePass(physics, kSettlesSeconds);
    stopped.saysItHolds = doing() == Grab::Doing::Holding;
    stopped.metresAboveTable = aboveTable();
    stopped.liesOnTheTable = liesOnTheTable(trial.thing, physics.moved().at(kThingId));
    return stopped;
}

struct Count {
    int right = 0, of = 0;
};

template <typename Result, typename Work>
std::vector<Result> inThreads(size_t count, Work&& work) {
    std::vector<Result> results(count);
    std::atomic<size_t> next{0};
    std::vector<std::thread> threads;
    const int kThreads = 6;
    for (int i = 0; i < kThreads; ++i) {
        threads.emplace_back([&] {
            for (size_t k = next++; k < count; k = next++) results[k] = work(k);
        });
    }
    for (std::thread& thread : threads) thread.join();
    return results;
}

bool isAsItShouldBe(const Trial& trial, const Outcome& outcome) {
    if (trial.isPossible) return outcome.isHeld && outcome.liftedMetres > 0.1;
    return !outcome.said.empty() && outcome.seconds == 0 && outcome.armMovedDegrees < 0.1;
}

std::pair<Count, Count> runAll(int things, int impossible, unsigned seed) {
    std::vector<Trial> trials;
    for (int i = 0; i < things; ++i) trials.push_back(possibleTrial(seed * 1000 + i));
    for (int i = 0; i < impossible; ++i) trials.push_back(impossibleTrial(seed * 1000 + i));
    const std::vector<Outcome> outcomes = inThreads<Outcome>(trials.size(), [&](size_t k) { return run(trials[k]); });
    Count held, refused;
    for (size_t i = 0; i < trials.size(); ++i) {
        const Trial& trial = trials[i];
        const Outcome& outcome = outcomes[i];
        const bool isRight = isAsItShouldBe(trial, outcome);
        Count& count = trial.isPossible ? held : refused;
        ++count.of;
        count.right += isRight;
        if (isRight) continue;
        std::printf("NOT  %s | %s: held %d, lifted %.0f mm, %.1f s, arm moved %.1f deg. %s\n",
                    number(static_cast<double>(i)).c_str(), trial.what.c_str(), outcome.isHeld,
                    1000 * outcome.liftedMetres, outcome.seconds, outcome.armMovedDegrees, outcome.said.c_str());
    }
    return {held, refused};
}

const double kMostMotorShare = 0.6;

struct Carried {
    std::string said, what;
    bool isRefused = false, isKept = false, isPutDown = false;
    double turnedDegrees = 0, hardestMotor = 0;
    std::vector<Vec3> movedInThing;
};

double degreesFromUpright(const Mat4& at) { return std::acos(std::clamp(at.at(2, 2), -1.0, 1.0)) / kRadiansPerDegree; }

Vec3 placeOf(const Mat4& at) { return {at.at(0, 3), at.at(1, 3), at.at(2, 3)}; }

void turnBy(ScenePhysics& physics, double radians, double seconds) {
    const Arm& arm = startScene().arm;
    const std::vector<double> from = *physics.jobs.jointsOf(kArmId);
    const int pan = arm.jointMaps[0].modelJoint;
    const long pictures = std::lround(seconds / kPictureSeconds);
    for (long picture = 1; picture <= pictures; ++picture) {
        const double share = static_cast<double>(picture) / pictures;
        std::vector<double> joints = from;
        joints[pan] += radians * share * share * (3 - 2 * share);
        physics.jobs.lead(kArmId, joints);
        physics.letTimePass(kPictureSeconds);
    }
}

void turnAQuarter(ScenePhysics& physics) {
    const int pan = startScene().arm.jointMaps[0].modelJoint;
    turnBy(physics, (physics.jobs.jointsOf(kArmId)->at(pan) > 0 ? -1 : 1) * M_PI / 2, 2.5);
}

double hardestMotorOfArm(const ScenePhysics& physics, const Arm& arm) {
    const std::vector<double> loads = physics.motorLoadsOf(kArmId);
    double most = 0;
    for (int k = 0; k < kGripper; ++k) most = std::max(most, loads[arm.jointMaps[k].modelJoint]);
    return most;
}

double lowestPointOf(const Part& thing, const Mat4& at) {
    const Vec3 half = thing.sizeMetres * 0.5;
    const Vec3 down{half.x * at.at(2, 0), half.y * at.at(2, 1), half.z * at.at(2, 2)};
    if (thing.shape == PartShape::Ball) return at.at(2, 3) - length(down);
    const bool isRound = thing.shape == PartShape::Cup || thing.shape == PartShape::Cylinder;
    const double aside = isRound ? std::hypot(down.x, down.y) : std::fabs(down.x) + std::fabs(down.y);
    return at.at(2, 3) - aside - std::fabs(down.z);
}

Carried liftCarryAndPutDown(const Part& thing, const std::vector<Part>& inIt = {}) {
    const double kLiftMetres = 0.1, kLeastLiftMetres = 0.085, kLongestSeconds = 40, kMostLeanDegrees = 5, kSameHeightMetres = 0.002, kMostOffTheQuarterDegrees = 15, kMostDroppedMetres = 0.002;
    const SceneWithArm& scene = startScene();
    const SceneLayout layout = sceneWith(thing, inIt);
    const std::vector<double> folded = modelJointsFor(scene.arm, kFoldedPose);
    ArmCollision collision(scene.arm, scene.meshes, layout);
    collision.ignoreContactsAlreadyIn(forwardKinematics(scene.arm.robot, folded));
    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(layout);
    letTimePass(physics, 1);
    const Mat4 before = physics.moved().at(kThingId);
    const auto isHolding = [&] { return physics.grabbingOf(kArmId)->grab.doing() == Grab::Doing::Holding; };
    const auto waitForTheArm = [&] {
        const double until = physics.seconds() + kLongestSeconds;
        while (physics.grabbingOf(kArmId)->grab.isMoving() && physics.seconds() < until) physics.letTimePass(kPictureSeconds);
    };
    Carried carried;
    carried.said = physics.grab(*layout.arm(), kThingId, scene.arm, [&](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); });
    carried.isRefused = !carried.said.empty();
    if (carried.isRefused) return carried;
    const auto endedWhile = [&](const std::string& doing) {
        carried.said = doing + ": " + physics.grabbingOf(kArmId)->grab.whatWentWrong();
        return carried;
    };
    waitForTheArm();
    if (!isHolding()) return endedWhile("grabbing");
    letTimePass(physics, 1);
    carried.hardestMotor = hardestMotorOfArm(physics, scene.arm);
    liftAsWithTheBall(physics, collision, before.at(2, 3) + kLiftMetres - heightOfThing(physics), 3);
    letTimePass(physics, 2);
    if (!isHolding() || heightOfThing(physics) < before.at(2, 3) + kLeastLiftMetres) return endedWhile("lifting");
    turnAQuarter(physics);
    letTimePass(physics, 1);
    if (!isHolding()) return endedWhile("carrying");
    carried.said = physics.letGo(kArmId);
    carried.isKept = !carried.said.empty();
    if (carried.isKept) return carried;
    while (physics.grabbingOf(kArmId)->grab.doing() < Grab::Doing::Opening && physics.grabbingOf(kArmId)->grab.isMoving()) physics.letTimePass(kPictureSeconds);
    const double droppedMetres = lowestPointOf(thing, physics.moved().at(kThingId)) - lowestPointOf(thing, before);
    waitForTheArm();
    letTimePass(physics, 1);
    const Mat4 after = physics.moved().at(kThingId);
    const Vec3 shoulder = shoulderInRoom(), from = placeOf(before) - shoulder, to = placeOf(after) - shoulder;
    carried.turnedDegrees = std::fabs(std::remainder(std::atan2(to.y, to.x) - std::atan2(from.y, from.x), 2 * M_PI)) / kRadiansPerDegree;
    if (std::fabs(carried.turnedDegrees - 90) > kMostOffTheQuarterDegrees) return endedWhile("turned " + std::to_string(carried.turnedDegrees));
    if (droppedMetres > kMostDroppedMetres) return endedWhile("let go " + std::to_string(droppedMetres) + " m above the table");
    carried.isPutDown = degreesFromUpright(after) < kMostLeanDegrees && std::fabs(after.at(2, 3) - before.at(2, 3)) < kSameHeightMetres &&
                        !physics.grabbingOf(kArmId)->grab.isMoving() && !isHolding();
    for (const Part& part : inIt) carried.movedInThing.push_back(transformPoint(inverse(after), placeOf(physics.moved().at(part.id))));
    return carried.isPutDown ? carried : endedWhile("putting down");
}

bool isHeldWhenStoppedInTheAir(const Part& thing, const std::vector<Part>& inIt) {
    const double kInTheAirMetres = 0.025, kLongestSeconds = 20;
    const SceneWithArm& scene = startScene();
    const SceneLayout layout = sceneWith(thing, inIt);
    const std::vector<double> folded = modelJointsFor(scene.arm, kFoldedPose);
    ArmCollision collision(scene.arm, scene.meshes, layout);
    collision.ignoreContactsAlreadyIn(forwardKinematics(scene.arm.robot, folded));
    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(layout);
    letTimePass(physics, 1);
    const double lay = heightOfThing(physics), until = physics.seconds() + kLongestSeconds;
    const std::string why = physics.grab(*layout.arm(), kThingId, scene.arm, [&](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); });
    CHECK_MSG(why.empty(), why);
    if (!why.empty()) return false;
    while (heightOfThing(physics) < lay + kInTheAirMetres && physics.seconds() < until) physics.letTimePass(kPictureSeconds);
    CHECK(physics.grabbingOf(kArmId)->grab.isMoving());
    physics.stopGrabbing(kArmId);
    letTimePass(physics, 1);
    CHECK_MSG(heightOfThing(physics) > lay + kInTheAirMetres / 2, std::to_string(heightOfThing(physics) - lay));
    return physics.grabbingOf(kArmId)->grab.doing() == Grab::Doing::Holding;
}

Part usualThing(PartShape shape, Vec3 size) {
    Part thing;
    thing.id = kThingId;
    thing.shape = shape;
    thing.sizeMetres = size;
    thing.name = shape == PartShape::Cup ? "Cup" : shape == PartShape::Bin ? "Bin" : "Block";
    giveUsualMaterial(thing);
    thing.upMetres = startScene().layout.arm()->upMetres;
    return thing;
}

struct HeldByTheArm {
    explicit HeldByTheArm(const Part& thing, const std::vector<Part>& more = {}) : HeldByTheArm(sceneWith(thing, more)) {}
    explicit HeldByTheArm(const SceneLayout& scenery) : layout(scenery), collision(startScene().arm, startScene().meshes, layout) {
        const SceneWithArm& scene = startScene();
        const std::vector<double> folded = modelJointsFor(scene.arm, kFoldedPose);
        collision.ignoreContactsAlreadyIn(forwardKinematics(scene.arm.robot, folded));
        physics.leadArm({folded, false});
        physics.play(layout);
        letTimePass(physics, 1);
        const Mat4 stood = thingAt();
        said = physics.grab(*layout.arm(), kThingId, scene.arm, [this](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); });
        if (said.empty()) waitForTheArm([&] {
            if (grab().doing() != Grab::Doing::ComingClose && grab().doing() != Grab::Doing::Closing) return;
            const Vec3 slid = placeOf(thingAt()) - placeOf(stood);
            mostSlidMetres = std::max(mostSlidMetres, std::hypot(slid.x, slid.y));
            mostLeanDegrees = std::max(mostLeanDegrees, degreesFromUpright(thingAt()));
        });
        if (said.empty()) said = grab().whatWentWrong();
        isHeld = said.empty() && grab().doing() == Grab::Doing::Holding;
        letTimePass(physics, 0.5);
    }

    const Grab& grab() const { return physics.grabbingOf(kArmId)->grab; }
    Mat4 thingAt() const { return physics.moved().at(kThingId); }

    template <typename AfterEachStep>
    void waitForTheArm(AfterEachStep afterEachStep) {
        const double until = physics.seconds() + 60;
        while (grab().isMoving() && physics.seconds() < until) {
            physics.letTimePass(physics::World::kStepSeconds);
            noteGoals();
            if (!hasSlipped && grab().whatWentWrong() == "slipped out of the gripper.") {
                hasSlipped = true;
                mostJawAheadDegrees = 0;
            }
            afterEachStep();
        }
    }

    double jawAheadDegrees() const {
        const int jaw = startScene().arm.jointMaps[kGripper].modelJoint;
        return ((*physics.armJoints())[jaw] - (*physics.jobs.jointsOf(kArmId))[jaw]) / kRadiansPerDegree;
    }

    void noteGoals() {
        const Grab::Doing doing = grab().doing();
        const bool isOpen = doing == Grab::Doing::GoingThere || doing == Grab::Doing::ComingDown || doing == Grab::Doing::Opening || doing == Grab::Doing::Leaving;
        if (!isOpen && doing != Grab::Doing::Nothing) mostJawAheadDegrees = std::max(mostJawAheadDegrees, jawAheadDegrees());
        std::vector<double> goals = *physics.jobs.jointsOf(kArmId);
        told.push_back(goals);
        goals[startScene().arm.jointMaps[kGripper].modelJoint] = 0;
        if (!goalsBefore.empty()) mostGoalStepDegrees = std::max(mostGoalStepDegrees, degreesApart(goalsBefore, goals));
        goalsBefore = goals;
    }

    double slippedOnTheWay() {
        const Vec3 before = physics.thingInGripper(kArmId)->position;
        double most = 0;
        waitForTheArm([&] {
            if (grab().doing() == Grab::Doing::Carrying) most = std::max(most, length(physics.thingInGripper(kArmId)->position - before));
        });
        return most;
    }

    SceneLayout layout;
    ArmCollision collision;
    ScenePhysics physics;
    std::string said;
    bool isHeld = false, hasSlipped = false;
    double mostGoalStepDegrees = 0, mostJawAheadDegrees = 0, mostSlidMetres = 0, mostLeanDegrees = 0;
    std::vector<double> goalsBefore;
    std::vector<std::vector<double>> told;
};

double liftedByTheSameMoves(const std::vector<std::vector<double>>& told, const Part& thing) {
    const double kHoldsSeconds = 2;
    ScenePhysics physics;
    physics.leadArm({modelJointsFor(startScene().arm, kFoldedPose), false});
    physics.play(sceneWith(thing));
    letTimePass(physics, 1);
    const double before = heightOfThing(physics);
    for (const std::vector<double>& joints : told) {
        physics.leadArm({joints, false, MadeBy::Sliders, 1});
        physics.letTimePass(physics::World::kStepSeconds);
    }
    letTimePass(physics, kHoldsSeconds);
    return heightOfThing(physics) - before;
}

struct PutDown {
    std::string said;
    double mostDegreesInAStep = 0, mostPushedDegrees = 0, leanDegrees = 90, movedMetres = 1, droppedMetres = 1, stillPushedDegrees = 90, tipAboveMetres = -1;
    bool stillTouches = true, wasHeld = false, isLost = false, wasLetGo = false;
};

const double kMostStillPushedDegrees = 6, kLeastTipAboveMetres = 0.015;

bool isLeftAlone(const PutDown& seen) { return !seen.stillTouches && seen.stillPushedDegrees < kMostStillPushedDegrees && seen.tipAboveMetres > kLeastTipAboveMetres; }

PutDown putDown(HeldByTheArm& arm) {
    PutDown seen;
    seen.wasHeld = arm.isHeld;
    if (!(seen.said = arm.physics.letGo(kArmId)).empty()) {
        seen.isLost = arm.grab().doing() != Grab::Doing::Holding;
        return seen;
    }
    const int jaw = startScene().arm.jointMaps[kGripper].modelJoint;
    std::vector<double> before = *arm.physics.armJoints();
    std::optional<Vec3> put;
    arm.waitForTheArm([&] {
        std::vector<double> now = *arm.physics.armJoints();
        now[jaw] = before[jaw];
        seen.mostDegreesInAStep = std::max(seen.mostDegreesInAStep, degreesApart(before, now));
        std::vector<double> told = *arm.physics.jobs.jointsOf(kArmId);
        told[jaw] = now[jaw];
        const Grab::Doing doing = arm.grab().doing();
        if (doing == Grab::Doing::PuttingDown || doing == Grab::Doing::Opening || doing == Grab::Doing::Leaving) {
            seen.mostPushedDegrees = std::max(seen.mostPushedDegrees, degreesApart(now, told));
        }
        before = now;
        if (!put && doing == Grab::Doing::Opening) put = placeOf(arm.thingAt());
    });
    letTimePass(arm.physics, 1);
    const Arm& model = startScene().arm;
    std::vector<double> now = *arm.physics.armJoints(), told = *arm.physics.jobs.jointsOf(kArmId);
    told[jaw] = now[jaw];
    seen.stillPushedDegrees = degreesApart(now, told);
    seen.tipAboveMetres = tipPosition(model, forwardKinematics(model.robot, now)).z - heightOfThing(arm.physics);
    const std::vector<PartTouch> touches = arm.physics.touchesSeenFrom({0, 0, 1});
    seen.stillTouches = std::any_of(touches.begin(), touches.end(), [](const PartTouch& touch) {
        return (touch.presser == kArmId && touch.pressed >= kThingId) || (touch.pressed == kArmId && touch.presser >= kThingId);
    });
    seen.leanDegrees = degreesFromUpright(arm.thingAt());
    seen.wasLetGo = put.has_value();
    if (!put) return seen;
    const Vec3 moved = placeOf(arm.thingAt()) - *put;
    seen.movedMetres = length(moved);
    seen.droppedMetres = -moved.z;
    return seen;
}

PutDown putDownHere(const Part& thing) {
    HeldByTheArm arm(thing);
    if (arm.isHeld) return putDown(arm);
    PutDown seen;
    seen.said = arm.said;
    return seen;
}

Vec3 aQuarterTurnFrom(const Part& thing) {
    const Vec3 shoulder = shoulderInRoom();
    const double sign = thing.yMetres > shoulder.y ? -1 : 1;
    return {shoulder.x - sign * (thing.yMetres - shoulder.y), shoulder.y + sign * (thing.xMetres - shoulder.x), 0};
}

PutDown putDownAQuarterFurther(const Part& thing, const std::vector<Part>& there, double liftMetres = 0.1) {
    HeldByTheArm arm(thing, there);
    PutDown seen;
    seen.said = arm.said;
    if (!arm.isHeld) return seen;
    const double lay = startScene().layout.floorZ + startScene().layout.arm()->upMetres + thing.sizeMetres.z / 2;
    liftAsWithTheBall(arm.physics, arm.collision, lay + liftMetres - heightOfThing(arm.physics), 3);
    turnAQuarter(arm.physics);
    letTimePass(arm.physics, 1);
    return putDown(arm);
}

PutDown putOnASlope(double bearingDegrees) {
    const double kAwayMetres = 0.18, kSlopeDegrees = 7;
    const Vec3 shoulder = shoulderInRoom();
    Part thin = usualThing(PartShape::Cylinder, {0.016, 0.016, 0.065}), slope = usualThing(PartShape::Box, {0.095, 0.095, 0.022});
    thin.xMetres = shoulder.x + kAwayMetres * std::cos(bearingDegrees * kRadiansPerDegree);
    thin.yMetres = shoulder.y + kAwayMetres * std::sin(bearingDegrees * kRadiansPerDegree);
    const Vec3 to = aQuarterTurnFrom(thin);
    slope.id = kThingId + 1;
    slope.xMetres = to.x;
    slope.yMetres = to.y;
    slope.turnDegrees.y = kSlopeDegrees;
    slope.isAnchored = true;
    return putDownAQuarterFurther(thin, {slope});
}

PutDown putBesideABlock(double wideMetres, double x, double y) {
    const double kGapMetres = 0.006;
    Part box = usualThing(PartShape::Box, {wideMetres, wideMetres, 0.038}), block = usualThing(PartShape::Box, {0.026, 0.026, 0.031});
    box.xMetres = x;
    box.yMetres = y;
    const Vec3 to = aQuarterTurnFrom(box);
    block.id = kThingId + 1;
    block.xMetres = to.x;
    block.yMetres = to.y + (wideMetres + block.sizeMetres.y) / 2 + kGapMetres;
    return putDownAQuarterFurther(box, {block});
}

struct Shelf {
    double wideMetres, highMetres, gapMetres, roofMetres = 0;
};

PutDown putUnderAShelf(const Shelf& size, double wideMetres, double highMetres, double x, double y) {
    const double kBoardMetres = 0.008, kOverhangMetres = 0.024;
    Part can = usualThing(PartShape::Cylinder, {wideMetres, wideMetres, highMetres});
    can.xMetres = x;
    can.yMetres = y;
    const Vec3 to = aQuarterTurnFrom(can);
    Part shelf = usualThing(PartShape::Box, {size.wideMetres, 0.038, kBoardMetres}), foot = usualThing(PartShape::Box, {size.wideMetres, 0.014, size.highMetres - kBoardMetres});
    shelf.id = kThingId + 1;
    foot.id = kThingId + 2;
    const double edge = to.y - wideMetres / 2 - size.gapMetres;
    shelf.yMetres = edge - shelf.sizeMetres.y / 2;
    foot.yMetres = edge - kOverhangMetres - foot.sizeMetres.y / 2;
    shelf.upMetres += foot.sizeMetres.z;
    shelf.xMetres = foot.xMetres = to.x;
    shelf.isAnchored = foot.isAnchored = true;
    if (size.roofMetres == 0) return putDownAQuarterFurther(can, {shelf, foot});
    const double kLiftMetres = 0.045;
    Part roof = usualThing(PartShape::Box, {0.054, 0.054, 0.008});
    roof.id = kThingId + 3;
    roof.xMetres = to.x;
    roof.yMetres = to.y;
    roof.upMetres += size.roofMetres;
    roof.isAnchored = true;
    return putDownAQuarterFurther(can, {shelf, foot, roof}, kLiftMetres);
}

const Vec3 kWhiteCup{0.038, 0.038, 0.036}, kWideCup{0.1, 0.1, 0.07}, kSmallBin{0.13, 0.13, 0.05}, kLargeBin{0.16, 0.16, 0.06};

void isCarriedFromAnywhere(PartShape shape, Vec3 size, int places, int mostRefused, double timesHeavier = 1, int mostFailed = 0) {
    std::vector<Part> things;
    std::vector<std::string> what;
    std::mt19937 random(static_cast<unsigned>(std::lround(1000 * size.x)));
    for (int i = 0; i < places; ++i) {
        things.push_back(usualThing(shape, size));
        things.back().densityKgPerM3 *= timesHeavier;
        things.back().turnDegrees.z = between(random, -180, 180);
        what.push_back(putInReach(things.back(), random));
    }
    const std::vector<Carried> all = inThreads<Carried>(things.size(), [&](size_t k) { return liftCarryAndPutDown(things[k]); });
    int refused = 0, kept = 0, failed = 0;
    std::string whichFailed, whichRefused;
    for (int i = 0; i < places; ++i) {
        refused += all[i].isRefused;
        if (all[i].isRefused) whichRefused += what[i] + ": " + all[i].said + " | ";
        kept += all[i].isKept;
        if (!all[i].isRefused && !all[i].isKept && !all[i].isPutDown) {
            ++failed;
            whichFailed += what[i] + ": " + all[i].said + " | ";
        }
        CHECK_MSG(all[i].hardestMotor < kMostMotorShare, what[i] + ": a motor of the arm works at " + std::to_string(all[i].hardestMotor));
    }
    CHECK_MSG(failed <= mostFailed, whichFailed);
    CHECK_MSG(failed + kept <= std::max(mostFailed, places / 8), whichFailed + std::to_string(kept) + " kept");
    CHECK_MSG(kept <= places / 8, what[0] + ", and elsewhere: " + std::to_string(kept) + " could not be put down");
    CHECK_MSG(refused <= mostRefused, whichRefused + std::to_string(refused) + " of " + std::to_string(places) + " refused");
}

Part inFrontOfTheArm(Part thing) {
    thing.xMetres = shoulderInRoom().x + 0.2;
    thing.yMetres = shoulderInRoom().y + 0.1;
    return thing;
}

void isRefusedOnlyBeyondALimit(const std::vector<Part>& worseAndWorse, size_t surelyHeld, const std::string& why) {
    const std::vector<Carried> all = inThreads<Carried>(worseAndWorse.size(), [&](size_t k) { return liftCarryAndPutDown(worseAndWorse[k]); });
    bool isBeyond = false;
    for (size_t i = 0; i < all.size(); ++i) {
        const std::string step = "step " + std::to_string(i) + ": " + all[i].said;
        isBeyond |= all[i].isRefused;
        CHECK_MSG(all[i].isRefused == isBeyond, step);
        CHECK_MSG(isBeyond ? all[i].said == why : all[i].isPutDown, step);
        CHECK_MSG(i >= surelyHeld || !isBeyond, step);
    }
    CHECK_MSG(all.back().isRefused, "the last");
}

struct Loosened {
    bool wasHeld = false, wasLost = false, saysItHolds = false, liesOnTheTable = false;
    double metresAboveTable = 0;
};

Loosened loosenForAMoment(const Trial& trial, double degreesPerSecond, double lostSeconds) {
    const SceneWithArm& scene = startScene();
    const SceneLayout layout = sceneWith(trial.thing);
    const std::vector<double> folded = modelJointsFor(scene.arm, kFoldedPose);
    ArmCollision collision(scene.arm, scene.meshes, layout);
    collision.ignoreContactsAlreadyIn(forwardKinematics(scene.arm.robot, folded));
    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(layout);
    letTimePass(physics, 0.5);
    Loosened loosened;
    const auto selfDepth = [&](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); };
    if (!physics.grab(*layout.arm(), kThingId, scene.arm, selfDepth).empty()) return loosened;
    const auto isHolding = [&] { return physics.grabbingOf(kArmId)->grab.doing() == Grab::Doing::Holding; };
    while (physics.grabbingOf(kArmId)->grab.isMoving()) physics.letTimePass(kPictureSeconds);
    loosened.wasHeld = isHolding();
    if (!loosened.wasHeld) return loosened;

    const double kShortSeconds = 0.002, kSettlesSeconds = 1.5;
    const std::vector<double> closed = *physics.jointsLedTo(kArmId);
    std::vector<double> open = closed;
    const int jaw = scene.arm.jointMaps[kGripper].modelJoint;
    const double widest = (*physics.armJoints())[jaw] + 3 * kRadiansPerDegree;
    while (isHolding() && open[jaw] < widest) {
        open[jaw] += degreesPerSecond * kRadiansPerDegree * kShortSeconds;
        physics.jobs.lead(kArmId, open);
        physics.letTimePass(kShortSeconds);
    }
    loosened.wasLost = !isHolding();
    physics.letTimePass(lostSeconds);
    physics.jobs.lead(kArmId, closed);
    letTimePass(physics, kSettlesSeconds);
    loosened.saysItHolds = isHolding();
    loosened.metresAboveTable = lowestPointAboveTable(trial.thing, physics.moved().at(kThingId));
    loosened.liesOnTheTable = liesOnTheTable(trial.thing, physics.moved().at(kThingId));
    return loosened;
}

Count loosenAtRandom(int things, unsigned seed) {
    const double kUpMetres = 0.002;
    std::vector<Loosened> all(things);
    std::vector<std::pair<double, double>> how(things);
    std::mt19937 random(seed);
    for (auto& [speed, seconds] : how) speed = between(random, 10, 60), seconds = between(random, 0, 0.02);
    std::atomic<int> next{0};
    std::vector<std::thread> threads;
    for (int i = 0; i < 6; ++i) {
        threads.emplace_back([&] {
            for (int k = next++; k < things; k = next++) all[k] = loosenForAMoment(possibleTrial(seed * 1000 + k), how[k].first, how[k].second);
        });
    }
    for (std::thread& thread : threads) thread.join();
    Count right;
    int caughtAgain = 0, dropped = 0;
    for (int k = 0; k < things; ++k) {
        const Loosened& one = all[k];
        if (!one.wasHeld) continue;
        const bool isUp = one.metresAboveTable > kUpMetres;
        caughtAgain += one.wasLost && isUp;
        dropped += !isUp;
        const bool isWrong = (one.saysItHolds && one.liesOnTheTable) || (!one.saysItHolds && isUp);
        ++right.of;
        right.right += !isWrong;
        if (!isWrong) continue;
        std::printf("NOT  %d | loosened at %.0f deg/s, lost for %.0f ms: says it holds: %d, %.1f mm above the table.\n", k, how[k].first,
                    1000 * how[k].second, one.saysItHolds, 1000 * one.metresAboveTable);
    }
    std::printf("Loosened for a moment: %d of %d were caught again, %d dropped.\n", caughtAgain, right.of, dropped);
    CHECK_MSG(caughtAgain >= 5 && dropped >= 5, std::to_string(caughtAgain) + " caught again, " + std::to_string(dropped) + " dropped");
    return right;
}

Count stopAtRandomMoments(int things, unsigned seed) {
    const double kLongestSeconds = 14, kUpMetres = 0.002;
    std::vector<Stopped> all(things);
    std::atomic<int> next{0};
    std::vector<std::thread> threads;
    std::mt19937 random(seed);
    std::vector<double> after(things);
    for (double& seconds : after) seconds = between(random, 0, kLongestSeconds);
    for (int i = 0; i < 6; ++i) {
        threads.emplace_back([&] {
            for (int k = next++; k < things; k = next++) all[k] = runAndStop(possibleTrial(seed * 1000 + k), after[k]);
        });
    }
    for (std::thread& thread : threads) thread.join();
    Count right;
    const auto many = [&](auto&& is) { return static_cast<int>(std::count_if(all.begin(), all.end(), is)); };
    const int refused = many([](const Stopped& one) { return one.isRefused; });
    const int held = many([&](const Stopped& one) { return one.saysItHolds && one.metresAboveTable > kUpMetres; });
    CHECK_MSG(refused <= things / 20, std::to_string(refused) + " were refused");
    CHECK_MSG(held >= things / 10, std::to_string(held) + " were stopped with the thing in the air");
    for (int k = 0; k < things; ++k) {
        const Stopped& stopped = all[k];
        const bool isWrong = (stopped.saysItHolds && stopped.liesOnTheTable) ||
                             (!stopped.saysItHolds && stopped.metresAboveTable > kUpMetres) || !stopped.wrongOnTheWay.empty();
        ++right.of;
        right.right += !isWrong;
        if (!isWrong) continue;
        std::printf("NOT  %d | stopped after %.1f s while %s: says it holds: %d, %.1f mm above the table. %s\n", k, after[k],
                    stopped.during.c_str(), stopped.saysItHolds, 1000 * stopped.metresAboveTable, stopped.wrongOnTheWay.c_str());
    }
    return right;
}

void testGrabOfCups() {
    test("grab: a small white cup is lifted, carried and put down upright, wherever it stands");
    isCarriedFromAnywhere(PartShape::Cup, kWhiteCup, 20, 0);

    test("grab: cups of 2 to 5 cm are taken around the outside or by the rim");
    for (const double width : {0.02, 0.03, 0.04, 0.05}) isCarriedFromAnywhere(PartShape::Cup, {width, width, 0.9 * width}, 6, 1);

    test("grab: a cup and bins far wider than the gripper are taken by the rim");
    isCarriedFromAnywhere(PartShape::Cup, kWideCup, 8, 1);
    isCarriedFromAnywhere(PartShape::Bin, kSmallBin, 8, 1);
    isCarriedFromAnywhere(PartShape::Bin, kLargeBin, 8, 1);

    test("grab: a wide bin that swings in the grip is let go on the table, not above it");
    const double kSwinging[][6] = {{152.9, 131.9, 59.0, 18.7, -174.1, -21}, {146.4, 124.0, 66.8, 224.0, 89.2, 159}, {139.4, 140.3, 68.3, 122.6, 155.8, 131},
                                   {136.4, 144.6, 67.2, 183.6, -141.0, -155}, {135.8, 147.5, 53.4, 62.8, 189.6, 159}};
    std::vector<Part> swinging;
    for (const auto& [wide, deep, high, x, y, turned] : kSwinging) {
        swinging.push_back(usualThing(PartShape::Bin, Vec3{wide, deep, high} * 0.001));
        swinging.back().xMetres = 0.001 * x;
        swinging.back().yMetres = 0.001 * y;
        swinging.back().turnDegrees.z = turned;
    }
    const std::vector<Carried> setDown = inThreads<Carried>(swinging.size(), [&](size_t k) { return liftCarryAndPutDown(swinging[k]); });
    for (size_t i = 0; i < setDown.size(); ++i) CHECK_MSG(setDown[i].isPutDown, "bin " + std::to_string(i) + ": " + setDown[i].said);

    test("grab: no motor of the arm pushes against its stop while a wide cup hangs, whichever way the cup stands");
    std::vector<Part> around;
    const double kPlaces[][3] = {{0.192, 51, -69}, {0.191, 54, 166}, {0.202, 75, 83}, {0.191, -82, -75}, {0.184, 51, 115},
                                 {0.206, -36, 123}, {0.193, -39, -178}, {0.192, -62, -109}, {0.211, 32, 145}, {0.203, 73, 68}};
    for (const auto& [away, bearing, turned] : kPlaces) {
        around.push_back(usualThing(PartShape::Cup, kWideCup));
        around.back().xMetres = shoulderInRoom().x + away * std::cos(bearing * kRadiansPerDegree);
        around.back().yMetres = shoulderInRoom().y + away * std::sin(bearing * kRadiansPerDegree);
        around.back().turnDegrees.z = turned;
    }
    const std::vector<Carried> hung = inThreads<Carried>(around.size(), [&](size_t k) { return liftCarryAndPutDown(around[k]); });
    int held = 0;
    for (size_t i = 0; i < hung.size(); ++i) {
        held += hung[i].hardestMotor > 0;
        CHECK_MSG(hung[i].hardestMotor < kMostMotorShare, "place " + std::to_string(i) + ": " + std::to_string(hung[i].hardestMotor));
    }
    CHECK_MSG(held >= 9, std::to_string(held) + " of 10 held");

    test("grab: a cup that gets heavier is held up to a weight and refused beyond it");
    const Part cup = inFrontOfTheArm(usualThing(PartShape::Cup, kWideCup));
    std::vector<Part> heavier, smoother;
    for (const double times : {1, 2, 4, 6, 8, 12, 20, 40}) {
        heavier.push_back(cup);
        heavier.back().densityKgPerM3 *= times;
    }
    isRefusedOnlyBeyondALimit(heavier, 4, "is too heavy for this grip.");

    test("grab: a small cup that is heavier than usual hangs upright and doesn't tip over when it is put down");
    isCarriedFromAnywhere(PartShape::Cup, kWhiteCup, 12, 0, 6);

    test("grab: a metal cube of 3.6 cm, 366 g, is not too heavy");
    Part cube = usualThing(PartShape::Box, {0.036, 0.036, 0.036});
    cube.densityKgPerM3 = 7850;
    cube.friction = 0.35;
    cube.xMetres = shoulderInRoom().x + 0.16;
    cube.yMetres = shoulderInRoom().y + 0.05;
    const Carried metal = liftCarryAndPutDown(cube);
    CHECK_MSG(metal.isPutDown, metal.said);

    test("grab: a metal cube that is too heavy isn't called too slippery, and a light box that slips isn't called heavy");
    for (const double width : {0.03725, 0.038, 0.05}) {
        cube.sizeMetres = {width, width, width};
        const Carried heavy = liftCarryAndPutDown(cube);
        CHECK_MSG(heavy.isRefused && heavy.said == "is too heavy for this grip.", std::to_string(width) + ": " + heavy.said);
    }
    Part smooth = cube;
    smooth.sizeMetres = {0.059, 0.059, 0.03};
    smooth.densityKgPerM3 = 10;
    for (const double friction : {0.1, 0.23}) {
        smooth.friction = friction;
        const Carried slips = liftCarryAndPutDown(smooth);
        CHECK_MSG(slips.isRefused && slips.said == "is too slippery to hold.", slips.said);
    }

    test("grab: heavy metal things with a curved side are carried, also if they aren't round");
    struct Curved {
        PartShape shape;
        Vec3 size;
    };
    const Curved kCurved[] = {
        {PartShape::Cylinder, {0.044, 0.044, 0.027}}, {PartShape::Cylinder, {0.048, 0.048, 0.023}},
        {PartShape::Cylinder, {0.048, 0.048, 0.025}}, {PartShape::Cylinder, {0.046, 0.047, 0.025}},
        {PartShape::Cylinder, {0.044, 0.050, 0.025}}, {PartShape::Cylinder, {0.036, 0.095, 0.020}}, {PartShape::Ball, {0.045, 0.045, 0.044}},
    };
    for (const Curved& curved : kCurved) {
        for (const double bearing : {-75.0, -25.0, 25.0, 75.0}) {
            Part heavy = usualThing(curved.shape, curved.size);
            heavy.densityKgPerM3 = 7850;
            heavy.friction = 0.35;
            heavy.xMetres = shoulderInRoom().x + 0.18 * std::cos(bearing * kRadiansPerDegree);
            heavy.yMetres = shoulderInRoom().y + 0.18 * std::sin(bearing * kRadiansPerDegree);
            const Carried carried = liftCarryAndPutDown(heavy);
            const bool isSetDownLeaning = carried.said == "putting down: ";
            CHECK_MSG(carried.isPutDown || (curved.shape == PartShape::Ball && isSetDownLeaning),
                      std::to_string(curved.size.x) + " x " + std::to_string(curved.size.y) + " at " + std::to_string(bearing) + ": " + carried.said);
        }
    }

    test("grab: a metal block is held where the grip is safest, not where it is only just enough");
    for (const double bearing : {-75.0, -50.0, -25.0, 0.0, 25.0, 50.0, 75.0}) {
        Part block = usualThing(PartShape::Box, {0.046, 0.03, 0.03});
        block.densityKgPerM3 = 7850;
        block.friction = 0.35;
        block.xMetres = shoulderInRoom().x + 0.18 * std::cos(bearing * kRadiansPerDegree);
        block.yMetres = shoulderInRoom().y + 0.18 * std::sin(bearing * kRadiansPerDegree);
        const Carried carried = liftCarryAndPutDown(block);
        CHECK_MSG(carried.isPutDown, "at " + std::to_string(bearing) + ": " + carried.said);
    }

    test("grab: a broad metal can, which is as wide everywhere, isn't gripped anew to be a little safer");
    Part can = usualThing(PartShape::Cylinder, {0.05, 0.05, 0.017});
    can.densityKgPerM3 = 7850;
    can.friction = 0.35;
    can.xMetres = 0.2366232;
    can.yMetres = -0.1628815;
    can.turnDegrees.z = 111.5448;
    CHECK_MSG(liftCarryAndPutDown(can).isPutDown, liftCarryAndPutDown(can).said);
    can.xMetres = shoulderInRoom().x + 0.16;
    can.yMetres = shoulderInRoom().y;
    can.turnDegrees.z = 0;
    CHECK_MSG(liftCarryAndPutDown(can).isPutDown, liftCarryAndPutDown(can).said);

    test("grab: light tubs and small light solids are put down upright");
    isCarriedFromAnywhere(PartShape::Bin, {0.05, 0.04, 0.03}, 8, 1);
    isCarriedFromAnywhere(PartShape::Cylinder, {0.015, 0.015, 0.02}, 8, 0, 1, 1);
    isCarriedFromAnywhere(PartShape::Box, {0.012, 0.012, 0.012}, 8, 0, 1, 1);

    test("grab: a block that stands in a loose metal cup doesn't weigh as much as the cup");
    Part inner = inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.055})), outer = inFrontOfTheArm(usualThing(PartShape::Cup, {0.13, 0.13, 0.055}));
    outer.id = kThingId + 1;
    outer.densityKgPerM3 = 7850;
    inner.upMetres += 0.003;
    CHECK_MSG(isHeldWhenStoppedInTheAir(inner, {outer}), "block in a cup");

    test("grab: a cup that gets more slippery is held up to a point and refused beyond it");
    for (const double friction : {0.4, 0.1, 0.03, 0.01, 0.003, 0.001, 0.0}) {
        smoother.push_back(cup);
        smoother.back().friction = friction;
    }
    isRefusedOnlyBeyondALimit(smoother, 3, "is too slippery to hold.");

    test("grab: a bin counts as held also with things in it, and is put down with them");
    const Part bin = inFrontOfTheArm(usualThing(PartShape::Bin, kSmallBin));
    std::vector<Part> blocks;
    for (const double side : {-0.03, 0.03}) {
        blocks.push_back(usualThing(PartShape::Box, {0.02, 0.02, 0.02}));
        blocks.back().id = kThingId + static_cast<int>(blocks.size());
        blocks.back().xMetres = bin.xMetres + side;
        blocks.back().yMetres = bin.yMetres;
        blocks.back().upMetres = bin.upMetres + 0.005;
    }
    CHECK(isHeldWhenStoppedInTheAir(bin, blocks));
    Part heavy = blocks[0];
    heavy.xMetres = bin.xMetres;
    heavy.sizeMetres = {0.04, 0.04, 0.04};
    heavy.densityKgPerM3 = 7850;
    const Carried loaded = liftCarryAndPutDown(bin, {heavy});
    CHECK_MSG(loaded.isRefused && loaded.said == "is too heavy for this grip.", loaded.said);
    const Carried full = liftCarryAndPutDown(bin, blocks);
    CHECK_MSG(full.isPutDown, full.said);
    for (const Vec3 block : full.movedInThing) {
        CHECK(std::fabs(block.x) < kSmallBin.x / 2 && std::fabs(block.y) < kSmallBin.y / 2 && std::fabs(block.z) < kSmallBin.z / 2);
    }
}

}

void testPuttingDownWideThings() {
    test("grab: where the gripper opens, the arm doesn't leap, and what it held stays there, also if that is wide");
    const double kFastestMotorDegreesInAStep = 1.5, kStaysMetres = 0.005;
    std::vector<Part> things;
    std::vector<std::string> what;
    std::mt19937 random(7);
    for (const auto& [shape, wide, high] : {std::tuple{PartShape::Cup, 0.05, 0.06}, {PartShape::Cup, 0.042, 0.05}, {PartShape::Cylinder, 0.05, 0.07}, {PartShape::Box, 0.05, 0.05}, {PartShape::Box, 0.03, 0.04}}) {
        for (int i = 0; i < 6; ++i) {
            things.push_back(usualThing(shape, {wide, wide, high}));
            things.back().turnDegrees.z = between(random, -180, 180);
            what.push_back(putInReach(things.back(), random));
        }
    }
    const std::vector<PutDown> all = inThreads<PutDown>(things.size(), [&](size_t k) { return putDownHere(things[k]); });
    int puts = 0;
    for (size_t i = 0; i < all.size(); ++i) {
        if (!all[i].said.empty()) continue;
        ++puts;
        CHECK_MSG(all[i].mostDegreesInAStep < kFastestMotorDegreesInAStep, what[i] + ": " + std::to_string(all[i].mostDegreesInAStep) + " degrees in a step");
        CHECK_MSG(all[i].movedMetres < kStaysMetres, what[i] + ": moved " + millimetres(all[i].movedMetres) + " mm");
    }
    CHECK_MSG(puts >= 25, std::to_string(puts));

    test("grab: where a finger reaches the table before a small thing does, the arm doesn't push ever harder, and the thing stands");
    const double kMostPushedDegrees = 8, kMostLeanDegrees = 5, kMostMovedMetres = 0.005;
    const double kSmall[][5] = {{12.78, 9.31, 80.3, -226.5, -44.3}, {14.45, 9.02, 186.0, -155.5, 139.1}, {14.92, 10.62, 220.3, -52.4, -68.1}, {8.26, 9.94, 278.3, -26.8, -23.6},
                                {14.76, 10.70, 184.9, -38.0, -41.4}, {12.6, 14.9, 164.8, 75.7, -100}};
    std::vector<Part> small;
    for (const auto& [wide, high, x, y, turned] : kSmall) {
        small.push_back(usualThing(PartShape::Cylinder, Vec3{wide, wide, high} * 0.001));
        small.back().xMetres = 0.001 * x;
        small.back().yMetres = 0.001 * y;
        small.back().turnDegrees.z = turned;
    }
    const std::vector<PutDown> set = inThreads<PutDown>(small.size(), [&](size_t k) { return putDownHere(small[k]); });
    for (size_t i = 0; i < set.size(); ++i) {
        const std::string which = "cylinder " + std::to_string(i) + ": " + set[i].said;
        CHECK_MSG(set[i].leanDegrees < kMostLeanDegrees && set[i].movedMetres < kMostMovedMetres && isLeftAlone(set[i]), which + " leans " + std::to_string(set[i].leanDegrees) + " degrees, moved " + std::to_string(set[i].movedMetres));
        CHECK_MSG(set[i].mostPushedDegrees < kMostPushedDegrees, which + " pushed " + std::to_string(set[i].mostPushedDegrees) + " degrees too far");
    }

    test("grab: a thin thing that is put on a slope mostly still stands there when the gripper has left");
    const std::vector<double> bearings{24, 26, 28, 30, 32, 34, 41, 42};
    const std::vector<PutDown> sloped = inThreads<PutDown>(bearings.size(), [&](size_t k) { return putOnASlope(bearings[k]); });
    const double kLeansWithTheSlopeDegrees = 10, kStillOnTheSlopeMetres = 0.02;
    const auto stands = [&](const PutDown& seen) { return seen.leanDegrees < kLeansWithTheSlopeDegrees && seen.movedMetres < kStillOnTheSlopeMetres && isLeftAlone(seen); };
    const auto standing = std::count_if(sloped.begin(), sloped.end(), stands);
    CHECK_MSG(standing >= 5, std::to_string(standing) + " of 8");

    test("grab: a box that is put beside a block is mostly not dropped where a finger touches the block");
    const std::vector<Vec3> boxes{{21.1, 209.3, -89.4}, {16.2, 198.5, -129.8}, {17.2, 209.5, -74.1}, {22.0, 174.6, -150.8}, {27.2, 161.5, -157.2}, {21.3, 200.4, -91.2},
                                  {23.0, 168.0, -135.5}, {30.1, 192.3, -93.6}, {28.3, 172.9, -127.6}, {33.7, 179.1, -127.8}, {22.9, 191.5, -67.7}, {32.4, 187.2, -75.9}};
    const std::vector<PutDown> beside = inThreads<PutDown>(boxes.size(), [&](size_t k) { return putBesideABlock(0.001 * boxes[k].x, 0.001 * boxes[k].y, 0.001 * boxes[k].z); });
    const double kMostDroppedMetres = 0.002;
    const auto isPutDown = [&](const PutDown& seen) { return seen.droppedMetres < kMostDroppedMetres && seen.leanDegrees < kMostLeanDegrees && isLeftAlone(seen); };
    const auto downGently = std::count_if(beside.begin(), beside.end(), isPutDown);
    CHECK_MSG(downGently >= 11, std::to_string(downGently) + " of 12");

    test("grab: where a shelf stops the gripper, also under a low roof, the arm touches and pushes nothing any more after it let go");
    const Shelf kLow{0.058, 0.023, 0.007}, kHigh{0.066, 0.043, 0.007}, kHighest{0.067, 0.051, 0.008}, kUnderARoof{0.058, 0.032, 0.006, 0.243};
    struct Can {
        Shelf beside;
        double wide, high, x, y;
    };
    const Can kCans[] = {{kLow, 12.7, 13.7, 141.7, -145.2}, {kLow, 13.6, 15.6, 103.5, -131.8}, {kLow, 20.4, 16.9, 208.5, -116.3}, {kLow, 20.4, 18.3, 188.7, -83.6},
                         {kLow, 22.5, 12.9, 133.8, -122.3}, {kLow, 15.5, 15.2, 133.3, -132.9}, {kLow, 17.1, 17.5, 170.6, -72.7}, {kLow, 20.3, 20.9, 169.0, -92.8},
                         {kHigh, 15.0, 15.1, 154.0, -94.4}, {kHigh, 13.4, 10.1, 169.7, -84.5}, {kHigh, 14.5, 12.5, 207.7, -118.2}, {kHigh, 11.1, 11.7, 162.1, -151.7},
                         {kHighest, 11.6, 14.9, 168.1, -96.5}, {kHighest, 11.5, 16.0, 205.4, -106.9}, {kHighest, 9.9, 15.0, 125.4, -164.3}, {kHighest, 11.5, 16.2, 182.4, -112.8},
                         {kUnderARoof, 15.7, 12.1, 206.2, -101.1}, {kUnderARoof, 9.4, 16.5, 185.0, -93.6}, {kUnderARoof, 15.1, 11.6, 143.2, -105.1}, {kUnderARoof, 16.6, 11.1, 182.7, -72.9}};
    const std::vector<PutDown> under = inThreads<PutDown>(std::size(kCans), [&](size_t k) {
        const auto& [beside, wide, high, x, y] = kCans[k];
        return putUnderAShelf(beside, 0.001 * wide, 0.001 * high, 0.001 * x, 0.001 * y);
    });
    const auto wasNeverHeld = [](const PutDown& seen) { return !seen.wasHeld; };
    const auto isKept = [](const PutDown& seen) { return seen.wasHeld && !seen.isLost && !seen.said.empty(); };
    const auto slippedOnTheWay = [](const PutDown& seen) { return seen.wasHeld && (seen.isLost || (seen.said.empty() && !seen.wasLetGo)); };
    const std::vector<PutDown> anywhere = inThreads<PutDown>(120, [&](size_t i) {
        std::mt19937 random(500 + static_cast<unsigned>(i));
        const double wide = between(random, 0.009, 0.023), high = between(random, 0.01, 0.021), away = between(random, 0.13, 0.24), aside = between(random, -1.3, 1.3);
        const Shelf shelves[] = {kLow, kHigh, kHighest, kUnderARoof};
        return putUnderAShelf(shelves[i % 4], wide, high, away * std::cos(aside), away * std::sin(aside));
    });
    const auto keeps = std::count_if(anywhere.begin(), anywhere.end(), isKept), slips = std::count_if(anywhere.begin(), anywhere.end(), slippedOnTheWay);
    const auto missed = std::count_if(anywhere.begin(), anywhere.end(), wasNeverHeld), pickedMissed = std::count_if(under.begin(), under.end(), wasNeverHeld);
    CHECK_MSG(missed <= 6 && pickedMissed == 0, std::to_string(missed) + " of 120 and " + std::to_string(pickedMissed) + " of 20 cans are never held");
    CHECK_MSG(keeps <= 16 && slips <= 4, std::to_string(keeps) + " of 120 are kept and " + std::to_string(slips) + " slip on the way");
    for (const PutDown& seen : anywhere) CHECK_MSG(wasNeverHeld(seen) || isKept(seen) || slippedOnTheWay(seen) || isLeftAlone(seen), "a random can is pushed " + number(seen.stillPushedDegrees) + " degrees after the arm let go");
    const int kLeastLetGo = 16, kMostLost = 1;
    const auto lost = std::count_if(under.begin(), under.end(), slippedOnTheWay);
    CHECK_MSG(lost <= kMostLost, std::to_string(lost) + " of these 20 cans slip on the way");
    int letGo = 0;
    for (size_t i = 0; i < under.size(); ++i) {
        if (isKept(under[i]) || slippedOnTheWay(under[i])) continue;
        const bool standsIfItShould = kCans[i].beside.highMetres > kLow.highMetres || under[i].leanDegrees < kMostLeanDegrees;
        ++letGo;
        CHECK_MSG(isLeftAlone(under[i]) && standsIfItShould, "can " + std::to_string(i) + ": " + under[i].said + (under[i].stillTouches ? " touches something," : "") + " still pushed " + std::to_string(under[i].stillPushedDegrees) + " degrees, tip above " + std::to_string(under[i].tipAboveMetres) + ", leans " + std::to_string(under[i].leanDegrees));
    }
    CHECK_MSG(letGo >= kLeastLetGo, "only " + std::to_string(letGo) + " of these 20 cans are let go");
}

struct LetGo {
    std::string what, said;
    bool wasHeld = false, isRefused = false, holdsOn = false, saysItStayed = false;
    double droppedMetres = 1, awayMetres = 1, leanDegrees = 90, besideMetres = 1, saidBesideMetres = 0;
    Vec3 endedAt;
};

LetGo letGoOf(HeldByTheArm& arm, const Part& thing, const std::function<std::string()>& begin, const std::function<void()>& meanwhile = [] {}) {
    LetGo seen;
    seen.wasHeld = arm.isHeld && arm.grab().doing() == Grab::Doing::Holding;
    if (!seen.wasHeld) return seen;
    const Vec3 hung = placeOf(arm.thingAt());
    std::optional<double> lowest;
    std::optional<physics::Pose> goal;
    seen.said = begin();
    if (seen.said.empty()) {
        goal = arm.grab().chosenPlace();
        arm.waitForTheArm([&] {
            meanwhile();
            if (!lowest && arm.grab().doing() == Grab::Doing::Opening) lowest = lowestPointOf(thing, arm.thingAt());
        });
        seen.said = arm.grab().whatWentWrong();
    }
    seen.saysItStayed = arm.grab().hasStayed();
    seen.saidBesideMetres = arm.grab().besideMetres();
    const Vec3 stood = placeOf(arm.thingAt());
    letTimePass(arm.physics, 1);
    seen.isRefused = !lowest;
    seen.holdsOn = arm.grab().doing() == Grab::Doing::Holding;
    seen.endedAt = placeOf(arm.thingAt());
    seen.leanDegrees = degreesFromUpright(arm.thingAt());
    seen.besideMetres = std::hypot(stood.x - hung.x, stood.y - hung.y);
    if (lowest) seen.droppedMetres = *lowest - lowestPointOf(thing, arm.thingAt());
    if (goal) seen.awayMetres = length(seen.endedAt - goal->position);
    return seen;
}

LetGo letGoHere(HeldByTheArm& arm, const Part& thing) { return letGoOf(arm, thing, [&] { return arm.physics.letGo(kArmId); }); }

std::string whatIsWrongWith(const LetGo& seen) {
    const double kMostDroppedMetres = 0.005, kThereMetres = 0.01, kMostBesideMetres = 0.065, kSaidWrongMetres = 0.002;
    if (!seen.wasHeld) return "wasn't held";
    if (seen.isRefused) return seen.said.empty() ? "is refused without a word" : seen.holdsOn ? "" : "is refused, but not held any more";
    if (seen.droppedMetres > kMostDroppedMetres) return "fell " + millimetres(seen.droppedMetres) + " mm after the gripper opened";
    if (!seen.saysItStayed) return "";
    if (seen.awayMetres > kThereMetres) return "is said to be put down, " + millimetres(seen.awayMetres) + " mm away from there";
    if (seen.besideMetres > kMostBesideMetres) return "is put down " + millimetres(seen.besideMetres) + " mm beside";
    const bool isSaidBeside = std::fabs(seen.saidBesideMetres - seen.besideMetres) < kSaidWrongMetres;
    return isSaidBeside ? "" : "is put down " + millimetres(seen.besideMetres) + " mm beside, and said to be " + millimetres(seen.saidBesideMetres);
}

LetGo letGoAQuarterFurther(HeldByTheArm& arm, const Part& thing) {
    if (!arm.isHeld) return {};
    const double lay = arm.layout.floorZ + thing.upMetres + thing.sizeMetres.z / 2, kLiftMetres = 0.1;
    liftAsWithTheBall(arm.physics, arm.collision, lay + kLiftMetres - heightOfThing(arm.physics), 3);
    turnAQuarter(arm.physics);
    letTimePass(arm.physics, 1);
    return letGoHere(arm, thing);
}

LetGo letGoAQuarterFurther(const Part& thing, const std::vector<Part>& there) {
    HeldByTheArm arm(thing, there);
    return letGoAQuarterFurther(arm, thing);
}

Part standingThere(PartShape shape, Vec3 size, Vec3 at, bool isAnchored, int number = 1) {
    Part part = usualThing(shape, size);
    part.id = kThingId + number;
    part.xMetres = at.x;
    part.yMetres = at.y;
    part.isAnchored = isAnchored;
    return part;
}

struct PushedAway {
    LetGo letGo;
    double supportMovedMetres = 0;
};

PushedAway letGoWhileAnotherArmPushesTheSupportAway(double fromDegrees, double afterSeconds) {
    const int kOtherArmId = 900, kPlankId = kThingId + 1;
    const double kPushesSeconds = 0.5, kPushesAtMetres = 0.18;
    const Vec3 kPlank{0.24, 0.045, 0.03};
    const SceneWithArm& start = startScene();
    const Part block = inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03}));
    const Vec3 to = aQuarterTurnFrom(block), outward = normalize({to.x, to.y, 0});
    Part plank = standingThere(PartShape::Box, kPlank, to + outward * 0.09, false);
    plank.turnDegrees.z = std::atan2(outward.y, outward.x) / kRadiansPerDegree;
    const auto at = [&](double share) { return start.joints(Pose{fromDegrees * (1 - 2 * share), 30, 10, 50, 0, 0}); };
    const Vec3 tip = tipPosition(start.arm, forwardKinematics(start.arm.robot, at(0.5)));
    const Vec3 base = to + outward * (std::hypot(tip.x, tip.y) + kPushesAtMetres);
    Part other = *start.layout.arm();
    other.id = kOtherArmId;
    other.name = "other";
    other.followsArm = false;
    other.isAnchored = true;
    other.joints = at(0);
    other.job = ArmJob{ArmJob::Kind::Sliders, ""};
    other.xMetres = base.x;
    other.yMetres = base.y;
    other.turnDegrees.z = (std::atan2(-outward.y, -outward.x) - std::atan2(tip.y, tip.x)) / kRadiansPerDegree;
    HeldByTheArm arm(block, {plank, other});
    if (!arm.isHeld) return {};
    liftAsWithTheBall(arm.physics, arm.collision, 0.1, 3);
    turnAQuarter(arm.physics);
    letTimePass(arm.physics, 1);
    const Vec3 plankBefore = placeOf(arm.physics.moved().at(kPlankId));
    std::optional<double> begins;
    PushedAway seen;
    seen.letGo = letGoOf(arm, block, [&] { return arm.physics.letGo(kArmId); }, [&] {
        const double now = arm.physics.seconds();
        if (!begins && arm.grab().doing() == Grab::Doing::PuttingDown) begins = now + afterSeconds;
        if (begins) arm.physics.jobs.leadFrom(other, at(std::clamp((now - *begins) / kPushesSeconds, 0.0, 1.0)));
    });
    seen.supportMovedMetres = length(placeOf(arm.physics.moved().at(kPlankId)) - plankBefore);
    return seen;
}

SceneLayout besideAnAbyss(const Part& thing) {
    const double kDeepMetres = 0.5, kFarMetres = 1;
    SceneLayout layout = sceneWith(thing);
    layout.floorZ -= kDeepMetres;
    for (Part& part : layout.parts) {
        if (part.shape != PartShape::Table) part.upMetres += kDeepMetres;
        if (part.shape != PartShape::Table) continue;
        part.sizeMetres.z += kDeepMetres;
        part.yMetres += std::copysign(part.sizeMetres.y / 2 + kFarMetres, thing.yMetres);
        part.sizeMetres.y += 2 * kFarMetres;
    }
    return layout;
}

struct Walk {
    std::string acts, wrong;
};

Walk letGoInOrder(size_t order) {
    using Act = std::function<void(HeldByTheArm&)>;
    const int kActs = 3;
    const double kWaitsSeconds = 0.7, kTurnsRadians = 0.15, kMostFellMetres = 0.005, kOnTheTableMetres = 0.003, kMostLeanDegrees = 3, kLiftsMetres = 0.04;
    const auto turnALittle = [&](HeldByTheArm& arm) {
        if (arm.grab().isMoving() || arm.grab().doing() != Grab::Doing::Holding) return;
        std::vector<double> joints = *arm.physics.jobs.jointsOf(kArmId);
        joints[startScene().arm.jointMaps[0].modelJoint] += kTurnsRadians;
        arm.physics.jobs.lead(kArmId, joints);
    };
    const std::vector<std::pair<std::string, Act>> acts{
        {"let go", [](HeldByTheArm& arm) { arm.physics.letGo(kArmId); }},
        {"stop", [](HeldByTheArm& arm) { arm.physics.stopGrabbing(kArmId); }},
        {"pause and play", [](HeldByTheArm& arm) { arm.physics.pause(); letTimePass(arm.physics, 0.1); arm.physics.play(arm.layout); }},
        {"turn", turnALittle},
        {"nothing", [](HeldByTheArm&) {}},
    };
    Part block = inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03}));
    HeldByTheArm arm(block, {standingThere(PartShape::Ball, {0.03, 0.03, 0.03}, aQuarterTurnFrom(block), false)});
    Walk walk;
    if (!arm.isHeld) return {"", "wasn't held"};
    liftAsWithTheBall(arm.physics, arm.collision, 0.05, 2);
    turnAQuarter(arm.physics);
    bool isAsked = false, isStopped = false;
    std::optional<double> lowest;
    const auto look = [&] {
        if (!lowest && arm.grab().doing() == Grab::Doing::Opening) lowest = lowestPointOf(block, arm.thingAt());
    };
    for (int k = 0; k < kActs; ++k, order /= acts.size()) {
        const auto& [name, act] = acts[order % acts.size()];
        walk.acts += name + ", ";
        if (name == "let go") isAsked = true, isStopped = false;
        if (name == "stop") isStopped = true;
        act(arm);
        for (long picture = std::lround(kWaitsSeconds / kPictureSeconds); picture > 0; --picture) {
            arm.physics.letTimePass(kPictureSeconds);
            look();
        }
    }
    arm.waitForTheArm(look);
    letTimePass(arm.physics, 1);
    const bool isHolding = arm.grab().doing() == Grab::Doing::Holding;
    if (isHolding) liftAsWithTheBall(arm.physics, arm.collision, kLiftsMetres, 2);
    const double above = lowestPointAboveTable(block, arm.thingAt()), lean = degreesFromUpright(arm.thingAt());
    const std::string where = millimetres(above) + " mm above the table, leaning " + millimetres(lean / 1000) + " degrees, " + wordsFor(arm.grab().doing()) + " " + arm.grab().whatWentWrong();
    if (isHolding ? above < kLiftsMetres / 2 : std::fabs(above) > kOnTheTableMetres || lean > kMostLeanDegrees) walk.wrong = "it is " + where;
    if (lowest && !isHolding && *lowest - lowestPointOf(block, arm.thingAt()) > kMostFellMetres) walk.wrong = "it fell " + where;
    if (!isAsked && !isHolding) walk.wrong = "let go unasked, " + where;
    if (isAsked && !isStopped && (isHolding || !arm.grab().hasStayed())) walk.wrong = "not put down, " + where;
    return walk;
}

void testPuttingDownWhereItStays() {
    test("grab: over anything that would not carry it, a thing is put down beside or kept in the gripper, and never falls");
    const double kOnTheTableMetres = 0.002, kMostLeanDegrees = 5;
    Part block = usualThing(PartShape::Box, {0.03, 0.03, 0.03}), ball = usualThing(PartShape::Ball, {0.03, 0.03, 0.03});
    block.xMetres = ball.xMetres = 0.2;
    block.yMetres = ball.yMetres = -0.08;
    const Vec3 to = aQuarterTurnFrom(block);
    const double onTheTable = startScene().layout.floorZ + block.upMetres + block.sizeMetres.z / 2;
    Part slope = standingThere(PartShape::Box, {0.06, 0.06, 0.03}, to, true), secondBall = standingThere(PartShape::Ball, {0.04, 0.04, 0.04}, to, false);
    slope.turnDegrees.y = 40;
    const Vec3 kOffCentre{0.019, 0, 0};
    struct Range {
        double least, most;
    };
    const Range kBeside{0.009, 0.065}, kRightThere{0, 0.006};
    struct Below {
        std::string what;
        Part thing;
        std::vector<Part> parts;
        Range beside;
        bool endsOnTheTable;
    };
    const Below kBelow[] = {
        {"a block over a steep slope", block, {slope}, kBeside, true},
        {"a ball over a steep slope", ball, {slope}, kBeside, true},
        {"a ball over a ball", ball, {secondBall}, kBeside, true},
        {"a block over a ball", block, {secondBall}, kBeside, true},
        {"a cup over a ball", [&] { Part cup = block; cup.shape = PartShape::Cup; cup.sizeMetres = {0.036, 0.036, 0.04}; return cup; }(), {secondBall}, kBeside, true},
        {"a block over the rim of a wide post", block, {standingThere(PartShape::Box, {0.03, 0.03, 0.05}, to + kOffCentre, true)}, kBeside, false},
        {"a block over a thin post", block, {standingThere(PartShape::Cylinder, {0.006, 0.006, 0.05}, to, true)}, kBeside, true},
        {"a block over one end of a loose bar that lies on a post", block, {standingThere(PartShape::Box, {0.02, 0.02, 0.03}, to + Vec3{0.03, 0, 0}, true), [&] {
            Part bar = standingThere(PartShape::Box, {0.1, 0.03, 0.006}, to + Vec3{0.03, 0, 0}, false, 2);
            bar.upMetres += 0.03;
            return bar;
        }()}, kBeside, false},
        {"a block beside a wall", block, {standingThere(PartShape::Box, {0.01, 0.1, 0.05}, to + Vec3{0.024, 0, 0}, true)}, {0, 0.015}, true},
        {"a block over a block", block, {standingThere(PartShape::Box, {0.04, 0.04, 0.04}, to, false)}, kRightThere, false},
        {"a block over a free table", block, {}, kRightThere, true},
    };
    const std::vector<LetGo> all = inThreads<LetGo>(std::size(kBelow), [&](size_t k) { return letGoAQuarterFurther(kBelow[k].thing, kBelow[k].parts); });
    for (size_t k = 0; k < all.size(); ++k) {
        const LetGo& seen = all[k];
        const std::string what = kBelow[k].what + ": " + seen.said + " ";
        CHECK_MSG(whatIsWrongWith(seen).empty(), what + whatIsWrongWith(seen));
        CHECK_MSG(!seen.isRefused && seen.saysItStayed, what + "isn't put down, though there is room beside");
        CHECK_MSG(seen.saidBesideMetres >= kBelow[k].beside.least && seen.saidBesideMetres <= kBelow[k].beside.most, what + "is put down " + millimetres(seen.saidBesideMetres) + " mm beside");
        const bool isOnTheTable = std::fabs(seen.endedAt.z - onTheTable - (kBelow[k].thing.sizeMetres.z - block.sizeMetres.z) / 2) < kOnTheTableMetres;
        if (kBelow[k].endsOnTheTable) CHECK_MSG(isOnTheTable, what + "ends " + millimetres(seen.endedAt.z - onTheTable) + " mm above the table");
        if (kBelow[k].thing.shape != PartShape::Ball) CHECK_MSG(seen.leanDegrees < kMostLeanDegrees, what + "leans " + number(seen.leanDegrees) + " degrees");
    }

    test("grab: a ball that is let go over a cup lies in the cup, and the cup still stands");
    {
        const Part cup = standingThere(PartShape::Cup, {0.09, 0.09, 0.05}, to, false);
        HeldByTheArm arm(ball, {cup});
        const LetGo seen = letGoAQuarterFurther(arm, ball);
        const Mat4 cupAt = arm.physics.moved().at(cup.id);
        CHECK_MSG(whatIsWrongWith(seen).empty() && !seen.isRefused, seen.said + " " + whatIsWrongWith(seen));
        CHECK(std::hypot(seen.endedAt.x - placeOf(cupAt).x, seen.endedAt.y - placeOf(cupAt).y) < cup.sizeMetres.x / 2 && degreesFromUpright(cupAt) < kMostLeanDegrees);
    }

    test("grab: with nothing below, the arm says why it doesn't let go, and holds on");
    {
        HeldByTheArm arm(besideAnAbyss(block));
        const LetGo seen = letGoAQuarterFurther(arm, block);
        CHECK_MSG(seen.wasHeld && seen.isRefused && seen.holdsOn && !seen.said.empty(), seen.said + " ended " + millimetres(seen.endedAt.z));
    }

    test("grab: where what was to carry it is gone or something stands there by now, the arm says so and holds on");
    const Part under = standingThere(PartShape::Box, {0.04, 0.04, 0.05}, to, false), plate = standingThere(PartShape::Box, {0.04, 0.04, 0.012}, to, true);
    const auto placeIn = [&](const std::vector<Part>& there) {
        HeldByTheArm arm(block, there);
        const double top = startScene().layout.floorZ + block.upMetres + (there.empty() ? 0 : there.front().sizeMetres.z);
        return *arm.physics.lookAtPlace(kArmId, {{to.x, to.y, top}, std::nullopt}, false);
    };
    for (const bool isGone : {true, false}) {
        const GrabPlace place = placeIn(isGone ? std::vector<Part>{under} : std::vector<Part>{});
        CHECK(place.why == GrabPlace::Why::Nothing);
        HeldByTheArm arm(block, isGone ? std::vector<Part>{} : std::vector<Part>{plate});
        const LetGo seen = letGoOf(arm, block, [&] {
            arm.physics.putAt(kArmId, place);
            return std::string();
        });
        CHECK_MSG(seen.isRefused && seen.holdsOn && !seen.said.empty(), std::string(isGone ? "gone: " : "stands there: ") + seen.said);
    }

    test("grab: a thing isn't let go on what another arm pushes away while it comes down, or at most once in 32 times");
    const std::vector<PushedAway> pushed = inThreads<PushedAway>(32, [](size_t i) { return letGoWhileAnotherArmPushesTheSupportAway(i % 2 ? 30 : -30, 0.1 * (i / 2)); });
    int wrong = 0;
    std::string whatWasWrong;
    for (size_t i = 0; i < pushed.size(); ++i) {
        const LetGo& seen = pushed[i].letGo;
        CHECK_MSG(pushed[i].supportMovedMetres > 0.05, std::to_string(i) + ": support moved " + millimetres(pushed[i].supportMovedMetres) + " mm");
        if (whatIsWrongWith(seen).empty()) continue;
        ++wrong;
        whatWasWrong += std::to_string(i) + ": block " + whatIsWrongWith(seen) + " " + seen.said + " | ";
    }
    CHECK_MSG(wrong <= 1, whatWasWrong);
    CHECK(std::any_of(pushed.begin(), pushed.end(), [](const PushedAway& one) { return one.letGo.isRefused; }));

    test("grab: a box that tips in the gripper, because it brushes something on the way down, is put down all the same, or at most once in 12 times held on to");
    const std::vector<LetGo> tipped = inThreads<LetGo>(12, [](size_t i) {
        Part box = usualThing(PartShape::Box, {0.0305, 0.0384, 0.0363});
        box.xMetres = 0.188285;
        box.yMetres = -0.094231;
        box.turnDegrees.z = 66;
        HeldByTheArm arm(box, {standingThere(PartShape::Cylinder, {0.0244, 0.0244, 0.036}, {0.237339, -0.007624, 0}, false)});
        if (!arm.isHeld) return LetGo{};
        turnBy(arm.physics, -(29.8 + 0.04 * i) * kRadiansPerDegree, 1.5);
        letTimePass(arm.physics, 0.5);
        return letGoHere(arm, box);
    });
    for (const LetGo& seen : tipped) CHECK_MSG(whatIsWrongWith(seen).empty() && (seen.isRefused || seen.leanDegrees < 2), seen.said + " " + whatIsWrongWith(seen));
    CHECK(std::count_if(tipped.begin(), tipped.end(), [](const LetGo& seen) { return seen.isRefused; }) <= 1);

    test("grab: a small box that hangs on its side is put down on that side");
    struct Small {
        double wide, high, x, y, turnDegrees;
    };
    const Small kSmall[] = {{29.7, 26.4, 154.6, -1.8, 47}, {32.5, 30.0, 153.9, -6.4, 56}, {30.5, 23.9, 146.2, -9.7, 65}, {32.6, 26.3, 146.6, -8.2, 73},
                            {34.0, 31.2, 150.7, -6.8, 65}, {32.7, 28.8, 148.0, -17.7, 36}, {39.9, 33.8, 150.4, -6.9, 59}, {31.4, 32.4, 146.6, -16.9, 74}};
    struct OnItsSide {
        LetGo letGo;
        double hungDegrees = 0, turnedOverDegrees = 180;
    };
    const std::vector<OnItsSide> hanging = inThreads<OnItsSide>(std::size(kSmall), [&](size_t i) {
        const auto& [wide, high, x, y, turnDegrees] = kSmall[i];
        Part box = usualThing(PartShape::Box, Vec3{wide, wide, high} * 0.001);
        box.xMetres = 0.001 * x;
        box.yMetres = 0.001 * y;
        box.turnDegrees.z = turnDegrees;
        HeldByTheArm arm(box);
        if (!arm.isHeld) return OnItsSide{};
        const auto upInTheBox = [&] {
            const Mat4 at = arm.thingAt();
            return Vec3{at.at(2, 0), at.at(2, 1), at.at(2, 2)};
        };
        const Vec3 hung = upInTheBox();
        OnItsSide seen;
        seen.hungDegrees = degreesFromUpright(arm.thingAt());
        seen.letGo = letGoHere(arm, box);
        seen.turnedOverDegrees = std::acos(std::clamp(dot(hung, upInTheBox()), -1.0, 1.0)) / kRadiansPerDegree;
        return seen;
    });
    const double kOnItsSideDegrees = 90, kMostOffItsSideDegrees = 30, kAnotherSideDegrees = 45;
    int onTheirSide = 0;
    for (size_t i = 0; i < hanging.size(); ++i) {
        const auto& [letGo, hungDegrees, turnedOverDegrees] = hanging[i];
        if (std::fabs(hungDegrees - kOnItsSideDegrees) > kMostOffItsSideDegrees) continue;
        ++onTheirSide;
        const std::string what = "box " + std::to_string(i) + ": " + letGo.said + " " + whatIsWrongWith(letGo) + " ";
        CHECK_MSG(whatIsWrongWith(letGo).empty() && !letGo.isRefused && letGo.saysItStayed, what);
        CHECK_MSG(std::fabs(letGo.leanDegrees - kOnItsSideDegrees) < kMostLeanDegrees && turnedOverDegrees < kAnotherSideDegrees, what + "lies " + number(letGo.leanDegrees) + " degrees from upright, turned over by " + number(turnedOverDegrees));
    }
    CHECK_MSG(onTheirSide > 0, "the grip tips none of " + std::to_string(hanging.size()) + " boxes on its side, so nothing was checked");

    test("grab: a ball is not let go on a slope that it would roll down, however slight");
    const std::vector<double> slopes{0.6, 0.8, 1, 1.5, 2};
    const std::vector<LetGo> onSlopes = inThreads<LetGo>(slopes.size(), [&](size_t i) {
        Part slight = standingThere(PartShape::Box, {0.1, 0.1, 0.04}, to, true);
        slight.turnDegrees.y = slopes[i];
        HeldByTheArm arm(ball, {slight});
        LetGo seen = letGoAQuarterFurther(arm, ball);
        const Vec3 was = placeOf(arm.thingAt());
        letTimePass(arm.physics, 5);
        seen.awayMetres = length(placeOf(arm.thingAt()) - was);
        return seen;
    });
    for (size_t i = 0; i < slopes.size(); ++i) {
        CHECK_MSG(onSlopes[i].wasHeld && whatIsWrongWith({onSlopes[i]}).empty() && onSlopes[i].awayMetres < 0.005, number(slopes[i]) + " degrees: " + onSlopes[i].said + " rolled " + millimetres(onSlopes[i].awayMetres) + " mm");
    }

    test("grab: where what was to carry it stands aside by now, the thing stays in the gripper");
    const std::vector<LetGo> aside = inThreads<LetGo>(3, [&](size_t i) {
        const Vec3 off[] = {{0.051, 0, 0}, {0, 0.055, 0}, {-0.06, 0, 0}};
        const PlaceWish onIt{{to.x, to.y, startScene().layout.floorZ + block.upMetres + 0.04}, std::nullopt};
        HeldByTheArm asItWas(block, {standingThere(PartShape::Box, {0.1, 0.1, 0.04}, to, true)});
        const std::optional<GrabPlace> place = asItWas.physics.lookAtPlace(kArmId, onIt, false);
        HeldByTheArm arm(block, {standingThere(PartShape::Box, {0.1, 0.1, 0.04}, to + off[i], true)});
        if (!place || place->why != GrabPlace::Why::Nothing) return LetGo{};
        return letGoOf(arm, block, [&] {
            arm.physics.putAt(kArmId, *place);
            return std::string();
        });
    });
    for (const LetGo& seen : aside) CHECK_MSG(seen.wasHeld && seen.isRefused && seen.holdsOn && !seen.said.empty(), seen.said + " fell " + millimetres(seen.droppedMetres) + " mm");

    test("grab: over a random heap, a thing is put down where it stays or kept in the gripper, and at most one of 120 falls, which is said");
    const std::vector<LetGo> random = inThreads<LetGo>(120, [](size_t i) {
        std::mt19937 random(3000 + static_cast<unsigned>(i));
        const Trial trial = possibleTrial(3000 + static_cast<unsigned>(i));
        const Vec3 to = aQuarterTurnFrom(trial.thing);
        std::vector<Part> heap;
        for (int k = 1 + random() % 4; k > 0; --k) {
            Part part = randomThing(random);
            part.id = kThingId + k;
            part.isAnchored = random() % 2;
            part.xMetres = to.x + between(random, -0.05, 0.05);
            part.yMetres = to.y + between(random, -0.05, 0.05);
            if (part.isAnchored) part.turnDegrees = {between(random, -60, 60), between(random, -60, 60), between(random, -180, 180)};
            const bool isInTheWay = touchesTheFoldedArm(part) || std::hypot(part.xMetres - trial.thing.xMetres, part.yMetres - trial.thing.yMetres) < 0.15;
            const bool isInAnother = std::any_of(heap.begin(), heap.end(), [&](const Part& other) { return std::hypot(part.xMetres - other.xMetres, part.yMetres - other.yMetres) < (length(part.sizeMetres) + length(other.sizeMetres)) / 2; });
            if (!isInTheWay && !isInAnother) heap.push_back(part);
        }
        LetGo seen = letGoAQuarterFurther(trial.thing, heap);
        seen.what = trial.what + " over " + std::to_string(heap.size());
        return seen;
    });
    const double kHighestSupportMetres = 0.06;
    int held = 0, down = 0, refused = 0, moved = 0, fell = 0;
    for (const LetGo& seen : random) {
        if (!seen.wasHeld) continue;
        ++held;
        ++(seen.isRefused ? refused : seen.saysItStayed ? down : moved);
        const bool isSaidToHaveFallen = !seen.isRefused && !seen.saysItStayed && !whatIsWrongWith(seen).empty() && seen.droppedMetres < kHighestSupportMetres;
        fell += isSaidToHaveFallen;
        CHECK_MSG(isSaidToHaveFallen || whatIsWrongWith(seen).empty(), seen.what + " " + whatIsWrongWith(seen));
    }
    const std::string counts = std::to_string(held) + " held, " + std::to_string(down) + " put down, " + std::to_string(refused) + " refused, " + std::to_string(moved) + " did not stay";
    std::printf("Over random heaps: %s.\n", counts.c_str());
    CHECK_MSG(held >= 80 && down * 100 >= held * 75 && moved * 100 <= held * 3 && fell <= 1, counts + ", " + std::to_string(fell) + " of them fell");

    test("grab: whatever is done in between, a thing over a ball is put down beside it or kept in the gripper");
    for (const Walk& walk : inThreads<Walk>(5 * 5 * 5, letGoInOrder)) CHECK_MSG(walk.wrong.empty(), walk.acts + walk.wrong);
}

struct Taken {
    std::string what, why, said;
    bool isHeld = false, isFree = false, saysItStayed = false;
    double awayMetres = 1, leanDegrees = 180, besideMouseMetres = 1, othersMovedMetres = 0, slippedMetres = 0, offTurnDegrees = 0, landedTurnedDegrees = 0;
};

Taken takenToARandomPlace(unsigned seed) {
    const double kMostAwayMetres = 0.33;
    std::mt19937 random(seed);
    Trial trial = possibleTrial(seed);
    Part block = usualThing(PartShape::Box, {0.05, 0.05, 0.03}), wall = usualThing(PartShape::Box, {0.02, 0.12, 0.15});
    block.id = kThingId + 1;
    wall.id = kThingId + 2;
    wall.isAnchored = true;
    for (Part* const other : {&block, &wall}) {
        do {
            const double away = between(random, 0.12, 0.35), aside = between(random, -M_PI / 2, M_PI / 2);
            other->xMetres = shoulderInRoom().x + away * std::cos(aside);
            other->yMetres = shoulderInRoom().y + away * std::sin(aside);
            other->turnDegrees = {0, 0, between(random, -180, 180)};
        } while (touchesTheFoldedArm(*other) || std::hypot(other->xMetres - trial.thing.xMetres, other->yMetres - trial.thing.yMetres) < 0.13);
    }
    Taken taken;
    taken.what = trial.what;
    HeldByTheArm arm(trial.thing, {block, wall});
    taken.isHeld = arm.isHeld;
    if (!arm.isHeld) return taken;
    const Vec3 shoulder = shoulderInRoom();
    const double away = std::sqrt(between(random, 0, kMostAwayMetres * kMostAwayMetres)), aside = between(random, -M_PI, M_PI);
    const Vec3 at{shoulder.x + away * std::cos(aside), shoulder.y + away * std::sin(aside), startScene().layout.floorZ + trial.thing.upMetres};
    const PlaceWish wish{at, random() % 2 ? std::optional<double>(between(random, -M_PI, M_PI)) : std::nullopt};
    const Mat4 blockBefore = arm.physics.moved().at(block.id);
    const std::optional<GrabPlace> seen = arm.physics.lookAtPlace(kArmId, wish, false);
    if (!seen) return taken;
    if (wish.heading) taken.offTurnDegrees = std::fabs(std::remainder(seen->heading() - *wish.heading, 2 * M_PI)) / kRadiansPerDegree;
    const Vec3 beside = seen->thing.position - at;
    taken.besideMouseMetres = std::hypot(beside.x, beside.y);
    taken.isFree = seen->why == GrabPlace::Why::Nothing;
    taken.why = std::to_string(static_cast<int>(seen->why)) + " at " + millimetres(at.x) + " " + millimetres(at.y);
    if (taken.isFree) arm.physics.putAt(kArmId, *seen);
    if (!taken.isFree) return taken;
    taken.slippedMetres = arm.slippedOnTheWay();
    taken.said = arm.grab().whatWentWrong();
    taken.saysItStayed = arm.grab().hasStayed();
    letTimePass(arm.physics, 1);
    const Mat4 now = arm.thingAt(), goal = physics::matrixOf(seen->thing);
    if (arm.physics.partOfBody(seen->body) != block.id) taken.othersMovedMetres = length(placeOf(arm.physics.moved().at(block.id)) - placeOf(blockBefore));
    taken.awayMetres = length(placeOf(now) - placeOf(goal));
    const auto across = [](const Mat4& of) { return std::atan2(of.at(1, 0), of.at(0, 0)); };
    const bool isRound = trial.thing.shape == PartShape::Ball || trial.thing.shape == PartShape::Cylinder;
    if (!isRound) taken.landedTurnedDegrees = std::fabs(std::remainder(across(now) - across(goal), 2 * M_PI)) / kRadiansPerDegree;
    taken.leanDegrees = std::acos(std::clamp(now.at(0, 2) * goal.at(0, 2) + now.at(1, 2) * goal.at(1, 2) + now.at(2, 2) * goal.at(2, 2), -1.0, 1.0)) / kRadiansPerDegree;
    return taken;
}

void testTakingThingsToChosenPlaces() {
    test("grab: random things are taken to random places, and stand there");
    const double kRightThereMetres = 0.001, kSlipsMetres = 0.01, kTurnedDegrees = 6, kThereMetres = 0.01, kUprightDegrees = 5, kPushedAsideMetres = 0.12, kLeftAloneMetres = 0.005;
    const std::vector<Taken> all = inThreads<Taken>(160, [](size_t i) { return takenToARandomPlace(static_cast<unsigned>(500 + i)); });
    int held = 0, free = 0, exact = 0, there = 0, refused = 0;
    for (const Taken& taken : all) {
        if (!taken.isHeld) continue;
        ++held;
        CHECK_MSG(!taken.why.empty(), taken.what + " is held, and no place is looked at");
        ++(taken.isFree ? free : refused);
        if (!taken.isFree) continue;
        CHECK_MSG(taken.offTurnDegrees < 0.1 && (taken.landedTurnedDegrees < kTurnedDegrees || !taken.saysItStayed), taken.what + ", " + taken.why + " stands turned otherwise");
        exact += taken.besideMouseMetres < kRightThereMetres;
        CHECK_MSG(taken.slippedMetres < kSlipsMetres, taken.what + ", " + taken.why + " moved " + millimetres(taken.slippedMetres) + " mm in the gripper on the way");
        CHECK_MSG(taken.said.empty(), taken.what + ", " + taken.why + ": " + taken.said);
        CHECK_MSG(taken.besideMouseMetres < kPushedAsideMetres, taken.what + ", " + taken.why + " is shown " + millimetres(taken.besideMouseMetres) + " mm beside the mouse");
        CHECK_MSG(taken.othersMovedMetres < kLeftAloneMetres, taken.what + ", " + taken.why + " pushed the block " + millimetres(taken.othersMovedMetres) + " mm");
        const bool isThere = taken.awayMetres < kThereMetres && (taken.leanDegrees < kUprightDegrees || taken.what.rfind("Ball", 0) == 0);
        there += isThere;
        if (!isThere) std::printf("NOT THERE  %s, %s: %s mm away, leans %s\n", taken.what.c_str(), taken.why.c_str(), millimetres(taken.awayMetres).c_str(), number(taken.leanDegrees).c_str());
        CHECK_MSG(!taken.saysItStayed || isThere, taken.what + ", " + taken.why + " is said to be put down, " + millimetres(taken.awayMetres) + " mm away");
    }
    std::printf("Held %d of %zu: %d free places, %d of them right where the mouse points, %d reached, %d others.\n", held, all.size(), free, exact, there, refused);
    CHECK_MSG(held >= 150 && free >= 45 && refused >= 85, std::to_string(held) + " held, " + std::to_string(free) + " free, " + std::to_string(refused) + " not");
    CHECK_MSG(exact * 100 >= free * 70, std::to_string(exact) + " of " + std::to_string(free) + " are right where the mouse points");
    CHECK_MSG(there * 100 >= free * 95, std::to_string(there) + " of " + std::to_string(free) + " are there");
}

void testPuttingSmallThingsBack() {
    test("grab: a small thing can be put back where it stood, unless it slid up so far that the fingers reach as low as it does");
    const double kThereMetres = 0.005, kUprightDegrees = 5, kBesideItMetres = 0.05;
    const int kMostMisplaced = 7, kMostRefused = 4, kMostFallen = 3;
    static const Vec3 kFingertipsInGripper{0, 0, -0.1055};
    struct PutBack {
        std::string what, said;
        bool isHeld = false, isFree = false, saysItStayed = false;
        double tipsAboveItsBottomMetres = 1, awayMetres = 1, leanDegrees = 90;
    };
    const std::vector<PutBack> all = inThreads<PutBack>(320, [](size_t i) {
        std::mt19937 random(900 + static_cast<unsigned>(i));
        const double wide = between(random, 0.008, 0.02), high = between(random, 0.01, 0.02);
        Part thing = usualThing(i % 2 ? PartShape::Box : PartShape::Cylinder, {wide, wide, high});
        const Vec3 shoulder = shoulderInRoom();
        const double away = between(random, 0.14, 0.25), aside = between(random, -1.2, 1.2);
        thing.xMetres = shoulder.x + away * std::cos(aside);
        thing.yMetres = shoulder.y + away * std::sin(aside);
        thing.turnDegrees.z = between(random, -180, 180);
        PutBack seen;
        seen.what = std::string(i % 2 ? "box " : "cylinder ") + millimetres(wide) + " x " + millimetres(high) + " mm at " + millimetres(thing.xMetres) + " " + millimetres(thing.yMetres);
        HeldByTheArm arm(thing);
        seen.isHeld = arm.isHeld;
        if (!arm.isHeld) return seen;
        const Mat4 held = arm.thingAt();
        const double upright = std::fabs(held.at(2, 2)), bottom = held.at(2, 3) - (high * upright + wide * std::sqrt(1 - std::min(1.0, upright * upright))) / 2;
        const Arm& model = startScene().arm;
        seen.tipsAboveItsBottomMetres = transformPoint(forwardKinematics(model.robot, *arm.physics.armJoints())[model.gripperLink], kFingertipsInGripper).z - bottom;
        const Vec3 stood{thing.xMetres, thing.yMetres, startScene().layout.floorZ + thing.upMetres};
        const std::optional<GrabPlace> place = arm.physics.lookAtPlace(kArmId, {stood, std::nullopt}, false);
        seen.isFree = place && place->why == GrabPlace::Why::Nothing;
        if (!seen.isFree) return seen;
        arm.physics.putAt(kArmId, *place);
        arm.waitForTheArm([] {});
        seen.said = arm.grab().whatWentWrong();
        seen.saysItStayed = arm.grab().hasStayed();
        letTimePass(arm.physics, 1);
        const Vec3 now = placeOf(arm.thingAt());
        seen.awayMetres = std::hypot(now.x - stood.x, now.y - stood.y);
        seen.leanDegrees = degreesFromUpright(arm.thingAt());
        return seen;
    });
    int held = 0, slidUp = 0, misplaced = 0, refused = 0, fallen = 0;
    std::string whichWrong;
    for (const PutBack& seen : all) {
        if (!seen.isHeld) continue;
        ++held;
        const bool hasSlidUp = seen.tipsAboveItsBottomMetres < 0;
        slidUp += hasSlidUp;
        const bool isThere = seen.awayMetres < kThereMetres && seen.leanDegrees < kUprightDegrees;
        if (seen.isFree ? seen.said.empty() && seen.saysItStayed && isThere : hasSlidUp) continue;
        const std::string what = seen.isFree ? seen.what + " is " + millimetres(seen.awayMetres) + " mm away and leans " + number(seen.leanDegrees) + ": " + seen.said
                                             : seen.what + " is held, " + millimetres(seen.tipsAboveItsBottomMetres) + " mm above the fingertips, and its own place is refused";
        const bool saysThatItFell = seen.said == "fell out of the gripper.";
        CHECK_MSG(seen.what.rfind("cylinder", 0) == 0 && (!seen.isFree || saysThatItFell || seen.awayMetres < kBesideItMetres), what);
        ++(!seen.isFree ? refused : saysThatItFell ? fallen : misplaced);
        whichWrong += what + " | ";
    }
    CHECK_MSG(misplaced <= kMostMisplaced && refused <= kMostRefused && fallen <= kMostFallen, whichWrong);
    std::printf("%d of %zu small things are held, %d of them slid up, %d cylinders lie or stand elsewhere, %d can't go back, %d fell.\n", held, all.size(), slidUp, misplaced, refused, fallen);
    CHECK_MSG(held >= 310 && slidUp <= 30, std::to_string(held) + " held, " + std::to_string(slidUp) + " slid up");
}

void testPlacesAtTheEdgeOfReach() {
    test("grab: where the arm only just gets its fingers up and off a tall thing, it still puts it there");
    const double kThereMetres = 0.01;
    const struct { PartShape shape; Vec3 size; double x, y; } kOnlyJust[] = {{PartShape::Box, {0.03, 0.03, 0.07}, 0.12, 0.06}, {PartShape::Box, {0.03, 0.03, 0.07}, 0.18, 0.18}, {PartShape::Cylinder, {0.035, 0.035, 0.07}, 0.18, 0.18}, {PartShape::Cup, {0.05, 0.05, 0.06}, 0.27, 0.10}};
    const std::vector<std::string> all = inThreads<std::string>(2 * std::size(kOnlyJust), [&](size_t i) -> std::string {
        const auto& to = kOnlyJust[i / 2];
        Part thing = usualThing(to.shape, to.size);
        thing.xMetres = 0.19;
        thing.yMetres = -0.10;
        thing.turnDegrees.z = i % 2 ? -30 : 0;
        HeldByTheArm arm(thing);
        if (!arm.isHeld) return "isn't held: " + arm.said;
        const std::optional<GrabPlace> place = arm.physics.lookAtPlace(kArmId, {{to.x, to.y, startScene().layout.floorZ + thing.upMetres}, std::nullopt}, false);
        if (!place || place->why != GrabPlace::Why::Nothing) return "is refused";
        arm.physics.putAt(kArmId, *place);
        arm.waitForTheArm([] {});
        letTimePass(arm.physics, 1);
        const double away = length(placeOf(arm.thingAt()) - place->thing.position);
        return away < kThereMetres ? "" : "stands " + millimetres(away) + " mm away";
    });
    for (size_t i = 0; i < all.size(); ++i) CHECK_MSG(all[i].empty(), "thing " + std::to_string(i) + " " + all[i]);
}

void testGoalsWhereTheArmEnds() {
    test("grab: at the edge of its reach the arm lifts a thing only as high as it can, and no goal of a joint jumps");
    const double kMostInAStepDegrees = 0.6;
    struct Lifted {
        std::string what;
        bool isHeld = false;
        double mostInAStepDegrees = 0;
    };
    const std::vector<Lifted> all = inThreads<Lifted>(48, [](size_t i) {
        std::mt19937 random(4700 + static_cast<unsigned>(i));
        const double wide = between(random, 0.02, 0.035), high = between(random, 0.015, 0.03), aside = between(random, -1.2, 1.2);
        Part thing = usualThing(i % 2 ? PartShape::Box : PartShape::Cylinder, {wide, wide, high});
        const Vec3 shoulder = shoulderInRoom();
        const double away = reachPointingDown(0.01).farthestMetres - between(random, 0, 0.025);
        thing.xMetres = shoulder.x + away * std::cos(aside);
        thing.yMetres = shoulder.y + away * std::sin(aside);
        thing.turnDegrees.z = between(random, -180, 180);
        HeldByTheArm arm(thing);
        Lifted seen;
        seen.what = millimetres(wide) + " x " + millimetres(high) + " mm, " + millimetres(away) + " mm away: " + arm.said;
        seen.isHeld = arm.isHeld;
        if (arm.isHeld) putDown(arm);
        seen.mostInAStepDegrees = arm.mostGoalStepDegrees;
        return seen;
    });
    int held = 0;
    for (const Lifted& seen : all) {
        held += seen.isHeld;
        CHECK_MSG(seen.mostInAStepDegrees < kMostInAStepDegrees, seen.what + " a goal jumps by " + number(seen.mostInAStepDegrees) + " degrees");
        CHECK_MSG(seen.isHeld || seen.mostInAStepDegrees == 0, seen.what + " is lost on the way up");
    }
    CHECK_MSG(held >= 20, std::to_string(held) + " held");
}

void testHoldingGently() {
    test("grab: the goal of the jaw is never far ahead of the jaw, so its motor doesn't work at full force for as long as it holds");
    const double kMostAheadDegrees = 6.5, kFirmlyAheadDegrees = 5.5, kMostDrive = 0.65, kHoldsSeconds = 3, kMostAheadOfHeavyDegrees = 11;
    Part can = usualThing(PartShape::Cylinder, {0.03, 0.03, 0.045}), cube = usualThing(PartShape::Box, {0.036, 0.036, 0.036});
    can.densityKgPerM3 = cube.densityKgPerM3 = 7850;
    can.friction = cube.friction = 0.35;
    const std::vector<std::pair<std::string, Part>> things = {
        {"a block", usualThing(PartShape::Box, {0.04, 0.04, 0.04})}, {"a ball", usualThing(PartShape::Ball, {0.04, 0.04, 0.04})},
        {"a can", usualThing(PartShape::Cylinder, {0.032, 0.032, 0.04})}, {"a cup by its rim", usualThing(PartShape::Cup, kWideCup)},
        {"a can of 250 g", can}, {"a metal cube of 366 g", cube}};
    struct Held {
        std::string said;
        bool isHeld = false, isStillHeld = false, hasStayed = false;
        double aheadDegrees = 0, mostAheadDegrees = 0, drive = 0;
    };
    const std::vector<Held> all = inThreads<Held>(things.size(), [&](size_t i) {
        HeldByTheArm arm(inFrontOfTheArm(things[i].second));
        Held seen;
        seen.said = arm.said;
        if (!(seen.isHeld = arm.isHeld)) return seen;
        letTimePass(arm.physics, kHoldsSeconds);
        seen.aheadDegrees = arm.jawAheadDegrees();
        seen.drive = arm.physics.motorLoadsOf(kArmId)[startScene().arm.jointMaps[kGripper].modelJoint];
        turnAQuarter(arm.physics);
        seen.isStillHeld = arm.grab().doing() == Grab::Doing::Holding;
        seen.said = putDown(arm).said;
        seen.hasStayed = arm.grab().hasStayed();
        seen.mostAheadDegrees = arm.mostJawAheadDegrees;
        return seen;
    });
    for (size_t i = 0; i < things.size(); ++i) {
        const auto& [what, thing] = things[i];
        const Held& seen = all[i];
        const bool isHeavy = what == "a metal cube of 366 g";
        CHECK_MSG(seen.isHeld && seen.isStillHeld && seen.hasStayed && seen.said.empty(), what + ": " + seen.said);
        CHECK_MSG(seen.mostAheadDegrees < (isHeavy ? kMostAheadOfHeavyDegrees : kMostAheadDegrees), what + ": " + number(seen.mostAheadDegrees) + " degrees ahead");
        CHECK_MSG(seen.aheadDegrees > kFirmlyAheadDegrees, what + " is held with the goal only " + number(seen.aheadDegrees) + " degrees ahead");
        CHECK_MSG(isHeavy || seen.drive < kMostDrive, what + ": the jaw's motor works at " + number(seen.drive));
    }
}

void testThingsThatLieElsewhere() {
    test("grab: a thing that lies 8 to 10 mm from where the arm thinks it is, in any direction, is still lifted");
    struct Case {
        std::string what;
        Part thing;
        double offMetres;
    };
    const int kWays = 8;
    const double kSurelyLiftedMetres = 0.02;
    const std::vector<Case> cases = {
        {"a block", inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})), 0.01},
        {"a can", inFrontOfTheArm(usualThing(PartShape::Cylinder, {0.034, 0.034, 0.04})), 0.01},
        {"a ball", inFrontOfTheArm(usualThing(PartShape::Ball, {0.024, 0.024, 0.024})), 0.008}};
    for (const Case& each : cases) {
        const HeldByTheArm asPlanned(each.thing);
        CHECK_MSG(asPlanned.isHeld, each.what + ": " + asPlanned.said);
        const std::vector<double> lifted = inThreads<double>(kWays, [&](size_t way) {
            Part elsewhere = each.thing;
            elsewhere.xMetres += each.offMetres * std::cos(2 * M_PI * way / kWays);
            elsewhere.yMetres += each.offMetres * std::sin(2 * M_PI * way / kWays);
            return liftedByTheSameMoves(asPlanned.told, elsewhere);
        });
        for (int way = 0; way < kWays; ++way) CHECK_MSG(lifted[way] > kSurelyLiftedMetres, each.what + " off towards " + std::to_string(360 * way / kWays) + " degrees is lifted " + number(1000 * lifted[way]) + " mm");
    }
}

void testClosingWithoutPushing() {
    test("grab: a thing that lies where the arm thinks it is hardly slides or leans while the gripper closes on it");
    const double kMostSlidMetres = 0.003, kMostLeanDegrees = 4.5;
    const std::vector<std::pair<std::string, Part>> things = {
        {"a block", usualThing(PartShape::Box, {0.03, 0.03, 0.03})}, {"a can", usualThing(PartShape::Cylinder, {0.034, 0.034, 0.04})},
        {"a slender can", usualThing(PartShape::Cylinder, {0.015, 0.015, 0.06})}, {"a slender box", usualThing(PartShape::Box, {0.015, 0.015, 0.06})}};
    for (const auto& [what, thing] : things) {
        const HeldByTheArm arm(inFrontOfTheArm(thing));
        CHECK_MSG(arm.isHeld, what + ": " + arm.said);
        CHECK_MSG(arm.mostSlidMetres < kMostSlidMetres, what + " slides " + number(1000 * arm.mostSlidMetres) + " mm");
        CHECK_MSG(arm.mostLeanDegrees < kMostLeanDegrees, what + " leans " + number(arm.mostLeanDegrees) + " degrees");
    }
}

bool standsAsBefore(const HeldByTheArm& arm, const Part& other) {
    const double kMostPushedMetres = 0.0005, kMostLeanDegrees = 2;
    const Mat4 now = arm.physics.moved().at(other.id);
    return std::hypot(placeOf(now).x - other.xMetres, placeOf(now).y - other.yMetres) < kMostPushedMetres && degreesFromUpright(now) < kMostLeanDegrees;
}

void testBetweenNeighbours() {
    test("grab: a block between four others is still taken where the gripper has little room, and pushes none of them");
    const double kWideMetres = 0.03;
    for (const double gapMetres : {0.016, 0.018, 0.02, 0.024}) {
        for (const double turnDegrees : {0, 20, 45}) {
            Part thing = inFrontOfTheArm(usualThing(PartShape::Box, {kWideMetres, kWideMetres, kWideMetres}));
            thing.turnDegrees.z = turnDegrees;
            std::vector<Part> others;
            for (int side = 0; side < 4; ++side) {
                const double way = (turnDegrees + 90 * side) * kRadiansPerDegree;
                others.push_back(thing);
                others.back().id = kThingId + 1 + side;
                others.back().name = "neighbour " + std::to_string(side);
                others.back().xMetres += (kWideMetres + gapMetres) * std::cos(way);
                others.back().yMetres += (kWideMetres + gapMetres) * std::sin(way);
            }
            const HeldByTheArm arm(thing, others);
            const std::string what = number(1000 * gapMetres) + " mm between them, turned by " + number(turnDegrees) + " degrees";
            CHECK_MSG(arm.isHeld, what + ": " + arm.said);
            for (const Part& other : others) {
                CHECK_MSG(standsAsBefore(arm, other), what + ": " + other.name + " was pushed");
            }
        }
    }
}

void testAmongCloseNeighbours() {
    test("grab: a thing among close neighbours is taken, also where the hand can't move over to it, and no neighbour is pushed");
    struct Standing {
        PartShape shape;
        double wideMetres, highMetres, x, y, turnDegrees;
    };
    const auto partOf = [](const Standing& standing, int number) {
        Part part = usualThing(standing.shape, {standing.wideMetres, standing.wideMetres, standing.highMetres});
        part.id = kThingId + number;
        part.name = "thing " + std::to_string(number);
        part.xMetres = standing.x;
        part.yMetres = standing.y;
        part.turnDegrees.z = standing.turnDegrees;
        return part;
    };
    const PartShape can = PartShape::Cylinder, box = PartShape::Box;
    const std::vector<std::vector<Standing>> places = {
        {{can, 0.02, 0.0237, 0.218, -0.0635, 31.7}, {box, 0.0337, 0.0349, 0.2209, -0.1045, 22.1}, {box, 0.0371, 0.0419, 0.2673, -0.0565, 10.9}, {box, 0.0352, 0.0407, 0.2314, -0.0202, 44.4}, {box, 0.0385, 0.0454, 0.17, -0.0473, 54.3}},
        {{box, 0.0299, 0.0232, 0.1894, -0.1049, 70.2}, {box, 0.021, 0.02, 0.2355, -0.1031, 83.7}, {box, 0.024, 0.048, 0.1758, -0.0639, 3.4}, {box, 0.0252, 0.0293, 0.1348, -0.1224, 50.6}, {box, 0.0331, 0.0484, 0.2139, -0.1506, 87.7}},
        {{can, 0.0236, 0.0224, 0.2305, -0.0553, 57.3}, {box, 0.0298, 0.0476, 0.2488, -0.1034, 70}, {box, 0.0318, 0.0374, 0.2784, -0.0487, 50.3}, {box, 0.0303, 0.0475, 0.227, -0.0114, 51.7}, {box, 0.0317, 0.0497, 0.1873, -0.0558, 65.7}},
        // Here only the old push of 6 mm is free: the hand can't move over to the can.
        {{can, 0.0236, 0.0224, 0.2305, -0.0553, 57.3}, {box, 0.0298, 0.0476, 0.2475, -0.1, 70}, {box, 0.0318, 0.0374, 0.2748, -0.0492, 50.3}, {box, 0.0303, 0.0475, 0.2273, -0.015, 51.7}, {box, 0.0317, 0.0497, 0.1909, -0.0558, 65.7}}};
    for (const std::vector<Standing>& place : places) {
        std::vector<Part> others;
        for (size_t i = 1; i < place.size(); ++i) others.push_back(partOf(place[i], static_cast<int>(i)));
        const HeldByTheArm arm(partOf(place[0], 0), others);
        const std::string what = "among neighbours at x " + number(place[0].x) + ", y " + number(place[0].y);
        CHECK_MSG(arm.isHeld, what + ": " + arm.said);
        for (const Part& other : others) {
            CHECK_MSG(standsAsBefore(arm, other), what + ": " + other.name + " was pushed");
        }
    }
}

// The block is wedged under two lips that nothing can lift, so each try slips, and tall boxes stand on both sides.
struct OpenedAfterAMiss {
    bool isTried = false, hasOpened = false, hasEnded = false;
    double pushedMetres = 0;
};

OpenedAfterAMiss openingAfterAMiss(double gapMetres, double highMetres) {
    Part block = usualThing(PartShape::Box, {0.03, 0.08, 0.03});
    block.xMetres = shoulderInRoom().x + 0.2;
    block.yMetres = shoulderInRoom().y;
    const Vec3 kLip{0.03, 0.02, 0.01}, kBeside{0.03, 0.05, highMetres};
    const double kLipAlongMetres = 0.035, kLipAboveMetres = 0.031;
    std::vector<Part> others;
    const auto add = [&](Vec3 size, Vec3 from, bool isAnchored) {
        others.push_back(usualThing(PartShape::Box, size));
        Part& part = others.back();
        part.id = kThingId + static_cast<int>(others.size());
        part.name = "other " + std::to_string(others.size());
        part.isAnchored = isAnchored;
        part.xMetres = block.xMetres + from.x;
        part.yMetres = block.yMetres + from.y;
        if (isAnchored) part.upMetres = block.upMetres + from.z;
    };
    for (const double side : {1, -1}) add(kLip, {0, side * kLipAlongMetres, kLipAboveMetres}, true);
    for (const double side : {1, -1}) add(kBeside, {side * (0.015 + gapMetres + kBeside.x / 2), 0, 0}, false);
    const SceneLayout layout = sceneWith(block, others);
    const ArmCollision collision(startScene().arm, startScene().meshes, layout);
    ScenePhysics physics;
    physics.leadArm({modelJointsFor(startScene().arm, kFoldedPose), false});
    physics.play(layout);
    letTimePass(physics, 1);
    const std::string refused = physics.grab(*layout.arm(), kThingId, startScene().arm, [&](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); });
    OpenedAfterAMiss seen;
    seen.isTried = refused.empty();
    if (!seen.isTried) return seen;
    const Grab& grab = physics.grabbingOf(kArmId)->grab;
    const double until = physics.seconds() + 60;
    while (grab.isMoving() && physics.seconds() < until) {
        const bool isOpening = grab.doing() == Grab::Doing::Opening;
        seen.hasOpened |= isOpening;
        const Vec3 before[] = {placeOf(physics.moved().at(others[2].id)), placeOf(physics.moved().at(others[3].id))};
        physics.letTimePass(physics::World::kStepSeconds);
        for (int i = 0; isOpening && i < 2; ++i) {
            const Vec3 by = placeOf(physics.moved().at(others[2 + i].id)) - before[i];
            seen.pushedMetres += std::hypot(by.x, by.y);
        }
    }
    seen.hasEnded = !grab.isMoving();
    return seen;
}

void testOpeningAfterAMiss() {
    test("grab: a gripper that missed a thing opens where it has room, and hardly pushes the tall things next door");
    const double kUsuallyPushedMetres = 0.0035, kHighMetres = 0.05, kLeastGapMetres = 0.0585, kFurtherMetres = 0.00025;
    const std::vector<OpenedAfterAMiss> all = inThreads<OpenedAfterAMiss>(12, [&](size_t i) { return openingAfterAMiss(kLeastGapMetres + kFurtherMetres * static_cast<double>(i), kHighMetres); });
    std::vector<double> pushed;
    for (const OpenedAfterAMiss& seen : all) {
        if (!seen.isTried) continue;
        CHECK_MSG(seen.hasOpened && seen.hasEnded, seen.hasOpened ? "the arm still moves after a minute" : "the gripper never opens");
        pushed.push_back(seen.pushedMetres);
    }
    CHECK_MSG(pushed.size() >= 8, "only " + std::to_string(pushed.size()) + " of 12 are tried");
    if (pushed.empty()) return;
    std::sort(pushed.begin(), pushed.end());
    const double middle = pushed[pushed.size() / 2];
    CHECK_MSG(middle < kUsuallyPushedMetres, "the middle one of " + std::to_string(pushed.size()) + " is pushed by " + number(1000 * middle) + " mm");
}

struct SlidWhileItCame {
    std::string said;
    double slidMetres = 0, pushedMetres = 0;
    bool isHeld = false;
};

// The block slides down a smooth board, away from the arm, until a low stop holds it.
SlidWhileItCame grabWhatSlidesOutwards(double awayMetres, double slidesMetres) {
    const double kTiltDegrees = 0.5, kAboveMetres = 0.0003, kStopMetres = 0.004;
    const Vec3 kBoard{0.2, 0.2, 0.01};
    Part block = usualThing(PartShape::Box, {0.03, 0.03, 0.03});
    block.xMetres = shoulderInRoom().x + awayMetres;
    block.yMetres = shoulderInRoom().y;
    Part board = usualThing(PartShape::Box, kBoard), stop = usualThing(PartShape::Box, {kStopMetres, 0.012, kStopMetres});
    board.id = kThingId + 1;
    board.name = "board";
    board.friction = 0;
    stop.id = kThingId + 2;
    stop.name = "stop";
    board.isAnchored = stop.isAnchored = true;
    board.turnDegrees.y = block.turnDegrees.y = kTiltDegrees;
    board.xMetres = block.xMetres;
    board.yMetres = stop.yMetres = block.yMetres;
    const double top = board.upMetres + kBoard.z;
    block.upMetres = top + kBoard.x / 2 * std::sin(kTiltDegrees * kRadiansPerDegree) + kAboveMetres;
    stop.upMetres = top;
    stop.xMetres = block.xMetres + (block.sizeMetres.x + kStopMetres) / 2 + slidesMetres;
    const SceneLayout layout = sceneWith(block, {board, stop});
    const ArmCollision collision(startScene().arm, startScene().meshes, layout);
    ScenePhysics physics;
    physics.leadArm({modelJointsFor(startScene().arm, kFoldedPose), false});
    physics.play(layout);
    letTimePass(physics, 0.05);
    const auto isAt = [&] { return placeOf(physics.moved().at(kThingId)); };
    const Vec3 stood = isAt();
    SlidWhileItCame seen;
    seen.said = physics.grab(*layout.arm(), kThingId, startScene().arm, [&](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); });
    if (!seen.said.empty()) return seen;
    const Grab& grab = physics.grabbingOf(kArmId)->grab;
    const double until = physics.seconds() + 60;
    std::optional<Vec3> lay;
    while (grab.isMoving() && physics.seconds() < until) {
        const Grab::Doing doing = grab.doing();
        const Vec3 now = isAt();
        if (doing == Grab::Doing::GoingThere || doing == Grab::Doing::Leaving) lay = now;
        if (doing == Grab::Doing::GoingThere && seen.pushedMetres == 0) seen.slidMetres = now.x - stood.x;
        if (lay && (doing == Grab::Doing::ComingClose || doing == Grab::Doing::Closing)) seen.pushedMetres = std::max(seen.pushedMetres, std::hypot(now.x - lay->x, now.y - lay->y));
        physics.letTimePass(physics::World::kStepSeconds);
    }
    seen.isHeld = grab.doing() == Grab::Doing::Holding;
    seen.said = grab.whatWentWrong();
    return seen;
}

void testThingsThatSlideOutOfReach() {
    test("grab: a block that slides to the edge of the reach while the arm comes is held, and is pushed by hardly more than 6 mm");
    const double kMostPushedMetres = 0.008, kNearlyMetres = 0.001;
    const std::vector<double> slides{0.004, 0.006, 0.008, 0.01};
    const size_t kPlaces = 6;
    const std::vector<SlidWhileItCame> all =
        inThreads<SlidWhileItCame>(slides.size() * kPlaces, [&](size_t i) { return grabWhatSlidesOutwards(0.238 + 0.001 * static_cast<double>(i % kPlaces), slides[i / kPlaces]); });
    for (size_t i = 0; i < all.size(); ++i) {
        const std::string what = "block " + std::to_string(i) + " slid " + number(1000 * all[i].slidMetres) + " mm and was pushed " + number(1000 * all[i].pushedMetres) + " mm: " + all[i].said;
        CHECK_MSG(std::fabs(all[i].slidMetres - slides[i / kPlaces]) < kNearlyMetres, what);
        CHECK_MSG(all[i].isHeld && all[i].pushedMetres < kMostPushedMetres, what);
    }
}

void testAtTheEdgeOfReach() {
    test("grab: a thing at the edge of the arm's reach is held, or refused before the arm moves, and no goal jumps");
    const double kMostInAStepDegrees = 1.5;
    struct Lying {
        PartShape shape;
        Vec3 size;
        double awayMetres, asideDegrees, turnDegrees;
    };
    const PartShape can = PartShape::Cylinder, box = PartShape::Box;
    std::vector<Lying> things = {
        {box, {0.0230, 0.0424, 0.0284}, 0.2789, 31.6, 35.6}, {box, {0.0369, 0.0579, 0.0154}, 0.2843, 4.8, 36.2},  {can, {0.0286, 0.0286, 0.0222}, 0.2822, 7.9, 67.6},
        {box, {0.0317, 0.0647, 0.0268}, 0.2775, 3.3, -43.7}, {can, {0.0222, 0.0222, 0.0249}, 0.2783, 8.5, 33.5},  {box, {0.0406, 0.0333, 0.0234}, 0.2826, 17.1, 75.2},
        {box, {0.0415, 0.0633, 0.0084}, 0.2886, 1.5, -20.1}, {box, {0.0229, 0.0402, 0.0169}, 0.2820, 38.0, 72.2}, {box, {0.0235, 0.0423, 0.0242}, 0.2795, 26.5, 44.9},
        {can, {0.0265, 0.0265, 0.0131}, 0.2821, -40.6, -83.5}, {can, {0.0399, 0.0399, 0.0269}, 0.2882, -23.3, -42.9}, {box, {0.0188, 0.0513, 0.0158}, 0.2781, -12.9, -29.1}};
    const size_t others = things.size();
    for (const double away : {0.262, 0.27, 0.278, 0.28, 0.281, 0.282, 0.283, 0.284}) things.push_back({box, {0.03, 0.064, 0.009}, away, 0, 0});
    struct Taken {
        std::string said;
        double mostInAStepDegrees = 0;
    };
    const std::vector<Taken> all = inThreads<Taken>(things.size(), [&](size_t i) {
        const Lying& lying = things[i];
        Part thing = usualThing(lying.shape, lying.size);
        thing.xMetres = shoulderInRoom().x + lying.awayMetres * std::cos(lying.asideDegrees * kRadiansPerDegree);
        thing.yMetres = shoulderInRoom().y + lying.awayMetres * std::sin(lying.asideDegrees * kRadiansPerDegree);
        thing.turnDegrees.z = lying.turnDegrees;
        const HeldByTheArm arm(thing);
        return Taken{arm.isHeld ? "" : arm.said.empty() ? "isn't held" : arm.said, arm.mostGoalStepDegrees};
    });
    for (size_t i = 0; i < all.size(); ++i) {
        const bool isRefused = !all[i].said.empty() && all[i].mostInAStepDegrees == 0;
        const std::string what = "thing " + std::to_string(i) + ", " + millimetres(things[i].awayMetres) + " mm away: " + all[i].said;
        CHECK_MSG(all[i].said.empty() || (isRefused && i < others), what);
        CHECK_MSG(all[i].mostInAStepDegrees < kMostInAStepDegrees, what + " a goal jumps by " + number(all[i].mostInAStepDegrees) + " degrees");
    }
}

void testTinyCansStayUpright() {
    test("grab: hardly any tiny light can tips over in the gripper");
    const double kMostLeanDegrees = 45;
    const int kCans = 108, kMostTipped = 12;
    const std::vector<int> isTipped = inThreads<int>(kCans, [&](size_t i) {
        std::mt19937 random(2000 + static_cast<unsigned>(i));
        const double wide = between(random, 0.008, 0.011), high = between(random, 0.01, 0.03), away = between(random, 0.14, 0.25), aside = between(random, -1.2, 1.2);
        Part thing = usualThing(PartShape::Cylinder, {wide, wide, high});
        thing.xMetres = shoulderInRoom().x + away * std::cos(aside);
        thing.yMetres = shoulderInRoom().y + away * std::sin(aside);
        const HeldByTheArm arm(thing);
        return !arm.isHeld || arm.hasSlipped || arm.grab().doing() != Grab::Doing::Holding || degreesFromUpright(arm.thingAt()) > kMostLeanDegrees;
    });
    const auto tipped = std::count(isTipped.begin(), isTipped.end(), 1);
    CHECK_MSG(tipped <= kMostTipped, std::to_string(tipped) + " of " + std::to_string(kCans) + " tip over or fall");
}

void testSecondTryAfterASlip() {
    test("grab: a heavy metal box between slanted fingers is held, if need be at a second try that presses harder");
    const Vec3 kSize{0.045, 0.037, 0.025};
    const double kKg = 0.189, kAwayMetres = 0.227, kGentlyAheadDegrees = 10;
    Part box = usualThing(PartShape::Box, kSize);
    box.densityKgPerM3 = kKg / (kSize.x * kSize.y * kSize.z);
    box.friction = 0.47;
    struct Tried {
        bool isHeld = false, hasSlipped = false;
        double mostAheadDegrees = 0;
        std::string said;
    };
    const std::vector<Tried> all = inThreads<Tried>(60, [&](size_t i) {
        Part turned = box;
        const double bearing = (-60 + 2.0 * i) * kRadiansPerDegree;
        turned.xMetres = shoulderInRoom().x + kAwayMetres * std::cos(bearing);
        turned.yMetres = shoulderInRoom().y + kAwayMetres * std::sin(bearing);
        turned.turnDegrees.z = 34.0 * i;
        const HeldByTheArm arm(turned);
        return Tried{arm.isHeld, arm.hasSlipped, arm.mostJawAheadDegrees, arm.said};
    });
    int slipped = 0;
    for (size_t i = 0; i < all.size(); ++i) {
        CHECK_MSG(all[i].isHeld, std::to_string(i) + ": " + all[i].said);
        CHECK_MSG(!all[i].hasSlipped || all[i].mostAheadDegrees > kGentlyAheadDegrees, std::to_string(i) + ": after a slip " + number(all[i].mostAheadDegrees) + " degrees ahead");
        slipped += all[i].hasSlipped;
    }
    CHECK_MSG(slipped < 12, std::to_string(slipped) + " slipped at the first try");
}

std::set<std::string> makersOf(HeldByTheArm& arm, const std::function<void()>& whatIsDone) {
    const std::filesystem::path file = std::filesystem::temp_directory_path() / ("so101-grab-tests-" + std::to_string(getpid()) + ".txt");
    std::string error;
    CHECK_MSG(arm.physics.record(file, arm.layout, {}, error), error);
    whatIsDone();
    arm.physics.finishRecording();
    std::set<std::string> makers;
    {
        std::ifstream in(file);
        for (std::string line; std::getline(in, line);) {
            if (line.rfind("#w made_by ", 0) == 0) makers.insert(line.substr(line.rfind(' ') + 1));
        }
    }
    std::filesystem::remove(file);
    return makers;
}

void testWhoMovedTheArm() {
    using Makers = std::set<std::string>;
    test("grab: where Grab has left the arm counts as its work until the sliders move it, and they may pass there later");
    HeldByTheArm arm(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})));
    arm.physics.followerIsLedBy = MadeBy::Sliders;
    const std::vector<double> left = *arm.physics.jobs.jointsOf(kArmId);
    std::vector<double> aside = left;
    aside[startScene().arm.jointMaps[0].modelJoint] -= 0.3;
    const auto leadTo = [&](const std::vector<double>& joints) {
        arm.physics.jobs.lead(kArmId, joints);
        letTimePass(arm.physics, 0.5);
    };
    CHECK(arm.isHeld && makersOf(arm, [&] { letTimePass(arm.physics, 0.5); }).count("grab"));
    CHECK(makersOf(arm, [&] { leadTo(aside); }) == Makers{"sliders"});
    CHECK(makersOf(arm, [&] { leadTo(left); }) == Makers{"sliders"});

    HeldByTheArm kept(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})));
    kept.physics.followerIsLedBy = MadeBy::Sliders;
    const std::vector<double> stands = *kept.physics.armJoints();
    const auto leadKept = [&](const std::vector<double>& joints) {
        kept.physics.jobs.lead(kArmId, joints);
        letTimePass(kept.physics, 0.5);
    };
    kept.physics.reset();
    kept.physics.jobs.leadFrom(*kept.layout.arm(), stands);
    CHECK(kept.isHeld && makersOf(kept, [&] { letTimePass(kept.physics, 0.5); }).count("grab"));
    kept.physics.jobs.lead(kArmId, aside);
    CHECK(makersOf(kept, [&] {
        letTimePass(kept.physics, 0.5);
        leadKept(stands);
        leadKept(aside);
    }) == Makers{"sliders"});

    HeldByTheArm wasAside(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})));
    wasAside.physics.followerIsLedBy = MadeBy::Sliders;
    const std::vector<double> stood = *wasAside.physics.armJoints();
    wasAside.physics.reset();
    for (const std::vector<double>& joints : {stood, aside, stood}) {
        wasAside.physics.leadArm({joints, false});
        letTimePass(wasAside.physics, 0.1);
    }
    CHECK(makersOf(wasAside, [&] { letTimePass(wasAside.physics, 0.5); }) == Makers{"sliders"});

    HeldByTheArm played(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})));
    played.physics.followerIsLedBy = MadeBy::Sliders;
    const std::vector<double> before = *played.physics.armJoints();
    const std::filesystem::path moves = std::filesystem::temp_directory_path() / ("so101-grab-moves-" + std::to_string(getpid()) + ".txt");
    std::ofstream(moves) << "# so101-angles v1\n0 1000.0 0 0 0 0 0 0\n1 1000.5 0.5 0 0 0 0 0\n";
    SceneLayout playing = played.layout;
    playing.find(kArmId)->job = {ArmJob::Kind::Recording, "moves"};
    played.physics.reset();
    CHECK(played.physics.jobs.beginUnlessOn(playing, before, startScene().arm, [&](const std::string&) { return moves.string(); }).empty());
    letTimePass(played.physics, 8);
    CHECK(!played.physics.jobs.followerIsPlaying() && played.physics.jobs.followerIsLedByRecording());
    played.physics.jobs.leadFrom(*played.layout.arm(), before);
    CHECK(makersOf(played, [&] { letTimePass(played.physics, 0.5); }).count("grab"));
    std::filesystem::remove(moves);

    for (int steps = 0; steps < 6; ++steps) {
        HeldByTheArm opening(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})));
        CHECK(opening.isHeld && opening.physics.letGo(kArmId).empty());
        opening.physics.followerIsLedBy = MadeBy::Sliders;
        while (opening.grab().isMoving() && opening.grab().doing() != Grab::Doing::Opening) opening.physics.letTimePass(physics::World::kStepSeconds);
        for (int step = 0; step < steps; ++step) opening.physics.letTimePass(physics::World::kStepSeconds);
        const std::vector<double> now = *opening.physics.armJoints();
        opening.physics.reset();
        opening.physics.jobs.leadFrom(*opening.layout.arm(), now);
        CHECK_MSG(makersOf(opening, [&] { letTimePass(opening.physics, 0.5); }).count("grab"), number(steps) + " steps after it began to open");
    }
}

void testWhoMadeAPoseAfterReset() {
    test("grab: after Reset the arm stands as it was placed, and nothing of Grab is left in what is recorded or kept");
    HeldByTheArm arm(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})));
    CHECK(arm.isHeld);
    arm.physics.reset();
    arm.physics.play(arm.layout);
    CHECK(makersOf(arm, [&] { letTimePass(arm.physics, 0.5); }) == std::set<std::string>{"nothing"});
    CHECK(arm.physics.asItIsNow(arm.layout).arm()->jointsMadeBy == MadeBy::Sliders);

    HeldByTheArm atOnce(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})));
    CHECK(atOnce.isHeld);
    atOnce.physics.reset();
    CHECK(makersOf(atOnce, [&] {
        atOnce.physics.play(atOnce.layout);
        letTimePass(atOnce.physics, 0.5);
    }) == std::set<std::string>{"nothing"});
}

struct ChoosingWithAHeldBlock {
    explicit ChoosingWithAHeldBlock(const std::vector<Part>& more = {}) : arm(inFrontOfTheArm(usualThing(PartShape::Box, {0.03, 0.03, 0.03})), more), chooser(arm.physics) { chooser.begin(kArmId, kThingId); }

    void showAPicture() {
        now += kPictureSeconds;
        arm.physics.letTimePass(kPictureSeconds);
        chooser.follow(arm.layout, arm.collision, now);
    }
    void waitForTheCheck() {
        for (int picture = 0; picture < 2000 && chooser.isOn() && !(chooser.place() && chooser.place()->isChecked); ++picture) {
            showAPicture();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    void waitForTheArmToGo() {
        for (int picture = 0; picture < 500 && !arm.grab().isMoving(); ++picture) {
            showAPicture();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    Vec3 aside(double x, double y) const { return {arm.layout.arm()->xMetres + x, arm.layout.arm()->yMetres + y, startScene().layout.floorZ + arm.layout.find(kThingId)->upMetres}; }
    void clickAt(Vec3 at) {
        chooser.pointAt(at);
        chooser.takeThere(arm.layout);
    }

    HeldByTheArm arm;
    PlaceChooser chooser;
    double now = 0;
};

double levelDistance(const std::optional<physics::Pose>& goal, Vec3 at) { return goal ? std::hypot(goal->position.x - at.x, goal->position.y - at.y) : 1; }

void testClicksBeforeTheCheck() {
    const double kThereMetres = 0.001;
    test("grab: a click before the place is checked in full waits for that, and then the arm goes there");
    {
        ChoosingWithAHeldBlock block;
        const Vec3 there = block.aside(0.17, 0.13);
        block.clickAt(there);
        CHECK(block.arm.isHeld && block.chooser.isOn() && !block.arm.grab().isMoving());
        block.waitForTheArmToGo();
        CHECK(!block.chooser.isOn() && levelDistance(block.arm.grab().chosenPlace(), there) < kThereMetres);
    }

    test("grab: a second click elsewhere before that is the one that counts");
    {
        ChoosingWithAHeldBlock block;
        const Vec3 there = block.aside(0.15, -0.14);
        block.clickAt(block.aside(0.17, 0.13));
        block.showAPicture();
        block.clickAt(there);
        block.waitForTheArmToGo();
        CHECK(levelDistance(block.arm.grab().chosenPlace(), there) < kThereMetres);
    }

    test("grab: a click on a place that the full check moves beside goes nowhere before it was shown, and then a second click goes there");
    {
        const double kLeastBesideMetres = 0.02, kMostBesideMetres = 0.065;
        const Vec3 there{0.18, 0.11, 0};
        Part ball = standingThere(PartShape::Ball, {0.03, 0.03, 0.03}, there, false);
        ChoosingWithAHeldBlock block({ball});
        const Vec3 onIt = block.aside(there.x, there.y) + Vec3{0, 0, ball.sizeMetres.z};
        block.clickAt(onIt);
        block.waitForTheCheck();
        for (int picture = 0; picture < 50; ++picture) block.showAPicture();
        CHECK(block.chooser.isOn() && !block.arm.grab().isMoving() && block.chooser.place() && block.chooser.place()->isFree);
        if (!block.chooser.place()) return;
        const Part shown = block.chooser.place()->thing;
        const double beside = std::hypot(shown.xMetres - onIt.x, shown.yMetres - onIt.y);
        CHECK_MSG(beside > kLeastBesideMetres && beside < kMostBesideMetres && std::fabs(beside - block.chooser.place()->besideMetres) < kThereMetres, number(beside) + " " + number(block.chooser.place()->besideMetres));
        block.clickAt(onIt);
        block.waitForTheArmToGo();
        CHECK(!block.chooser.isOn() && levelDistance(block.arm.grab().chosenPlace(), {shown.xMetres, shown.yMetres, 0}) < kThereMetres);
    }

    test("grab: pause, R, or the end of choosing takes back a click that still waits");
    const auto staysAfter = [](const std::function<void(ChoosingWithAHeldBlock&)>& takeBack) {
        ChoosingWithAHeldBlock block;
        block.clickAt(block.aside(0.17, 0.13));
        takeBack(block);
        for (int picture = 0; picture < 100; ++picture) {
            block.showAPicture();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return block.arm.isHeld && block.arm.grab().doing() == Grab::Doing::Holding && !block.arm.grab().isMoving();
    };
    CHECK(staysAfter([](ChoosingWithAHeldBlock& block) { block.arm.physics.pause(); }));
    CHECK(staysAfter([](ChoosingWithAHeldBlock& block) { block.chooser.turn(); }));
    CHECK(staysAfter([](ChoosingWithAHeldBlock& block) { block.chooser.end(); }));

    test("grab: Enter puts it down right below without holding up a picture, also where the mouse points nowhere");
    {
        ChoosingWithAHeldBlock block;
        const Vec3 hung = placeOf(block.arm.thingAt());
        block.chooser.takeRightHere();
        CHECK(block.chooser.isOn() && !block.arm.grab().isMoving());
        block.waitForTheArmToGo();
        CHECK(!block.chooser.isOn() && block.arm.grab().doing() == Grab::Doing::TurningDown && levelDistance(block.arm.grab().chosenPlace(), hung) < kThereMetres);
    }

    test("grab: a block is put onto a much narrower support, where that is clicked");
    for (const auto& [shape, wide, deep] : {std::tuple{PartShape::Box, 0.009, 0.05}, {PartShape::Box, 0.05, 0.009}, {PartShape::Cylinder, 0.012, 0.012}}) {
        const double kHighMetres = 0.035;
        const Vec3 shoulder = shoulderInRoom();
        Part support = standingThere(shape, {wide, deep, kHighMetres}, {shoulder.x + 0.18, shoulder.y - 0.12, 0}, true);
        ChoosingWithAHeldBlock block({support});
        block.clickAt({support.xMetres, support.yMetres, block.aside(0, 0).z + kHighMetres});
        block.waitForTheArmToGo();
        block.arm.waitForTheArm([] {});
        letTimePass(block.arm.physics, 1);
        const Vec3 stands = placeOf(block.arm.thingAt());
        const double away = std::hypot(stands.x - support.xMetres, stands.y - support.yMetres), above = heightOfThing(block.arm.physics) - block.aside(0, 0).z - 0.03 / 2;
        CHECK_MSG(away < 0.003 && std::fabs(above - kHighMetres) < 0.002, number(1000 * wide) + " mm wide: " + millimetres(away) + " mm away, " + millimetres(above) + " mm high");
    }

    test("grab: in every order of Enter, a click, R, pause, play and Esc, the arm goes only where the last of them sends it");
    enum class Does { Enter, Click, Turn, Pause, Play, End };
    const int kActions = 6, kSteps = 3, kOrders = kActions * kActions * kActions;
    const std::vector<std::string> wrong = inThreads<std::string>(3 * kOrders, [&](size_t order) {
        const bool isClickUnderWay = order / kOrders == 1, isEnterUnderWay = order / kOrders == 2;
        order %= kOrders;
        ChoosingWithAHeldBlock block;
        const Vec3 hung = placeOf(block.arm.thingAt()), there = block.aside(0.17, 0.13), elsewhere = block.aside(0.15, -0.12);
        std::string did = isClickUnderWay ? "while a click elsewhere is checked: " : isEnterUnderWay ? "while Enter is checked: " : "";
        std::optional<Vec3> goal;
        bool isOn = true, isPlaying = true;
        if (isClickUnderWay) block.clickAt(elsewhere);
        if (isEnterUnderWay) block.chooser.takeRightHere();
        if (isClickUnderWay || isEnterUnderWay) {
            goal = isClickUnderWay ? elsewhere : hung;
            block.showAPicture();
            if (block.arm.grab().isMoving()) return did + "went before the check was read";
        }
        for (int step = 0; step < kSteps; ++step, order /= kActions) {
            const Does does = static_cast<Does>(order % kActions);
            did += std::string(1, "ecrPpx"[order % kActions]);
            switch (does) {
                case Does::Enter:
                    if (isPlaying) block.chooser.takeRightHere();
                    if (isPlaying && isOn) goal = hung;
                    break;
                case Does::Click:
                    if (isPlaying) block.clickAt(there);
                    if (isPlaying && isOn) goal = there;
                    break;
                case Does::Turn:
                    block.chooser.turn();
                    goal.reset();
                    break;
                case Does::Pause:
                    block.arm.physics.pause();
                    block.showAPicture();
                    isPlaying = false;
                    goal.reset();
                    break;
                case Does::Play:
                    block.arm.physics.play(block.arm.layout);
                    isPlaying = true;
                    break;
                case Does::End:
                    block.chooser.end();
                    isOn = false;
                    goal.reset();
                    break;
            }
        }
        for (int picture = 0; picture < (goal ? 2000 : 60) && !block.arm.grab().isMoving(); ++picture) {
            block.showAPicture();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (!goal) return block.arm.grab().isMoving() ? did + " goes, though nothing sends it" : "";
        if (!block.arm.grab().isMoving()) return did + " goes nowhere";
        return levelDistance(block.arm.grab().chosenPlace(), *goal) < kThereMetres ? "" : did + " goes elsewhere";
    });
    for (const std::string& one : wrong) CHECK_MSG(one.empty(), one);

    test("grab: a turn asked for while no place is shown is there once one is, and is kept from then on");
    ChoosingWithAHeldBlock block;
    const Vec3 here = block.aside(0.14, -0.13), beside = block.aside(0.15, -0.12);
    const auto turnAt = [&](Vec3 at) {
        block.chooser.pointAt(at);
        block.waitForTheCheck();
        CHECK(block.chooser.place() && block.chooser.place()->isChecked);
        return block.chooser.place() ? block.chooser.place()->thing.turnDegrees.z : 0;
    };
    const auto turnedBy = [](double from, double to) { return std::remainder(to - from, 360); };
    const double before = turnAt(here);
    block.chooser.pointAt(std::nullopt);
    block.showAPicture();
    CHECK(!block.chooser.place());
    block.chooser.turn();
    const double after = turnAt(here);
    CHECK_MSG(std::fabs(turnedBy(before, after) - 90) < 1, number(before) + " " + number(after));
    CHECK(std::fabs(turnedBy(after, turnAt(beside))) < 1);
}

struct PastTheShoulder {
    std::string what, said;
    bool isFree = false, isThere = false;
    double slippedMetres = 0;
};

void testCarryingWideThingsPastTheArm() {
    test("grab: a wide cup is carried around the arm's own shoulder, not into it");
    const double kSlipsMetres = 0.005;
    const int kAsides = 9, kHeadings = 8, kAways = 2;
    const std::vector<PastTheShoulder> all = inThreads<PastTheShoulder>(kAsides * kHeadings * kAways, [&](size_t i) {
        Part cup = usualThing(PartShape::Cup, {0.095, 0.095, 0.065});
        cup.xMetres = 0.19;
        cup.yMetres = -0.10;
        cup.turnDegrees.z = -30;
        const double away = i % kAways ? 0.13 : 0.105, aside = (60 + 15.0 * (i / kAways % kAsides)) * kRadiansPerDegree;
        const double heading = 2 * M_PI * (i / kAways / kAsides) / kHeadings;
        PastTheShoulder seen;
        HeldByTheArm arm(cup);
        const Vec3 shoulder = shoulderInRoom();
        const Vec3 at{shoulder.x + away * std::cos(aside), shoulder.y + away * std::sin(aside), startScene().layout.floorZ + cup.upMetres};
        seen.what = millimetres(at.x) + " " + millimetres(at.y) + " turned " + number(heading / kRadiansPerDegree);
        if (!arm.isHeld) return seen;
        const std::optional<GrabPlace> place = arm.physics.lookAtPlace(kArmId, {at, heading}, false);
        seen.isFree = place && place->why == GrabPlace::Why::Nothing;
        if (!seen.isFree) return seen;
        arm.physics.putAt(kArmId, *place);
        seen.slippedMetres = arm.slippedOnTheWay();
        seen.said = arm.grab().whatWentWrong();
        letTimePass(arm.physics, 1);
        seen.isThere = length(placeOf(arm.thingAt()) - place->thing.position) < 0.01;
        return seen;
    });
    int free = 0;
    for (const PastTheShoulder& seen : all) {
        free += seen.isFree;
        CHECK_MSG(seen.isThere == seen.isFree, seen.what + ": it doesn't stand there");
        CHECK_MSG(seen.slippedMetres < kSlipsMetres && seen.said.empty(), seen.what + ": " + millimetres(seen.slippedMetres) + " mm " + seen.said);
    }
    std::printf("%d of %zu places beside the shoulder are free.\n", free, all.size());
    CHECK_MSG(free >= 10, std::to_string(free));
}

void testGrab() {
    test("grab: it takes hold of things that lie around it, and says no to those it can't take");
    const auto [held, refused] = runAll(200, 50, 1);
    CHECK_MSG(held.right * 100 >= held.of * 95, std::to_string(held.right) + " of " + std::to_string(held.of));
    CHECK_MSG(refused.right == refused.of, std::to_string(refused.right) + " of " + std::to_string(refused.of));

    test("grab: stopped at any moment, it says that it holds a thing if that hangs in the gripper, and only then");
    const Count told = stopAtRandomMoments(150, 1);
    CHECK_MSG(told.right == told.of, std::to_string(told.right) + " of " + std::to_string(told.of));

    test("grab: a thing that slips for a moment is said to be held again once it is caught, and not if it falls");
    const Count caught = loosenAtRandom(60, 1);
    CHECK_MSG(caught.right == caught.of, std::to_string(caught.right) + " of " + std::to_string(caught.of));

    testGrabOfCups();
    testPuttingDownWideThings();
    testPuttingDownWhereItStays();
    testTakingThingsToChosenPlaces();
    testPuttingSmallThingsBack();
    testPlacesAtTheEdgeOfReach();
    testGoalsWhereTheArmEnds();
    testHoldingGently();
    testThingsThatLieElsewhere();
    testClosingWithoutPushing();
    testBetweenNeighbours();
    testAmongCloseNeighbours();
    testOpeningAfterAMiss();
    testThingsThatSlideOutOfReach();
    testAtTheEdgeOfReach();
    testTinyCansStayUpright();
    testSecondTryAfterASlip();
    testCarryingWideThingsPastTheArm();
    testClicksBeforeTheCheck();
    testWhoMovedTheArm();
    testWhoMadeAPoseAfterReset();
}

int runGrabTrials(int things, int impossible, unsigned seed) {
    for (const double high : {0.02, 0.05}) {
        std::printf("Things %.0f cm high lie from %.0f to %.0f mm away from the shoulder.\n", 100 * high,
                    1000 * reachOver(high).nearestMetres, 1000 * reachOver(high).farthestMetres);
    }
    const auto [held, refused] = runAll(things, impossible, seed);
    std::printf("%d of %d were lifted 10 cm and held. %d of %d others got a no, and the arm stood still.\n", held.right,
                held.of, refused.right, refused.of);
    return held.right * 100 >= held.of * 95 && refused.right == refused.of ? 0 : 1;
}

void printWhereGrabReaches() {
    for (const double tipsAboveTable : {0.0025, 0.01, 0.03, 0.05, 0.09}) {
        const Reach reach = reachPointingDown(tipsAboveTable);
        std::printf("tips %.1f cm above the table: from %.0f to %.0f mm away from the shoulder\n", 100 * tipsAboveTable,
                    1000 * reach.nearestMetres, 1000 * reach.farthestMetres);
    }
}
