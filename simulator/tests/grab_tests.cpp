#include "grab_tests.h"

#include <atomic>
#include <mutex>
#include <random>

#include "app/arm_session.h"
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
    const Sliders sliders;
    for (int k = kLift; k <= kFlex; ++k) {
        if (!(pose[k] > sliders.low[k] + kMarginRadians && pose[k] < sliders.high[k] - kMarginRadians)) return false;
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
        for (int centimetres = 0; centimetres <= 6; ++centimetres) {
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
    const PartShape shapes[] = {PartShape::Box, PartShape::Ball, PartShape::Cylinder};
    thing.shape = shapes[random() % 3];
    thing.name = thing.shape == PartShape::Box ? "Block" : thing.shape == PartShape::Ball ? "Ball" : "Cylinder";
    const double side = between(random, 0.02, 0.05);
    thing.sizeMetres = {side, side, side};
    if (thing.shape != PartShape::Ball) {
        thing.sizeMetres = {between(random, 0.02, 0.05), between(random, 0.02, 0.05), between(random, 0.02, 0.05)};
        if (thing.shape == PartShape::Cylinder) thing.sizeMetres.y = thing.sizeMetres.x;
    }
    giveUsualMaterial(thing);
    thing.upMetres = startScene().layout.arm()->upMetres;
    const bool liesOnItsSide = thing.shape != PartShape::Ball && random() % 3 == 0;
    if (liesOnItsSide) thing.turnDegrees = {90, 0, 0};
    thing.turnDegrees.z = between(random, -180, 180);
    return thing;
}

std::string millimetres(double metres) { return number(std::round(1000 * metres)); }

Trial possibleTrial(unsigned seed) {
    std::mt19937 random(seed);
    Trial trial;
    Part& thing = trial.thing;
    thing = randomThing(random);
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
    trial.what = thing.name + " " + millimetres(thing.sizeMetres.x) + " x " + millimetres(thing.sizeMetres.y) + " x " +
                 millimetres(thing.sizeMetres.z) + " mm, " + millimetres(away) + " mm away at " +
                 number(std::round(aside / kRadiansPerDegree)) + " deg, turned " +
                 number(std::round(thing.turnDegrees.x)) + ", " + number(std::round(thing.turnDegrees.z));
    return trial;
}

Trial impossibleTrial(unsigned seed) {
    Trial trial = possibleTrial(seed + 100000);
    std::mt19937 random(seed + 200000);
    Part& thing = trial.thing;
    trial.isPossible = false;
    if (random() % 2) {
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

SceneLayout sceneWith(const Part& thing) {
    SceneLayout layout = startScene().layout;
    for (Part& part : layout.parts) {
        if (part.shape == PartShape::Table) {
            part.sizeMetres.x = 1.2;
            part.xMetres = 0.25;
        }
    }
    layout.parts.push_back(thing);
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
    const Sliders sliders;
    const std::vector<double> atLow = modelJointsFor(arm, sliders.low), atHigh = modelJointsFor(arm, sliders.high);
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
    if (thing.shape == PartShape::Cylinder) below = std::hypot(up(0), up(1)) * half.x + up(2) * half.z;
    return at.at(2, 3) - below - table;
}

struct Stopped {
    std::string during;
    bool isRefused = false;
    bool saysItHolds = false;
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
    return stopped;
}

struct Count {
    int right = 0, of = 0;
};

std::vector<Outcome> outcomesOf(const std::vector<Trial>& trials) {
    std::vector<Outcome> outcomes(trials.size());
    std::atomic<size_t> next{0};
    std::vector<std::thread> threads;
    const int kThreads = 6;
    for (int i = 0; i < kThreads; ++i) {
        threads.emplace_back([&] {
            for (size_t k = next++; k < trials.size(); k = next++) outcomes[k] = run(trials[k]);
        });
    }
    for (std::thread& thread : threads) thread.join();
    return outcomes;
}

bool isAsItShouldBe(const Trial& trial, const Outcome& outcome) {
    if (trial.isPossible) return outcome.isHeld && outcome.liftedMetres > 0.1;
    return !outcome.said.empty() && outcome.seconds == 0 && outcome.armMovedDegrees < 0.1;
}

std::pair<Count, Count> runAll(int things, int impossible, unsigned seed) {
    std::vector<Trial> trials;
    for (int i = 0; i < things; ++i) trials.push_back(possibleTrial(seed * 1000 + i));
    for (int i = 0; i < impossible; ++i) trials.push_back(impossibleTrial(seed * 1000 + i));
    const std::vector<Outcome> outcomes = outcomesOf(trials);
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

struct Loosened {
    bool wasHeld = false, wasLost = false, saysItHolds = false;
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
    return loosened;
}

Count loosenAtRandom(int things, unsigned seed) {
    const double kOnTheTableMetres = 0.0005, kUpMetres = 0.002;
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
        const bool isWrong = (one.saysItHolds && one.metresAboveTable < kOnTheTableMetres) || (!one.saysItHolds && isUp);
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
    const double kLongestSeconds = 14, kOnTheTableMetres = 0.0005, kUpMetres = 0.002;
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
        const bool isWrong = (stopped.saysItHolds && stopped.metresAboveTable < kOnTheTableMetres) ||
                             (!stopped.saysItHolds && stopped.metresAboveTable > kUpMetres) || !stopped.wrongOnTheWay.empty();
        ++right.of;
        right.right += !isWrong;
        if (!isWrong) continue;
        std::printf("NOT  %d | stopped after %.1f s while %s: says it holds: %d, %.1f mm above the table. %s\n", k, after[k],
                    stopped.during.c_str(), stopped.saysItHolds, 1000 * stopped.metresAboveTable, stopped.wrongOnTheWay.c_str());
    }
    return right;
}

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
