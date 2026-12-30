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
    const Mat4 at = worldFromPart(*startScene().layout.arm(), startScene().layout.floorZ) * links[arm.robot.joints[arm.jointMaps[0].modelJoint].child];
    return {at.at(0, 3), at.at(1, 3), at.at(2, 3)};
}

struct Reach {
    double nearestMetres = 1, farthestMetres = 0;
};
Reach reachPointingDown(double tipsAboveTable) {
    const Arm& arm = startScene().arm;
    const Sliders sliders;
    const Mat4 base = worldFromPart(*startScene().layout.arm(), startScene().layout.floorZ);
    const Vec3 shoulder = shoulderInRoom();
    const double kEvery = 1.0;
    Reach reach;
    for (double lift = -100; lift <= 100; lift += kEvery) {
        for (double elbow = -96; elbow <= 96; elbow += kEvery) {
            Pose pose{};
            pose[1] = lift * kRadiansPerDegree;
            pose[2] = elbow * kRadiansPerDegree;
            const std::vector<double> straight = modelJointsFor(arm, pose);
            const double model = (straight[arm.jointMaps[1].modelJoint] + straight[arm.jointMaps[2].modelJoint]);
            std::vector<double> joints = straight;
            joints[arm.jointMaps[3].modelJoint] = M_PI / 2 - model;
            pose[3] = poseValueFor(arm, 3, joints);
            bool isWithin = true;
            for (int k = 1; k < 4; ++k) isWithin &= pose[k] > sliders.low[k] + 0.02 && pose[k] < sliders.high[k] - 0.02;
            if (!isWithin) continue;
            const Mat4 gripper = base * forwardKinematics(arm.robot, joints)[arm.gripperLink];
            if (std::fabs(gripper.at(2, 3) - 0.1055 - tipsAboveTable - startScene().layout.arm()->upMetres - startScene().layout.floorZ) > 0.003) continue;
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
        for (int centimetres = 0; centimetres <= 6; ++centimetres) all.push_back(reachPointingDown(centimetres / 100.0 + 0.01));
        return all;
    }();
    return byCentimetre[static_cast<size_t>(std::ceil(heightMetres * 100 - 1e-9))];
}

double between(std::mt19937& random, double low, double high) { return low + (high - low) * (random() / 4294967296.0); }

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

Trial possibleTrial(unsigned seed) {
    std::mt19937 random(seed);
    Trial trial;
    Part& thing = trial.thing;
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
    if (thing.shape != PartShape::Ball && random() % 3 == 0) thing.turnDegrees = {90, 0, 0};
    thing.turnDegrees.z = between(random, -180, 180);
    const double high = thing.turnDegrees.x == 0 ? thing.sizeMetres.z : thing.sizeMetres.y;
    const Reach& reach = reachOver(high);
    const Vec3 shoulder = shoulderInRoom();
    double away = 0, aside = 0;
    do {
        away = std::sqrt(between(random, reach.nearestMetres * reach.nearestMetres, reach.farthestMetres * reach.farthestMetres));
        aside = between(random, -100, 100) * kRadiansPerDegree;
        thing.xMetres = shoulder.x + away * std::cos(aside);
        thing.yMetres = shoulder.y + away * std::sin(aside);
    } while (touchesTheFoldedArm(thing));
    trial.what = thing.name + " " + number(std::round(1000 * thing.sizeMetres.x)) + " x " + number(std::round(1000 * thing.sizeMetres.y)) +
                 " x " + number(std::round(1000 * thing.sizeMetres.z)) + " mm, " + number(std::round(1000 * away)) + " mm away at " +
                 number(std::round(aside / kRadiansPerDegree)) + " deg, turned " + number(std::round(thing.turnDegrees.x)) + ", " +
                 number(std::round(thing.turnDegrees.z));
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
        trial.what = "too far, " + number(std::round(1000 * away)) + " mm, " + trial.what;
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
    const auto depth = [&](const std::vector<double>& at) { return collision.penetrationWithMarginMetres(at); };
    const Vec3 tip = tipPosition(arm, forwardKinematics(arm.robot, joints));
    std::vector<double> goalJoints = joints;
    solveIk(arm.robot, goalJoints, chain, arm.tipLink, tip + Vec3{0, 0, metres}, 200, depth);
    Pose goal = moved.pose;
    for (int k = 0; k < kIkJointCount; ++k) goal[k] = poseValueFor(arm, k, goalJoints);
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) {
        stepToward(moved, goal, kPictureSeconds, [&](const Pose& pose) { return depth(modelJointsFor(arm, pose)); });
        physics.jobs.lead(kArmId, modelJointsFor(arm, moved.pose));
        physics.letTimePass(kPictureSeconds);
    }
}

Outcome run(const Trial& trial) {
    const double kLongestSeconds = 40;
    const SceneWithArm& scene = startScene();
    const SceneLayout layout = sceneWith(trial.thing);
    const ArmCollision collision(scene.arm, scene.meshes, layout);
    const std::vector<double> folded = modelJointsFor(scene.arm, kFoldedPose);
    ArmCollision itself = collision;
    itself.ignoreContactsAlreadyIn(forwardKinematics(scene.arm.robot, folded));
    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(layout);
    for (int i = 0; i < 30; ++i) physics.letTimePass(kPictureSeconds);
    const std::vector<double> before = *physics.armJoints();
    const double at = physics.moved().at(kThingId).at(2, 3);
    const auto selfDepth = [&](const std::vector<Mat4>& links) { return itself.selfPenetrationWithMarginMetres(links); };
    Outcome outcome;
    outcome.said = physics.grab(*layout.arm(), kThingId, scene.arm, selfDepth);
    const double began = physics.seconds();
    while (physics.grabbingOf(kArmId) && physics.grabbingOf(kArmId)->grab.isMoving() && physics.seconds() < began + kLongestSeconds) {
        physics.letTimePass(kPictureSeconds);
    }
    outcome.seconds = physics.seconds() - began;
    const Grabbing* const grabbing = physics.grabbingOf(kArmId);
    if (grabbing && outcome.said.empty()) outcome.said = grabbing->grab.whatWentWrong();
    const bool isHeld = grabbing && grabbing->grab.doing() == Grab::Doing::Holding;
    if (isHeld) {
        const double now = physics.moved().at(kThingId).at(2, 3);
        liftAsWithTheBall(physics, itself, at + 0.115 - now, 3);
        for (int i = 0; i < 180; ++i) physics.letTimePass(kPictureSeconds);
        outcome.isHeld = physics.grabbingOf(kArmId)->grab.doing() == Grab::Doing::Holding;
    } else if (!trial.isPossible) {
        for (int i = 0; i < 60; ++i) physics.letTimePass(kPictureSeconds);
    }
    outcome.liftedMetres = physics.moved().at(kThingId).at(2, 3) - at;
    outcome.armMovedDegrees = degreesApart(before, *physics.armJoints());
    return outcome;
}

struct Count {
    int right = 0, of = 0;
};

std::pair<Count, Count> runAll(int things, int impossible, unsigned seed, bool tellsMore) {
    std::vector<Trial> trials;
    for (int i = 0; i < things; ++i) trials.push_back(possibleTrial(seed * 1000 + i));
    for (int i = 0; i < impossible; ++i) trials.push_back(impossibleTrial(seed * 1000 + i));
    startScene();
    reachOver(0.05);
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
    Count held, refused;
    for (size_t i = 0; i < trials.size(); ++i) {
        const Trial& trial = trials[i];
        const Outcome& outcome = outcomes[i];
        const bool isRight = trial.isPossible ? outcome.isHeld && outcome.liftedMetres > 0.1
                                              : !outcome.said.empty() && outcome.seconds == 0 && outcome.armMovedDegrees < 0.1;
        Count& count = trial.isPossible ? held : refused;
        ++count.of;
        count.right += isRight;
        if (isRight && !tellsMore) continue;
        std::printf("%s %s | %s: held %d, lifted %.0f mm, %.1f s, arm moved %.1f deg. %s\n", isRight ? "ok  " : "NOT ", number(static_cast<double>(i)).c_str(),
                    trial.what.c_str(), outcome.isHeld, 1000 * outcome.liftedMetres, outcome.seconds, outcome.armMovedDegrees, outcome.said.c_str());
    }
    return {held, refused};
}

}

void testGrab() {
    test("grab: it takes hold of things that lie around it, and says no to those it can't take");
    const auto [held, refused] = runAll(200, 50, 1, false);
    CHECK_MSG(held.right * 100 >= held.of * 95, std::to_string(held.right) + " of " + std::to_string(held.of));
    CHECK_MSG(refused.right == refused.of, std::to_string(refused.right) + " of " + std::to_string(refused.of));
}

int runGrabTrials(int things, int impossible, unsigned seed) {
    for (const double high : {0.02, 0.05}) {
        std::printf("Things %.0f cm high lie from %.0f to %.0f mm away from the shoulder.\n", 100 * high, 1000 * reachOver(high).nearestMetres, 1000 * reachOver(high).farthestMetres);
    }
    const auto [held, refused] = runAll(things, impossible, seed, false);
    std::printf("%d of %d were lifted 10 cm and held. %d of %d others got a no, and the arm stood still.\n", held.right, held.of, refused.right,
                refused.of);
    return held.right * 100 >= held.of * 95 && refused.right == refused.of ? 0 : 1;
}

void printWhereGrabReaches() {
    for (const double tipsAboveTable : {0.0025, 0.01, 0.03, 0.05, 0.09}) {
        const Reach reach = reachPointingDown(tipsAboveTable);
        std::printf("tips %.1f cm above the table: from %.0f to %.0f mm away from the shoulder\n", 100 * tipsAboveTable, 1000 * reach.nearestMetres, 1000 * reach.farthestMetres);
    }
}
