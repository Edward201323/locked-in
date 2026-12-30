
#include "real_grip_tests.h"

#include <random>

#include "app/led_arm.h"
#include "arm_opens.h"
#include "physics/hollow.h"

namespace {
using physics::Pose;

constexpr int kStepsPerPicture = 4;

int modelJointOf(int streamedJoint) { return armFiles().arm.jointMaps[streamedJoint].modelJoint; }
double fullyShutRadians() { return armFiles().arm.robot.joints[modelJointOf(kGripper)].lower; }

double smoothstep(double share) {
    share = std::clamp(share, 0.0, 1.0);
    return share * share * (3 - 2 * share);
}

struct FollowingArm {
    ArmScene& scene;
    LedArm led;
    ArmLead lead;
    long steps = 0;

    FollowingArm(ArmScene& armScene, const std::vector<double>& measured)
        : scene(armScene), led(armScene.arm, armFiles().onFloor, measured), lead{measured, true} {}
    void step(const std::vector<double>& measured) {
        if (steps++ % kStepsPerPicture == 0) lead.joints = measured;
        led.beforeStep(scene.world, lead);
        scene.world.step();
    }
    double jawDegrees() const { return scene.world.angle(scene.hinge(kGripper)) / kRadiansPerDegree; }
};

struct ContactExtremes {
    double deepestMetres = 0, forceNewtons = 0, topSpeed = 0;

    void update(const ArmScene& scene, const std::vector<int>& bodies) {
        const auto isWatched = [&](int body) { return std::count(bodies.begin(), bodies.end(), body) > 0; };
        for (const Touch& touch : scene.world.touches()) {
            if (!isWatched(touch.bodyA) && !isWatched(touch.bodyB)) continue;
            if (!scene.isOfArm(touch.bodyA) && !scene.isOfArm(touch.bodyB)) continue;
            deepestMetres = std::max(deepestMetres, -touch.gapMetres), forceNewtons = std::max(forceNewtons, touch.forceNewtons);
        }
        for (int body : bodies) topSpeed = std::max(topSpeed, length(scene.world.velocity(body)));
    }
};

struct GraspObject {
    const char* name;
    BodyPlan plan;
    double width, height;
};
std::vector<GraspObject> graspObjects() {
    const Vec3 smallSize{0.04, 0.04, 0.04}, cupSize{0.06, 0.06, 0.07};
    return {{"box", bodyOf(physics::box(smallSize), {}, physicsOf(kPlastic)), smallSize.x, smallSize.z},
            {"ball", bodyOf(physics::ball(smallSize), {}, physicsOf(kPlastic)), smallSize.x, smallSize.z},
            {"cup", physics::cup(cupSize, 0.0025, physicsOf(kPlastic)), cupSize.x, cupSize.z}};
}

Pose gripperPoseAt(const std::vector<double>& joints) {
    return armFiles().onFloor * physics::poseOf(forwardKinematics(armFiles().arm.robot, joints)[armFiles().arm.gripperLink]);
}

void putFingersAround(std::vector<double>& joints, Vec3 objectMiddle, double width, double clearance) {
    const double halfBarThickness = physics::kBarHandle.barThickness / 2, directionFromShoulder = std::atan2(objectMiddle.y, objectMiddle.x - 0.0388);
    for (int refinement = 0; refinement < 3; ++refinement) {
        const Vec3 towardsJaw = mat3Of(gripperPoseAt(joints).turn).x;
        const Pose bar{objectMiddle - towardsJaw * (width / 2 + clearance - halfBarThickness), physics::turnAlong({0, 0, directionFromShoulder - M_PI / 2})};
        ArmOpens::solve(joints, bar, 0, -75 * kRadiansPerDegree);
    }
}
std::vector<double> jointsAround(Vec3 objectMiddle, double width, double jawDegrees) {
    std::vector<double> joints = modelAngles({0, -10, 40, 50, 90, jawDegrees});
    putFingersAround(joints, objectMiddle, width, 0.003);
    return joints;
}

void moveFingertips(std::vector<double>& joints, Vec3 offset) {
    const Pose gripper = gripperPoseAt(joints);
    const Vec3 fingerDirection = mat3Of(gripper.turn).z * -1;
    ArmOpens::solve(joints, Pose{(gripper * Pose{{-0.003, 0, -0.092}, {}}).position + offset, gripper.turn}, 0, std::asin(fingerDirection.z));
}

class PretendHand {
public:
    PretendHand(unsigned seed, double offsetMetres) : random_(seed), offsetMetres_(offsetMetres) {
        offsetDirection_ = direction();
        offsetAxis_ = normalize(cross(offsetDirection_, direction()));
        const double kTremorRadians = 0.05 * kRadiansPerDegree;
        for (Wave& wave : tremor_) wave = {kTremorRadians * between(0.5, 1.5), 2 * M_PI * between(6, 12), 2 * M_PI * between(0, 1)};
    }
    std::vector<double> measured(double seconds, std::vector<double> intended) const {
        const double kSampleSeconds = 1.0 / 120, kSecondsPerOffsetTurn = 8, kServoStepRadians = 2 * M_PI / 4096;
        seconds = std::floor(seconds / kSampleSeconds) * kSampleSeconds;
        if (offsetMetres_ > 0) moveFingertips(intended, mat3Of(physics::turnAlong(offsetAxis_ * (2 * M_PI * seconds / kSecondsPerOffsetTurn))) * offsetDirection_ * offsetMetres_);
        for (int k = 0; k < kJointCount; ++k) {
            double& angle = intended[modelJointOf(k)];
            for (const Wave* wave = &tremor_[k * kWavesPerJoint]; wave != &tremor_[(k + 1) * kWavesPerJoint]; ++wave) {
                angle += wave->radians * std::sin(wave->radiansPerSecond * seconds + wave->phase);
            }
            angle = std::round(angle / kServoStepRadians) * kServoStepRadians;
        }
        double& jaw = intended[modelJointOf(kGripper)];
        jaw = std::max(jaw, fullyShutRadians());
        return intended;
    }

private:
    struct Wave {
        double radians, radiansPerSecond, phase;
    };
    static constexpr int kWavesPerJoint = 2;

    double between(double low, double high) { return low + (high - low) * (random_() / 4294967296.0); }
    Vec3 direction() {
        const double z = between(-1, 1), azimuth = 2 * M_PI * between(0, 1), horizontal = std::sqrt(1 - z * z);
        return {horizontal * std::cos(azimuth), horizontal * std::sin(azimuth), z};
    }

    std::mt19937 random_;
    double offsetMetres_;
    Vec3 offsetDirection_, offsetAxis_;
    Wave tremor_[kJointCount * kWavesPerJoint];
};

void testClosesOnThings() {
    test("real grip: what an arm that follows the real one does to a thing on which that one shuts its gripper all the way");
    for (const GraspObject& thing : graspObjects()) {
        const Vec3 start{0.24, 0, thing.height / 2};
        const std::vector<double> openJoints = jointsAround(start, thing.width, 60), raisedJoints = jointsAround(start + Vec3{0, 0, 0.05}, thing.width, 60);
        ArmScene scene(openJoints);
        BodyPlan plan = thing.plan;
        plan.pose = {start, {}};
        const int body = scene.world.add(plan);
        FollowingArm arm(scene, openJoints);
        ContactExtremes closing, lifting;
        double shutAtDegrees = 0, raisedMetres = 0;
        for (long i = 0; i < stepsIn(4); ++i) {
            const double now = i * kStep, shutShare = smoothstep((now - 0.5) / 0.4), raisedShare = smoothstep((now - 1.5) / 1);
            std::vector<double> measured = openJoints;
            for (int k = 0; k < kGripper; ++k) measured[modelJointOf(k)] += (raisedJoints[modelJointOf(k)] - openJoints[modelJointOf(k)]) * raisedShare;
            measured[modelJointOf(kGripper)] += (fullyShutRadians() - measured[modelJointOf(kGripper)]) * shutShare;
            arm.step(measured);
            (now < 1.5 ? closing : lifting).update(scene, {body});
            if (now < 1.5) shutAtDegrees = arm.jawDegrees();
            raisedMetres = scene.world.pose(body).position.z - start.z;
        }
        std::printf("      %-6s: the jaw went to %5.1f degrees of %5.1f, %5.2f mm into it, pressing with up to %9.1f N, and it went at up to "
                    "%5.2f m/s; lifted by 50 mm it was %5.1f mm up, after up to %5.2f m/s\n", thing.name, shutAtDegrees,
                    fullyShutRadians() / kRadiansPerDegree, std::max(closing.deepestMetres, lifting.deepestMetres) * 1000,
                    std::max(closing.forceNewtons, lifting.forceNewtons), closing.topSpeed, raisedMetres * 1000, lifting.topSpeed);
        CHECK_MSG(shutAtDegrees > fullyShutRadians() / kRadiansPerDegree + 10, std::string(thing.name) + ": the jaw went through it, to " + number(shutAtDegrees));
        CHECK_MSG(std::max(closing.deepestMetres, lifting.deepestMetres) < 0.001, std::string(thing.name) + ": " + number(closing.deepestMetres) + " m deep");
        CHECK_MSG(std::max(closing.topSpeed, lifting.topSpeed) < 0.5, std::string(thing.name) + ": thrown at " + number(closing.topSpeed));
        CHECK_MSG(raisedMetres > 0.04, std::string(thing.name) + ": only " + number(raisedMetres) + " m up");
    }

    ArmOpens arm;
    World& world = arm.scene.world;
    FollowingArm followingArm(arm.scene, arm.goals());
    std::vector<ContactExtremes> contacts(arm.things.size());
    std::vector<double> openedTo(arm.things.size()), shutAtDegrees(arm.things.size());
    while (world.seconds() < arm.secondsInAll() + 1) {
        arm.aim(world);
        std::vector<double> measured = arm.goals();
        for (const ArmOpens::Thing& thing : arm.things) {
            const double now = world.seconds() - thing.began;
            if (now >= 0 && world.seconds() < thing.ended - ArmOpens::kLetGo) measured[modelJointOf(kGripper)] += (fullyShutRadians() - measured[modelJointOf(kGripper)]) * smoothstep(now / 0.4);
        }
        followingArm.step(measured);
        for (size_t i = 0; i < arm.things.size(); ++i) {
            const ArmOpens::Thing& thing = arm.things[i];
            contacts[i].update(arm.scene, {thing.inWorld.frame, thing.inWorld.moving});
            if (world.seconds() < thing.began + 0.8) shutAtDegrees[i] = followingArm.jawDegrees();
            if (world.seconds() < thing.ended) openedTo[i] = world.angle(thing.inWorld.hinge);
        }
    }
    for (size_t i = 0; i < arm.things.size(); ++i) {
        const ArmOpens::Thing& thing = arm.things[i];
        const double shownPerUnit = thing.plan.hinge.slides ? 1000 : 1 / kRadiansPerDegree;
        std::printf("      %-6s: the jaw went to %5.1f degrees of %5.1f, %5.2f mm into the handle, pressing with up to %9.1f N; it was opened by "
                    "%5.1f %s of %5.1f and went at up to %5.2f m/s, its frame went %5.1f mm\n", thing.name, shutAtDegrees[i],
                    fullyShutRadians() / kRadiansPerDegree, contacts[i].deepestMetres * 1000, contacts[i].forceNewtons, openedTo[i] * shownPerUnit,
                    thing.plan.hinge.slides ? "mm" : "degrees", thing.opens * shownPerUnit, contacts[i].topSpeed,
                    length(world.pose(thing.inWorld.frame).position - thing.stands.position) * 1000);
        CHECK_MSG(openedTo[i] > 0.8 * thing.opens, std::string(thing.name) + ": only opened by " + number(openedTo[i] * shownPerUnit));
        CHECK_MSG(contacts[i].deepestMetres < 0.001, std::string(thing.name) + ": " + number(contacts[i].deepestMetres) + " m deep");
        CHECK_MSG(contacts[i].topSpeed < 0.5, std::string(thing.name) + ": thrown at " + number(contacts[i].topSpeed));
    }
}

struct Outcome {
    std::string failure;
    double topSpeed = 0;
    double deepestMetres = 0;
    double openedShare = 1;
};

Outcome carryBox(const PretendHand& hand) {
    const double kBoxSide = 0.04, kOpenJaw = 60 * kRadiansPerDegree, kClearance = 0.006, kCarryHeight = 0.06;
    const Vec3 start{0.21, -0.1, kBoxSide / 2}, target{0.21, 0.1, kBoxSide / 2};
    std::vector<double> intended = jointsAround(start + Vec3{0, 0, kCarryHeight}, kBoxSide, 60);
    ArmScene scene(intended);
    BodyPlan plan = bodyOf(physics::box({kBoxSide, kBoxSide, kBoxSide}), {start, physics::turnAlong({0, 0, std::atan2(start.y, start.x - 0.0388)})}, physicsOf(kPlastic));
    const int box = scene.world.add(plan);
    FollowingArm arm(scene, intended);
    const auto turnOf = [&] { return mat3Of(scene.world.pose(box).turn); };
    ContactExtremes contact;
    double highestLift = 0;
    for (double now = 0; now < 9.5; now += kStep) {
        const double shutShare = smoothstep((now - 1.5) / 0.6) - smoothstep((now - 7) / 0.6);
        const double loweredShare = smoothstep((now - 0.3) / 1) - smoothstep((now - 2.3) / 1) + smoothstep((now - 5.6) / 1.2) - smoothstep((now - 7.8) / 1);
        const Vec3 aimedMiddle = start + (target - start) * smoothstep((now - 3.3) / 2.3) + Vec3{0, 0, kCarryHeight * (1 - loweredShare)};
        if (arm.steps % kStepsPerPicture == 0) putFingersAround(intended, aimedMiddle, kBoxSide, kClearance * (1 - shutShare));
        intended[modelJointOf(kGripper)] = kOpenJaw + (fullyShutRadians() - kOpenJaw) * shutShare;
        arm.step(arm.steps % kStepsPerPicture == 0 ? hand.measured(now, intended) : arm.lead.joints);
        contact.update(scene, {box});
        highestLift = std::max(highestLift, scene.world.pose(box).position.z - kBoxSide / 2);
    }
    const Vec3 end = scene.world.pose(box).position;
    Outcome outcome{"", contact.topSpeed, contact.deepestMetres};
    if (highestLift < 0.04) outcome.failure = "was not lifted";
    else if (std::hypot(end.x - target.x, end.y - target.y) > 0.02) outcome.failure = "is " + number(std::hypot(end.x - target.x, end.y - target.y) * 1000) + " mm from where it should be";
    else if (std::fabs(end.z - kBoxSide / 2) > 0.001 || turnOf().z.z < 0.999) outcome.failure = "does not stand on the floor";
    return outcome;
}

struct HandOpeningThings {
    ArmOpens arm;
    FollowingArm following{arm.scene, arm.goals()};

    explicit HandOpeningThings(physics::Motion motionOfFrames) : arm(physicsOf(kPlastic), physics::Moves::Normal, motionOfFrames) {}
    World& world() { return arm.scene.world; }
    const ArmOpens::Thing* currentThing() const {
        const ArmOpens::Thing* found = nullptr;
        for (const ArmOpens::Thing& thing : arm.things) {
            if (arm.scene.world.seconds() >= thing.began) found = &thing;
        }
        return found;
    }
    void step(const std::function<Vec3()>& fingerOffset, const std::function<std::vector<double>(double, const std::vector<double>&)>& measuredFrom) {
        const double kClearance = 0.006, now = world().seconds();
        arm.aim(world());
        if (following.steps % kStepsPerPicture != 0) return following.step(following.lead.joints);
        double shutShare = 0;
        for (const ArmOpens::Thing& thing : arm.things) {
            shutShare += smoothstep((now - thing.began) / ArmOpens::kClose) - smoothstep((now - thing.ended + ArmOpens::kLetGo) / ArmOpens::kLetGo);
        }
        std::vector<double> intended = arm.goals();
        moveFingertips(intended, mat3Of(gripperPoseAt(intended).turn) * (Vec3{-kClearance * (1 - shutShare), 0, 0} + fingerOffset()));
        double& jaw = intended[modelJointOf(kGripper)];
        jaw += (fullyShutRadians() - jaw) * shutShare;
        following.step(measuredFrom(now, intended));
    }
};

std::vector<Outcome> openAllThree(const PretendHand& hand, physics::Motion motionOfFrames) {
    HandOpeningThings run(motionOfFrames);
    const std::vector<ArmOpens::Thing>& things = run.arm.things;
    const World& world = run.world();
    std::vector<ContactExtremes> contacts(things.size());
    std::vector<double> openedTo(things.size()), stayedOpenAt(things.size());
    while (world.seconds() < run.arm.secondsInAll() + 0.5) {
        run.step([] { return Vec3{}; }, [&](double now, const std::vector<double>& intended) { return hand.measured(now, intended); });
        for (size_t i = 0; i < things.size(); ++i) {
            contacts[i].update(run.arm.scene, {things[i].inWorld.frame, things[i].inWorld.moving});
            if (world.seconds() < things[i].ended) openedTo[i] = world.angle(things[i].inWorld.hinge);
            if (world.seconds() < things[i].ended + ArmOpens::kBack) stayedOpenAt[i] = world.angle(things[i].inWorld.hinge);
        }
    }
    std::vector<Outcome> outcomes;
    for (size_t i = 0; i < things.size(); ++i) {
        const ArmOpens::Thing& thing = things[i];
        const double shownPerUnit = thing.plan.hinge.slides ? 1000 : 1 / kRadiansPerDegree;
        const char* const unitName = thing.plan.hinge.slides ? " mm" : " degrees";
        const Pose frame = world.pose(thing.inWorld.frame);
        const double frameMoved = length(frame.position - thing.stands.position);
        Outcome outcome{"", contacts[i].topSpeed, contacts[i].deepestMetres, stayedOpenAt[i] / thing.opens};
        const double kEnoughShare = 2.0 / 3;
        if (openedTo[i] < kEnoughShare * thing.opens) outcome.failure = "was only opened by " + number(openedTo[i] * shownPerUnit) + unitName;
        else if (stayedOpenAt[i] < kEnoughShare * thing.opens) outcome.failure = "was shut again to " + number(stayedOpenAt[i] * shownPerUnit) + unitName;
        else if (frameMoved > 0.03 || mat3Of(frame.turn).z.z < 0.99) outcome.failure = "was pushed " + number(frameMoved * 1000) + " mm";
        outcomes.push_back(outcome);
    }
    return outcomes;
}

void testHandDoesThings() {
    test("real grip: how often a hand with a tremor, whose way is off by some millimetres, carries a box and opens a drawer, a door and a lid");
    const int kTries = 50;
    const char* const taskNames[]{"box", "drawer", "door", "lid", "drawer, anchored", "door, anchored", "lid, anchored"};
    for (const double offsetMetres : {0.0, 0.001, 0.003, 0.005}) {
        std::vector<std::vector<Outcome>> outcomes(kTries);
        std::vector<std::thread> threads;
        const int kThreads = 4;
        for (int threadIndex = 0; threadIndex < kThreads; ++threadIndex) {
            threads.emplace_back([&, threadIndex] {
                for (int i = threadIndex; i < kTries; i += kThreads) {
                    const PretendHand hand(1000 + i, offsetMetres);
                    outcomes[i] = {carryBox(hand)};
                    for (const auto motionOfFrames : {physics::Motion::Free, physics::Motion::Still}) {
                        for (const Outcome& outcome : openAllThree(hand, motionOfFrames)) outcomes[i].push_back(outcome);
                    }
                }
            });
        }
        for (std::thread& thread : threads) thread.join();
        for (size_t task = 0; task < std::size(taskNames); ++task) {
            int successes = 0;
            double topSpeed = 0, deepestMetres = 0;
            std::vector<double> openedShares;
            std::string failures;
            for (int i = 0; i < kTries; ++i) {
                const Outcome& outcome = outcomes[i][task];
                successes += outcome.failure.empty(), openedShares.push_back(outcome.openedShare);
                topSpeed = std::max(topSpeed, outcome.topSpeed), deepestMetres = std::max(deepestMetres, outcome.deepestMetres);
                if (!outcome.failure.empty() && failures.size() < 200) failures += "; " + std::to_string(i) + " " + outcome.failure;
            }
            std::nth_element(openedShares.begin(), openedShares.begin() + kTries / 2, openedShares.end());
            std::printf("      off by %.0f mm, %-16s: %2d of %d worked, half of them opened by %3.0f%% or more, at most %.2f m/s and %.2f mm deep%s\n", offsetMetres * 1000,
                        taskNames[task], successes, kTries, openedShares[kTries / 2] * 100, topSpeed, deepestMetres * 1000, failures.c_str());
            const bool isAnchored = std::string(taskNames[task]).find("anchored") != std::string::npos;
            const double leastShare = isAnchored ? (offsetMetres < 0.0005 ? 0.96 : offsetMetres < 0.002 ? 0.8 : 0.4) : offsetMetres < 0.004 ? 0.96 : 0.7;
            const std::string name = std::string(taskNames[task]) + ", off by " + number(offsetMetres * 1000) + " mm";
            CHECK_MSG(successes >= leastShare * kTries, name + ": only " + std::to_string(successes) + " worked");
            CHECK_MSG(topSpeed < 0.5, name + ": thrown at " + number(topSpeed) + " m/s");
            CHECK_MSG(deepestMetres < 0.003, name + ": " + number(deepestMetres) + " m deep");
        }
        std::fflush(stdout);
    }
}

void testJawFollows() {
    test("real grip: with nothing between its fingers the jaw is where the real one is, as every other joint, however quick it goes");
    std::vector<double> start = modelAngles({0, -60, 60, 40, 0, 0});
    start[modelJointOf(4)] = start[modelJointOf(kGripper)];
    ArmScene scene(start);
    FollowingArm arm(scene, start);
    const PretendHand hand(7, 0);
    double farthestApart = 0, fastestJaw = 0, jawBefore = start[modelJointOf(kGripper)];
    const double kMovingSeconds = 6, kRestingSeconds = 1;
    std::vector<double> measured;
    for (double now = 0; now < kMovingSeconds + kRestingSeconds; now += kStep) {
        const double motionTime = std::min(now, kMovingSeconds), jawDegrees = 50 - 50 * std::cos(2 * M_PI * (0.5 * motionTime + 0.125 * motionTime * motionTime));
        measured = start;
        measured[modelJointOf(kGripper)] = jawDegrees * kRadiansPerDegree;
        measured = hand.measured(motionTime, measured);
        measured[modelJointOf(4)] = measured[modelJointOf(kGripper)];
        arm.step(measured);
        const double jaw = scene.world.angle(scene.hinge(kGripper)), roll = scene.world.angle(scene.hinge(4));
        farthestApart = std::max(farthestApart, std::fabs(jaw - roll) / kRadiansPerDegree);
        fastestJaw = std::max(fastestJaw, std::fabs(jaw - jawBefore) / kStep / kRadiansPerDegree), jawBefore = jaw;
    }
    const double missAtRest = std::fabs(arm.jawDegrees() - measured[modelJointOf(kGripper)] / kRadiansPerDegree);
    std::printf("      at up to %.0f degrees a second it was at most %.6f degrees from there, and at rest %.6f degrees from the measured angle\n", fastestJaw, farthestApart, missAtRest);
    CHECK_MSG(fastestJaw > 500, number(fastestJaw) + " degrees a second is not quick");
    CHECK_MSG(farthestApart < 0.5, number(farthestApart) + " degrees");
    CHECK_MSG(missAtRest < 0.5, number(missAtRest) + " degrees at rest");
}

void testLetsGo() {
    test("real grip: the jaw lets go as soon as the real one opens, and is with it again at once");
    const GraspObject box = graspObjects()[0];
    const Vec3 start{0.24, 0, box.height / 2};
    const std::vector<double> openJoints = jointsAround(start, box.width, 60);
    ArmScene holdingScene(openJoints), emptyScene(openJoints);
    BodyPlan plan = box.plan;
    plan.pose = {start, {}};
    holdingScene.world.add(plan);
    FollowingArm holdingArm(holdingScene, openJoints), emptyArm(emptyScene, openJoints);
    const double kReopensAt = 1.5;
    double heldDegrees = 0, emptyDegrees = 0, lostContactAt = 0, lastApartAt = 0;
    for (double now = 0; now < 3; now += kStep) {
        std::vector<double> measured = openJoints;
        measured[modelJointOf(kGripper)] += (fullyShutRadians() - openJoints[modelJointOf(kGripper)]) * (smoothstep((now - 0.3) / 0.6) - smoothstep((now - kReopensAt) / 0.15));
        holdingArm.step(measured), emptyArm.step(measured);
        if (now < kReopensAt) heldDegrees = holdingArm.jawDegrees(), emptyDegrees = emptyArm.jawDegrees();
        if (now > kReopensAt && lostContactAt == 0 && emptyArm.jawDegrees() > heldDegrees) lostContactAt = now;
        if (std::fabs(holdingArm.jawDegrees() - emptyArm.jawDegrees()) > 0.5) lastApartAt = now;
    }
    std::printf("      it held at %.1f degrees; opened again in 0.15 seconds, it was with the empty one %.0f ms after that had come so far\n", heldDegrees, (lastApartAt - lostContactAt) * 1000);
    CHECK_MSG(heldDegrees > emptyDegrees + 10, "it held at " + number(heldDegrees) + " degrees, and the empty one was at " + number(emptyDegrees));
    CHECK_MSG(lastApartAt - lostContactAt < 0.15, number(lastApartAt - lostContactAt) + " s");
}

void testRunsIntoThings() {
    test("real grip: whatever the arm runs into, nothing flies off, its jaw stays between its end stops, and is where the real one is once nothing touches it");
    const Joint& jawJoint = armFiles().arm.robot.joints[modelJointOf(kGripper)];
    const double lowestJaw = jawJoint.lower, highestJaw = jawJoint.upper + 12.5 * kRadiansPerDegree;
    double farthestBeyond = 0, farthestApart = 0, topSpeed = 0;
    int touchedSteps = 0, untouchedRuns = 0;
    for (int run = 0; run < 24; ++run) {
        std::mt19937 random(run);
        const auto between = [&](double low, double high) { return low + (high - low) * (random() / 4294967296.0); };
        const auto anyPose = [&] {
            return modelAngles({between(-60, 60), between(-30, 60), between(-40, 60), between(-60, 90), between(-90, 90), between(0, 90)});
        };
        std::vector<double> from = modelAngles({0, -100, 90, 60, 0, 10}), to = anyPose();
        ArmScene scene(from);
        World& world = scene.world;
        std::vector<int> looseBodies;
        for (int i = 0; i < 12; ++i) {
            const double side = between(0.03, 0.06), x = between(0.15, 0.35), y = between(-0.25, 0.25);
            looseBodies.push_back(world.add(bodyOf(i % 3 ? physics::box({side, side, side}) : physics::ball({side, side, side}), {{x, y, 0.3 + 0.07 * i}, {}}, physicsOf(kPlastic))));
        }
        BodyPlan wall = bodyOf(physics::box({0.02, 0.1, 0.25}), {{0.3, between(0.12, 0.2), 0.125}, {}}, physicsOf(kPlastic));
        wall.motion = physics::Motion::Still;
        world.add(wall);
        const Vec3 cabinet{0.12, 0.12, 0.10};
        for (const auto motion : {physics::Motion::Still, physics::Motion::Free}) {
            const Vec3 at = motion == physics::Motion::Still ? Vec3{0.28, between(-0.25, -0.15), 0} : Vec3{0.45, between(-0.05, 0.05), 0};
            addOpenable(world, openable(formOf(physics::OpenableKind::CabinetWithDoor, cabinet, 0.004), physicsOf(kPlastic), physics::Moves::Normal),
                        {{at.x, at.y, cabinet.z / 2}, physics::turnAlong({0, 0, between(-3, 3)})}, motion);
        }
        FollowingArm arm(scene, from);
        const double kSecondsPerMove = 0.7;
        for (long i = 0; i < stepsIn(8); ++i) {
            const double now = i * kStep, share = smoothstep(std::fmod(now, kSecondsPerMove) / kSecondsPerMove);
            if (i > 0 && std::fmod(now, kSecondsPerMove) < kStep) from = to, to = anyPose();
            std::vector<double> measured = from;
            for (size_t k = 0; k < measured.size(); ++k) measured[k] += (to[k] - from[k]) * share;
            arm.step(measured);
            const double jaw = world.angle(scene.hinge(kGripper));
            touchedSteps += world.isTouched(scene.hinge(kGripper));
            farthestBeyond = std::max({farthestBeyond, lowestJaw - jaw, jaw - highestJaw, std::isfinite(jaw) ? 0 : 1e300});
            for (const int body : looseBodies) topSpeed = std::max(topSpeed, length(world.velocity(body)));
        }
        std::vector<double> restingJoints = modelAngles({0, -100, 90, 60, 0, 10});
        for (long i = 0; i < stepsIn(1); ++i) arm.step(restingJoints);
        if (world.isTouched(scene.hinge(kGripper))) continue;
        ++untouchedRuns, farthestApart = std::max(farthestApart, std::fabs(arm.jawDegrees() - restingJoints[modelJointOf(kGripper)] / kRadiansPerDegree));
    }
    std::printf("      in 24 runs its jaw was touched in %d steps and went at most %.3f degrees past an end stop; in %d nothing touched it in the end, and it "
                "was at most %.4f degrees from the real one. The fastest thing went %.1f m/s\n", touchedSteps, farthestBeyond / kRadiansPerDegree, untouchedRuns, farthestApart, topSpeed);
    CHECK_MSG(touchedSteps > 1000, "only touched in " + std::to_string(touchedSteps) + " steps");
    CHECK_MSG(farthestBeyond < 1 * kRadiansPerDegree, number(farthestBeyond / kRadiansPerDegree) + " degrees past an end stop");
    CHECK_MSG(topSpeed < 20, "a thing flew off at " + number(topSpeed) + " m/s");
    CHECK_MSG(untouchedRuns > 12, "it was free in the end in only " + std::to_string(untouchedRuns) + " runs");
    CHECK_MSG(farthestApart < 0.5, number(farthestApart) + " degrees from the real one in the end");
}

struct GripResult {
    double newtons = 0, millimetresUp = 0, jawDegrees = 0, deepestMetres = 0, topSpeed = 0;
};
GripResult gripAndLift(const GraspObject& thing, double grams, double shutDegrees, bool followsRealArm, Vec3 objectOffset = {}) {
    const Vec3 start{0.24, 0, thing.height / 2};
    const std::vector<double> openJoints = jointsAround(start, thing.width, 60), raisedJoints = jointsAround(start + Vec3{0, 0, 0.05}, thing.width, 60);
    ArmScene scene(openJoints);
    BodyPlan plan = thing.plan;
    plan.pose = {start + objectOffset, {}};
    if (grams > 0) {
        const physics::Mass ownMass = physics::massOf(plan.pieces);
        const double massScale = grams / 1000 / ownMass.kg;
        plan.mass = physics::Mass{ownMass.kg * massScale, ownMass.centre, {ownMass.inertia.x * massScale, ownMass.inertia.y * massScale, ownMass.inertia.z * massScale}};
    }
    const int object = scene.world.add(plan), jawBody = scene.body("moving_jaw_so101_v1_link");
    FollowingArm arm(scene, openJoints);
    arm.lead.isMeasured = followsRealArm;
    for (int k = 0; k < kGripper && !followsRealArm; ++k) scene.world.setOnPath(scene.hinge(k), true);
    ContactExtremes contact;
    GripResult result;
    for (double now = 0; now < 5; now += kStep) {
        std::vector<double> measured = openJoints;
        for (int k = 0; k < kGripper; ++k) measured[modelJointOf(k)] += (raisedJoints[modelJointOf(k)] - openJoints[modelJointOf(k)]) * smoothstep((now - 1.5) / 1.5);
        measured[modelJointOf(kGripper)] += (shutDegrees * kRadiansPerDegree - measured[modelJointOf(kGripper)]) * smoothstep((now - 0.3) / 0.6);
        arm.step(measured);
        contact.update(scene, {object});
        if (now < 1.5) {
            result.newtons = 0, result.jawDegrees = arm.jawDegrees();
            for (const Touch& touch : scene.world.touches()) {
                const bool isJawOnObject = (touch.bodyA == object && touch.bodyB == jawBody) || (touch.bodyA == jawBody && touch.bodyB == object);
                if (isJawOnObject) result.newtons += touch.forceNewtons;
            }
        }
    }
    result.millimetresUp = (scene.world.pose(object).position.z - start.z) * 1000;
    result.deepestMetres = contact.deepestMetres, result.topSpeed = contact.topSpeed;
    return result;
}

double heaviestLiftedGrams(const GraspObject& thing, bool followsRealArm, Vec3 objectOffset) {
    double low = 1, high = 3000;
    while (high / low > 1.03) {
        const double grams = std::sqrt(low * high);
        (gripAndLift(thing, grams, fullyShutRadians() / kRadiansPerDegree, followsRealArm, objectOffset).millimetresUp > 40 ? low : high) = grams;
    }
    return low;
}

void testHoldsAsFirmly() {
    test("real grip: a jaw that follows the real one holds things as firmly as one that the sliders shut just as far");
    for (const GraspObject& thing : graspObjects()) {
        const std::string name = thing.name;
        const double contactDegrees = gripAndLift(thing, 0, fullyShutRadians() / kRadiansPerDegree, false).jawDegrees;
        for (const double degreesBeyond : {3.0, 6.0, 1000.0}) {
            const double shutDegrees = std::max(contactDegrees - degreesBeyond, fullyShutRadians() / kRadiansPerDegree);
            const GripResult bySliders = gripAndLift(thing, 0, shutDegrees, false), byHand = gripAndLift(thing, 0, shutDegrees, true);
            std::printf("      %-4s, shut to %5.1f degrees: by the sliders %5.2f N at %5.2f degrees, at most %.3f mm deep and %.2f m/s, and %4.1f mm up; "
                        "by hand %5.2f N at %5.2f degrees, %.3f mm, %.2f m/s and %4.1f mm\n", thing.name, shutDegrees, bySliders.newtons, bySliders.jawDegrees,
                        bySliders.deepestMetres * 1000, bySliders.topSpeed, bySliders.millimetresUp, byHand.newtons, byHand.jawDegrees, byHand.deepestMetres * 1000,
                        byHand.topSpeed, byHand.millimetresUp);
            CHECK_MSG(std::fabs(byHand.newtons / bySliders.newtons - 1) < 0.1, name + ": " + number(byHand.newtons) + " N by hand, " + number(bySliders.newtons));
            CHECK_MSG(byHand.deepestMetres < 1.1 * bySliders.deepestMetres + 5e-5, name + ": " + number(byHand.deepestMetres) + " m deep by hand, " + number(bySliders.deepestMetres));
            CHECK_MSG(byHand.topSpeed < 1.1 * bySliders.topSpeed + 0.02, name + ": " + number(byHand.topSpeed) + " m/s by hand, " + number(bySliders.topSpeed));
        }
        const int kStartingPlaces = 7;
        double meanGrams[2]{};
        for (const bool followsRealArm : {false, true}) {
            std::printf("      %-4s, shut all the way %s: it lifts up to", thing.name, followsRealArm ? "by hand       " : "by the sliders");
            for (int place = 0; place < kStartingPlaces; ++place) {
                const double grams = heaviestLiftedGrams(thing, followsRealArm, {(place - kStartingPlaces / 2) * 0.0001, 0, 0});
                meanGrams[followsRealArm] += grams / kStartingPlaces;
                std::printf(" %.0f", grams);
            }
            std::printf(" g, on average %.0f g\n", meanGrams[followsRealArm]);
        }
        CHECK_MSG(meanGrams[1] > 0.9 * meanGrams[0], name + ": only " + number(meanGrams[1]) + " g by hand, " + number(meanGrams[0]) + " by the sliders");
    }
}

void testHowFarOff() {
    test("real grip: how far a hand may be from the way of a handle before that slips out of the fingers");
    const std::pair<const char*, Vec3> sides[]{{"towards the jaw", {1, 0, 0}},  {"away from the jaw", {-1, 0, 0}}, {"past the handle", {0, 0, -1}},
                                               {"back from the handle", {0, 0, 1}}, {"along its bar", {0, 1, 0}},    {"along it the other way", {0, -1, 0}}};
    const double kLargestTriedMillimetres = 30;
    struct Slack {
        double millimetres[3]{};
    };
    Slack found[2][std::size(sides)];
    std::vector<std::thread> threads;
    for (const int isAnchored : {0, 1}) {
        for (size_t side = 0; side < std::size(sides); ++side) {
            threads.emplace_back([&, isAnchored, side] {
                bool isLost[3]{};
                for (double offsetMillimetres = 1; offsetMillimetres <= kLargestTriedMillimetres && !(isLost[0] && isLost[1] && isLost[2]); offsetMillimetres += offsetMillimetres < 10 ? 1 : 2) {
                    HandOpeningThings run(isAnchored ? physics::Motion::Still : physics::Motion::Free);
                    bool isHeld[3]{};
                    while (run.world().seconds() < run.arm.things.back().ended) {
                        const ArmOpens::Thing* const thing = run.currentThing();
                        const double pulledShare = thing ? smoothstep((run.world().seconds() - thing->began - ArmOpens::kClose) / ArmOpens::kPull) : 0;
                        run.step([&] { return sides[side].second * (offsetMillimetres / 1000 * pulledShare); }, [](double, const std::vector<double>& meant) { return meant; });
                        for (size_t i = 0; i < run.arm.things.size(); ++i) {
                            const ArmOpens::Thing& own = run.arm.things[i];
                            if (std::fabs(run.world().seconds() - (own.ended - ArmOpens::kLetGo)) > kStep) continue;
                            for (const Touch& touch : run.world().touches()) {
                                isHeld[i] |= (touch.bodyA == own.inWorld.moving || touch.bodyB == own.inWorld.moving) &&
                                             (run.arm.scene.isOfArm(touch.bodyA) || run.arm.scene.isOfArm(touch.bodyB)) &&
                                             run.world().angle(own.inWorld.hinge) > 0.5 * own.opens;
                            }
                        }
                    }
                    for (int i = 0; i < 3; ++i) {
                        if (!isHeld[i]) isLost[i] = true;
                        if (!isLost[i]) found[isAnchored][side].millimetres[i] = offsetMillimetres;
                    }
                }
            });
        }
    }
    for (std::thread& thread : threads) thread.join();
    for (const int isAnchored : {0, 1}) {
        for (size_t side = 0; side < std::size(sides); ++side) {
            const Slack& slack = found[isAnchored][side];
            std::printf("      %s, %-22s: the drawer is held up to %2.0f mm off, the door up to %2.0f, the lid up to %2.0f, of %.0f tried\n",
                        isAnchored ? "anchored" : "loose   ", sides[side].first, slack.millimetres[0], slack.millimetres[1], slack.millimetres[2], kLargestTriedMillimetres);
            const double least = *std::min_element(std::begin(slack.millimetres), std::end(slack.millimetres));
            CHECK_MSG(least >= (isAnchored ? 2 : 5), std::string(sides[side].first) + ": slips at " + number(least + 1) + " mm");
        }
    }
}

}

void testRealGrip() {
    testClosesOnThings();
    testJawFollows();
    testLetsGo();
    testRunsIntoThings();
    testHoldsAsFirmly();
}

void testPretendHand() { testHandDoesThings(); }

void testHandOff() { testHowFarOff(); }
