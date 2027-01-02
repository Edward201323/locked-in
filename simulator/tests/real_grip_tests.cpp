#include "real_grip_tests.h"

#include <random>

#include "app/led_arm.h"
#include "arm_opens.h"
#include "physics/hollow.h"

namespace {

using physics::Pose;

constexpr int kStepsPerPicture = 4;
constexpr int kWristRoll = 4;
constexpr double kShoulderX = 0.0388;
constexpr double kOpenJawDegrees = 60;
constexpr double kLiftMetres = 0.05;

int modelJointOf(int streamedJoint) { return armFiles().arm.jointMaps[streamedJoint].modelJoint; }
double fullyShutRadians() { return armFiles().arm.robot.joints[modelJointOf(kGripper)].lower; }
double fullyShutDegrees() { return fullyShutRadians() / kRadiansPerDegree; }

double smoothstep(double share) {
    share = std::clamp(share, 0.0, 1.0);
    return share * share * (3 - 2 * share);
}
double progress(double now, double startsAt, double seconds) { return smoothstep((now - startsAt) / seconds); }

double directionFromShoulder(Vec3 place) { return std::atan2(place.y, place.x - kShoulderX); }

void turnJawTowards(std::vector<double>& joints, double targetRadians, double share) {
    double& jaw = joints[modelJointOf(kGripper)];
    jaw += (targetRadians - jaw) * share;
}

void moveArmTowards(std::vector<double>& joints, const std::vector<double>& target, double share) {
    for (int k = 0; k < kGripper; ++k) {
        const int joint = modelJointOf(k);
        joints[joint] += (target[joint] - joints[joint]) * share;
    }
}

struct UniformRandom {
    std::mt19937 generator;

    explicit UniformRandom(unsigned seed) : generator(seed) {}
    double between(double low, double high) { return low + (high - low) * (generator() / 4294967296.0); }
};

struct FollowingArm {
    ArmScene& scene;
    LedArm led;
    ArmLead lead;
    long steps = 0;

    FollowingArm(ArmScene& armScene, const std::vector<double>& measured)
        : scene(armScene), led(armScene.arm, armFiles().onFloor, measured), lead{measured, true} {}
    bool isAtNewPicture() const { return steps % kStepsPerPicture == 0; }
    void step(const std::vector<double>& measured) {
        if (isAtNewPicture()) lead.joints = measured;
        ++steps;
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
            deepestMetres = std::max(deepestMetres, -touch.gapMetres);
            forceNewtons = std::max(forceNewtons, touch.forceNewtons);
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
    return armFiles().onFloor *
           physics::poseOf(forwardKinematics(armFiles().arm.robot, joints)[armFiles().arm.gripperLink]);
}

void putFingersAround(std::vector<double>& joints, Vec3 objectMiddle, double width, double clearanceToFixedFinger) {
    const double halfBarThickness = physics::kBarHandle.barThickness / 2;
    const double kFingerTilt = -75 * kRadiansPerDegree;
    const physics::Quat barTurn = physics::turnAlong({0, 0, directionFromShoulder(objectMiddle) - M_PI / 2});
    const int kRefinements = 3;
    for (int refinement = 0; refinement < kRefinements; ++refinement) {
        const Vec3 towardsJaw = mat3Of(gripperPoseAt(joints).turn).x;
        const double fromMiddle = width / 2 + clearanceToFixedFinger - halfBarThickness;
        ArmOpens::solve(joints, Pose{objectMiddle - towardsJaw * fromMiddle, barTurn}, 0, kFingerTilt);
    }
}
std::vector<double> openJointsAround(Vec3 objectMiddle, double width) {
    std::vector<double> joints = modelAngles({0, -10, 40, 50, 90, kOpenJawDegrees});
    putFingersAround(joints, objectMiddle, width, 0.003);
    return joints;
}

struct GraspPoses {
    Vec3 objectMiddle;
    std::vector<double> open, raised;

    explicit GraspPoses(const GraspObject& object)
        : objectMiddle{0.24, 0, object.height / 2}, open(openJointsAround(objectMiddle, object.width)),
          raised(openJointsAround(objectMiddle + Vec3{0, 0, kLiftMetres}, object.width)) {}
};

void moveFingertips(std::vector<double>& joints, Vec3 offset) {
    const Pose kBetweenFingertipsInGripper{{-0.003, 0, -0.092}, {}};
    const Pose gripper = gripperPoseAt(joints);
    const Vec3 fingerDirection = mat3Of(gripper.turn).z * -1;
    const Pose moved{(gripper * kBetweenFingertipsInGripper).position + offset, gripper.turn};
    ArmOpens::solve(joints, moved, 0, std::asin(fingerDirection.z));
}

class PretendHand {
public:
    PretendHand(unsigned seed, double offsetMetres) : random_(seed), offsetMetres_(offsetMetres) {
        offsetDirection_ = randomDirection();
        offsetAxis_ = normalize(cross(offsetDirection_, randomDirection()));
        const double kTremorRadians = 0.05 * kRadiansPerDegree;
        for (Wave& wave : tremor_) {
            wave = {kTremorRadians * random_.between(0.5, 1.5), 2 * M_PI * random_.between(6, 12),
                    2 * M_PI * random_.between(0, 1)};
        }
    }
    std::vector<double> measured(double seconds, std::vector<double> intended) const {
        const double kSampleSeconds = 1.0 / 120, kServoStepRadians = 2 * M_PI / 4096;
        seconds = std::floor(seconds / kSampleSeconds) * kSampleSeconds;
        if (offsetMetres_ > 0) moveFingertips(intended, offsetAt(seconds));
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

    Vec3 offsetAt(double seconds) const {
        const double kSecondsPerOffsetTurn = 8;
        const physics::Quat turned = physics::turnAlong(offsetAxis_ * (2 * M_PI * seconds / kSecondsPerOffsetTurn));
        return mat3Of(turned) * offsetDirection_ * offsetMetres_;
    }
    Vec3 randomDirection() {
        const double z = random_.between(-1, 1);
        const double azimuth = 2 * M_PI * random_.between(0, 1);
        const double horizontal = std::sqrt(1 - z * z);
        return {horizontal * std::cos(azimuth), horizontal * std::sin(azimuth), z};
    }

    UniformRandom random_;
    double offsetMetres_;
    Vec3 offsetDirection_, offsetAxis_;
    Wave tremor_[kJointCount * kWavesPerJoint];
};

struct ShownUnit {
    double perUnit;
    const char* name;
};
ShownUnit shownUnitOf(const ArmOpens::Thing& thing) {
    return thing.plan.hinge.slides ? ShownUnit{1000, "mm"} : ShownUnit{1 / kRadiansPerDegree, "degrees"};
}

void checkShutsOnAndLifts(const GraspObject& object) {
    const GraspPoses poses(object);
    ArmScene scene(poses.open);
    BodyPlan plan = object.plan;
    plan.pose = {poses.objectMiddle, {}};
    const int body = scene.world.add(plan);
    FollowingArm arm(scene, poses.open);
    const double kLiftsAt = 1.5;
    ContactExtremes closing, lifting;
    double shutAtDegrees = 0, raisedMetres = 0;
    for (long i = 0; i < stepsIn(4); ++i) {
        const double now = i * kStep;
        std::vector<double> measured = poses.open;
        moveArmTowards(measured, poses.raised, progress(now, kLiftsAt, 1));
        turnJawTowards(measured, fullyShutRadians(), progress(now, 0.5, 0.4));
        arm.step(measured);
        (now < kLiftsAt ? closing : lifting).update(scene, {body});
        if (now < kLiftsAt) shutAtDegrees = arm.jawDegrees();
        raisedMetres = scene.world.pose(body).position.z - poses.objectMiddle.z;
    }
    const double deepestMetres = std::max(closing.deepestMetres, lifting.deepestMetres);
    std::printf(
        "      %-6s: the jaw went to %5.1f degrees of %5.1f, %5.2f mm into it, pressing with up to %9.1f N, and it went at up to "
        "%5.2f m/s; lifted by 50 mm it was %5.1f mm up, after up to %5.2f m/s\n",
        object.name, shutAtDegrees, fullyShutDegrees(), deepestMetres * 1000,
        std::max(closing.forceNewtons, lifting.forceNewtons), closing.topSpeed, raisedMetres * 1000, lifting.topSpeed);
    const std::string name = object.name;
    CHECK_MSG(shutAtDegrees > fullyShutDegrees() + 10, name + ": the jaw went through it, to " + number(shutAtDegrees));
    CHECK_MSG(deepestMetres < 0.001, name + ": " + number(closing.deepestMetres) + " m deep");
    CHECK_MSG(std::max(closing.topSpeed, lifting.topSpeed) < 0.5, name + ": thrown at " + number(closing.topSpeed));
    CHECK_MSG(raisedMetres > 0.04, name + ": only " + number(raisedMetres) + " m up");
}

void checkShutsOnHandlesAndOpens() {
    const double kShutSeconds = 0.4;
    ArmOpens arm;
    const World& world = arm.scene.world;
    FollowingArm followingArm(arm.scene, arm.goals());
    std::vector<ContactExtremes> contacts(arm.things.size());
    std::vector<double> openedTo(arm.things.size()), shutAtDegrees(arm.things.size());
    while (world.seconds() < arm.secondsInAll() + 1) {
        arm.aim(arm.scene.world);
        std::vector<double> measured = arm.goals();
        for (const ArmOpens::Thing& thing : arm.things) {
            const bool isShut = world.seconds() - thing.began >= 0 && world.seconds() < thing.ended - ArmOpens::kLetGo;
            const double shutShare = isShut ? progress(world.seconds(), thing.began, kShutSeconds) : 0;
            turnJawTowards(measured, fullyShutRadians(), shutShare);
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
        const ShownUnit unit = shownUnitOf(thing);
        const double frameMoved = length(world.pose(thing.inWorld.frame).position - thing.stands.position);
        std::printf(
            "      %-6s: the jaw went to %5.1f degrees of %5.1f, %5.2f mm into the handle, pressing with up to %9.1f N; it was opened by "
            "%5.1f %s of %5.1f and went at up to %5.2f m/s, its frame went %5.1f mm\n",
            thing.name, shutAtDegrees[i], fullyShutDegrees(), contacts[i].deepestMetres * 1000,
            contacts[i].forceNewtons, openedTo[i] * unit.perUnit, unit.name, thing.opens * unit.perUnit,
            contacts[i].topSpeed, frameMoved * 1000);
        const std::string name = thing.name;
        CHECK_MSG(openedTo[i] > 0.8 * thing.opens, name + ": only opened by " + number(openedTo[i] * unit.perUnit));
        CHECK_MSG(contacts[i].deepestMetres < 0.001, name + ": " + number(contacts[i].deepestMetres) + " m deep");
        CHECK_MSG(contacts[i].topSpeed < 0.5, name + ": thrown at " + number(contacts[i].topSpeed));
    }
}

void testClosesOnThings() {
    test("real grip: what an arm that follows the real one does to a thing on which that one shuts its gripper all the way");
    for (const GraspObject& object : graspObjects()) checkShutsOnAndLifts(object);
    checkShutsOnHandlesAndOpens();
}

struct Outcome {
    std::string failure;
    double topSpeed = 0;
    double deepestMetres = 0;
    double openedShare = 1;
};

Outcome carryBox(const PretendHand& hand) {
    const double kBoxSide = 0.04, kClearance = 0.006, kCarryHeight = 0.06;
    const double kOpenJaw = kOpenJawDegrees * kRadiansPerDegree;
    const Vec3 start{0.21, -0.1, kBoxSide / 2}, target{0.21, 0.1, kBoxSide / 2};
    std::vector<double> intended = openJointsAround(start + Vec3{0, 0, kCarryHeight}, kBoxSide);
    ArmScene scene(intended);
    const Pose boxAtStart{start, physics::turnAlong({0, 0, directionFromShoulder(start)})};
    const physics::ShapePtr boxShape = physics::box({kBoxSide, kBoxSide, kBoxSide});
    const int box = scene.world.add(bodyOf(boxShape, boxAtStart, physicsOf(kPlastic)));
    FollowingArm arm(scene, intended);
    ContactExtremes contact;
    double highestLift = 0;
    for (double now = 0; now < 9.5; now += kStep) {
        const double lowersToGrip = progress(now, 0.3, 1);
        const double shuts = progress(now, 1.5, 0.6);
        const double lifts = progress(now, 2.3, 1);
        const double carries = progress(now, 3.3, 2.3);
        const double lowersToPlace = progress(now, 5.6, 1.2);
        const double opens = progress(now, 7, 0.6);
        const double leaves = progress(now, 7.8, 1);
        const double shutShare = shuts - opens;
        const double loweredShare = lowersToGrip - lifts + lowersToPlace - leaves;
        const Vec3 aimedMiddle = start + (target - start) * carries + Vec3{0, 0, kCarryHeight * (1 - loweredShare)};
        if (arm.isAtNewPicture()) putFingersAround(intended, aimedMiddle, kBoxSide, kClearance * (1 - shutShare));
        intended[modelJointOf(kGripper)] = kOpenJaw + (fullyShutRadians() - kOpenJaw) * shutShare;
        arm.step(arm.isAtNewPicture() ? hand.measured(now, intended) : arm.lead.joints);
        contact.update(scene, {box});
        highestLift = std::max(highestLift, scene.world.pose(box).position.z - kBoxSide / 2);
    }
    const Pose end = scene.world.pose(box);
    const double offTarget = std::hypot(end.position.x - target.x, end.position.y - target.y);
    const bool standsOnFloor = std::fabs(end.position.z - kBoxSide / 2) <= 0.001 && mat3Of(end.turn).z.z >= 0.999;
    Outcome outcome{"", contact.topSpeed, contact.deepestMetres};
    if (highestLift < 0.04) outcome.failure = "was not lifted";
    else if (offTarget > 0.02) outcome.failure = "is " + number(offTarget * 1000) + " mm from where it should be";
    else if (!standsOnFloor) outcome.failure = "does not stand on the floor";
    return outcome;
}

struct HandOpeningThings {
    ArmOpens arm;
    FollowingArm following{arm.scene, arm.goals()};

    explicit HandOpeningThings(Motion motionOfFrames)
        : arm(physicsOf(kPlastic), physics::Moves::Normal, motionOfFrames) {}
    const World& world() const { return arm.scene.world; }
    const ArmOpens::Thing* currentThing() const {
        const ArmOpens::Thing* found = nullptr;
        for (const ArmOpens::Thing& thing : arm.things) {
            if (world().seconds() >= thing.began) found = &thing;
        }
        return found;
    }
    void step(Vec3 offsetInGripper, const PretendHand* unsteadyHand) {
        const double kClearance = 0.006, now = world().seconds();
        arm.aim(arm.scene.world);
        if (!following.isAtNewPicture()) return following.step(following.lead.joints);
        double shutShare = 0;
        for (const ArmOpens::Thing& thing : arm.things) {
            const double shuts = progress(now, thing.began, ArmOpens::kClose);
            const double opens = smoothstep((now - thing.ended + ArmOpens::kLetGo) / ArmOpens::kLetGo);
            shutShare += shuts - opens;
        }
        std::vector<double> intended = arm.goals();
        const Vec3 clearance{-kClearance * (1 - shutShare), 0, 0};
        moveFingertips(intended, mat3Of(gripperPoseAt(intended).turn) * (clearance + offsetInGripper));
        turnJawTowards(intended, fullyShutRadians(), shutShare);
        following.step(unsteadyHand ? unsteadyHand->measured(now, intended) : intended);
    }
};

Outcome outcomeOfOpening(const World& world, const ArmOpens::Thing& thing, const ContactExtremes& contact,
                         double openedTo, double stayedOpenAt) {
    const double kEnoughShare = 2.0 / 3;
    const ShownUnit unit = shownUnitOf(thing);
    const auto shown = [&](double opened) { return number(opened * unit.perUnit) + " " + unit.name; };
    const Pose frame = world.pose(thing.inWorld.frame);
    const double frameMoved = length(frame.position - thing.stands.position);
    Outcome outcome{"", contact.topSpeed, contact.deepestMetres, stayedOpenAt / thing.opens};
    const bool wasPushed = frameMoved > 0.03 || mat3Of(frame.turn).z.z < 0.99;
    if (openedTo < kEnoughShare * thing.opens) outcome.failure = "was only opened by " + shown(openedTo);
    else if (stayedOpenAt < kEnoughShare * thing.opens) outcome.failure = "was shut again to " + shown(stayedOpenAt);
    else if (wasPushed) outcome.failure = "was pushed " + number(frameMoved * 1000) + " mm";
    return outcome;
}

std::vector<Outcome> openAllThree(const PretendHand& hand, Motion motionOfFrames) {
    HandOpeningThings run(motionOfFrames);
    const std::vector<ArmOpens::Thing>& things = run.arm.things;
    const World& world = run.world();
    std::vector<ContactExtremes> contacts(things.size());
    std::vector<double> openedTo(things.size()), stayedOpenAt(things.size());
    while (world.seconds() < run.arm.secondsInAll() + 0.5) {
        run.step({}, &hand);
        for (size_t i = 0; i < things.size(); ++i) {
            const physics::OpenableInWorld& thing = things[i].inWorld;
            contacts[i].update(run.arm.scene, {thing.frame, thing.moving});
            if (world.seconds() < things[i].ended) openedTo[i] = world.angle(thing.hinge);
            if (world.seconds() < things[i].ended + ArmOpens::kBack) stayedOpenAt[i] = world.angle(thing.hinge);
        }
    }
    std::vector<Outcome> outcomes;
    for (size_t i = 0; i < things.size(); ++i) {
        outcomes.push_back(outcomeOfOpening(world, things[i], contacts[i], openedTo[i], stayedOpenAt[i]));
    }
    return outcomes;
}

const char* const kHandTasks[]{"box", "drawer", "door", "lid", "drawer, anchored", "door, anchored", "lid, anchored"};
using OutcomeOfEachTask = std::vector<Outcome>;

OutcomeOfEachTask tryEachTask(const PretendHand& hand) {
    OutcomeOfEachTask outcomes{carryBox(hand)};
    for (const Motion motionOfFrames : {Motion::Free, Motion::Still}) {
        for (const Outcome& outcome : openAllThree(hand, motionOfFrames)) outcomes.push_back(outcome);
    }
    return outcomes;
}

std::vector<OutcomeOfEachTask> tryWithManyHands(int hands, double offsetMetres) {
    std::vector<OutcomeOfEachTask> outcomes(hands);
    std::vector<std::thread> threads;
    const int kThreads = 4;
    for (int first = 0; first < kThreads; ++first) {
        threads.emplace_back([&, first] {
            for (int i = first; i < hands; i += kThreads) {
                const PretendHand hand(1000 + i, offsetMetres);
                outcomes[i] = tryEachTask(hand);
            }
        });
    }
    for (std::thread& thread : threads) thread.join();
    return outcomes;
}

double leastShareThatWorks(bool isAnchored, double offsetMetres) {
    if (!isAnchored) return offsetMetres < 0.004 ? 0.96 : 0.7;
    if (offsetMetres < 0.0005) return 0.96;
    return offsetMetres < 0.002 ? 0.8 : 0.4;
}

void checkHandTask(size_t task, double offsetMetres, const std::vector<OutcomeOfEachTask>& outcomes) {
    const int tries = static_cast<int>(outcomes.size());
    int successes = 0;
    double topSpeed = 0, deepestMetres = 0;
    std::vector<double> openedShares;
    std::string failures;
    for (int i = 0; i < tries; ++i) {
        const Outcome& outcome = outcomes[i][task];
        successes += outcome.failure.empty();
        openedShares.push_back(outcome.openedShare);
        topSpeed = std::max(topSpeed, outcome.topSpeed);
        deepestMetres = std::max(deepestMetres, outcome.deepestMetres);
        const bool isListed = !outcome.failure.empty() && failures.size() < 200;
        if (isListed) failures += "; " + std::to_string(i) + " " + outcome.failure;
    }
    std::nth_element(openedShares.begin(), openedShares.begin() + tries / 2, openedShares.end());
    std::printf(
        "      off by %.0f mm, %-16s: %2d of %d worked, half of them opened by %3.0f%% or more, at most %.2f m/s and %.2f mm deep%s\n",
        offsetMetres * 1000, kHandTasks[task], successes, tries, openedShares[tries / 2] * 100, topSpeed,
        deepestMetres * 1000, failures.c_str());
    const double leastShare = leastShareThatWorks(contains(kHandTasks[task], "anchored"), offsetMetres);
    const std::string name = std::string(kHandTasks[task]) + ", off by " + number(offsetMetres * 1000) + " mm";
    CHECK_MSG(successes >= leastShare * tries, name + ": only " + std::to_string(successes) + " worked");
    CHECK_MSG(topSpeed < 0.5, name + ": thrown at " + number(topSpeed) + " m/s");
    CHECK_MSG(deepestMetres < 0.003, name + ": " + number(deepestMetres) + " m deep");
}

void testHandDoesThings() {
    test("real grip: how often a hand with a tremor, whose way is off by some millimetres, carries a box and opens a drawer, a door and a lid");
    for (const double offsetMetres : {0.0, 0.001, 0.003, 0.005}) {
        const std::vector<OutcomeOfEachTask> outcomes = tryWithManyHands(50, offsetMetres);
        for (size_t task = 0; task < std::size(kHandTasks); ++task) checkHandTask(task, offsetMetres, outcomes);
        std::fflush(stdout);
    }
}

double everFasterJawDegrees(double seconds) {
    const double kHalfSwingDegrees = 50, kHertzAtStart = 0.5, kHertzPerSecond = 0.25;
    const double cycles = kHertzAtStart * seconds + kHertzPerSecond / 2 * seconds * seconds;
    return kHalfSwingDegrees - kHalfSwingDegrees * std::cos(2 * M_PI * cycles);
}

void testJawFollows() {
    test("real grip: with nothing between its fingers the jaw is where the real one is, as every other joint, however quick it goes");
    std::vector<double> start = modelAngles({0, -60, 60, 40, 0, 0});
    start[modelJointOf(kWristRoll)] = start[modelJointOf(kGripper)];
    ArmScene scene(start);
    FollowingArm arm(scene, start);
    const PretendHand hand(7, 0);
    double farthestApart = 0, fastestJaw = 0, jawBefore = start[modelJointOf(kGripper)];
    const double kMovingSeconds = 6, kRestingSeconds = 1;
    std::vector<double> measured;
    for (double now = 0; now < kMovingSeconds + kRestingSeconds; now += kStep) {
        const double motionTime = std::min(now, kMovingSeconds);
        measured = start;
        measured[modelJointOf(kGripper)] = everFasterJawDegrees(motionTime) * kRadiansPerDegree;
        measured = hand.measured(motionTime, measured);
        measured[modelJointOf(kWristRoll)] = measured[modelJointOf(kGripper)];
        arm.step(measured);
        const double jaw = scene.world.angle(scene.hinge(kGripper)), roll = scene.world.angle(scene.hinge(kWristRoll));
        farthestApart = std::max(farthestApart, std::fabs(jaw - roll) / kRadiansPerDegree);
        fastestJaw = std::max(fastestJaw, std::fabs(jaw - jawBefore) / kStep / kRadiansPerDegree);
        jawBefore = jaw;
    }
    const double missAtRest = std::fabs(arm.jawDegrees() - measured[modelJointOf(kGripper)] / kRadiansPerDegree);
    std::printf("      at up to %.0f degrees a second it was at most %.6f degrees from there, and at rest %.6f degrees from the measured angle\n",
                fastestJaw, farthestApart, missAtRest);
    CHECK_MSG(fastestJaw > 500, number(fastestJaw) + " degrees a second is not quick");
    CHECK_MSG(farthestApart < 0.5, number(farthestApart) + " degrees");
    CHECK_MSG(missAtRest < 0.5, number(missAtRest) + " degrees at rest");
}

void testLetsGo() {
    test("real grip: the jaw lets go as soon as the real one opens, and is with it again at once");
    const GraspObject box = graspObjects()[0];
    const GraspPoses poses(box);
    ArmScene holdingScene(poses.open), emptyScene(poses.open);
    BodyPlan plan = box.plan;
    plan.pose = {poses.objectMiddle, {}};
    holdingScene.world.add(plan);
    FollowingArm holdingArm(holdingScene, poses.open), emptyArm(emptyScene, poses.open);
    const double kReopensAt = 1.5;
    double heldDegrees = 0, emptyDegrees = 0, lostContactAt = 0, lastApartAt = 0;
    for (double now = 0; now < 3; now += kStep) {
        std::vector<double> measured = poses.open;
        turnJawTowards(measured, fullyShutRadians(), progress(now, 0.3, 0.6) - progress(now, kReopensAt, 0.15));
        holdingArm.step(measured);
        emptyArm.step(measured);
        if (now < kReopensAt) {
            heldDegrees = holdingArm.jawDegrees();
            emptyDegrees = emptyArm.jawDegrees();
        }
        if (now > kReopensAt && lostContactAt == 0 && emptyArm.jawDegrees() > heldDegrees) lostContactAt = now;
        if (std::fabs(holdingArm.jawDegrees() - emptyArm.jawDegrees()) > 0.5) lastApartAt = now;
    }
    std::printf("      it held at %.1f degrees; opened again in 0.15 seconds, it was with the empty one %.0f ms after that had come so far\n",
                heldDegrees, (lastApartAt - lostContactAt) * 1000);
    CHECK_MSG(heldDegrees > emptyDegrees + 10,
              "it held at " + number(heldDegrees) + " degrees, and the empty one was at " + number(emptyDegrees));
    CHECK_MSG(lastApartAt - lostContactAt < 0.15, number(lastApartAt - lostContactAt) + " s");
}

std::vector<int> addFallingThings(World& world, UniformRandom& random) {
    std::vector<int> bodies;
    for (int i = 0; i < 12; ++i) {
        const double side = random.between(0.03, 0.06), x = random.between(0.15, 0.35), y = random.between(-0.25, 0.25);
        const double heightClearOfOthers = 0.3 + 0.07 * i;
        const Vec3 size{side, side, side};
        const physics::ShapePtr shape = i % 3 ? physics::box(size) : physics::ball(size);
        bodies.push_back(world.add(bodyOf(shape, {{x, y, heightClearOfOthers}, {}}, physicsOf(kPlastic))));
    }
    return bodies;
}

void addWallAndCabinets(World& world, UniformRandom& random) {
    const Pose wall{{0.3, random.between(0.12, 0.2), 0.125}, {}};
    world.add(bodyOf(physics::box({0.02, 0.1, 0.25}), wall, physicsOf(kPlastic), Motion::Still));
    const Vec3 kCabinet{0.12, 0.12, 0.10};
    const physics::OpenableForm form = formOf(physics::OpenableKind::CabinetWithDoor, kCabinet, 0.004);
    const auto addCabinet = [&](double x, double y, Motion motion) {
        const Pose place{{x, y, kCabinet.z / 2}, physics::turnAlong({0, 0, random.between(-3, 3)})};
        addOpenable(world, openable(form, physicsOf(kPlastic), physics::Moves::Normal), place, motion);
    };
    const double yOfAnchored = random.between(-0.25, -0.15);
    addCabinet(0.28, yOfAnchored, Motion::Still);
    const double yOfLoose = random.between(-0.05, 0.05);
    addCabinet(0.45, yOfLoose, Motion::Free);
}

struct CollisionRun {
    int touchedSteps = 0;
    double farthestBeyondStop = 0, topSpeed = 0;
    bool isUntouchedAtEnd = false;
    double missAtEndDegrees = 0;
};
CollisionRun runIntoThings(unsigned seed) {
    const Joint& jawJoint = armFiles().arm.robot.joints[modelJointOf(kGripper)];
    const double kExtraJawTravel = 12.5 * kRadiansPerDegree;
    const double lowestJaw = jawJoint.lower, highestJaw = jawJoint.upper + kExtraJawTravel;
    UniformRandom random(seed);
    const auto anyPose = [&] {
        return modelAngles({random.between(-60, 60), random.between(-30, 60), random.between(-40, 60),
                            random.between(-60, 90), random.between(-90, 90), random.between(0, 90)});
    };
    const std::vector<double> rest = modelAngles({0, -100, 90, 60, 0, 10});
    std::vector<double> from = rest, to = anyPose();
    ArmScene scene(rest);
    World& world = scene.world;
    const std::vector<int> looseBodies = addFallingThings(world, random);
    addWallAndCabinets(world, random);
    FollowingArm arm(scene, rest);
    CollisionRun result;
    const double kSecondsPerMove = 0.7;
    for (long i = 0; i < stepsIn(8); ++i) {
        const double sinceMoveBegan = std::fmod(i * kStep, kSecondsPerMove);
        if (i > 0 && sinceMoveBegan < kStep) {
            from = to;
            to = anyPose();
        }
        const double share = smoothstep(sinceMoveBegan / kSecondsPerMove);
        std::vector<double> measured = from;
        for (size_t joint = 0; joint < measured.size(); ++joint) measured[joint] += (to[joint] - from[joint]) * share;
        arm.step(measured);
        const double jaw = world.angle(scene.hinge(kGripper));
        result.touchedSteps += world.isTouched(scene.hinge(kGripper));
        result.farthestBeyondStop =
            std::max({result.farthestBeyondStop, lowestJaw - jaw, jaw - highestJaw, std::isfinite(jaw) ? 0 : 1e300});
        for (const int body : looseBodies) result.topSpeed = std::max(result.topSpeed, length(world.velocity(body)));
    }
    for (long i = 0; i < stepsIn(1); ++i) arm.step(rest);
    result.isUntouchedAtEnd = !world.isTouched(scene.hinge(kGripper));
    result.missAtEndDegrees = std::fabs(arm.jawDegrees() - rest[modelJointOf(kGripper)] / kRadiansPerDegree);
    return result;
}

void testRunsIntoThings() {
    test("real grip: whatever the arm runs into, nothing flies off, its jaw stays between its end stops, and is where the real one is once nothing touches it");
    double farthestBeyondStop = 0, farthestApart = 0, topSpeed = 0;
    int touchedSteps = 0, untouchedRuns = 0;
    for (int run = 0; run < 24; ++run) {
        const CollisionRun result = runIntoThings(run);
        touchedSteps += result.touchedSteps;
        farthestBeyondStop = std::max(farthestBeyondStop, result.farthestBeyondStop);
        topSpeed = std::max(topSpeed, result.topSpeed);
        if (!result.isUntouchedAtEnd) continue;
        ++untouchedRuns;
        farthestApart = std::max(farthestApart, result.missAtEndDegrees);
    }
    std::printf("      in 24 runs its jaw was touched in %d steps and went at most %.3f degrees past an end stop; in %d nothing touched it in the end, and it "
                "was at most %.4f degrees from the real one. The fastest thing went %.1f m/s\n",
                touchedSteps, farthestBeyondStop / kRadiansPerDegree, untouchedRuns, farthestApart, topSpeed);
    CHECK_MSG(touchedSteps > 1000, "only touched in " + std::to_string(touchedSteps) + " steps");
    CHECK_MSG(farthestBeyondStop < 1 * kRadiansPerDegree,
              number(farthestBeyondStop / kRadiansPerDegree) + " degrees past an end stop");
    CHECK_MSG(topSpeed < 20, "a thing flew off at " + number(topSpeed) + " m/s");
    CHECK_MSG(untouchedRuns > 12, "it was free in the end in only " + std::to_string(untouchedRuns) + " runs");
    CHECK_MSG(farthestApart < 0.5, number(farthestApart) + " degrees from the real one in the end");
}

enum class LedBy { Sliders, RealArm };

const double kOwnWeight = 0;

physics::Mass scaledToGrams(const physics::Mass& mass, double grams) {
    const double scale = grams / 1000 / mass.kg;
    return {mass.kg * scale, mass.centre, {mass.inertia.x * scale, mass.inertia.y * scale, mass.inertia.z * scale}};
}

double forceBetween(const World& world, int bodyA, int bodyB) {
    double newtons = 0;
    for (const Touch& touch : world.touches()) {
        const bool isBetween =
            (touch.bodyA == bodyA && touch.bodyB == bodyB) || (touch.bodyA == bodyB && touch.bodyB == bodyA);
        if (isBetween) newtons += touch.forceNewtons;
    }
    return newtons;
}

struct GripResult {
    double newtons = 0, millimetresUp = 0, jawDegrees = 0, deepestMetres = 0, topSpeed = 0;
};
GripResult gripAndLift(const GraspObject& object, double grams, double shutDegrees, LedBy ledBy,
                       Vec3 objectOffset = {}) {
    const GraspPoses poses(object);
    ArmScene scene(poses.open);
    BodyPlan plan = object.plan;
    plan.pose = {poses.objectMiddle + objectOffset, {}};
    if (grams != kOwnWeight) plan.mass = scaledToGrams(physics::massOf(plan.pieces), grams);
    const int body = scene.world.add(plan), jawBody = scene.body("moving_jaw_so101_v1_link");
    FollowingArm arm(scene, poses.open);
    arm.lead.isMeasured = ledBy == LedBy::RealArm;
    if (ledBy == LedBy::Sliders) {
        for (int k = 0; k < kGripper; ++k) scene.world.setOnPath(scene.hinge(k), true);
    }
    const double kLiftsAt = 1.5;
    ContactExtremes contact;
    GripResult result;
    for (double now = 0; now < 5; now += kStep) {
        std::vector<double> measured = poses.open;
        moveArmTowards(measured, poses.raised, progress(now, kLiftsAt, 1.5));
        turnJawTowards(measured, shutDegrees * kRadiansPerDegree, progress(now, 0.3, 0.6));
        arm.step(measured);
        contact.update(scene, {body});
        if (now < kLiftsAt) {
            result.newtons = forceBetween(scene.world, body, jawBody);
            result.jawDegrees = arm.jawDegrees();
        }
    }
    result.millimetresUp = (scene.world.pose(body).position.z - poses.objectMiddle.z) * 1000;
    result.deepestMetres = contact.deepestMetres;
    result.topSpeed = contact.topSpeed;
    return result;
}

double heaviestLiftedGrams(const GraspObject& object, LedBy ledBy, Vec3 objectOffset) {
    double lifted = 1, tooHeavy = 3000;
    while (tooHeavy / lifted > 1.03) {
        const double grams = std::sqrt(lifted * tooHeavy);
        const bool isLifted = gripAndLift(object, grams, fullyShutDegrees(), ledBy, objectOffset).millimetresUp > 40;
        (isLifted ? lifted : tooHeavy) = grams;
    }
    return lifted;
}

double meanHeaviestLiftedGrams(const GraspObject& object, LedBy ledBy) {
    std::printf("      %-4s, shut all the way %s: it lifts up to", object.name, ledBy == LedBy::RealArm ? "by hand       " : "by the sliders");
    const int kPlaces = 7;
    const double kMetresApart = 0.0001;
    double mean = 0;
    for (int place = 0; place < kPlaces; ++place) {
        const double grams = heaviestLiftedGrams(object, ledBy, {(place - kPlaces / 2) * kMetresApart, 0, 0});
        mean += grams / kPlaces;
        std::printf(" %.0f", grams);
    }
    std::printf(" g, on average %.0f g\n", mean);
    return mean;
}

void testHoldsAsFirmly() {
    test("real grip: a jaw that follows the real one holds things as firmly as one that the sliders shut just as far");
    for (const GraspObject& object : graspObjects()) {
        const std::string name = object.name;
        const double contactDegrees = gripAndLift(object, kOwnWeight, fullyShutDegrees(), LedBy::Sliders).jawDegrees;
        for (const double degreesBeyond : {3.0, 6.0, 1000.0}) {
            const double shutDegrees = std::max(contactDegrees - degreesBeyond, fullyShutDegrees());
            const GripResult bySliders = gripAndLift(object, kOwnWeight, shutDegrees, LedBy::Sliders);
            const GripResult byHand = gripAndLift(object, kOwnWeight, shutDegrees, LedBy::RealArm);
            std::printf(
                "      %-4s, shut to %5.1f degrees: by the sliders %5.2f N at %5.2f degrees, at most %.3f mm deep and %.2f m/s, and %4.1f mm up; "
                "by hand %5.2f N at %5.2f degrees, %.3f mm, %.2f m/s and %4.1f mm\n",
                object.name, shutDegrees, bySliders.newtons, bySliders.jawDegrees, bySliders.deepestMetres * 1000,
                bySliders.topSpeed, bySliders.millimetresUp, byHand.newtons, byHand.jawDegrees,
                byHand.deepestMetres * 1000, byHand.topSpeed, byHand.millimetresUp);
            CHECK_MSG(std::fabs(byHand.newtons / bySliders.newtons - 1) < 0.1,
                      name + ": " + number(byHand.newtons) + " N by hand, " + number(bySliders.newtons));
            CHECK_MSG(byHand.deepestMetres < 1.1 * bySliders.deepestMetres + 5e-5,
                      name + ": " + number(byHand.deepestMetres) + " m deep by hand, " +
                          number(bySliders.deepestMetres));
            CHECK_MSG(byHand.topSpeed < 1.1 * bySliders.topSpeed + 0.02,
                      name + ": " + number(byHand.topSpeed) + " m/s by hand, " + number(bySliders.topSpeed));
        }
        const double gramsBySliders = meanHeaviestLiftedGrams(object, LedBy::Sliders);
        const double gramsByHand = meanHeaviestLiftedGrams(object, LedBy::RealArm);
        CHECK_MSG(gramsByHand > 0.9 * gramsBySliders,
                  name + ": only " + number(gramsByHand) + " g by hand, " + number(gramsBySliders) + " by the sliders");
    }
}

void testLoosensItsGrip() {
    test("real grip: a jaw that is told at once to press less hard doesn't open, and keeps what it could also have lifted that way");
    const double kLoosensAt = 1.5;
    for (const GraspObject& object : graspObjects()) {
        const double contactDegrees = gripAndLift(object, kOwnWeight, fullyShutDegrees(), LedBy::Sliders).jawDegrees;
        for (const double degreesBeyond : {3.0, 5.0, 10.0, 25.0}) {
            const double loosenedDegrees = contactDegrees - degreesBeyond, kLifted = 40;
            const bool isLiftedThatWay = gripAndLift(object, kOwnWeight, loosenedDegrees, LedBy::Sliders).millimetresUp > kLifted;
            const GraspPoses poses(object);
            ArmScene scene(poses.open);
            BodyPlan plan = object.plan;
            plan.pose = {poses.objectMiddle, {}};
            const int body = scene.world.add(plan);
            FollowingArm arm(scene, poses.open);
            arm.lead.isMeasured = false;
            arm.lead.loosensGently = true;
            for (int k = 0; k < kGripper; ++k) scene.world.setOnPath(scene.hinge(k), true);
            double heldAt = 0, widest = -1000, pressedWith = 0, pressesWith = 0;
            for (double now = 0; now < 4; now += kStep) {
                std::vector<double> target = poses.open;
                moveArmTowards(target, poses.raised, progress(now, kLoosensAt + 0.5, 1.5));
                turnJawTowards(target, fullyShutRadians(), progress(now, 0.3, 0.6));
                if (now >= kLoosensAt) target[modelJointOf(kGripper)] = loosenedDegrees * kRadiansPerDegree;
                arm.step(target);
                (now < kLoosensAt ? pressedWith : pressesWith) = std::fabs(scene.world.drive(scene.hinge(kGripper)));
                if (now < kLoosensAt) heldAt = arm.jawDegrees();
                else widest = std::max(widest, arm.jawDegrees());
            }
            const double millimetresUp = (scene.world.pose(body).position.z - poses.objectMiddle.z) * 1000;
            if (degreesBeyond == 3) CHECK_MSG(pressesWith < 0.95 * pressedWith, std::string(object.name) + ": its motor goes from " + number(pressedWith) + " to " + number(pressesWith));
            CHECK_MSG(widest < heldAt + 0.5 && (millimetresUp > kLifted || !isLiftedThatWay),
                      std::string(object.name) + ", told to press from " + number(degreesBeyond) + " degrees inside: the jaw opens by " +
                          number(widest - heldAt) + " degrees, and the thing is " + number(millimetresUp) + " mm up");
        }
    }
}

constexpr double kFarthestTriedMillimetres = 30;

bool isHeldAndOpen(const ArmScene& scene, const ArmOpens::Thing& thing) {
    const bool isOpen = scene.world.angle(thing.inWorld.hinge) > 0.5 * thing.opens;
    if (!isOpen) return false;
    const std::vector<Touch> touches = scene.world.touches();
    return std::any_of(touches.begin(), touches.end(), [&](const Touch& touch) {
        return (touch.bodyA == thing.inWorld.moving || touch.bodyB == thing.inWorld.moving) &&
               (scene.isOfArm(touch.bodyA) || scene.isOfArm(touch.bodyB));
    });
}

std::array<bool, 3> areHeldUntilRelease(Motion motionOfFrames, Vec3 offsetWhenPulled) {
    HandOpeningThings run(motionOfFrames);
    const World& world = run.world();
    std::array<bool, 3> isHeld{};
    while (world.seconds() < run.arm.things.back().ended) {
        const ArmOpens::Thing* const current = run.currentThing();
        const double pulledShare =
            current ? smoothstep((world.seconds() - current->began - ArmOpens::kClose) / ArmOpens::kPull) : 0;
        run.step(offsetWhenPulled * pulledShare, nullptr);
        for (size_t i = 0; i < isHeld.size(); ++i) {
            const ArmOpens::Thing& thing = run.arm.things[i];
            const double releasedAt = thing.ended - ArmOpens::kLetGo;
            const bool isAtRelease = std::fabs(world.seconds() - releasedAt) <= kStep;
            if (isAtRelease && isHeldAndOpen(run.arm.scene, thing)) isHeld[i] = true;
        }
    }
    return isHeld;
}

std::array<double, 3> largestToleratedMillimetres(Motion motionOfFrames, Vec3 side) {
    std::array<double, 3> tolerated{};
    std::array<bool, 3> isLost{};
    const auto areAllLost = [&] { return isLost[0] && isLost[1] && isLost[2]; };
    for (double offset = 1; offset <= kFarthestTriedMillimetres && !areAllLost(); offset += offset < 10 ? 1 : 2) {
        const std::array<bool, 3> isHeld = areHeldUntilRelease(motionOfFrames, side * (offset / 1000));
        for (size_t i = 0; i < isHeld.size(); ++i) {
            if (!isHeld[i]) isLost[i] = true;
            if (!isLost[i]) tolerated[i] = offset;
        }
    }
    return tolerated;
}

void testHowFarOff() {
    test("real grip: how far a hand may be from the way of a handle before that slips out of the fingers");
    const std::pair<const char*, Vec3> sidesInGripper[]{
        {"towards the jaw", {1, 0, 0}},      {"away from the jaw", {-1, 0, 0}}, {"past the handle", {0, 0, -1}},
        {"back from the handle", {0, 0, 1}}, {"along its bar", {0, 1, 0}},      {"along it the other way", {0, -1, 0}}};
    struct Experiment {
        bool isAnchored;
        const char* sideName;
        Vec3 side;
        std::array<double, 3> toleratedMillimetres;
    };
    std::vector<Experiment> experiments;
    for (const bool isAnchored : {false, true}) {
        for (const auto& [name, side] : sidesInGripper) experiments.push_back({isAnchored, name, side, {}});
    }
    std::vector<std::thread> threads;
    for (Experiment& experiment : experiments) {
        threads.emplace_back([&experiment] {
            const Motion motionOfFrames = experiment.isAnchored ? Motion::Still : Motion::Free;
            experiment.toleratedMillimetres = largestToleratedMillimetres(motionOfFrames, experiment.side);
        });
    }
    for (std::thread& thread : threads) thread.join();
    for (const Experiment& experiment : experiments) {
        const auto& [drawer, door, lid] = experiment.toleratedMillimetres;
        std::printf(
            "      %s, %-22s: the drawer is held up to %2.0f mm off, the door up to %2.0f, the lid up to %2.0f, of %.0f tried\n",
            experiment.isAnchored ? "anchored" : "loose   ", experiment.sideName, drawer, door, lid,
            kFarthestTriedMillimetres);
        const double least = std::min({drawer, door, lid});
        CHECK_MSG(least >= (experiment.isAnchored ? 2 : 5),
                  std::string(experiment.sideName) + ": slips at " + number(least + 1) + " mm");
    }
}

}

void testRealGrip() {
    testClosesOnThings();
    testJawFollows();
    testLetsGo();
    testRunsIntoThings();
    testHoldsAsFirmly();
    testLoosensItsGrip();
}

void testPretendHand() { testHandDoesThings(); }

void testHandOff() { testHowFarOff(); }
