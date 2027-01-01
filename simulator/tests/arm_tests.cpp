#include "arm_tests.h"

#include <functional>
#include <random>

#include "arm_scene.h"
#include "kinematics.h"
#include "physics/hollow.h"
#include "real_runs.h"

namespace {

using physics::Pose;

void testLinkWeights() {
    test("arm: each link has the weight of the URDF, and all together 685 g");
    const double kArmKg = 0.68503, kBaseKg = 0.16438;
    const Robot& robot = armFiles().arm.robot;
    ArmScene scene(modelAngles({0, 0, 0, 0, 0, 0}));
    double totalKg = 0;
    for (const Link& link : robot.links) totalKg += link.mass.kg;
    CHECK_NEAR(totalKg, kArmKg, 1e-4);
    double movingKg = 0;
    for (int body = 0; body < scene.world.bodyCount(); ++body) movingKg += scene.world.massKg(body);
    CHECK_NEAR(movingKg, kArmKg - kBaseKg, 1e-4);
    CHECK_NEAR(scene.world.massKg(scene.body("lower_arm_link")), 0.11059, 1e-9);
    CHECK_VEC(robot.links[1].mass.centre, (Vec3{-0.0291212, -1.1565e-05, -0.0230619}), 1e-9);
    CHECK(scene.world.hingeCount() == 6);
}

void testLinkWeightsAgainstParts() {
    test("arm: each link of the URDF weighs what its parts and screws add up to, in the right place");
    FILE* const script = popen("\"" TEST_PYTHON "\" \"" TEST_ARM_WEIGHTS "\" \"" TEST_URDF "\"", "r");
    for (const Link& link : armFiles().arm.robot.links) {
        if (link.visuals.empty()) continue;
        char name[64] = "";
        double kg = 0, xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
        Vec3 centre;
        CHECK(script && std::fscanf(script, "%63s %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", name, &kg, &centre.x,
                                    &centre.y, &centre.z, &xx, &xy, &xz, &yy, &yz, &zz) == 11);
        CHECK_MSG(link.name == name, link.name + " and not " + name);
        CHECK_MSG(std::fabs(link.mass.kg - kg) < 1e-6,
                  link.name + " has " + number(link.mass.kg) + " kg and not " + number(kg));
        CHECK_VEC(link.mass.centre, centre, 1e-6);
        CHECK_VEC(link.mass.inertia.x, (Vec3{xx, xy, xz}), 1e-9);
        CHECK_VEC(link.mass.inertia.y, (Vec3{xy, yy, yz}), 1e-9);
        CHECK_VEC(link.mass.inertia.z, (Vec3{xz, yz, zz}), 1e-9);
    }
    if (script) CHECK(pclose(script) == 0);
}

void testLinkPlaces() {
    test("arm: its links are where the forward kinematics puts them");
    const Robot& robot = armFiles().arm.robot;
    Random random(5);
    double largestError = 0;
    for (int i = 0; i < 50; ++i) {
        std::vector<double> angles;
        for (const Joint& joint : robot.joints) angles.push_back(random.between(joint.lower, joint.upper));
        const ArmScene posed(angles);
        const std::vector<Mat4> expectedFromBase = forwardKinematics(robot, angles);
        for (size_t link = 0; link < robot.links.size(); ++link) {
            if (robot.links[link].visuals.empty()) continue;
            const Mat4 expected = matrixOf(armFiles().onFloor) * expectedFromBase[link];
            const Mat4 found = matrixOf(posed.world.pose(posed.arm.bodyOfLink[link]));
            for (int n = 0; n < 12; ++n) {
                const double error = found.at(n / 4, n % 4) - expected.at(n / 4, n % 4);
                largestError = std::max(largestError, std::fabs(error));
            }
        }
    }
    CHECK_MSG(largestError < 1e-9, number(largestError));
}

const std::vector<std::vector<double>> kFivePoses = {{0, 78, -90, 0, 0, 0},
                                                     {40, 60, -30, 20, 0, 30},
                                                     {-70, 20, 30, 40, 90, 0},
                                                     {0, -40, 60, -50, 45, 60},
                                                     {110, 75, -75, 60, -120, 10}};

constexpr int kLiftingJoints[] = {1, 2, 3};
const std::vector<double> kStretched = {0, 55, -55, -5, 0, 0};

ArmScene armWithoutFloor(const std::vector<double>& angles) {
    return ArmScene(angles, kArmMotors, false, armFiles().arm.robot, false);
}

std::vector<double> weightTorques(const ArmScene& scene) {
    std::string command = std::string("\"" TEST_PYTHON "\" \"" TEST_ARM_TORQUES "\" \"" TEST_URDF "\"");
    for (int hinge = 0; hinge < kJointCount; ++hinge) command += " " + number(scene.world.angle(hinge));
    std::vector<double> torques(kJointCount);
    FILE* const script = popen(command.c_str(), "r");
    for (double& torque : torques) CHECK(script && std::fscanf(script, "%lf", &torque) == 1);
    if (script) CHECK(pclose(script) == 0);
    return torques;
}

void testHolding() {
    test("arm: in five poses the motors and the friction in their gears hold just what the script says, weight times lever");
    double largestErrorShare = 0;
    for (const std::vector<double>& degrees : kFivePoses) {
        ArmScene scene = armWithoutFloor(modelAngles(degrees));
        scene.run(3);
        CHECK_MSG(scene.armTouches().empty(), scene.armTouches());
        const std::vector<double> expected = weightTorques(scene);
        double largestTorque = 0;
        for (double torque : expected) largestTorque = std::max(largestTorque, std::fabs(torque));
        CHECK_MSG(largestTorque > 0.05, "a pose that needs no torque shows nothing");
        for (int hinge = 0; hinge < kJointCount; ++hinge) {
            const double held = scene.world.motorTorque(hinge) + scene.world.frictionTorque(hinge);
            const double error = std::fabs(held - expected[hinge]), size = std::fabs(expected[hinge]);
            CHECK_MSG(error < std::max(0.02 * size, 0.001 * largestTorque),
                      "hinge " + number(hinge) + " holds " + number(held) + " and not " + number(expected[hinge]));
            if (size > 0.01) largestErrorShare = std::max(largestErrorShare, error / size);
        }
    }
    std::printf("      off by at most %.4f %%\n", largestErrorShare * 100);
}

bool isBorneByFriction(const ArmScene& scene, const ArmMotors& motors) {
    const std::vector<double> torques = weightTorques(scene);
    for (int k = 0; k < kJointCount; ++k) {
        const physics::HingeFriction friction = servoOf(motors.kind, motors.volts, motors.gears[k].gear).friction;
        const double load = std::fabs(torques[scene.hinge(k)]);
        if (!(load < 1.1 * (friction.dry + friction.perLoad * load))) return false;
    }
    return true;
}

void testFalling() {
    test("arm: without power it sinks unless its friction bears it, is not thrown about, and comes to rest");
    int sinkingPoses = 0;
    ArmMotors unpowered = kArmMotors;
    unpowered.volts = 0;
    const std::vector<std::vector<double>> poses = {
        kStretched, {0, 0, -90, 0, 0, 0}, {40, -45, 0, 0, 30, 30}, {-70, 0, -45, 20, 60, 0}};
    for (const std::vector<double>& degrees : poses) {
        ArmScene scene(modelAngles(degrees), unpowered, true);
        const int gripperBody = scene.body("gripper_link");
        const double heightBefore = scene.world.pose(gripperBody).position.z;
        const bool staysUp = isBorneByFriction(scene, unpowered);
        double fastestJoint = 0;
        for (long i = stepsIn(40); i > 0; --i) {
            scene.world.step();
            for (int hinge = 0; hinge < kJointCount; ++hinge) {
                fastestJoint = std::max(fastestJoint, std::fabs(scene.world.turningSpeed(hinge)));
            }
        }
        const double heightAfter = scene.world.pose(gripperBody).position.z;
        CHECK_MSG(staysUp ? std::fabs(heightAfter - heightBefore) < 0.001 : heightAfter < heightBefore - 0.05,
                  std::string(staysUp ? "borne, " : "") + "from " + number(heightBefore) + " to " +
                      number(heightAfter) + " m");
        sinkingPoses += !staysUp;
        CHECK_MSG(fastestJoint < 5, number(fastestJoint) + " radians per second");
        CHECK(scene.world.isAsleep(gripperBody));
    }
    CHECK_MSG(sinkingPoses >= 3, number(sinkingPoses) + " poses");
}

constexpr double kFrictionHinders = 1, kFrictionHelps = -1;

double loadTorqueAtFullDrive(const Servo& servo, double frictionSign) {
    const double perLoad = frictionSign * servo.friction.perLoad, dry = frictionSign * servo.friction.dry;
    return (servo.motor.stallTorque() * (1 - perLoad) - dry) / (1 + perLoad);
}
double driveForLoadTorque(const Servo& servo, double loadTorque, double frictionSign) {
    const double perLoad = frictionSign * servo.friction.perLoad, dry = frictionSign * servo.friction.dry;
    const double motorTorque = (loadTorque * (1 + perLoad) + dry) / (1 - perLoad);
    return std::clamp(motorTorque / servo.motor.stallTorque(), 0.0, 1.0);
}

struct LoadLimit {
    double kg = 0;
    int weakestJoint = -1;
    double volts = 0;
    std::vector<double> drives;
};
LoadLimit loadLimitByFormula(const ArmMotors& motors, double frictionSign) {
    const Arm& arm = armFiles().arm;
    const std::vector<double> angles = modelAngles(kStretched);
    const std::vector<Mat4> poses = forwardKinematics(arm.robot, angles);
    const ArmScene scene(angles, motors);
    const std::vector<double> weightTorqueOfHinge = weightTorques(scene);
    const auto ownTorque = [&](int k) { return weightTorqueOfHinge[scene.hinge(k)]; };
    const auto leverOf = [&](int k) {
        const Mat4& jointPose = poses[arm.robot.joints[arm.jointMaps[k].modelJoint].child];
        return tipPosition(arm, poses).x - jointPose.at(0, 3);
    };
    LoadLimit limit;
    limit.volts = motors.volts;
    limit.drives.resize(kJointCount);
    const auto servoAt = [&](int k) { return servoOf(motors.kind, limit.volts, motors.gears[k].gear); };
    const int kIterationsUntilVoltsSettle = 30;
    for (int iteration = 0; iteration < kIterationsUntilVoltsSettle; ++iteration) {
        limit.kg = 1e300;
        for (int k : kLiftingJoints) {
            const double torqueToSpare = loadTorqueAtFullDrive(servoAt(k), frictionSign) - std::fabs(ownTorque(k));
            const double kg = torqueToSpare / (kGravity * leverOf(k));
            if (kg < limit.kg) {
                limit.kg = kg;
                limit.weakestJoint = k;
            }
        }
        double ampsPerVolt = 0;
        for (int k : kLiftingJoints) {
            const Servo servo = servoAt(k);
            const double loadTorque = std::fabs(ownTorque(k)) + limit.kg * kGravity * leverOf(k);
            const double drive = driveForLoadTorque(servo, loadTorque, frictionSign);
            limit.drives[k] = std::copysign(drive, ownTorque(k));
            ampsPerVolt += drive * drive * servo.motor.ampsPerVolt();
        }
        limit.volts = motors.volts / (1 + motors.supplyOhms * ampsPerVolt);
    }
    return limit;
}

struct Supply {
    const char* name;
    ArmMotors motors;
};
std::vector<Supply> suppliesToTry() {
    ArmMotors at7Volts = kArmMotors, sellerGears = kArmMotors;
    at7Volts.volts = kServo7Volts.volts;
    for (JointGear& gear : sellerGears.gears) gear.gear = kGearOfSeller;
    ArmMotors at12Volts = sellerGears;
    at12Volts.kind = kServo12Volts;
    at12Volts.volts = kServo12Volts.volts;
    return {{"its own supply", kArmMotors},
            {"7.4 V", at7Volts},
            {"its own supply and 1:345 in all six", sellerGears},
            {"the 12 V kind and 1:345 in all six", at12Volts}};
}

ArmScene stretchedArmWithLoad(const LoadLimit& limit, const ArmMotors& motors, double kg, double degreesBelowGoal) {
    const Arm& arm = armFiles().arm;
    std::vector<double> angles = modelAngles(kStretched), goals = angles;
    for (int k : kLiftingJoints) {
        const int joint = arm.jointMaps[k].modelJoint;
        const bool isWeakest = k == limit.weakestJoint;
        goals[joint] += limit.drives[k] * (isWeakest ? 1 : kFullVoltageDegrees * kRadiansPerDegree);
        if (isWeakest) angles[joint] -= std::copysign(degreesBelowGoal * kRadiansPerDegree, limit.drives[k]);
    }
    ArmScene scene(angles, motors, false, robotHolding(kg), false);
    for (int k : kLiftingJoints) scene.world.setGoal(scene.hinge(k), {goals[arm.jointMaps[k].modelJoint], 0});
    return scene;
}

double loadToTry(const LoadLimit& limit, bool isTooMuch) { return limit.kg * (isTooMuch ? 1.07 : 0.93); }

double degreesUpFrom(double angleBefore, const ArmScene& scene, const LoadLimit& limit) {
    const double up = std::copysign(1.0, limit.drives[limit.weakestJoint]);
    return up * (scene.world.angle(scene.hinge(limit.weakestJoint)) - angleBefore) / kRadiansPerDegree;
}

void testHoldingLoads() {
    test("arm: at full stretch it holds just under what its weakest joint can bear, and gives way under just more");
    for (const auto& [supplyName, motors] : suppliesToTry()) {
        const LoadLimit limit = loadLimitByFormula(motors, kFrictionHelps);
        for (bool isTooMuch : {false, true}) {
            ArmScene scene = stretchedArmWithLoad(limit, motors, loadToTry(limit, isTooMuch), 0);
            const double before = scene.world.angle(scene.hinge(limit.weakestJoint));
            scene.run(0.2);
            const double volts = scene.world.volts(scene.arm.supply);
            scene.run(3.8);
            const double saggedDegrees = -degreesUpFrom(before, scene, limit);
            CHECK_MSG(isTooMuch ? saggedDegrees > 2 * kFullVoltageDegrees : std::fabs(saggedDegrees) < 0.5,
                      std::string(supplyName) + ", " + (isTooMuch ? "over" : "under") + ": it sagged by " +
                          number(saggedDegrees) + " degrees");
            CHECK_MSG(std::fabs(volts - limit.volts) < 0.02 * limit.volts,
                      number(volts) + " V and not " + number(limit.volts));
        }
        std::printf("      with %s: %.0f g at %.2f V, then %s gives way\n", supplyName, limit.kg * 1000, limit.volts,
                    kStreamedJointNames[limit.weakestJoint]);
    }
}

void testLiftingLoads() {
    test("arm: at full stretch it lifts just under what its weakest joint can, and not just more");
    for (const auto& [supplyName, motors] : suppliesToTry()) {
        const LoadLimit limit = loadLimitByFormula(motors, kFrictionHinders);
        for (bool isTooMuch : {false, true}) {
            ArmScene scene = stretchedArmWithLoad(limit, motors, loadToTry(limit, isTooMuch), 3);
            scene.run(1);
            const double before = scene.world.angle(scene.hinge(limit.weakestJoint));
            scene.run(1);
            const double risenDegrees = degreesUpFrom(before, scene, limit);
            CHECK_MSG(isTooMuch ? std::fabs(risenDegrees) < 0.01 : risenDegrees > 1,
                      std::string(supplyName) + ", " + (isTooMuch ? "over" : "under") + ": it rose by " +
                          number(risenDegrees) + " degrees");
        }
        std::printf("      with %s: %.0f g at %.2f V, as much as %s can\n", supplyName, limit.kg * 1000, limit.volts,
                    kStreamedJointNames[limit.weakestJoint]);
    }
}

void testRealSag() {
    test("arm: standing still it sags as far as the real one did");
    std::vector<std::istringstream> lines = linesOf(TEST_REAL_SAG);
    CHECK(lines.size() == 14);
    if (lines.size() != 14) return;
    std::string word;
    Calibration calibration;
    lines[0] >> word;
    calibration.least = readTicks(lines[0]);
    lines[1] >> word;
    calibration.most = readTicks(lines[1]);
    std::vector<double> errors;
    for (size_t i = 2; i < lines.size(); ++i) {
        std::string day, time;
        lines[i] >> day >> time;
        const std::vector<double> goal = calibration.modelJoints(readTicks(lines[i]));
        const std::vector<double> measured = calibration.modelJoints(readTicks(lines[i]));
        CHECK(!lines[i].fail());
        ArmScene scene = armWithoutFloor(goal);
        scene.run(3);
        std::printf("      %s", time.c_str());
        for (int k : kLiftingJoints) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double realSag = (goal[joint] - measured[joint]) / kRadiansPerDegree;
            const double simulatedSag = (goal[joint] - scene.world.angle(scene.hinge(k))) / kRadiansPerDegree;
            errors.push_back(std::fabs(simulatedSag - realSag));
            std::printf("  %s %5.1f and not %5.1f", kStreamedJointNames[k], simulatedSag, realSag);
        }
        std::printf("\n");
    }
    std::sort(errors.begin(), errors.end());
    const double median = (errors[errors.size() / 2 - 1] + errors[errors.size() / 2]) / 2;
    double squares = 0;
    for (double error : errors) squares += error * error;
    std::printf("      off by %.2f degrees in the middle, %.2f rms, %.2f at most\n", median,
                std::sqrt(squares / errors.size()), errors.back());
    CHECK_MSG(median < 0.7, number(median));
    CHECK_MSG(errors.back() < 3.2, number(errors.back()));
}

void testSwinging() {
    test("arm: no joint swings when its goal jumps by 2 degrees, neither stretched out nor folded in");
    const double kJump = 2 * kRadiansPerDegree;
    for (const std::vector<double>& degrees : {kStretched, {0, -45, 45, 0, 0, 40}}) {
        const std::vector<double> angles = modelAngles(degrees);
        for (int k = 0; k < kJointCount; ++k) {
            ArmScene scene = armWithoutFloor(angles);
            scene.run(2);
            const int hinge = scene.hinge(k);
            const double from = scene.world.angle(hinge);
            scene.world.setGoal(hinge, {angles[armFiles().arm.jointMaps[k].modelJoint] + kJump, 0});
            double farthest = 0;
            for (long i = stepsIn(2); i > 0; --i) {
                scene.world.step();
                farthest = std::max(farthest, scene.world.angle(hinge) - from);
            }
            const double finalMove = scene.world.angle(hinge) - from;
            std::printf("      %-14s goes %4.1f %% too far\n", kStreamedJointNames[k], (farthest / finalMove - 1) * 100);
            CHECK_MSG(farthest < 1.05 * finalMove, std::string(kStreamedJointNames[k]));
        }
    }
}

struct GripperWithBox {
    ArmScene scene;
    double side, friction;
    int gripperBody, jawBody, jawHinge, box;
    Pose placeInGripper;

    GripperWithBox(const std::vector<double>& degrees, double kg, double sideMetres, double boxFriction, bool isArmFirm,
                   bool letsThingsSleep = false)
        : scene(modelAngles(degrees), kArmMotors, letsThingsSleep), side(sideMetres), friction(boxFriction), gripperBody(scene.body("gripper_link")),
          jawBody(scene.body("moving_jaw_so101_v1_link")), jawHinge(scene.hinge(kGripper)),
          placeInGripper{{-0.0064 + side / 2, 0, -0.085}, {}} {
        if (isArmFirm) stiffenArm();
        scene.run(1);
        physics::Material material;
        material.density = kg / (side * side * side);
        material.friction = friction;
        material.restitution = 0.1;
        const Pose place = scene.world.pose(gripperBody) * placeInGripper;
        box = scene.world.add(bodyOf(physics::box({side, side, side}), place, material));
    }
    void addPlateUnderBox(double lowersAfterSeconds) {
        const double kPlateSide = 0.012, kLoweringSpeed = 0.5, beganAt = scene.world.seconds();
        const Vec3 underBox = scene.world.pose(box).position - Vec3{0, 0, (side + kPlateSide) / 2};
        BodyPlan plate = bodyOf(physics::box({kPlateSide, kPlateSide, kPlateSide}), {}, {}, Motion::OnPath);
        plate.path = [=](double seconds) {
            const double lowered = kLoweringSpeed * std::max(0.0, seconds - beganAt - lowersAfterSeconds);
            return Pose{{underBox.x, underBox.y, underBox.z - lowered}, {}};
        };
        scene.world.add(plate);
    }
    Vec3 positionInGripper() const {
        return (inverseOf(scene.world.pose(gripperBody)) * scene.world.pose(box)).position;
    }
    double forceOfFinger(int finger) const {
        double newtons = 0;
        for (const Touch& touch : scene.world.touches()) {
            if (areTouching(touch, finger)) newtons += touch.forceNewtons;
        }
        return newtons;
    }
    bool isPressedByBothFingers() const { return forceOfFinger(gripperBody) > 1 && forceOfFinger(jawBody) > 1; }
    double deepestInFingers() const {
        double deepestMetres = 0;
        for (const Touch& touch : scene.world.touches()) {
            if (!areTouching(touch, gripperBody) && !areTouching(touch, jawBody)) continue;
            deepestMetres = std::max(deepestMetres, -touch.gapMetres);
        }
        return deepestMetres;
    }
    double heaviestLoadNewtons() const {
        const double frictionSquared = friction * kPlastic.friction;
        double newtons = 0;
        for (const Touch& touch : scene.world.touches()) {
            if (touch.bodyA != box && touch.bodyB != box) continue;
            const double upShare = touch.normal.z * (touch.bodyB == box ? 1 : -1);
            const double frictionUpShare = std::sqrt(frictionSquared * (1 - upShare * upShare));
            newtons += touch.forceNewtons * (upShare + frictionUpShare);
        }
        return newtons;
    }

private:
    void stiffenArm() {
        physics::Motor firm = servoMotor(kServo7Volts, kArmMotors.volts, kGearOfSeller);
        firm.torquePerVolt *= 100;
        for (int k = 0; k < kGripper; ++k) scene.world.setMotor(scene.hinge(k), firm);
    }
    bool areTouching(const Touch& touch, int finger) const {
        return (touch.bodyA == finger && touch.bodyB == box) || (touch.bodyA == box && touch.bodyB == finger);
    }
};

struct Grip {
    double deepestMetres = 0, shovedMetres = 0;
    double slidMetres = 0, creptMetres = 0;
    double forceNewtons = 0, heaviestLoadNewtons = 0;
    bool isBetween = false, isHeld = false;
};

void closeJaw(GripperWithBox& gripper, double seconds, Grip& grip) {
    const double kTopSpeed = 40 * kRadiansPerDegree, kAcceleration = 60 * kRadiansPerDegree;
    const double kShut = -10 * kRadiansPerDegree;
    World& world = gripper.scene.world;
    const double beganAt = world.seconds();
    double goal = world.angle(gripper.jawHinge), speed = 0;
    while (world.seconds() < beganAt + seconds) {
        speed = std::min(kTopSpeed, speed + kAcceleration * kStep);
        goal = std::max(kShut, goal - speed * kStep);
        world.setGoal(gripper.jawHinge, {goal, goal > kShut ? -speed : 0});
        world.step();
        const Vec3 moved = gripper.positionInGripper() - gripper.placeInGripper.position;
        grip.deepestMetres = std::max(grip.deepestMetres, gripper.deepestInFingers());
        grip.shovedMetres = std::max(grip.shovedMetres, std::hypot(moved.y, moved.z));
    }
    grip.isBetween = gripper.isPressedByBothFingers();
}

void holdForTenSeconds(GripperWithBox& gripper, Grip& grip) {
    const long kStepsToSettle = stepsIn(1);
    const Vec3 atStart = gripper.positionInGripper();
    Vec3 settled;
    for (long i = 0; i < stepsIn(10); ++i) {
        gripper.scene.world.step();
        const Vec3 now = gripper.positionInGripper();
        grip.slidMetres = std::max(grip.slidMetres, length(now - atStart));
        if (i == kStepsToSettle) settled = now;
        if (i > kStepsToSettle) grip.creptMetres = std::max(grip.creptMetres, length(now - settled));
    }
    grip.deepestMetres = std::max(grip.deepestMetres, gripper.deepestInFingers());
    grip.forceNewtons = gripper.forceOfFinger(gripper.jawBody);
    grip.heaviestLoadNewtons = gripper.heaviestLoadNewtons();
    grip.isHeld = grip.slidMetres < gripper.side && gripper.isPressedByBothFingers();
}

Grip gripBox(const std::vector<double>& degrees, double kg, double side, double friction, bool isArmFirm) {
    const double kClosingSeconds = 3;
    GripperWithBox gripper(degrees, kg, side, friction, isArmFirm);
    gripper.addPlateUnderBox(kClosingSeconds);
    Grip grip;
    closeJaw(gripper, kClosingSeconds, grip);
    holdForTenSeconds(gripper, grip);
    return grip;
}

void testGrippingLightBoxes() {
    test("arm: its gripper closes on a light box without pushing it into a finger, and holds it for 10 s");
    for (double kg : {0.02, 0.005, 0.1}) {
        const Grip grip = gripBox({0, 0, 0, 0, 90, 45}, kg, 0.02, kPlastic.friction, false);
        std::printf("      %3.0f g: %.2f mm deep, shoved %.2f mm, then slid %.3f mm, held with %.1f N\n", kg * 1000,
                    grip.deepestMetres * 1000, grip.shovedMetres * 1000, grip.slidMetres * 1000, grip.forceNewtons);
        CHECK(grip.isBetween && grip.isHeld);
        CHECK_MSG(grip.deepestMetres < 0.002, number(grip.deepestMetres));
        CHECK_MSG(grip.shovedMetres < 0.005, number(grip.shovedMetres));
        CHECK_MSG(grip.slidMetres < 0.00015, number(grip.slidMetres));
        CHECK_MSG(grip.creptMetres < 0.000002, number(grip.creptMetres));
    }
}

void testGrippingHeavyBoxes() {
    test("arm: its gripper drops a box that is too heavy for its friction, and holds one that is not quite");
    const auto gripFromAbove = [](double kg) { return gripBox({0, 0, 0, 90, 0, 45}, kg, 0.02, 0.4, true); };
    const Grip light = gripFromAbove(0.1);
    CHECK(light.isBetween && light.isHeld);
    const double limitKg = light.heaviestLoadNewtons / kGravity;

    const Servo servo = servoOf(kArmMotors.kind, kArmMotors.volts, kArmMotors.gears[kGripper].gear);
    const double stallTorque = servo.motor.stallTorque();
    const double dryFriction = servo.friction.dry, perLoad = servo.friction.perLoad;
    const double closingTorque = loadTorqueAtFullDrive(servo, kFrictionHinders);
    const double limitWithGearsKg =
        limitKg * (stallTorque * (1 + perLoad) + dryFriction) / (1 - perLoad) / closingTorque;

    const Grip under = gripFromAbove(0.8 * limitKg), over = gripFromAbove(1.2 * limitWithGearsKg);
    std::printf("      pressing with %.1f N it should hold %.0f g, and by its gears at most %.0f g; %.0f g slid %.2f mm, %.0f g slid %.0f mm\n",
                light.forceNewtons, limitKg * 1000, limitWithGearsKg * 1000, 800 * limitKg, under.slidMetres * 1000,
                1200 * limitWithGearsKg, over.slidMetres * 1000);
    CHECK(under.isBetween && over.isBetween);
    CHECK_MSG(under.isHeld && under.slidMetres < 0.001, number(under.slidMetres));
    CHECK_MSG(!over.isHeld, number(over.slidMetres));
}

struct ProtectedGrip {
    std::vector<double> newtons, drives, goals;
    size_t actedAt = 0;
    int changes = 0;
    bool wasAsleepBefore = false, isHeld = false;

    double newtonsBefore() const { return newtons[actedAt - 1]; }
    double mostNewtonsBefore() const { return *std::max_element(newtons.begin(), newtons.begin() + actedAt); }
    double mostNewtonsAfter() const { return *std::max_element(newtons.begin() + actedAt, newtons.end()); }
    double leastNewtonsAfter() const { return *std::min_element(newtons.begin() + actedAt, newtons.end()); }
    bool isOverloadedAtLastGoal(size_t step) const {
        const physics::OverloadProtection protection;
        return drives[step] > protection.aboveDrive && std::fabs(goals[step] - goals.back()) <= protection.newGoalRadians;
    }
    double overloadedSecondsBefore() const {
        size_t first = actedAt;
        while (first > 0 && isOverloadedAtLastGoal(first - 1)) --first;
        return (actedAt - first) * kStep;
    }
    double longestOverloadSeconds() const {
        long now = 0, longest = 0;
        for (size_t i = 0; i < drives.size(); ++i) longest = std::max(longest, now = isOverloadedAtLastGoal(i) ? now + 1 : 0);
        return longest * kStep;
    }
};

ProtectedGrip gripAtFullForce(GripperWithBox& gripper, const physics::OverloadProtection& protection, double seconds) {
    const double kSecondsOnPlate = 1.5, kShut = -10 * kRadiansPerDegree, kSpeed = 60 * kRadiansPerDegree;
    ArmScene& scene = gripper.scene;
    for (int k = 0; k < kJointCount; ++k) {
        physics::Motor motor = servoMotor(kArmMotors.kind, kArmMotors.volts, kArmMotors.gears[k].gear);
        motor.protection = protection;
        scene.world.setMotor(scene.hinge(k), motor);
    }
    gripper.addPlateUnderBox(kSecondsOnPlate);
    ProtectedGrip grip;
    double goal = scene.world.angle(gripper.jawHinge);
    for (long i = 0; i < stepsIn(seconds); ++i) {
        goal = std::max(kShut, goal - kSpeed * kStep);
        scene.world.setGoal(gripper.jawHinge, {goal, goal > kShut ? -kSpeed : 0});
        const bool wasProtected = scene.world.isProtected(gripper.jawHinge), wasAsleep = scene.world.isAsleep(gripper.box);
        scene.world.step();
        grip.newtons.push_back(gripper.forceOfFinger(gripper.jawBody));
        grip.goals.push_back(goal);
        grip.drives.push_back(std::fabs(scene.world.drive(gripper.jawHinge)));
        if (scene.world.isProtected(gripper.jawHinge) == wasProtected) continue;
        if (grip.changes++ == 0) grip.actedAt = i, grip.wasAsleepBefore = wasAsleep;
    }
    grip.isHeld = gripper.isPressedByBothFingers();
    return grip;
}

void testGripProtectsItself() {
    test("arm: a gripper that protects itself loosens its grip on a box after 2 s, also when the grip was asleep");
    for (bool letsThingsSleep : {false, true}) {
        double leastWhenSudden = 0;
        for (double fallSeconds : {0.0, 0.1}) {
            GripperWithBox gripper({0, 0, 0, 0, 90, 45}, 0.02, 0.02, kPlastic.friction, false, letsThingsSleep);
            physics::OverloadProtection protection;
            protection.fallSeconds = fallSeconds;
            const ProtectedGrip grip = gripAtFullForce(gripper, protection, 20);
            CHECK_MSG(grip.changes == 1, number(grip.changes) + " changes");
            if (grip.changes != 1) continue;
            std::printf("      %s, in %.1f s: from %.1f to %.1f N, least %.1f N\n", letsThingsSleep ? "asleep" : "awake ", fallSeconds,
                        grip.newtonsBefore(), grip.newtons.back(), grip.leastNewtonsAfter());
            CHECK(grip.wasAsleepBefore == letsThingsSleep);
            CHECK_NEAR(grip.overloadedSecondsBefore(), 2, 0.025);
            CHECK_MSG(grip.mostNewtonsAfter() < 1.005 * grip.newtonsBefore(), number(grip.mostNewtonsAfter()));
            CHECK_MSG(grip.newtons.back() < 0.6 * grip.newtonsBefore(), number(grip.newtons.back()));
            CHECK_MSG(grip.newtons.back() > 0.2 * grip.newtonsBefore(), number(grip.newtons.back()));
            CHECK(grip.isHeld);
            if (fallSeconds == 0) leastWhenSudden = grip.leastNewtonsAfter();
            if (fallSeconds > 0) CHECK_MSG(grip.leastNewtonsAfter() > 1.3 * leastWhenSudden, number(leastWhenSudden));
        }
    }
}

void testRandomGripsProtectThemselves() {
    test("arm: whatever its gripper holds, its force does not jump up when it lets go, and it keeps no more than its share");
    std::mt19937 random(11);
    const auto between = [&](double low, double high) { return low + (high - low) * (random() / 4294967296.0); };
    int acted = 0, held = 0;
    const int kTries = 24;
    for (int i = 0; i < kTries; ++i) {
        const double kg = between(0.005, 0.2), side = between(0.012, 0.03), friction = between(0.2, 0.8);
        const std::vector<double> degrees{0, 0, 0, between(-15, 15), between(75, 105), 50};
        GripperWithBox gripper(degrees, kg, side, friction, false, i % 2);
        physics::OverloadProtection protection;
        protection.driveLeft = between(0, 0.4);
        protection.fallSeconds = i % 3 ? between(0, 0.3) : 0;
        const ProtectedGrip grip = gripAtFullForce(gripper, protection, 6);
        const std::string what = number(kg * 1000) + " g, " + number(side * 1000) + " mm, friction " + number(friction);
        CHECK_MSG(grip.changes <= 1, what + ": " + number(grip.changes) + " changes");
        CHECK_MSG(grip.changes > 0 || grip.longestOverloadSeconds() < 2.025, what + ": never acted");
        if (grip.changes == 0) continue;
        ++acted, held += grip.isHeld;
        CHECK_MSG(grip.overloadedSecondsBefore() > 1.99, what + ": after " + number(grip.overloadedSecondsBefore()) + " s");
        CHECK_MSG(grip.newtons[grip.actedAt] < 1.005 * grip.newtonsBefore(), what + ": " + number(grip.newtons[grip.actedAt]) + " N");
        CHECK_MSG(grip.mostNewtonsAfter() <= grip.mostNewtonsBefore(), what + ": " + number(grip.mostNewtonsAfter()) + " N");
        const size_t fallen = grip.actedAt + stepsIn(protection.fallSeconds) + 1;
        const double mostDrive = *std::max_element(grip.drives.begin() + fallen, grip.drives.end());
        CHECK_MSG(mostDrive <= protection.driveLeft + 1e-9, what + ": " + number(mostDrive) + " of " + number(protection.driveLeft));
    }
    std::printf("      it acted in %d of %d grips, and %d still held\n", acted, kTries, held);
    CHECK_MSG(acted > kTries / 2, number(acted) + " grips");
}

double widestHingeGap(const ArmScene& scene) {
    const std::vector<Joint>& joints = armFiles().arm.robot.joints;
    double widest = 0;
    for (size_t k = 0; k < joints.size(); ++k) {
        if (scene.arm.hingeOfJoint[k] < 0) continue;
        const Pose parent = scene.world.pose(scene.arm.bodyOfLink[joints[k].parent]);
        const Pose child = scene.world.pose(scene.arm.bodyOfLink[joints[k].child]);
        const Vec3 onParent = (parent * physics::poseOf(joints[k].origin)).position;
        widest = std::max(widest, length(child.position - onParent));
    }
    return widest;
}

void checkHit(ArmScene& scene, int other) {
    bool isHit = false;
    double widestGap = 0, fastestJoint = 0;
    for (long i = stepsIn(4); i > 0; --i) {
        scene.world.step();
        for (const Touch& touch : scene.world.touches()) {
            isHit |= touch.bodyA == other && scene.isOfArm(touch.bodyB);
            isHit |= touch.bodyB == other && scene.isOfArm(touch.bodyA);
        }
        widestGap = std::max(widestGap, widestHingeGap(scene));
        for (int hinge = 0; hinge < kJointCount; ++hinge) {
            fastestJoint = std::max(fastestJoint, std::fabs(scene.world.turningSpeed(hinge)));
        }
    }
    CHECK(isHit);
    CHECK_MSG(widestGap < 0.0001, "a hinge opened by " + number(widestGap * 1000) + " mm");
    CHECK_MSG(fastestJoint < 8, number(fastestJoint) + " radians per second");
    for (int hinge = 0; hinge < kJointCount; ++hinge) CHECK_NEAR(scene.world.turningSpeed(hinge), 0, 0.001);
}

void testHits() {
    test("arm: whatever it hits, no hinge opens, nothing is thrown, and it stops there");
    const std::vector<double> start = modelAngles({0, 0, -45, 0, 0, 0});

    ArmScene hitsWall(start);
    const int shoulder = hitsWall.hinge(1);
    const Pose inFront{{0.3, 0, 0.1}, {}};
    hitsWall.world.setGoal(shoulder, {80 * kRadiansPerDegree, 0});
    const BodyPlan wall = bodyOf(physics::box({0.05, 0.3, 0.2}), inFront, physicsOf(kPlastic), Motion::Still);
    checkHit(hitsWall, hitsWall.world.add(wall));
    CHECK_MSG(hitsWall.world.angle(shoulder) < 70 * kRadiansPerDegree, number(hitsWall.world.angle(shoulder)));
    CHECK_NEAR(std::fabs(hitsWall.world.drive(shoulder)), 1, 1e-9);

    ArmScene hitByBox(start);
    const double kBoxKg = 0.5, kBoxVolume = 2.16e-4, kInertiaPerDensity = 1.296e-7;
    BodyPlan flying = bodyOf(physics::box({0.06, 0.06, 0.06}), {{0.25, 0.3, 0.42}, {}}, physicsOf(kPlastic));
    physics::Mass massPerDensity{kBoxVolume, {}, {}};
    massPerDensity.inertia = {{kInertiaPerDensity, 0, 0}, {0, kInertiaPerDensity, 0}, {0, 0, kInertiaPerDensity}};
    flying.mass = physics::ofDensity(kBoxKg / kBoxVolume, massPerDensity);
    flying.velocity = {0, -3, 0.5};
    checkHit(hitByBox, hitByBox.world.add(flying));
}

void testSameness() {
    test("arm: the same start gives the same motion to the last bit, also from a saved state");
    const int kBoxes = 8;
    const auto yOfBox = [](int i) { return -0.2 + 0.045 * i; };
    const auto sceneInMotion = [&] {
        ArmScene scene(modelAngles({-40, 45, -30, 30, 0, 45}));
        for (int i = 0; i < kBoxes; ++i) {
            const Pose place{{0.36, yOfBox(i), 0.02}, {}};
            scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), place, physicsOf(kWood)));
        }
        scene.world.setGoal(scene.hinge(0), {40 * kRadiansPerDegree, 0});
        return scene;
    };
    ArmScene one = sceneInMotion(), two = sceneInMotion();
    one.run(0.6);
    two.run(0.6);
    World resumed = one.world;
    one.run(1.4);
    two.run(1.4);
    CHECK(haveSamePoses(one.world, two.world));
    for (long i = stepsIn(1.4); i > 0; --i) resumed.step();
    CHECK(haveSamePoses(one.world, resumed));
    const int firstBox = one.world.bodyCount() - kBoxes;
    double movedMetres = 0;
    for (int i = 0; i < kBoxes; ++i) {
        movedMetres += std::fabs(one.world.pose(firstBox + i).position.y - yOfBox(i));
    }
    CHECK_MSG(movedMetres > 0.05, "the arm moved the boxes by " + number(movedMetres) + " m in all");
}

void testFollowing() {
    test("arm: it follows the demo recording no farther behind than the real arm would be, and touches nothing but where it rests");
    const std::vector<Sample> samples = samplesOf(TEST_DEMO);
    CHECK_MSG(samples.size() > 5000, number(samples.size()) + " samples");
    if (samples.size() < 2) return;
    const Arm& arm = armFiles().arm;
    const long steps = stepsIn(samples.back().seconds);
    ArmScene scene(samples[0].angles);
    RecordingGoals recording(samples);
    const auto goalOf = [&](int k) { return recording.goalAt(scene.world.seconds(), arm.jointMaps[k].modelJoint); };
    double largestError[kJointCount]{}, largestDrive[kJointCount]{}, errorSum[kJointCount]{};
    std::string firstTouch;
    for (long i = 0; i < steps; ++i) {
        for (int k = 0; k < kJointCount; ++k) scene.world.setGoal(scene.hinge(k), goalOf(k));
        scene.world.step();
        for (int k = 0; k < kJointCount; ++k) {
            const double error = std::fabs(scene.world.angle(scene.hinge(k)) - goalOf(k).angle) / kRadiansPerDegree;
            largestError[k] = std::max(largestError[k], error);
            errorSum[k] += error;
            largestDrive[k] = std::max(largestDrive[k], std::fabs(scene.world.drive(scene.hinge(k))));
        }
        const double kFarFromRest = 0.2;
        const double unfolded = scene.world.angle(scene.hinge(1)) - samples[0].angles[arm.jointMaps[1].modelJoint];
        if (unfolded > kFarFromRest && firstTouch.empty() && !scene.armTouches().empty()) {
            firstTouch = scene.armTouches() + "at " + number(scene.world.seconds()) + " s";
        }
    }
    for (int k = 0; k < kJointCount; ++k) {
        const std::string joint = kStreamedJointNames[k];
        const double meanError = errorSum[k] / static_cast<double>(steps);
        CHECK_MSG(largestError[k] < 7, joint + " was " + number(largestError[k]) + " degrees off");
        CHECK_MSG(meanError < 3, joint + " was " + number(meanError) + " degrees off on average");
        std::printf("      %-14s at most %.2f degrees off and usually %.2f, with at most %.0f %% of its voltage\n",
                    kStreamedJointNames[k], largestError[k], meanError, largestDrive[k] * 100);
    }
    CHECK_MSG(firstTouch.empty(), firstTouch);
}

struct EndOfJoint {
    int joint;
    std::vector<double> towardsDegrees;
    double reportedDegrees;
};
const EndOfJoint kMeasuredEnds[] = {
    {0, {-120, -40, 40, 0, 0, 30}, -111.82}, {0, {120, -40, 40, 0, 0, 30}, 111.82},
    {1, {0, -120, 40, 0, 0, 30}, -95.03},    {1, {0, 120, -40, 0, 0, 30}, 95.03},
    {2, {0, 0, -120, 0, 0, 30}, -97.36},     {2, {0, -90, 120, 0, 0, 30}, 97.36},
    {3, {0, 0, 0, -120, 0, 30}, -102.99},    {3, {0, 0, 0, 120, 0, 30}, 102.99},
};

void testMeasuredEnds() {
    test("arm: pan, lift, elbow and flex stop where the real arm's calibration says that they end");
    const Arm& arm = armFiles().arm;
    for (const EndOfJoint& end : kMeasuredEnds) {
        const double side = end.reportedDegrees > 0 ? 1 : -1;
        std::vector<double> start = end.towardsDegrees;
        start[end.joint] = end.reportedDegrees - side * 10;
        ArmScene scene(modelAngles(start), kArmMotors, false, arm.robot, false);
        for (int k = 0; k < kJointCount; ++k) scene.world.setGoal(scene.hinge(k), {end.towardsDegrees[k] * kRadiansPerDegree, 0});
        scene.run(2);
        const ArmToModelJoint& map = arm.jointMaps[end.joint];
        const double reported = (scene.world.angle(scene.hinge(end.joint)) - map.offsetRadians) / map.scale / kRadiansPerDegree;
        CHECK_MSG(std::fabs(reported - end.reportedDegrees) < 0.3, std::string(kStreamedJointNames[end.joint]) + " stops at " + number(reported) +
                  " degrees and not at " + number(end.reportedDegrees));
    }
}

const std::vector<double> kRaisedDegrees = {0, -30, -10, 60, 0, 30}, kLoweredDegrees = {0, 30, 0.8, 72.1, 0, 30};
constexpr int kTimedBoxes = 20;

void addTwoRowsOfBoxes(ArmScene& scene) {
    for (int i = 0; i < kTimedBoxes; ++i) {
        const Vec3 at{0.24 + 0.045 * (i % 2), 0.06 + 0.045 * (i / 2), 0.02};
        scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), {at, {}}, physicsOf(kWood)));
    }
}
void addHeapOfBoxes(ArmScene& scene) {
    for (int i = 0; i < kTimedBoxes; ++i) {
        const Vec3 at{0.24 + 0.041 * (i % 2), 0.041 * (i / 2 % 2) - 0.02, 0.02 + 0.041 * (i / 4)};
        scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), {at, {}}, physicsOf(kWood)));
    }
}
void addCupOfTenBalls(ArmScene& scene, Vec3 at) {
    BodyPlan cup = physics::cup({0.07, 0.07, 0.07}, 0.0025, physicsOf(kPlastic));
    cup.pose.position = at + Vec3{0, 0, 0.035};
    scene.world.add(cup);
    for (int i = 0; i < 10; ++i) {
        const Vec3 inCup{0.011 * (i % 2 ? 1 : -1), 0.011 * (i / 2 % 2 ? 1 : -1), 0.014 + 0.021 * (i / 4)};
        scene.world.add(bodyOf(physics::ball({0.02, 0.02, 0.02}), {at + inCup, {}}, physicsOf(kPlastic)));
    }
}

void setGoals(ArmScene& scene, const std::vector<double>& degrees) {
    const std::vector<double> angles = modelAngles(degrees);
    for (int k = 0; k < kJointCount; ++k) {
        scene.world.setGoal(scene.hinge(k), {angles[armFiles().arm.jointMaps[k].modelJoint], 0});
    }
}
void sweep(ArmScene& scene, double seconds) {
    std::vector<double> degrees = kLoweredDegrees;
    degrees[0] = -70 * std::sin(seconds * M_PI / 4);
    setGoals(scene, degrees);
}
void press(ArmScene& scene, double) { setGoals(scene, kLoweredDegrees); }

bool timeScene(const char* name, const std::function<void(ArmScene&)>& addThings, void (*moveArm)(ArmScene&, double)) {
    const int kRepetitions = 5;
    const double kSlowestAllowedMs = 2;
    std::vector<double> milliseconds(60 * 8, 1e300);
    double slowestOfFirstRun = 0;
    for (int repetition = 0; repetition < kRepetitions; ++repetition) {
        ArmScene scene(modelAngles(kRaisedDegrees));
        addThings(scene);
        ArmScene atStart = scene;
        atStart.world.step();
        if (!atStart.armTouches().empty()) {
            std::printf("%34s: the arm starts inside them, so this measures nothing\n", name);
            return false;
        }
        for (size_t picture = 0; picture < milliseconds.size(); ++picture) {
            const auto start = std::chrono::steady_clock::now();
            moveArm(scene, picture / 60.0);
            scene.run(1.0 / 60);
            const double elapsedMs = secondsSince(start) * 1000;
            milliseconds[picture] = std::min(milliseconds[picture], elapsedMs);
            if (repetition == 0) slowestOfFirstRun = std::max(slowestOfFirstRun, elapsedMs);
        }
    }
    const auto slowestPicture = std::max_element(milliseconds.begin(), milliseconds.end()) - milliseconds.begin();
    std::sort(milliseconds.begin(), milliseconds.end());
    const double median = milliseconds[milliseconds.size() / 2], slowest = milliseconds.back();
    const double percentile99 = milliseconds[milliseconds.size() * 99 / 100];
    std::printf("%34s %10.3f %10.3f %10.3f %10.2f %14.3f\n", name, median, percentile99, slowest, slowestPicture / 60.0,
                slowestOfFirstRun);
    return slowest < kSlowestAllowedMs;
}

}

void testArm() {
    testLinkWeights();
    testLinkWeightsAgainstParts();
    testLinkPlaces();
    testHolding();
    testFalling();
    testHoldingLoads();
    testLiftingLoads();
    testRealSag();
    testSwinging();
    testGrippingLightBoxes();
    testGrippingHeavyBoxes();
    testGripProtectsItself();
    testRandomGripsProtectThemselves();
    testHits();
    testSameness();
    testFollowing();
    testMeasuredEnds();
}

int timeArm() {
    std::printf("\nThe arm and %d boxes or a cup, all awake. Milliseconds for each 1/60 second of physics, as above.\n",
                kTimedBoxes);
    std::printf("%34s %10s %10s %10s %10s %14s\n", "", "middle", "99 of 100", "slowest", "at second", "of one time");
    const auto cupBeside = [](ArmScene& scene) { addCupOfTenBalls(scene, {0.26, 0.08, 0}); };
    const auto cupBelow = [](ArmScene& scene) { addCupOfTenBalls(scene, {0.26, 0, 0}); };
    bool areFast = timeScene("sweeps into rows of them", addTwoRowsOfBoxes, sweep);
    areFast &= timeScene("presses on a heap of them", addHeapOfBoxes, press);
    areFast &= timeScene("sweeps a cup of ten balls away", cupBeside, sweep);
    areFast &= timeScene("presses on a cup of ten balls", cupBelow, press);
    return areFast ? 0 : 1;
}
