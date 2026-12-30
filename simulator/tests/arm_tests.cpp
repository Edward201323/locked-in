
#include "arm_tests.h"

#include <cstring>

#include "arm_scene.h"
#include "kinematics.h"
#include "physics/hollow.h"
#include "real_runs.h"

namespace {
void testArmModel() {
    const Robot& robot = armFiles().arm.robot;
    test("arm: each link has the weight of the URDF, and all together 685 g");
    ArmScene scene(modelAngles({0, 0, 0, 0, 0, 0}));
    double totalKg = 0;
    for (const Link& link : robot.links) totalKg += link.mass.kg;
    CHECK_NEAR(totalKg, 0.68503, 1e-4);
    double movingKg = 0;
    for (int body = 0; body < scene.world.bodyCount(); ++body) movingKg += scene.world.massKg(body);
    CHECK_NEAR(movingKg, 0.68503 - 0.16438, 1e-4);
    CHECK_NEAR(scene.world.massKg(scene.body("lower_arm_link")), 0.11059, 1e-9);
    CHECK_VEC(robot.links[1].mass.centre, (Vec3{-0.0291212, -1.1565e-05, -0.0230619}), 1e-9);
    CHECK(scene.world.hingeCount() == 6);

    test("arm: each link of the URDF weighs what its parts and screws add up to, in the right place");
    FILE* const script = popen("\"" TEST_PYTHON "\" \"" TEST_ARM_WEIGHTS "\" \"" TEST_URDF "\"", "r");
    for (const Link& link : robot.links) {
        if (link.visuals.empty()) continue;
        char name[64] = "";
        double kg = 0, xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
        Vec3 centre;
        CHECK(script && std::fscanf(script, "%63s %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", name, &kg, &centre.x, &centre.y, &centre.z,
                                    &xx, &xy, &xz, &yy, &yz, &zz) == 11);
        CHECK_MSG(link.name == name, link.name + " and not " + name);
        CHECK_MSG(std::fabs(link.mass.kg - kg) < 1e-6, link.name + " has " + number(link.mass.kg) + " kg and not " + number(kg));
        CHECK_VEC(link.mass.centre, centre, 1e-6);
        CHECK_VEC(link.mass.inertia.x, (Vec3{xx, xy, xz}), 1e-9);
        CHECK_VEC(link.mass.inertia.y, (Vec3{xy, yy, yz}), 1e-9);
        CHECK_VEC(link.mass.inertia.z, (Vec3{xz, yz, zz}), 1e-9);
    }
    if (script) CHECK(pclose(script) == 0);

    test("arm: its links are where the forward kinematics puts them");
    Random random(5);
    double largestError = 0;
    for (int i = 0; i < 50; ++i) {
        std::vector<double> angles(robot.joints.size());
        for (size_t k = 0; k < angles.size(); ++k) angles[k] = random.between(robot.joints[k].lower, robot.joints[k].upper);
        const ArmScene posed(angles);
        std::vector<Mat4> expected = forwardKinematics(robot, angles);
        for (Mat4& pose : expected) pose = matrixOf(armFiles().onFloor) * pose;
        for (size_t link = 0; link < robot.links.size(); ++link) {
            if (robot.links[link].visuals.empty()) continue;
            const Mat4 found = matrixOf(posed.world.pose(posed.arm.bodyOfLink[link]));
            for (int n = 0; n < 12; ++n) largestError = std::max(largestError, std::fabs(found.at(n / 4, n % 4) - expected[link].at(n / 4, n % 4)));
        }
    }
    CHECK_MSG(largestError < 1e-9, number(largestError));
}

const std::vector<std::vector<double>> kFivePoses = {
    {0, 90, -90, 0, 0, 0}, {40, 60, -30, 20, 0, 30}, {-70, 20, 30, 40, 90, 0}, {0, -40, 60, -50, 45, 60}, {110, 75, -75, 60, -120, 10}};

constexpr int kLiftingJoints[] = {1, 2, 3};
const std::vector<double> kStretched = {0, 75, -75, -5, 0, 0};

std::vector<double> weightTorques(const std::vector<double>& angles) {
    std::string command = std::string("\"" TEST_PYTHON "\" \"" TEST_ARM_TORQUES "\" \"" TEST_URDF "\"");
    for (double angle : angles) command += " " + number(angle);
    std::vector<double> torques(angles.size());
    FILE* const script = popen(command.c_str(), "r");
    for (double& torque : torques) CHECK(script && std::fscanf(script, "%lf", &torque) == 1);
    if (script) CHECK(pclose(script) == 0);
    return torques;
}
std::vector<double> weightTorques(const ArmScene& scene) {
    std::vector<double> angles;
    for (int hinge = 0; hinge < kJointCount; ++hinge) angles.push_back(scene.world.angle(hinge));
    return weightTorques(angles);
}

void testHolding() {
    test("arm: in five poses the motors and the friction in their gears hold just what the script says, weight times lever");
    double largestErrorShare = 0;
    for (const std::vector<double>& degrees : kFivePoses) {
        ArmScene scene(modelAngles(degrees), kArmMotors, false, armFiles().arm.robot, false);
        scene.run(3);
        CHECK_MSG(scene.armTouches().empty(), scene.armTouches());
        const std::vector<double> expected = weightTorques(scene);
        double largestTorque = 0;
        for (double torque : expected) largestTorque = std::max(largestTorque, std::fabs(torque));
        CHECK_MSG(largestTorque > 0.05, "a pose that needs no torque shows nothing");
        for (int hinge = 0; hinge < 6; ++hinge) {
            const double held = scene.world.motorTorque(hinge) + scene.world.frictionTorque(hinge);
            const double error = std::fabs(held - expected[hinge]);
            const double allowed = std::max(0.02 * std::fabs(expected[hinge]), 0.001 * largestTorque);
            CHECK_MSG(error < allowed, "hinge " + number(hinge) + " holds " + number(held) +
                                         " and not " + number(expected[hinge]));
            if (std::fabs(expected[hinge]) > 0.01) largestErrorShare = std::max(largestErrorShare, error / std::fabs(expected[hinge]));
        }
    }
    std::printf("      off by at most %.4f %%\n", largestErrorShare * 100);
}

void testFalling() {
    test("arm: without power it sinks unless its friction bears it, is not thrown about, and comes to rest");
    int sinkingPoses = 0;
    ArmMotors unpowered = kArmMotors;
    unpowered.volts = 0;
    for (const std::vector<double>& degrees : std::vector<std::vector<double>>{
             kStretched, {0, 0, -90, 0, 0, 0}, {40, -45, 0, 0, 30, 30}, {-70, 0, -45, 20, 60, 0}}) {
        ArmScene scene(modelAngles(degrees), unpowered, true);
        const double heightBefore = scene.world.pose(scene.body("gripper_link")).position.z;
        const std::vector<double> torques = weightTorques(scene);
        bool isBorneByFriction = true;
        for (int k = 0; k < kJointCount; ++k) {
            const physics::HingeFriction friction = servoOf(unpowered.kind, unpowered.volts, unpowered.gears[k].gear).friction;
            const double load = std::fabs(torques[scene.hinge(k)]);
            isBorneByFriction &= load < 1.1 * (friction.dry + friction.perLoad * load);
        }
        double fastestJoint = 0;
        for (long i = stepsIn(40); i > 0; --i) {
            scene.world.step();
            for (int hinge = 0; hinge < 6; ++hinge) fastestJoint = std::max(fastestJoint, std::fabs(scene.world.turningSpeed(hinge)));
        }
        const double heightAfter = scene.world.pose(scene.body("gripper_link")).position.z;
        CHECK_MSG(isBorneByFriction ? std::fabs(heightAfter - heightBefore) < 0.001 : heightAfter < heightBefore - 0.05,
                  std::string(isBorneByFriction ? "borne, " : "") + "from " + number(heightBefore) + " to " + number(heightAfter) + " m");
        sinkingPoses += !isBorneByFriction;
        CHECK_MSG(fastestJoint < 5, number(fastestJoint) + " radians per second");
        CHECK(scene.world.isAsleep(scene.body("gripper_link")));
    }
    CHECK_MSG(sinkingPoses >= 3, number(sinkingPoses) + " poses");
}

struct LoadLimit {
    double kg = 0;
    int weakestJoint = -1;
    double volts = 0;
    std::vector<double> drives;
};
LoadLimit loadLimitByFormula(const ArmMotors& motors, bool isLifted) {
    const Arm& arm = armFiles().arm;
    const std::vector<double> angles = modelAngles(kStretched);
    const std::vector<Mat4> poses = forwardKinematics(arm.robot, angles);
    const std::vector<double> ownWeightTorques = weightTorques(ArmScene(angles, motors));
    const ArmScene scene(angles, motors);
    const auto leverOf = [&](int k) {
        return tipPosition(arm, poses).x - poses[arm.robot.joints[arm.jointMaps[k].modelJoint].child].at(0, 3);
    };
    const double frictionSign = isLifted ? 1 : -1;
    LoadLimit limit;
    limit.volts = motors.volts, limit.drives.resize(kJointCount);
    for (int iteration = 0; iteration < 30; ++iteration) {
        limit.kg = 1e300;
        for (int k : kLiftingJoints) {
            const Servo servo = servoOf(motors.kind, limit.volts, motors.gears[k].gear);
            const double loadFriction = frictionSign * servo.friction.perLoad, dryFriction = frictionSign * servo.friction.dry;
            const double torque = (servo.motor.stallTorque() * (1 - loadFriction) - dryFriction) / (1 + loadFriction);
            const double kg = (torque - std::fabs(ownWeightTorques[scene.hinge(k)])) / (kGravity * leverOf(k));
            if (kg < limit.kg) limit.kg = kg, limit.weakestJoint = k;
        }
        double ampsPerVolt = 0;
        for (int k : kLiftingJoints) {
            const Servo servo = servoOf(motors.kind, limit.volts, motors.gears[k].gear);
            const double loadFriction = frictionSign * servo.friction.perLoad, dryFriction = frictionSign * servo.friction.dry;
            const double torque = std::fabs(ownWeightTorques[scene.hinge(k)]) + limit.kg * kGravity * leverOf(k);
            const double drive = std::clamp((torque * (1 + loadFriction) + dryFriction) / (1 - loadFriction) / servo.motor.stallTorque(), 0.0, 1.0);
            limit.drives[k] = std::copysign(drive, ownWeightTorques[scene.hinge(k)]);
            ampsPerVolt += drive * drive * servo.motor.ampsPerVolt();
        }
        limit.volts = motors.volts / (1 + motors.supplyOhms * ampsPerVolt);
    }
    return limit;
}

void testLifting() {
    const Arm& arm = armFiles().arm;
    const auto sceneWith = [&](const LoadLimit& limit, const ArmMotors& motors, double kg, double degreesLower) {
        Robot robot = arm.robot;
        const double inertia = kg * 0.02 * 0.02 / 6;
        robot.links[arm.tipLink].mass = {kg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
        std::vector<double> angles = modelAngles(kStretched), goals = angles;
        for (int k : kLiftingJoints) {
            const int joint = arm.jointMaps[k].modelJoint;
            goals[joint] += limit.drives[k] * (k == limit.weakestJoint ? 1 : kFullVoltageDegrees * kRadiansPerDegree);
            if (k == limit.weakestJoint) angles[joint] -= std::copysign(degreesLower * kRadiansPerDegree, limit.drives[k]);
        }
        ArmScene scene(angles, motors, false, robot, false);
        for (int k : kLiftingJoints) scene.world.setGoal(scene.hinge(k), {goals[arm.jointMaps[k].modelJoint], 0});
        return scene;
    };
    ArmMotors sellerGears = kArmMotors, at7Volts = kArmMotors, at12Volts;
    for (JointGear& gear : sellerGears.gears) gear.gear = kGearOfSeller;
    at7Volts.volts = kServo7Volts.volts;
    at12Volts = sellerGears, at12Volts.kind = kServo12Volts, at12Volts.volts = kServo12Volts.volts;
    const std::pair<const char*, ArmMotors> supplies[] = {{"its own supply", kArmMotors},
                                                       {"7.4 V", at7Volts},
                                                       {"its own supply and 1:345 in all six", sellerGears},
                                                       {"the 12 V kind and 1:345 in all six", at12Volts}};

    test("arm: at full stretch it holds just under what its weakest joint can bear, and gives way under just more");
    for (const auto& [supplyName, motors] : supplies) {
        const LoadLimit limit = loadLimitByFormula(motors, false);
        const double up = std::copysign(1.0, limit.drives[limit.weakestJoint]);
        for (bool isTooMuch : {false, true}) {
            ArmScene scene = sceneWith(limit, motors, limit.kg * (isTooMuch ? 1.07 : 0.93), 0);
            const double before = scene.world.angle(scene.hinge(limit.weakestJoint));
            scene.run(0.2);
            const double volts = scene.world.volts(scene.arm.supply);
            scene.run(3.8);
            const double saggedDegrees = up * (before - scene.world.angle(scene.hinge(limit.weakestJoint))) / kRadiansPerDegree;
            CHECK_MSG(isTooMuch ? saggedDegrees > 2 * kFullVoltageDegrees : std::fabs(saggedDegrees) < 0.5,
                      std::string(supplyName) + ", " + (isTooMuch ? "over" : "under") + ": it sagged by " + number(saggedDegrees) + " degrees");
            CHECK_MSG(std::fabs(volts - limit.volts) < 0.02 * limit.volts, number(volts) + " V and not " + number(limit.volts));
        }
        std::printf("      with %s: %.0f g at %.2f V, then %s gives way\n", supplyName, limit.kg * 1000, limit.volts, kStreamedJointNames[limit.weakestJoint]);
    }

    test("arm: at full stretch it lifts just under what its weakest joint can, and not just more");
    for (const auto& [supplyName, motors] : supplies) {
        const LoadLimit limit = loadLimitByFormula(motors, true);
        const double up = std::copysign(1.0, limit.drives[limit.weakestJoint]);
        for (bool isTooMuch : {false, true}) {
            ArmScene scene = sceneWith(limit, motors, limit.kg * (isTooMuch ? 1.07 : 0.93), 3);
            scene.run(1);
            const double before = scene.world.angle(scene.hinge(limit.weakestJoint));
            scene.run(1);
            const double risenDegrees = up * (scene.world.angle(scene.hinge(limit.weakestJoint)) - before) / kRadiansPerDegree;
            CHECK_MSG(isTooMuch ? std::fabs(risenDegrees) < 0.01 : risenDegrees > 1,
                      std::string(supplyName) + ", " + (isTooMuch ? "over" : "under") + ": it rose by " + number(risenDegrees) + " degrees");
        }
        std::printf("      with %s: %.0f g at %.2f V, as much as %s can\n", supplyName, limit.kg * 1000, limit.volts, kStreamedJointNames[limit.weakestJoint]);
    }
}

void testRealSag() {
    test("arm: standing still it sags as far as the real one did");
    std::vector<std::istringstream> lines = linesOf(TEST_REAL_SAG);
    CHECK(lines.size() == 14);
    if (lines.size() != 14) return;
    std::string word;
    lines[0] >> word, lines[1] >> word;
    Calibration calibration;
    calibration.least = readTicks(lines[0]), calibration.most = readTicks(lines[1]);
    std::vector<double> errors;
    for (size_t i = 2; i < lines.size(); ++i) {
        std::string day, time;
        lines[i] >> day >> time;
        const std::vector<double> goal = calibration.modelJoints(readTicks(lines[i])), measured = calibration.modelJoints(readTicks(lines[i]));
        CHECK(!lines[i].fail());
        ArmScene scene(goal, kArmMotors, false, armFiles().arm.robot, false);
        scene.run(3);
        std::printf("      %s", time.c_str());
        for (int k : {1, 2, 3}) {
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
    std::printf("      off by %.2f degrees in the middle, %.2f rms, %.2f at most\n", median, std::sqrt(squares / errors.size()), errors.back());
    CHECK_MSG(median < 0.7, number(median));
    CHECK_MSG(errors.back() < 3.2, number(errors.back()));
}

void testSwinging() {
    test("arm: no joint swings when its goal jumps by 2 degrees, neither stretched out nor folded in");
    for (const std::vector<double>& degrees : {kStretched, {0, -45, 45, 0, 0, 40}}) {
        for (int k = 0; k < kJointCount; ++k) {
            ArmScene scene(modelAngles(degrees), kArmMotors, false, armFiles().arm.robot, false);
            scene.run(2);
            const double step = 2 * kRadiansPerDegree, from = scene.world.angle(scene.hinge(k));
            scene.world.setGoal(scene.hinge(k), {modelAngles(degrees)[armFiles().arm.jointMaps[k].modelJoint] + step, 0});
            double farthest = 0;
            for (long i = stepsIn(2); i > 0; --i) {
                scene.world.step();
                farthest = std::max(farthest, scene.world.angle(scene.hinge(k)) - from);
            }
            const double finalMove = scene.world.angle(scene.hinge(k)) - from;
            std::printf("      %-14s goes %4.1f %% too far\n", kStreamedJointNames[k], (farthest / finalMove - 1) * 100);
            CHECK_MSG(farthest < 1.05 * finalMove, std::string(kStreamedJointNames[k]));
        }
    }
}

struct Grip {
    double deepestMetres = 0, shovedMetres = 0;
    double slidMetres = 0, forceNewtons = 0;
    double creptMetres = 0;
    double frictionLimitNewtons = 0;
    bool isBetween = false, isHeld = false;
};

Grip gripBox(const std::vector<double>& degrees, double kg, double side, double friction, bool isArmFirm) {
    ArmScene scene(modelAngles(degrees));
    World& world = scene.world;
    const int gripperBody = scene.body("gripper_link"), jawBody = scene.body("moving_jaw_so101_v1_link"), jawHinge = scene.hinge(kGripper);
    for (int k = 0; isArmFirm && k < kGripper; ++k) {
        physics::Motor firm = servoMotor(kServo7Volts, kArmMotors.volts, kGearOfSeller);
        firm.torquePerVolt *= 100;
        world.setMotor(scene.hinge(k), firm);
    }
    scene.run(1);
    const physics::Pose placeInGripper{{-0.0064 + side / 2, 0, -0.085}, {}};
    const Vec3 start = (world.pose(gripperBody) * placeInGripper).position;
    const int object = world.add(bodyOf(physics::box({side, side, side}), world.pose(gripperBody) * placeInGripper,
                                       physics::Material{kg / (side * side * side), friction, 0.1, 0.01}));
    const double kPlateSide = 0.012, kClosingSeconds = 3, beganAt = world.seconds();
    BodyPlan plate = bodyOf(physics::box({kPlateSide, kPlateSide, kPlateSide}), {}, {}, Motion::OnPath);
    plate.path = [=](double seconds) {
        const double lowered = 0.5 * std::max(0.0, seconds - beganAt - kClosingSeconds);
        return physics::Pose{{start.x, start.y, start.z - (side + kPlateSide) / 2 - lowered}, {}};
    };
    world.add(plate);

    Grip grip;
    const auto positionInGripper = [&] { return (opposite(world.pose(gripperBody)) * world.pose(object)).position; };
    const auto pressingForce = [&](int finger) {
        double sum = 0;
        for (const Touch& touch : world.touches()) {
            if (std::minmax(touch.bodyA, touch.bodyB) != std::minmax(finger, object)) continue;
            sum += touch.forceNewtons;
            grip.deepestMetres = std::max(grip.deepestMetres, -touch.gapMetres);
        }
        return sum;
    };
    const double kTopSpeed = 40 * kRadiansPerDegree, kAcceleration = 60 * kRadiansPerDegree, kShut = -10 * kRadiansPerDegree;
    double goal = world.angle(jawHinge), speed = 0;
    while (world.seconds() < beganAt + kClosingSeconds) {
        speed = std::min(kTopSpeed, speed + kAcceleration * kStep);
        goal = std::max(kShut, goal - speed * kStep);
        world.setGoal(jawHinge, {goal, goal > kShut ? -speed : 0});
        world.step();
        pressingForce(gripperBody), pressingForce(jawBody);
        const Vec3 moved = positionInGripper() - placeInGripper.position;
        grip.shovedMetres = std::max(grip.shovedMetres, std::hypot(moved.y, moved.z));
    }
    grip.isBetween = pressingForce(gripperBody) > 1 && pressingForce(jawBody) > 1;
    const Vec3 held = positionInGripper();
    Vec3 heldAfterFirstSecond;
    for (long i = 0; i < stepsIn(10); ++i) {
        world.step();
        grip.slidMetres = std::max(grip.slidMetres, length(positionInGripper() - held));
        if (i == stepsIn(1)) heldAfterFirstSecond = positionInGripper();
        if (i > stepsIn(1)) grip.creptMetres = std::max(grip.creptMetres, length(positionInGripper() - heldAfterFirstSecond));
    }
    grip.forceNewtons = pressingForce(jawBody);
    for (const Touch& touch : world.touches()) {
        if (touch.bodyA != object && touch.bodyB != object) continue;
        const double upShare = touch.normal.z * (touch.bodyB == object ? 1 : -1);
        grip.frictionLimitNewtons += touch.forceNewtons * (upShare + std::sqrt(friction * kPlastic.friction * (1 - upShare * upShare)));
    }
    grip.isHeld = grip.slidMetres < side && pressingForce(gripperBody) > 1 && grip.forceNewtons > 1;
    return grip;
}

void testGrip() {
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

    test("arm: its gripper drops a box that is too heavy for its friction, and holds one that is not quite");
    const std::vector<double> down = {0, 0, 0, 90, 0, 45};
    const double friction = 0.4, side = 0.02;
    const Grip light = gripBox(down, 0.1, side, friction, true);
    CHECK(light.isBetween && light.isHeld);
    const double limitKg = light.frictionLimitNewtons / kGravity;
    const Servo servo = servoOf(kArmMotors.kind, kArmMotors.volts, kArmMotors.gears[kGripper].gear);
    const double stallTorque = servo.motor.stallTorque(), dryFriction = servo.friction.dry, loadFriction = servo.friction.perLoad;
    const double limitWithGearsKg = limitKg * (stallTorque * (1 + loadFriction) + dryFriction) / (1 - loadFriction) / ((stallTorque * (1 - loadFriction) - dryFriction) / (1 + loadFriction));
    const Grip under = gripBox(down, 0.8 * limitKg, side, friction, true), over = gripBox(down, 1.2 * limitWithGearsKg, side, friction, true);
    std::printf("      pressing with %.1f N it should hold %.0f g, and by its gears at most %.0f g; %.0f g slid %.2f mm, %.0f g slid %.0f mm\n",
                light.forceNewtons, limitKg * 1000, limitWithGearsKg * 1000, 800 * limitKg, under.slidMetres * 1000, 1200 * limitWithGearsKg, over.slidMetres * 1000);
    CHECK(under.isBetween && over.isBetween);
    CHECK_MSG(under.isHeld && under.slidMetres < 0.001, number(under.slidMetres));
    CHECK_MSG(!over.isHeld, number(over.slidMetres));
}

void testHits() {
    test("arm: whatever it hits, no hinge opens, nothing is thrown, and it stops there");
    const Robot& robot = armFiles().arm.robot;
    for (bool isHitByBox : {false, true}) {
        ArmScene scene(modelAngles({0, 0, -45, 0, 0, 0}));
        BodyPlan plan;
        if (isHitByBox) {
            plan = bodyOf(physics::box({0.06, 0.06, 0.06}), {{0.25, 0.3, 0.42}, {}}, physicsOf(kPlastic));
            plan.mass = physics::ofDensity(0.5 / 2.16e-4, {2.16e-4, {}, {{1.296e-7, 0, 0}, {0, 1.296e-7, 0}, {0, 0, 1.296e-7}}});
            plan.velocity = {0, -3, 0.5};
        } else {
            plan = bodyOf(physics::box({0.05, 0.3, 0.2}), {{0.3, 0, 0.1}, {}}, physicsOf(kPlastic), Motion::Still);
            scene.world.setGoal(scene.hinge(1), {80 * kRadiansPerDegree, 0});
        }
        const int other = scene.world.add(plan);
        bool isHit = false;
        double widestHingeGap = 0, fastestJoint = 0;
        for (long i = stepsIn(4); i > 0; --i) {
            scene.world.step();
            for (const Touch& touch : scene.world.touches()) {
                isHit |= (touch.bodyA == other && scene.isOfArm(touch.bodyB)) || (touch.bodyB == other && scene.isOfArm(touch.bodyA));
            }
            for (size_t k = 0; k < robot.joints.size(); ++k) {
                const Joint& joint = robot.joints[k];
                if (scene.arm.hingeOfJoint[k] < 0) continue;
                const Vec3 onParent = (scene.world.pose(scene.arm.bodyOfLink[joint.parent]) * physics::poseOf(joint.origin)).position;
                widestHingeGap = std::max(widestHingeGap, length(scene.world.pose(scene.arm.bodyOfLink[joint.child]).position - onParent));
                fastestJoint = std::max(fastestJoint, std::fabs(scene.world.turningSpeed(scene.arm.hingeOfJoint[k])));
            }
        }
        CHECK(isHit);
        CHECK_MSG(widestHingeGap < 0.0001, "a hinge opened by " + number(widestHingeGap * 1000) + " mm");
        CHECK_MSG(fastestJoint < 8, number(fastestJoint) + " radians per second");
        for (int hinge = 0; hinge < 6; ++hinge) CHECK_NEAR(scene.world.turningSpeed(hinge), 0, 0.001);
        if (isHitByBox) continue;
        CHECK_MSG(scene.world.angle(scene.hinge(1)) < 70 * kRadiansPerDegree, number(scene.world.angle(scene.hinge(1))));
        CHECK_NEAR(std::fabs(scene.world.drive(scene.hinge(1))), 1, 1e-9);
    }

    test("arm: the same start gives the same motion to the last bit, also from a saved state");
    const auto sceneInMotion = [] {
        ArmScene scene(modelAngles({-40, 45, -30, 30, 0, 45}));
        for (int i = 0; i < 8; ++i) {
            const double y = -0.2 + 0.045 * i;
            scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), {{0.36, y, 0.02}, {}}, physicsOf(kWood)));
        }
        scene.world.setGoal(scene.hinge(0), {40 * kRadiansPerDegree, 0});
        return scene;
    };
    const auto isSame = [](const World& a, const World& b) {
        for (int body = 0; body < a.bodyCount(); ++body) {
            const physics::Pose poseA = a.pose(body), poseB = b.pose(body);
            if (std::memcmp(&poseA, &poseB, sizeof poseA) != 0) return false;
        }
        return true;
    };
    ArmScene one = sceneInMotion(), two = sceneInMotion();
    one.run(0.6), two.run(0.6);
    World resumed = one.world;
    one.run(1.4), two.run(1.4);
    CHECK(isSame(one.world, two.world));
    for (long i = stepsIn(1.4); i > 0; --i) resumed.step();
    CHECK(isSame(one.world, resumed));
    double movedMetres = 0;
    for (int i = 0; i < 8; ++i) movedMetres += std::fabs(one.world.pose(one.floor + 8 + i).position.y - (-0.2 + 0.045 * i));
    CHECK_MSG(movedMetres > 0.05, "the arm moved the boxes by " + number(movedMetres) + " m in all");
}

void testFollowing() {
    test("arm: it follows the demo recording no farther behind than the real arm would be, and touches nothing but where it rests");
    const std::vector<Sample> samples = samplesOf(TEST_DEMO);
    CHECK_MSG(samples.size() > 5000, number(samples.size()) + " samples");
    if (samples.size() < 2) return;
    const Arm& arm = armFiles().arm;
    ArmScene scene(samples[0].angles);
    double largestError[kJointCount]{}, largestDrive[kJointCount]{}, errorSum[kJointCount]{};
    std::string firstTouch;
    size_t next = 1;
    for (long i = 0; i < stepsIn(samples.back().seconds); ++i) {
        const auto goalAt = [&](double time, int k, double& speed) {
            while (next + 1 < samples.size() && samples[next].seconds < time) ++next;
            const Sample &a = samples[next - 1], &b = samples[next];
            const int joint = arm.jointMaps[k].modelJoint;
            speed = (b.angles[joint] - a.angles[joint]) / (b.seconds - a.seconds);
            return a.angles[joint] + speed * (time - a.seconds);
        };
        double speed = 0;
        for (int k = 0; k < kJointCount; ++k) {
            const double goal = goalAt(scene.world.seconds(), k, speed);
            scene.world.setGoal(scene.hinge(k), {goal, speed});
        }
        scene.world.step();
        for (int k = 0; k < kJointCount; ++k) {
            const double error = scene.world.angle(scene.hinge(k)) - goalAt(scene.world.seconds(), k, speed);
            largestError[k] = std::max(largestError[k], std::fabs(error) / kRadiansPerDegree);
            errorSum[k] += std::fabs(error) / kRadiansPerDegree;
            largestDrive[k] = std::max(largestDrive[k], std::fabs(scene.world.drive(scene.hinge(k))));
        }
        const double kFarFromRest = 0.2;
        const double unfolded = scene.world.angle(scene.hinge(1)) - samples[0].angles[arm.jointMaps[1].modelJoint];
        if (unfolded > kFarFromRest && firstTouch.empty() && !scene.armTouches().empty()) {
            firstTouch = scene.armTouches() + "at " + number(scene.world.seconds()) + " s";
        }
    }
    for (int k = 0; k < kJointCount; ++k) {
        const double meanError = errorSum[k] / static_cast<double>(stepsIn(samples.back().seconds));
        CHECK_MSG(largestError[k] < 7, std::string(kStreamedJointNames[k]) + " was " + number(largestError[k]) + " degrees off");
        CHECK_MSG(meanError < 3, std::string(kStreamedJointNames[k]) + " was " + number(meanError) + " degrees off on average");
        std::printf("      %-14s at most %.2f degrees off and usually %.2f, with at most %.0f %% of its voltage\n", kStreamedJointNames[k],
                    largestError[k], meanError, largestDrive[k] * 100);
    }
    CHECK_MSG(firstTouch.empty(), firstTouch);
}

}

void testArm() {
    testArmModel();
    testHolding();
    testFalling();
    testLifting();
    testRealSag();
    testSwinging();
    testGrip();
    testHits();
    testFollowing();
}

int timeArm() {
    const int kBoxes = 20, kRepetitions = 5;
    const std::vector<double> raisedPose = {0, -30, -10, 60, 0, 30}, loweredPose = {0, 30, 0.8, 72.1, 0, 30};
    std::printf("\nThe arm and %d boxes or a cup, all awake. Milliseconds for each 1/60 second of physics, as above.\n", kBoxes);
    std::printf("%34s %10s %10s %10s %10s %14s\n", "", "middle", "99 of 100", "slowest", "at second", "of one time");
    using Fill = std::function<void(ArmScene&)>;
    const auto timeScene = [&](const char* what, const Fill& fill, const std::function<void(ArmScene&, double)>& lead) {
        std::vector<double> milliseconds(60 * 8, 1e300);
        double slowestOfFirstRun = 0;
        for (int repetition = 0; repetition < kRepetitions; ++repetition) {
            ArmScene scene(modelAngles(raisedPose));
            fill(scene);
            ArmScene atStart = scene;
            atStart.world.step();
            if (!atStart.armTouches().empty()) {
                std::printf("%34s: the arm starts inside them, so this measures nothing\n", what);
                return false;
            }
            for (size_t i = 0; i < milliseconds.size(); ++i) {
                const auto start = std::chrono::steady_clock::now();
                lead(scene, i / 60.0);
                scene.run(1.0 / 60);
                const double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                milliseconds[i] = std::min(milliseconds[i], elapsedMs);
                if (repetition == 0) slowestOfFirstRun = std::max(slowestOfFirstRun, elapsedMs);
            }
        }
        const double slowestAt = (std::max_element(milliseconds.begin(), milliseconds.end()) - milliseconds.begin()) / 60.0;
        std::sort(milliseconds.begin(), milliseconds.end());
        std::printf("%34s %10.3f %10.3f %10.3f %10.2f %14.3f\n", what, milliseconds[milliseconds.size() / 2], milliseconds[milliseconds.size() * 99 / 100],
                    milliseconds.back(), slowestAt, slowestOfFirstRun);
        return milliseconds.back() < 2;
    };
    const auto boxes = [&](bool isHeap) {
        return [=](ArmScene& scene) {
            for (int i = 0; i < kBoxes; ++i) {
                const Vec3 at = isHeap ? Vec3{0.24 + 0.041 * (i % 2), 0.041 * (i / 2 % 2) - 0.02, 0.02 + 0.041 * (i / 4)}
                                       : Vec3{0.24 + 0.045 * (i % 2), 0.06 + 0.045 * (i / 2), 0.02};
                scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), {at, {}}, physicsOf(kWood)));
            }
        };
    };
    const auto cupOfBalls = [](Vec3 at) {
        return [=](ArmScene& scene) {
            BodyPlan plan = physics::cup({0.07, 0.07, 0.07}, 0.0025, physicsOf(kPlastic));
            plan.pose.position = at + Vec3{0, 0, 0.035};
            scene.world.add(plan);
            for (int i = 0; i < 10; ++i) {
                const Vec3 inCup{0.011 * (i % 2 ? 1 : -1), 0.011 * (i / 2 % 2 ? 1 : -1), 0.014 + 0.021 * (i / 4)};
                scene.world.add(bodyOf(physics::ball({0.02, 0.02, 0.02}), {at + inCup, {}}, physicsOf(kPlastic)));
            }
        };
    };
    const auto goTo = [](ArmScene& scene, const std::vector<double>& degrees) {
        const std::vector<double> angles = modelAngles(degrees);
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            scene.world.setGoal(scene.arm.hingeOfJoint[joint], {angles[joint], 0});
        }
    };
    const auto sweep = [&](ArmScene& scene, double seconds) {
        std::vector<double> degrees = loweredPose;
        degrees[0] = -70 * std::sin(seconds * M_PI / 4);
        goTo(scene, degrees);
    };
    const auto press = [&](ArmScene& scene, double) { goTo(scene, loweredPose); };
    const bool areFast[] = {timeScene("sweeps into rows of them", boxes(false), sweep), timeScene("presses on a heap of them", boxes(true), press),
                            timeScene("sweeps a cup of ten balls away", cupOfBalls({0.26, 0.08, 0}), sweep),
                            timeScene("presses on a cup of ten balls", cupOfBalls({0.26, 0, 0}), press)};
    return std::all_of(std::begin(areFast), std::end(areFast), [](bool isFast) { return isFast; }) ? 0 : 1;
}
