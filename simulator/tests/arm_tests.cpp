// The arm with its motors, without a window: against its URDF, the forward kinematics, and a script of its own that adds
// up weight times lever (arm_torques.py).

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
    double sum = 0;
    for (const Link& link : robot.links) sum += link.mass.kg;
    CHECK_NEAR(sum, 0.68503, 1e-4);
    double moving = 0;
    for (int body = 0; body < scene.world.bodyCount(); ++body) moving += scene.world.massKg(body);
    CHECK_NEAR(moving, 0.68503 - 0.16438, 1e-4);  // The base stands still.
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
    double farthest = 0;
    for (int i = 0; i < 50; ++i) {
        std::vector<double> angles(robot.joints.size());
        for (size_t k = 0; k < angles.size(); ++k) angles[k] = random.between(robot.joints[k].lower, robot.joints[k].upper);
        const ArmScene posed(angles);
        std::vector<Mat4> expected = forwardKinematics(robot, angles);
        for (Mat4& pose : expected) pose = matrixOf(armFiles().onFloor) * pose;
        for (size_t link = 0; link < robot.links.size(); ++link) {
            if (robot.links[link].visuals.empty()) continue;
            const Mat4 found = matrixOf(posed.world.pose(posed.arm.bodyOfLink[link]));
            for (int n = 0; n < 12; ++n) farthest = std::max(farthest, std::fabs(found.at(n / 4, n % 4) - expected[link].at(n / 4, n % 4)));
        }
    }
    CHECK_MSG(farthest < 1e-9, number(farthest));
}

const std::vector<std::vector<double>> kFivePoses = {
    {0, 90, -90, 0, 0, 0}, {40, 60, -30, 20, 0, 30}, {-70, 20, 30, 40, 90, 0}, {0, -40, 60, -50, 45, 60}, {110, 75, -75, 60, -120, 10}};

constexpr int kLiftingJoints[] = {1, 2, 3};  // The others turn about upright axes or along the arm.
const std::vector<double> kStretched = {0, 75, -75, -5, 0, 0};  // The fingertips are as far from the base as they can be.

// What each hinge must bear by the script, in newton metres.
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
    double farthestOff = 0;
    for (const std::vector<double>& degrees : kFivePoses) {
        ArmScene scene(modelAngles(degrees), kArmMotors, false, armFiles().arm.robot, false);  // No floor holds it.
        scene.run(3);
        CHECK_MSG(scene.armTouches().empty(), scene.armTouches());
        const std::vector<double> expected = weightTorques(scene);
        double most = 0;
        for (double torque : expected) most = std::max(most, std::fabs(torque));
        CHECK_MSG(most > 0.05, "a pose that needs no torque shows nothing");
        for (int hinge = 0; hinge < 6; ++hinge) {
            // Where next to nothing is to be held, against a thousandth of what the pose needs at the most.
            const double held = scene.world.motorTorque(hinge) + scene.world.frictionTorque(hinge);
            const double off = std::fabs(held - expected[hinge]);
            const double allowed = std::max(0.02 * std::fabs(expected[hinge]), 0.001 * most);
            CHECK_MSG(off < allowed, "hinge " + number(hinge) + " holds " + number(held) +
                                         " and not " + number(expected[hinge]));
            if (std::fabs(expected[hinge]) > 0.01) farthestOff = std::max(farthestOff, off / std::fabs(expected[hinge]));
        }
    }
    std::printf("      off by at most %.4f %%\n", farthestOff * 100);
}

void testFalling() {
    test("arm: without power it sinks unless its friction bears it, is not thrown about, and comes to rest");
    int sank = 0;
    ArmMotors off = kArmMotors;
    off.volts = 0;
    for (const std::vector<double>& degrees : std::vector<std::vector<double>>{
             kStretched, {0, 0, -90, 0, 0, 0}, {40, -45, 0, 0, 30, 30}, {-70, 0, -45, 20, 60, 0}}) {
        ArmScene scene(modelAngles(degrees), off, true);
        const double before = scene.world.pose(scene.body("gripper_link")).position.z;
        const std::vector<double> loads = weightTorques(scene);
        bool isBorne = true;  // Or all but a tenth: then it need not go far until it is.
        for (int k = 0; k < kJointCount; ++k) {
            const physics::HingeFriction friction = servoOf(off.kind, off.volts, off.gears[k].gear).friction;
            const double load = std::fabs(loads[scene.hinge(k)]);
            isBorne &= load < 1.1 * (friction.dry + friction.perLoad * load);
        }
        double fastest = 0;
        for (long i = stepsIn(40); i > 0; --i) {
            scene.world.step();
            for (int hinge = 0; hinge < 6; ++hinge) fastest = std::max(fastest, std::fabs(scene.world.turningSpeed(hinge)));
        }
        const double after = scene.world.pose(scene.body("gripper_link")).position.z;
        CHECK_MSG(isBorne ? std::fabs(after - before) < 0.001 : after < before - 0.05,
                  std::string(isBorne ? "borne, " : "") + "from " + number(before) + " to " + number(after) + " m");
        sank += !isBorne;
        CHECK_MSG(fastest < 5, number(fastest) + " radians per second");
        CHECK(scene.world.isAsleep(scene.body("gripper_link")));
    }
    CHECK_MSG(sank >= 3, number(sank) + " poses");
}

// What the arm can bear at full stretch by formula: how much at the fingertips until the first of its joints can do no more. The friction
// of the gears is against what it lifts, and helps with what it only holds.
struct Bearing {
    double kg = 0;
    int joint = -1;
    double volts = 0;                   // Left of the supply then.
    std::vector<double> drives;         // Of each joint then, positive along its axis.
};
Bearing mostBorne(const ArmMotors& motors, bool isLifted) {
    const Arm& arm = armFiles().arm;
    const std::vector<double> angles = modelAngles(kStretched);
    const std::vector<Mat4> poses = forwardKinematics(arm.robot, angles);
    const std::vector<double> own = weightTorques(ArmScene(angles, motors));
    const ArmScene scene(angles, motors);
    const auto leverOf = [&](int k) {
        return tipPosition(arm, poses).x - poses[arm.robot.joints[arm.jointMaps[k].modelJoint].child].at(0, 3);
    };
    const double way = isLifted ? 1 : -1;
    Bearing most;
    most.volts = motors.volts, most.drives.resize(kJointCount);
    for (int round = 0; round < 30; ++round) {  // The voltage depends on the load, and the load on the voltage.
        most.kg = 1e300;
        for (int k : kLiftingJoints) {
            const Servo servo = servoOf(motors.kind, most.volts, motors.gears[k].gear);
            const double share = way * servo.friction.perLoad, dry = way * servo.friction.dry;
            const double bears = (servo.motor.stallTorque() * (1 - share) - dry) / (1 + share);
            const double kg = (bears - std::fabs(own[scene.hinge(k)])) / (kGravity * leverOf(k));
            if (kg < most.kg) most.kg = kg, most.joint = k;
        }
        double ampsPerVolt = 0;  // The joints that lift nothing draw next to nothing.
        for (int k : kLiftingJoints) {
            const Servo servo = servoOf(motors.kind, most.volts, motors.gears[k].gear);
            const double share = way * servo.friction.perLoad, dry = way * servo.friction.dry;
            const double bears = std::fabs(own[scene.hinge(k)]) + most.kg * kGravity * leverOf(k);
            const double drive = std::clamp((bears * (1 + share) + dry) / (1 - share) / servo.motor.stallTorque(), 0.0, 1.0);
            most.drives[k] = std::copysign(drive, own[scene.hinge(k)]);
            ampsPerVolt += drive * drive * servo.motor.ampsPerVolt();
        }
        most.volts = motors.volts / (1 + motors.supplyOhms * ampsPerVolt);
    }
    return most;
}

void testLifting() {
    const Arm& arm = armFiles().arm;
    // At full stretch with something at the fingertips. The weakest joint gives all it can, from some degrees lower. The others give just
    // what they need by the formula.
    const auto sceneWith = [&](const Bearing& most, const ArmMotors& motors, double kg, double degreesLower) {
        Robot robot = arm.robot;
        const double inertia = kg * 0.02 * 0.02 / 6;  // As a cube of 2 cm.
        robot.links[arm.tipLink].mass = {kg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
        std::vector<double> angles = modelAngles(kStretched), goals = angles;
        for (int k : kLiftingJoints) {
            const int joint = arm.jointMaps[k].modelJoint;
            goals[joint] += most.drives[k] * (k == most.joint ? 1 : kFullVoltageDegrees * kRadiansPerDegree);
            if (k == most.joint) angles[joint] -= std::copysign(degreesLower * kRadiansPerDegree, most.drives[k]);
        }
        ArmScene scene(angles, motors, false, robot, false);
        for (int k : kLiftingJoints) scene.world.setGoal(scene.hinge(k), {goals[arm.jointMaps[k].modelJoint], 0});
        return scene;
    };
    ArmMotors all345 = kArmMotors, strong = kArmMotors, strongest;
    for (JointGear& gear : all345.gears) gear.gear = kGearOfSeller;
    strong.volts = kServo7Volts.volts;
    strongest = all345, strongest.kind = kServo12Volts, strongest.volts = kServo12Volts.volts;
    const std::pair<const char*, ArmMotors> kinds[] = {{"its own supply", kArmMotors},
                                                       {"7.4 V", strong},
                                                       {"its own supply and 1:345 in all six", all345},
                                                       {"the 12 V kind and 1:345 in all six", strongest}};

    test("arm: at full stretch it holds just under what its weakest joint can bear, and gives way under just more");
    for (const auto& [name, motors] : kinds) {
        const Bearing most = mostBorne(motors, false);
        const double up = std::copysign(1.0, most.drives[most.joint]);
        for (bool isTooMuch : {false, true}) {
            ArmScene scene = sceneWith(most, motors, most.kg * (isTooMuch ? 1.07 : 0.93), 0);
            const double before = scene.world.angle(scene.hinge(most.joint));
            scene.run(0.2);
            const double volts = scene.world.volts(scene.arm.supply);
            scene.run(3.8);
            const double sagged = up * (before - scene.world.angle(scene.hinge(most.joint))) / kRadiansPerDegree;
            CHECK_MSG(isTooMuch ? sagged > 2 * kFullVoltageDegrees : std::fabs(sagged) < 0.5,
                      std::string(name) + ", " + (isTooMuch ? "over" : "under") + ": it sagged by " + number(sagged) + " degrees");
            CHECK_MSG(std::fabs(volts - most.volts) < 0.02 * most.volts, number(volts) + " V and not " + number(most.volts));
        }
        std::printf("      with %s: %.0f g at %.2f V, then %s gives way\n", name, most.kg * 1000, most.volts, kStreamedJointNames[most.joint]);
    }

    test("arm: at full stretch it lifts just under what its weakest joint can, and not just more");
    for (const auto& [name, motors] : kinds) {
        const Bearing most = mostBorne(motors, true);
        const double up = std::copysign(1.0, most.drives[most.joint]);
        for (bool isTooMuch : {false, true}) {
            ArmScene scene = sceneWith(most, motors, most.kg * (isTooMuch ? 1.07 : 0.93), 3);
            scene.run(1);
            const double before = scene.world.angle(scene.hinge(most.joint));
            scene.run(1);
            const double risen = up * (scene.world.angle(scene.hinge(most.joint)) - before) / kRadiansPerDegree;
            CHECK_MSG(isTooMuch ? std::fabs(risen) < 0.01 : risen > 1,
                      std::string(name) + ", " + (isTooMuch ? "over" : "under") + ": it rose by " + number(risen) + " degrees");
        }
        std::printf("      with %s: %.0f g at %.2f V, as much as %s can\n", name, most.kg * 1000, most.volts, kStreamedJointNames[most.joint]);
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
    std::vector<double> misses;
    for (size_t i = 2; i < lines.size(); ++i) {
        std::string day, time;
        lines[i] >> day >> time;
        const std::vector<double> goal = calibration.modelJoints(readTicks(lines[i])), was = calibration.modelJoints(readTicks(lines[i]));
        CHECK(!lines[i].fail());
        ArmScene scene(goal, kArmMotors, false, armFiles().arm.robot, false);
        scene.run(3);
        std::printf("      %s", time.c_str());
        for (int k : {1, 2, 3}) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double real = (goal[joint] - was[joint]) / kRadiansPerDegree;
            const double simulated = (goal[joint] - scene.world.angle(scene.hinge(k))) / kRadiansPerDegree;
            misses.push_back(std::fabs(simulated - real));
            std::printf("  %s %5.1f and not %5.1f", kStreamedJointNames[k], simulated, real);
        }
        std::printf("\n");
    }
    std::sort(misses.begin(), misses.end());
    const double typical = (misses[misses.size() / 2 - 1] + misses[misses.size() / 2]) / 2;
    double squares = 0;
    for (double miss : misses) squares += miss * miss;
    std::printf("      off by %.2f degrees in the middle, %.2f rms, %.2f at most\n", typical, std::sqrt(squares / misses.size()), misses.back());
    CHECK_MSG(typical < 0.7, number(typical));
    CHECK_MSG(misses.back() < 3.2, number(misses.back()));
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
            const double end = scene.world.angle(scene.hinge(k)) - from;
            std::printf("      %-14s goes %4.1f %% too far\n", kStreamedJointNames[k], (farthest / end - 1) * 100);
            CHECK_MSG(farthest < 1.05 * end, std::string(kStreamedJointNames[k]));
        }
    }
}

struct Grip {
    double deepest = 0, shoved = 0;  // While it closes, in metres.
    double slid = 0, force = 0;      // After that.
    double crept = 0;                // The part of it after the first second.
    double canBear = 0;              // What its friction can hold up at the most, in newtons.
    bool isBetween = false, isHeld = false;
};

// The gripper closes on a box that rests on a small plate, as fast as a slider moves it. Then the plate goes away.
Grip gripBox(const std::vector<double>& degrees, double kg, double side, double friction, bool isArmFirm) {
    ArmScene scene(modelAngles(degrees));
    World& world = scene.world;
    const int gripper = scene.body("gripper_link"), jaw = scene.body("moving_jaw_so101_v1_link"), jawHinge = scene.hinge(kGripper);
    for (int k = 0; isArmFirm && k < kGripper; ++k) {
        physics::Motor firm = servoMotor(kServo7Volts, kArmMotors.volts, kGearOfSeller);
        firm.torquePerVolt *= 100;
        world.setMotor(scene.hinge(k), firm);
    }
    scene.run(1);
    const physics::Pose place{{-0.0064 + side / 2, 0, -0.085}, {}};  // In the gripper's axes, a millimetre from the still finger.
    const Vec3 at = (world.pose(gripper) * place).position;
    const int thing = world.add(bodyOf(physics::box({side, side, side}), world.pose(gripper) * place,
                                       physics::Material{kg / (side * side * side), friction, 0.1, 0.01}));
    const double kPlate = 0.012, kClosing = 3, began = world.seconds();
    BodyPlan plate = bodyOf(physics::box({kPlate, kPlate, kPlate}), {}, {}, Motion::OnPath);
    plate.path = [=](double seconds) {
        const double down = 0.5 * std::max(0.0, seconds - began - kClosing);
        return physics::Pose{{at.x, at.y, at.z - (side + kPlate) / 2 - down}, {}};
    };
    world.add(plate);

    Grip grip;
    const auto inGripper = [&] { return (opposite(world.pose(gripper)) * world.pose(thing)).position; };
    const auto pressOf = [&](int finger) {
        double sum = 0;
        for (const Touch& touch : world.touches()) {
            if (std::minmax(touch.bodyA, touch.bodyB) != std::minmax(finger, thing)) continue;
            sum += touch.forceNewtons;
            grip.deepest = std::max(grip.deepest, -touch.gapMetres);
        }
        return sum;
    };
    const double kTop = 40 * kRadiansPerDegree, kFaster = 60 * kRadiansPerDegree, kShut = -10 * kRadiansPerDegree;
    double goal = world.angle(jawHinge), speed = 0;
    while (world.seconds() < began + kClosing) {
        speed = std::min(kTop, speed + kFaster * kStep);
        goal = std::max(kShut, goal - speed * kStep);
        world.setGoal(jawHinge, {goal, goal > kShut ? -speed : 0});
        world.step();
        pressOf(gripper), pressOf(jaw);
        const Vec3 moved = inGripper() - place.position;
        grip.shoved = std::max(grip.shoved, std::hypot(moved.y, moved.z));  // Along the fingers.
    }
    grip.isBetween = pressOf(gripper) > 1 && pressOf(jaw) > 1;
    const Vec3 held = inGripper();
    Vec3 later;
    for (long i = 0; i < stepsIn(10); ++i) {
        world.step();
        grip.slid = std::max(grip.slid, length(inGripper() - held));
        if (i == stepsIn(1)) later = inGripper();
        if (i > stepsIn(1)) grip.crept = std::max(grip.crept, length(inGripper() - later));
    }
    grip.force = pressOf(jaw);
    for (const Touch& touch : world.touches()) {
        if (touch.bodyA != thing && touch.bodyB != thing) continue;
        const double up = touch.normal.z * (touch.bodyB == thing ? 1 : -1);
        grip.canBear += touch.forceNewtons * (up + std::sqrt(friction * kPlastic.friction * (1 - up * up)));
    }
    grip.isHeld = grip.slid < side && pressOf(gripper) > 1 && grip.force > 1;
    return grip;
}

void testGrip() {
    test("arm: its gripper closes on a light box without pushing it into a finger, and holds it for 10 s");
    for (double kg : {0.02, 0.005, 0.1}) {
        const Grip grip = gripBox({0, 0, 0, 0, 90, 45}, kg, 0.02, kPlastic.friction, false);
        std::printf("      %3.0f g: %.2f mm deep, shoved %.2f mm, then slid %.3f mm, held with %.1f N\n", kg * 1000,
                    grip.deepest * 1000, grip.shoved * 1000, grip.slid * 1000, grip.force);
        CHECK(grip.isBetween && grip.isHeld);
        CHECK_MSG(grip.deepest < 0.002, number(grip.deepest));
        CHECK_MSG(grip.shoved < 0.005, number(grip.shoved));
        CHECK_MSG(grip.slid < 0.00015, number(grip.slid));  // All of it when the plate leaves it.
        CHECK_MSG(grip.crept < 0.000002, number(grip.crept));
    }

    test("arm: its gripper drops a box that is too heavy for its friction, and holds one that is not quite");
    // The fingers point down. If they were level, a box that they don't hold at its middle would also turn between them.
    const std::vector<double> down = {0, 0, 0, 90, 0, 45};
    const double friction = 0.4, side = 0.02;
    const Grip light = gripBox(down, 0.1, side, friction, true);
    CHECK(light.isBetween && light.isHeld);
    const double most = light.canBear / kGravity;
    // The friction in its gears is against the gripper while it closes. A heavy box pushes it open, and then that friction helps to hold.
    const Servo servo = servoOf(kArmMotors.kind, kArmMotors.volts, kArmMotors.gears[kGripper].gear);
    const double motor = servo.motor.stallTorque(), dry = servo.friction.dry, perLoad = servo.friction.perLoad;
    const double withGears = most * (motor * (1 + perLoad) + dry) / (1 - perLoad) / ((motor * (1 - perLoad) - dry) / (1 + perLoad));
    const Grip under = gripBox(down, 0.8 * most, side, friction, true), over = gripBox(down, 1.2 * withGears, side, friction, true);
    std::printf("      pressing with %.1f N it should hold %.0f g, and by its gears at most %.0f g; %.0f g slid %.2f mm, %.0f g slid %.0f mm\n",
                light.force, most * 1000, withGears * 1000, 800 * most, under.slid * 1000, 1200 * withGears, over.slid * 1000);
    CHECK(under.isBetween && over.isBetween);
    CHECK_MSG(under.isHeld && under.slid < 0.001, number(under.slid));
    CHECK_MSG(!over.isHeld, number(over.slid));
}

void testHits() {
    test("arm: whatever it hits, no hinge opens, nothing is thrown, and it stops there");
    const Robot& robot = armFiles().arm.robot;
    for (bool isHitItself : {false, true}) {
        ArmScene scene(modelAngles({0, 0, -45, 0, 0, 0}));
        BodyPlan plan;
        if (isHitItself) {
            plan = bodyOf(physics::box({0.06, 0.06, 0.06}), {{0.25, 0.3, 0.42}, {}}, physicsOf(kPlastic));
            plan.mass = physics::ofDensity(0.5 / 2.16e-4, {2.16e-4, {}, {{1.296e-7, 0, 0}, {0, 1.296e-7, 0}, {0, 0, 1.296e-7}}});
            plan.velocity = {0, -3, 0.5};
        } else {
            plan = bodyOf(physics::box({0.05, 0.3, 0.2}), {{0.3, 0, 0.1}, {}}, physicsOf(kPlastic), Motion::Still);
            scene.world.setGoal(scene.hinge(1), {80 * kRadiansPerDegree, 0});  // Down onto it, as fast as it can.
        }
        const int other = scene.world.add(plan);
        bool isHit = false;
        double widest = 0, fastest = 0;
        for (long i = stepsIn(4); i > 0; --i) {
            scene.world.step();
            for (const Touch& touch : scene.world.touches()) {
                isHit |= (touch.bodyA == other && scene.isOfArm(touch.bodyB)) || (touch.bodyB == other && scene.isOfArm(touch.bodyA));
            }
            for (size_t k = 0; k < robot.joints.size(); ++k) {
                const Joint& joint = robot.joints[k];
                if (scene.arm.hingeOfJoint[k] < 0) continue;
                const Vec3 onParent = (scene.world.pose(scene.arm.bodyOfLink[joint.parent]) * physics::poseOf(joint.origin)).position;
                widest = std::max(widest, length(scene.world.pose(scene.arm.bodyOfLink[joint.child]).position - onParent));
                fastest = std::max(fastest, std::fabs(scene.world.turningSpeed(scene.arm.hingeOfJoint[k])));
            }
        }
        CHECK(isHit);
        CHECK_MSG(widest < 0.0001, "a hinge opened by " + number(widest * 1000) + " mm");
        CHECK_MSG(fastest < 8, number(fastest) + " radians per second");
        for (int hinge = 0; hinge < 6; ++hinge) CHECK_NEAR(scene.world.turningSpeed(hinge), 0, 0.001);
        if (isHitItself) continue;
        CHECK_MSG(scene.world.angle(scene.hinge(1)) < 70 * kRadiansPerDegree, number(scene.world.angle(scene.hinge(1))));
        CHECK_NEAR(std::fabs(scene.world.drive(scene.hinge(1))), 1, 1e-9);
    }

    test("arm: the same start gives the same motion to the last bit, also from a saved state");
    const auto lively = [] {
        ArmScene scene(modelAngles({-40, 45, -30, 30, 0, 45}));  // Its gripper is just above the floor.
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
    ArmScene one = lively(), two = lively();
    one.run(0.6), two.run(0.6);
    World again = one.world;
    one.run(1.4), two.run(1.4);
    CHECK(isSame(one.world, two.world));
    for (long i = stepsIn(1.4); i > 0; --i) again.step();
    CHECK(isSame(one.world, again));
    double moved = 0;
    for (int i = 0; i < 8; ++i) moved += std::fabs(one.world.pose(one.floor + 8 + i).position.y - (-0.2 + 0.045 * i));
    CHECK_MSG(moved > 0.05, "the arm moved the boxes by " + number(moved) + " m in all");
}

void testFollowing() {
    test("arm: it follows the demo recording no farther behind than the real arm would be, and touches nothing but where it rests");
    const std::vector<Sample> samples = samplesOf(TEST_DEMO);
    CHECK_MSG(samples.size() > 5000, number(samples.size()) + " samples");
    if (samples.size() < 2) return;
    const Arm& arm = armFiles().arm;
    ArmScene scene(samples[0].angles);
    double largest[kJointCount]{}, hardest[kJointCount]{}, sum[kJointCount]{};
    std::string touched;
    size_t next = 1;
    for (long i = 0; i < stepsIn(samples.back().seconds); ++i) {
        const auto wanted = [&](double time, int k, double& speed) {
            while (next + 1 < samples.size() && samples[next].seconds < time) ++next;
            const Sample &a = samples[next - 1], &b = samples[next];
            const int joint = arm.jointMaps[k].modelJoint;
            speed = (b.angles[joint] - a.angles[joint]) / (b.seconds - a.seconds);
            return a.angles[joint] + speed * (time - a.seconds);
        };
        double speed = 0;
        for (int k = 0; k < kJointCount; ++k) {
            const double goal = wanted(scene.world.seconds(), k, speed);
            scene.world.setGoal(scene.hinge(k), {goal, speed});
        }
        scene.world.step();
        for (int k = 0; k < kJointCount; ++k) {
            const double gap = scene.world.angle(scene.hinge(k)) - wanted(scene.world.seconds(), k, speed);
            largest[k] = std::max(largest[k], std::fabs(gap) / kRadiansPerDegree);
            sum[k] += std::fabs(gap) / kRadiansPerDegree;
            hardest[k] = std::max(hardest[k], std::fabs(scene.world.drive(scene.hinge(k))));
        }
        // Folded up it sags onto the floor, which is a few millimetres below it.
        const double kFarFromRest = 0.2;
        const double unfolded = scene.world.angle(scene.hinge(1)) - samples[0].angles[arm.jointMaps[1].modelJoint];
        if (unfolded > kFarFromRest && touched.empty() && !scene.armTouches().empty()) {
            touched = scene.armTouches() + "at " + number(scene.world.seconds()) + " s";
        }
    }
    for (int k = 0; k < kJointCount; ++k) {
        // In the log the real shoulder is up to 6.5 degrees behind. Then streamer/ stops the goal until it has caught up.
        const double usual = sum[k] / static_cast<double>(stepsIn(samples.back().seconds));
        CHECK_MSG(largest[k] < 7, std::string(kStreamedJointNames[k]) + " was " + number(largest[k]) + " degrees off");
        CHECK_MSG(usual < 3, std::string(kStreamedJointNames[k]) + " was " + number(usual) + " degrees off on average");
        std::printf("      %-14s at most %.2f degrees off and usually %.2f, with at most %.0f %% of its voltage\n", kStreamedJointNames[k],
                    largest[k], usual, hardest[k] * 100);
    }
    CHECK_MSG(touched.empty(), touched);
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
    const int kBoxes = 20, kTimes = 5;
    const std::vector<double> up = {0, -30, -10, 60, 0, 30}, low = {0, 30, 0.8, 72.1, 0, 30};
    std::printf("\nThe arm and %d boxes or a cup, all awake. Milliseconds for each 1/60 second of physics, as above.\n", kBoxes);
    std::printf("%34s %10s %10s %10s %10s %14s\n", "", "middle", "99 of 100", "slowest", "at second", "of one time");
    using Fill = std::function<void(ArmScene&)>;
    const auto timeOne = [&](const char* what, const Fill& fill, const std::function<void(ArmScene&, double)>& lead) {
        std::vector<double> times(60 * 8, 1e300);
        double slowestOfOne = 0;
        for (int time = 0; time < kTimes; ++time) {
            ArmScene scene(modelAngles(up));
            fill(scene);
            ArmScene atStart = scene;
            atStart.world.step();
            if (!atStart.armTouches().empty()) {
                std::printf("%34s: the arm starts inside them, so this measures nothing\n", what);
                return false;
            }
            for (size_t i = 0; i < times.size(); ++i) {
                const auto start = std::chrono::steady_clock::now();
                lead(scene, i / 60.0);
                scene.run(1.0 / 60);
                const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                times[i] = std::min(times[i], took);
                if (time == 0) slowestOfOne = std::max(slowestOfOne, took);
            }
        }
        const double slowestAt = (std::max_element(times.begin(), times.end()) - times.begin()) / 60.0;
        std::sort(times.begin(), times.end());
        std::printf("%34s %10.3f %10.3f %10.3f %10.2f %14.3f\n", what, times[times.size() / 2], times[times.size() * 99 / 100],
                    times.back(), slowestAt, slowestOfOne);
        return times.back() < 2;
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
        std::vector<double> degrees = low;
        degrees[0] = -70 * std::sin(seconds * M_PI / 4);
        goTo(scene, degrees);
    };
    const auto press = [&](ArmScene& scene, double) { goTo(scene, low); };
    const bool areFast[] = {timeOne("sweeps into rows of them", boxes(false), sweep), timeOne("presses on a heap of them", boxes(true), press),
                            timeOne("sweeps a cup of ten balls away", cupOfBalls({0.26, 0.08, 0}), sweep),
                            timeOne("presses on a cup of ten balls", cupOfBalls({0.26, 0, 0}), press)};
    return std::all_of(std::begin(areFast), std::end(areFast), [](bool isFast) { return isFast; }) ? 0 : 1;
}
