// The arm with its motors, without a window: against its URDF, the forward kinematics, and a script of its own that adds
// up weight times lever (arm_torques.py).

#include "arm_tests.h"

#include <cstring>

#include "app/arm_model.h"
#include "arm_body.h"
#include "kinematics.h"
#include "materials.h"
#include "physics/hollow.h"
#include "unit_testing.h"

namespace {

using physics::BodyPlan;
using physics::Motion;
using physics::Touch;
using physics::World;

const double kGravity = 9.81;
const double kStep = World::kStepSeconds;

long stepsIn(double seconds) { return std::lround(seconds / kStep); }

struct ArmFiles {
    Arm arm;
    ArmPieces pieces;
    physics::Pose onFloor;
};
const ArmFiles& armFiles() {
    static const ArmFiles files = [] {
        ArmFiles read;
        std::string error;
        if (!loadArm(TEST_URDF, TEST_JOINT_MAP, read.arm, error)) std::printf("%s\n", error.c_str()), std::exit(1);
        std::map<std::string, Mesh> meshes;
        for (const Link& link : read.arm.robot.links) {
            for (const Visual& visual : link.visuals) {
                std::ifstream file(visual.meshPath, std::ios::binary);
                const std::string data{std::istreambuf_iterator<char>(file), {}};
                if (!meshes.count(visual.meshPath) && !parseStl(data, meshes[visual.meshPath], error)) std::exit(1);
            }
        }
        read.pieces = armPiecesOf(read.arm.robot, meshes, modelJointsFor(read.arm, kFoldedPose));
        double lowest = 1;
        for (const physics::Piece& piece : read.pieces.ofLink[read.arm.robot.root]) {
            lowest = std::min(lowest, piece.pose.position.z + piece.shape->farthest({0, 0, -1}).z);
        }
        read.onFloor.position.z = -lowest;
        return read;
    }();
    return files;
}

std::vector<double> modelAngles(const std::vector<double>& degrees) {
    const Arm& arm = armFiles().arm;
    std::vector<double> angles(arm.robot.joints.size());
    for (int k = 0; k < kJointCount; ++k) angles[arm.jointMaps[k].modelJoint] = degrees[k] * kRadiansPerDegree;
    return angles;
}

// The arm on the floor.
struct ArmScene {
    World world;
    ArmInWorld arm;
    int floor = -1;

    explicit ArmScene(const std::vector<double>& angles, const ArmMotors& motors = kArmMotors, bool letsThingsSleep = false,
                      const Robot& robot = armFiles().arm.robot, bool hasFloor = true)
        : world(physics::Settings{{0, 0, -kGravity}, letsThingsSleep}) {
        if (hasFloor) floor = world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
        arm = addArm(world, robot, armFiles().pieces, armFiles().onFloor, angles, motors);
    }
    int hinge(int streamedJoint) const { return arm.hingeOfJoint[armFiles().arm.jointMaps[streamedJoint].modelJoint]; }
    int body(const std::string& link) const {
        const std::vector<Link>& links = armFiles().arm.robot.links;
        for (size_t i = 0; i < links.size(); ++i) {
            if (links[i].name == link) return arm.bodyOfLink[i];
        }
        return -1;
    }
    bool isOfArm(int body) const {
        return std::find(arm.bodyOfLink.begin(), arm.bodyOfLink.end(), body) != arm.bodyOfLink.end();
    }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
    std::string armTouches() const {
        std::string said;
        for (const Touch& touch : world.touches()) {
            if (isOfArm(touch.bodyA) || isOfArm(touch.bodyB)) said += number(touch.bodyA) + " and " + number(touch.bodyB) + " ";
        }
        return said;
    }
};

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

const std::vector<double> kStretched = {0, 75, -75, -5, 0, 0};  // The fingertips are as far from the base as they can be.

void testHolding() {
    test("arm: in five poses the motors hold just what the script says, weight times lever");
    double farthestOff = 0;
    for (const std::vector<double>& degrees : kFivePoses) {
        ArmScene scene(modelAngles(degrees), kArmMotors, false, armFiles().arm.robot, false);  // No floor holds it.
        scene.run(3);
        CHECK_MSG(scene.armTouches().empty(), scene.armTouches());
        std::string command = std::string("\"" TEST_PYTHON "\" \"" TEST_ARM_TORQUES "\" \"" TEST_URDF "\"");
        for (int hinge = 0; hinge < 6; ++hinge) command += " " + number(scene.world.angle(hinge));
        std::vector<double> expected(6);
        FILE* const script = popen(command.c_str(), "r");
        for (double& torque : expected) CHECK(script && std::fscanf(script, "%lf", &torque) == 1);
        if (script) CHECK(pclose(script) == 0);
        double most = 0;
        for (double torque : expected) most = std::max(most, std::fabs(torque));
        CHECK_MSG(most > 0.05, "a pose that needs no torque shows nothing");
        for (int hinge = 0; hinge < 6; ++hinge) {
            // Where next to nothing is to be held, against a thousandth of what the pose needs at the most.
            const double off = std::fabs(scene.world.motorTorque(hinge) - expected[hinge]);
            const double allowed = std::max(0.02 * std::fabs(expected[hinge]), 0.001 * most);
            CHECK_MSG(off < allowed, "hinge " + number(hinge) + " holds " + number(scene.world.motorTorque(hinge)) +
                                         " and not " + number(expected[hinge]));
            if (std::fabs(expected[hinge]) > 0.01) farthestOff = std::max(farthestOff, off / std::fabs(expected[hinge]));
        }
    }
    std::printf("      off by at most %.4f %%\n", farthestOff * 100);
}

// --------------------------------------------------------------------------------------------------------------- recordings

struct Sample {
    double seconds;
    std::vector<double> angles;  // Of the model.
};

std::vector<Sample> samplesOf(const std::string& path) {
    std::vector<Sample> samples;
    std::ifstream file(path);
    double first = -1;
    for (std::string line; std::getline(file, line);) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream in(line);
        double sequence, seconds;
        ::Pose pose{};
        in >> sequence >> seconds;
        for (int k = 0; k < kJointCount; ++k) in >> pose[k];
        if (first < 0) first = seconds;
        samples.push_back({seconds - first, modelJointsFor(armFiles().arm, pose)});
    }
    return samples;
}

void testFalling() {
    test("arm: without power it sinks, is not thrown about, and comes to rest");
    ArmMotors off = kArmMotors;
    off.volts = 0;
    for (const std::vector<double>& degrees : std::vector<std::vector<double>>{
             kStretched, {0, 0, -90, 0, 0, 0}, {40, -45, 0, 0, 30, 30}, {-70, 0, -45, 20, 60, 0}}) {
        ArmScene scene(modelAngles(degrees), off, true);
        const double before = scene.world.pose(scene.body("gripper_link")).position.z;
        double fastest = 0;
        for (long i = stepsIn(40); i > 0; --i) {
            scene.world.step();
            for (int hinge = 0; hinge < 6; ++hinge) fastest = std::max(fastest, std::fabs(scene.world.turningSpeed(hinge)));
        }
        const double after = scene.world.pose(scene.body("gripper_link")).position.z;
        CHECK_MSG(after < before - 0.05, "from " + number(before) + " to " + number(after) + " m");
        CHECK_MSG(fastest < 5, number(fastest) + " radians per second");
        CHECK(scene.world.isAsleep(scene.body("gripper_link")));
    }
}

void testLifting() {
    test("arm: at full stretch it holds just under what its weakest joint can bear, and gives way under just more");
    const Arm& arm = armFiles().arm;
    const std::vector<double> angles = modelAngles(kStretched);
    const std::vector<Mat4> poses = forwardKinematics(arm.robot, angles);
    const auto loaded = [&](double kg) {
        Robot robot = arm.robot;
        const double inertia = kg * 0.02 * 0.02 / 6;  // As a cube of 2 cm.
        robot.links[arm.tipLink].mass = {kg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
        return robot;
    };
    ArmMotors all345 = kArmMotors, strong = kArmMotors, strongest;
    for (JointGear& gear : all345.gears) gear.gear = kGearOfSeller;
    strong.volts = kServo7Volts.volts;
    strongest = all345, strongest.kind = kServo12Volts, strongest.volts = kServo12Volts.volts;
    const std::pair<const char*, ArmMotors> kinds[] = {{"4.8 V", kArmMotors},
                                                       {"7.4 V", strong},
                                                       {"4.8 V and 1:345 in all six", all345},
                                                       {"the 12 V kind and 1:345 in all six", strongest}};
    for (const auto& [name, motors] : kinds) {
        ArmScene empty(angles, motors);
        empty.run(2);
        double most = 1e300;
        int weakest = -1;
        for (int k : {1, 2, 3}) {  // The others turn about upright axes or along the arm.
            const double lever = tipPosition(arm, poses).x - poses[arm.robot.joints[arm.jointMaps[k].modelJoint].child].at(0, 3);
            const double stall = servoMotor(motors.kind, motors.volts, motors.gears[k].gear).stallTorque();
            const double kg = (stall - std::fabs(empty.world.motorTorque(empty.hinge(k)))) / (kGravity * lever);
            if (kg < most) most = kg, weakest = k;
        }
        const int joint = arm.jointMaps[weakest].modelJoint;
        for (bool isTooMuch : {false, true}) {
            ArmScene scene(angles, motors, false, loaded(most * (isTooMuch ? 1.07 : 0.93)));
            scene.run(4);
            const double sagged = std::fabs(scene.world.angle(scene.hinge(weakest)) - angles[joint]) / kRadiansPerDegree;
            CHECK_MSG(isTooMuch ? sagged > 2 * kFullVoltageDegrees : sagged < kFullVoltageDegrees,
                      std::string(name) + ": it sagged by " + number(sagged) + " degrees");
        }
        std::printf("      with %s: %.0f g, then %s gives way\n", name, most * 1000, kStreamedJointNames[weakest]);
    }
}

// Lines of a file without what comes after a #.
std::vector<std::istringstream> linesOf(const std::string& path) {
    std::vector<std::istringstream> lines;
    std::ifstream file(path);
    for (std::string line; std::getline(file, line);) {
        if (!line.empty() && line[0] != '#') lines.emplace_back(line);
    }
    return lines;
}

void testRealSag() {
    test("arm: standing still it sags as far as the real one did");
    using Ticks = std::array<double, kJointCount>;
    const auto read = [](std::istringstream& in) {
        Ticks ticks{};
        for (double& tick : ticks) in >> tick;
        return ticks;
    };
    std::vector<std::istringstream> lines = linesOf(TEST_REAL_SAG);
    CHECK(lines.size() == 14);
    if (lines.size() != 14) return;
    std::string word;
    lines[0] >> word, lines[1] >> word;
    const Ticks least = read(lines[0]), most = read(lines[1]);
    const auto modelJoints = [&](const Ticks& ticks) {  // As streamer/stream_angles.py makes angles of them.
        ::Pose pose{};
        for (int k = 0; k < kAngleCount; ++k) pose[k] = (ticks[k] - (least[k] + most[k]) / 2) * 2 * M_PI / 4096;
        pose[kGripper] = (ticks[kGripper] - least[kGripper]) / (most[kGripper] - least[kGripper]);
        return modelJointsFor(armFiles().arm, pose);
    };
    std::vector<double> misses;
    for (size_t i = 2; i < lines.size(); ++i) {
        std::string day, time;
        lines[i] >> day >> time;
        const std::vector<double> goal = modelJoints(read(lines[i])), was = modelJoints(read(lines[i]));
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
    std::printf("      off by %.2f degrees in the middle, %.2f at most\n", typical, misses.back());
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
    for (long i = stepsIn(10); i > 0; --i) {
        world.step();
        grip.slid = std::max(grip.slid, length(inGripper() - held));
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
        CHECK_MSG(grip.slid < 0.0001, number(grip.slid));
    }

    test("arm: its gripper drops a box that is too heavy for its friction, and holds one that is not quite");
    // The fingers point down. If they were level, a box that they don't hold at its middle would also turn between them.
    const std::vector<double> down = {0, 0, 0, 90, 0, 45};
    const double friction = 0.4, side = 0.02;
    const Grip light = gripBox(down, 0.1, side, friction, true);
    CHECK(light.isBetween && light.isHeld);
    const double most = light.canBear / kGravity;
    const Grip under = gripBox(down, 0.8 * most, side, friction, true), over = gripBox(down, 1.2 * most, side, friction, true);
    std::printf("      pressing with %.1f N it should hold %.0f g; %.0f g slid %.2f mm, %.0f g slid %.0f mm\n", light.force,
                most * 1000, 800 * most, under.slid * 1000, 1200 * most, over.slid * 1000);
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
    test("arm: it follows the demo recording within 3 degrees, and touches nothing but where it rests");
    const std::vector<Sample> samples = samplesOf(TEST_DEMO);
    CHECK_MSG(samples.size() > 5000, number(samples.size()) + " samples");
    if (samples.size() < 2) return;
    const Arm& arm = armFiles().arm;
    ArmScene scene(samples[0].angles);
    double largest[kJointCount]{}, hardest[kJointCount]{};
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
        CHECK_MSG(largest[k] < 3, std::string(kStreamedJointNames[k]) + " was " + number(largest[k]) + " degrees off");
        std::printf("      %-14s at most %.2f degrees off, with at most %.0f %% of its voltage\n", kStreamedJointNames[k],
                    largest[k], hardest[k] * 100);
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
