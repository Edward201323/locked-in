// The arm with its motors, without a window: against its URDF, the forward kinematics, and a script of its own that adds
// up weight times lever (arm_torques.py).

#include "arm_tests.h"

#include <cstring>

#include "app/arm_model.h"
#include "arm_body.h"
#include "kinematics.h"
#include "materials.h"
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
    int floor = 0;

    explicit ArmScene(const std::vector<double>& angles, const ServoSupply& supply = kArmSupply, bool letsThingsSleep = false,
                      const Robot& robot = armFiles().arm.robot)
        : world(physics::Settings{{0, 0, -kGravity}, letsThingsSleep}) {
        floor = world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
        arm = addArm(world, robot, armFiles().pieces, armFiles().onFloor, angles, supply);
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
    test("arm: each link has the weight of the URDF, and all together 632 g");
    ArmScene scene(modelAngles({0, 0, 0, 0, 0, 0}));
    double sum = 0;
    for (const Link& link : robot.links) sum += link.mass.kg;
    CHECK_NEAR(sum, 0.632, 1e-4);
    double moving = 0;
    for (int body = 0; body < scene.world.bodyCount(); ++body) moving += scene.world.massKg(body);
    CHECK_NEAR(moving, 0.632 - 0.147, 1e-4);  // The base stands still.
    CHECK_NEAR(scene.world.massKg(scene.body("lower_arm_link")), 0.104, 1e-9);
    CHECK_VEC(robot.links[1].mass.centre, (Vec3{-0.0307604, -1.66727e-05, -0.0252713}), 1e-9);
    CHECK(scene.world.hingeCount() == 6);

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
        ArmScene scene(modelAngles(degrees));
        scene.world = [&] {  // In the air, so that no floor holds it.
            World world(physics::Settings{{0, 0, -kGravity}, false});
            scene.arm = addArm(world, armFiles().arm.robot, armFiles().pieces, {}, modelAngles(degrees));
            return world;
        }();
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
    ServoSupply off = kArmSupply;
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
    test("arm: at full stretch it holds just under what its shoulder can bear, and gives way under just more");
    const Arm& arm = armFiles().arm;
    const std::vector<double> angles = modelAngles(kStretched);
    const auto loaded = [&](double kg) {
        Robot robot = arm.robot;
        const double inertia = kg * 0.02 * 0.02 / 6;  // As a cube of 2 cm.
        robot.links[arm.tipLink].mass = {kg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
        return robot;
    };
    const struct {
        const char* name;
        ServoSupply supply;
    } supplies[] = {{"5 V", {kServo7Volts, 5}}, {"7.4 V", {kServo7Volts, 7.4}}, {"the 12 V kind at 12 V", {kServo12Volts, 12}}};
    for (const auto& [name, supply] : supplies) {
        const int shoulder = 1;
        ArmScene empty(angles, supply);
        empty.run(2);
        const std::vector<Mat4> poses = forwardKinematics(arm.robot, angles);
        const int joint = arm.jointMaps[shoulder].modelJoint;
        const double lever = tipPosition(arm, poses).x - poses[arm.robot.joints[joint].child].at(0, 3);
        const double stall = supply.kind.stallTorque * supply.volts / supply.kind.volts;
        const double most = (stall - std::fabs(empty.world.motorTorque(empty.hinge(shoulder)))) / (kGravity * lever);
        for (bool isTooMuch : {false, true}) {
            const Robot robot = loaded(most * (isTooMuch ? 1.07 : 0.93));
            ArmScene scene(angles, supply, false, robot);
            scene.run(4);
            const double sagged = std::fabs(scene.world.angle(scene.hinge(shoulder)) - angles[joint]) / kRadiansPerDegree;
            CHECK_MSG(isTooMuch ? sagged > 4 : sagged < 2, std::string(name) + ": it sagged by " + number(sagged) + " degrees");
        }
        std::printf("      with %s: %.0f g at %.3f m from the shoulder's hinge\n", name, most * 1000, lever);
    }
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
        ArmScene scene(modelAngles({-40, 0, -45, 0, 0, 45}));
        for (int i = 0; i < 8; ++i) {
            const double y = -0.2 + 0.045 * i;
            scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), {{0.33, y, 0.02 + 0.04 * (i % 2)}, {}}, physicsOf(kWood)));
        }
        scene.world.setGoal(scene.hinge(0), {40 * kRadiansPerDegree, 0});
        scene.world.setGoal(scene.hinge(1), {60 * kRadiansPerDegree, 0});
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
    test("arm: it follows the demo recording within 2 degrees, and touches nothing but where it rests");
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
        CHECK_MSG(largest[k] < 2, std::string(kStreamedJointNames[k]) + " was " + number(largest[k]) + " degrees off");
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
    testHits();
    testFollowing();
}
