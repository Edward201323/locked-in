// The scenes that mujoco_scenes.py also sets up, in the simulator's own physics. Prints one line "name value" for each number.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>

#include "app/arm_model.h"
#include "arm_body.h"
#include "kinematics.h"
#include "materials.h"
#include "physics/world.h"

namespace {

using namespace physics;
const double kGravity = 9.81;

void say(const std::string& name, double value) { std::printf("%s %.9g\n", name.c_str(), value), std::fflush(stdout); }

physics::Material stuff(double friction, double restitution = 0, double rolling = 0) { return {620, friction, restitution, rolling}; }
Quat aboutY(double degrees) { return turnAlong({0, degrees * kRadiansPerDegree, 0}); }

World emptyWorld() { return World(Settings{{0, 0, -kGravity}, false}); }
void run(World& world, double seconds) {
    for (long i = std::lround(seconds * World::kStepsPerSecond); i > 0; --i) world.step();
}
double lean(const World& world, int body) { return std::acos(std::clamp(mat3Of(world.pose(body).turn).z.z, -1.0, 1.0)) / kRadiansPerDegree; }

// The value between which and its neighbour the answer changes from no to yes.
double turningPoint(double no, double yes, const std::function<bool(double)>& does) {
    for (int i = 0; i < 16; ++i) {
        const double middle = (no + yes) / 2;
        (does(middle) ? yes : no) = middle;
    }
    return (no + yes) / 2;
}

struct Slope {
    World world = emptyWorld();
    int body;
    Vec3 up;
    double startLean;
    Slope(ShapePtr shape, double degrees, double friction) {
        const Quat turn = aboutY(degrees);
        up = mat3Of(turn).z;
        world.add(bodyOf(box({6, 6, 0.1}), {up * -0.05, turn}, stuff(friction), Motion::Still));
        body = world.add(bodyOf(shape, {up * shape->half.z, turn}, stuff(friction)));
        startLean = lean(world, body);
    }
};

void slopes() {
    for (double friction : {0.2, 0.4, 0.7}) {
        say("slide_" + std::to_string(friction).substr(0, 3), turningPoint(0, 60, [&](double degrees) {
                Slope slope(box({0.05, 0.05, 0.04}), degrees, friction);
                run(slope.world, 2);
                return length(slope.world.velocity(slope.body)) > 0.01;
            }));
    }
    Slope steep(box({0.05, 0.05, 0.04}), 30, 0.4);
    run(steep.world, 1);
    say("slide_speed_30deg", length(steep.world.velocity(steep.body)));
    for (const auto& [name, shape] : {std::pair("box", box({0.05, 0.05, 0.15})), std::pair("cylinder", cylinder({0.05, 0.05, 0.15}))}) {
        say(std::string("tip_slope_") + name, turningPoint(5, 40, [&, shape = shape](double degrees) {
                Slope slope(shape, degrees, 0.9);
                run(slope.world, 4);
                return lean(slope.world, slope.body) - slope.startLean > 10;
            }));
    }
}

void pushes() {
    for (const auto& [name, shape] : {std::pair("box", box({0.05, 0.05, 0.15})), std::pair("cylinder", cylinder({0.05, 0.05, 0.15}))}) {
        for (double friction : {0.25, 0.4}) {
            // A small smooth ball pushes it slowly. Low down it slides, high up it tips.
            say(std::string("push_height_mm_") + name + "_" + std::to_string(friction).substr(0, 4), 1000 * turningPoint(0.02, 0.145, [&, shape = shape](double height) {
                    World world = emptyWorld();
                    world.add(bodyOf(floorBelow(), {}, stuff(friction), Motion::Still));
                    const int body = world.add(bodyOf(shape, {{0, 0, 0.075}, {}}, stuff(friction)));
                    BodyPlan pusher = bodyOf(ball({0.01, 0.01, 0.01}), {}, stuff(0), Motion::OnPath);
                    pusher.path = [=](double seconds) { return physics::Pose{{-0.0301 + 0.02 * seconds, 0, height}, {}}; };
                    world.add(pusher);
                    run(world, 2);
                    return lean(world, body) > 10;
                }));
        }
        // Let go while it leans on its lower edge: it falls back or over.
        say(std::string("lean_") + name, turningPoint(5, 40, [&, shape = shape](double degrees) {
                World world = emptyWorld();
                world.add(bodyOf(floorBelow(), {}, stuff(0.9), Motion::Still));
                const Quat turn = aboutY(degrees);
                const Vec3 edge = mat3Of(turn) * Vec3{0.025, 0, -0.075};
                const int body = world.add(bodyOf(shape, {{0, 0, -edge.z}, turn}, stuff(0.9)));
                run(world, 3);
                return lean(world, body) > 45;
            }));
    }
}

void balls() {
    const double radius = 0.02;
    {
        World world = emptyWorld();
        world.add(bodyOf(floorBelow(), {}, stuff(0.4), Motion::Still));
        BodyPlan plan = bodyOf(ball({0.04, 0.04, 0.04}), {{0, 0, radius}, {}}, stuff(0.4, 0, 0.01));
        plan.velocity = {0.2, 0, 0};
        plan.spin = {0, 0.2 / radius, 0};
        const int body = world.add(plan);
        run(world, 5);
        say("roll_way_mm", 1000 * world.pose(body).position.x);
    }
    {
        World world = emptyWorld();
        world.add(bodyOf(floorBelow(), {}, stuff(0.4), Motion::Still));
        BodyPlan plan = bodyOf(ball({0.04, 0.04, 0.04}), {{0, 0, radius}, {}}, stuff(0.4));
        plan.velocity = {1, 0, 0};
        const int body = world.add(plan);
        run(world, 0.05);
        say("thrown_ball_speed_50ms", world.velocity(body).x);
        run(world, 0.95);
        say("thrown_ball_speed_end", world.velocity(body).x);
    }
    {
        Slope slope(ball({0.04, 0.04, 0.04}), 10, 0.4);
        run(slope.world, 1);
        say("ball_down_10deg_speed", length(slope.world.velocity(slope.body)));
    }
    for (double restitution : {0.3, 0.5, 0.75}) {
        World world = emptyWorld();
        world.add(bodyOf(floorBelow(), {}, stuff(0.4), Motion::Still));
        const int body = world.add(bodyOf(ball({0.04, 0.04, 0.04}), {{0, 0, radius + 0.3}, {}}, stuff(0.4, restitution)));
        double top = 0, before = 0.3;
        int bounces = 0;
        bool isRising = false;
        while (bounces < 3 && world.seconds() < 5) {
            world.step();
            const double now = world.pose(body).position.z - radius;
            if (now > before) {
                isRising = true;
                top = std::max(top, now);
            }
            if (isRising && now < before) {
                say("bounce_" + std::to_string(restitution).substr(0, 4) + "_" + std::to_string(++bounces), top * 1000);
                isRising = false;
                top = 0;
            }
            before = now;
        }
    }
}

void stack() {
    World world = emptyWorld();
    world.add(bodyOf(floorBelow(), {}, stuff(0.4), Motion::Still));
    for (int i = 0; i < 5; ++i) world.add(bodyOf(box({0.04, 0.04, 0.04}), {{0, 0, (i + 0.5) * 0.04}, {}}, stuff(0.4)));
    run(world, 60);
    double moved = 0, force = 0;
    for (int i = 0; i < 5; ++i) moved = std::max(moved, length(world.pose(i + 1).position - Vec3{0, 0, (i + 0.5) * 0.04}));
    for (const Touch& touch : world.touches()) {
        if (touch.bodyA == 0 || touch.bodyB == 0) force += touch.forceNewtons;
    }
    say("stack_moved_mm", moved * 1000);
    say("stack_floor_N", force);
    // The top one hangs over: it stays while its middle is above the one below.
    say("stack_overhang_mm", 1000 * turningPoint(0, 0.04, [&](double shift) {
            World askew = emptyWorld();
            askew.add(bodyOf(floorBelow(), {}, stuff(0.4), Motion::Still));
            int body = 0;
            for (int i = 0; i < 5; ++i) body = askew.add(bodyOf(box({0.04, 0.04, 0.04}), {{i == 4 ? shift : 0, 0, (i + 0.5) * 0.04}, {}}, stuff(0.4)));
            run(askew, 3);
            return lean(askew, body) > 5;
        }));
}

struct Files {
    Arm arm;
    ArmPieces pieces;
    double lowest = 1;
};
const Files& files() {
    static const Files read = [] {
        Files f;
        std::string error;
        if (!loadArm(TEST_URDF, TEST_JOINT_MAP, f.arm, error)) {
            std::printf("%s\n", error.c_str());
            std::exit(1);
        }
        std::map<std::string, Mesh> meshes;
        for (const Link& link : f.arm.robot.links) {
            for (const Visual& visual : link.visuals) {
                std::ifstream file(visual.meshPath, std::ios::binary);
                const std::string data{std::istreambuf_iterator<char>(file), {}};
                if (!meshes.count(visual.meshPath) && !parseStl(data, meshes[visual.meshPath], error)) std::exit(1);
            }
        }
        f.pieces = armPiecesOf(f.arm.robot, meshes, modelJointsFor(f.arm, kFoldedPose));
        for (const Piece& piece : f.pieces.ofLink[f.arm.robot.root]) f.lowest = std::min(f.lowest, piece.pose.position.z + piece.shape->farthest({0, 0, -1}).z);
        return f;
    }();
    return read;
}
const char* const kNames[] = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
std::vector<double> anglesOf(const std::vector<double>& degrees) {
    std::vector<double> angles(files().arm.robot.joints.size());
    for (int k = 0; k < 6; ++k) angles[files().arm.robot.findJoint(kNames[k])] = degrees[k] * kRadiansPerDegree;
    return angles;
}

void armTorques() {
    const std::vector<std::vector<double>> poses = {
        {0, 90, -90, 0, 0, 0}, {40, 60, -30, 20, 0, 30}, {-70, 20, 30, 40, 90, 0}, {0, -40, 60, -50, 45, 60}, {110, 75, -75, 60, -120, 10}};
    for (size_t p = 0; p < poses.size(); ++p) {
        World world = emptyWorld();
        const ArmInWorld arm = addArm(world, files().arm.robot, files().pieces, {}, anglesOf(poses[p]));
        run(world, 3);
        for (const char* name : kNames) {
            const int hinge = arm.hingeOfJoint[files().arm.robot.findJoint(name)];
            say("arm_angle_" + std::to_string(p) + "_" + name, world.angle(hinge));
            say("arm_torque_" + std::to_string(p) + "_" + name, world.motorTorque(hinge));
        }
    }
}

// The physics cannot hold a loose arm by its hinges yet. Here the arm is one stiff thing in each pose, that stands on the floor.
bool stiffArmTips(double pan, double lift, double grams) {
    const Files& f = files();
    const std::vector<Mat4> where = forwardKinematics(f.arm.robot, anglesOf({pan, lift, -75, -5, 0, 0}));
    BodyPlan plan;
    Mass mass;
    for (size_t link = 0; link < where.size(); ++link) {
        const physics::Pose pose = poseOf(where[link]);
        for (const Piece& piece : f.pieces.ofLink[link]) plan.pieces.push_back({piece.shape, pose * piece.pose, piece.material});
        if (f.arm.robot.links[link].mass.kg > 0) mass = together(mass, movedBy(f.arm.robot.links[link].mass, pose));
    }
    if (grams > 0) {
        const double kg = grams / 1000, inertia = kg * 0.02 * 0.02 / 6;
        mass = together(mass, movedBy({kg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}}, poseOf(where[f.arm.tipLink])));
    }
    plan.mass = mass;
    plan.pose.position.z = -f.lowest;
    World world = emptyWorld();
    world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
    const int body = world.add(plan);
    run(world, 6);
    return lean(world, body) > 2;
}

void stiffArm() {
    for (int pan : {0, 90, -35}) {
        for (int grams : {0, 20, 50, 150}) {
            const std::string end = "_" + std::to_string(pan) + "_" + std::to_string(grams);
            say("stiff_arm_forward" + end, turningPoint(-22, 15, [&](double lift) { return stiffArmTips(pan, lift, grams); }));
            say("stiff_arm_back" + end, turningPoint(-22, -65, [&](double lift) { return stiffArmTips(pan, lift, grams); }));
        }
    }
}

}

int main(int argc, char** argv) {
    const std::pair<const char*, void (*)()> parts[] = {{"slopes", slopes}, {"pushes", pushes}, {"balls", balls}, {"stack", stack}, {"torques", armTorques}, {"stiff", stiffArm}};
    for (const auto& [name, part] : parts) {
        if (argc < 2 || std::string(argv[1]) == name) part();
    }
}
