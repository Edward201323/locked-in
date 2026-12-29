#include "odd_start_tests.h"

#include <cmath>

#include "arm_scene.h"
#include "physics/openable.h"
#include "physics/nearest.h"

namespace {

using physics::Placed;
using physics::Pose;
using physics::Quat;
using physics::ShapePtr;

const double kThrown = 0.5;

Quat randomTurn(Random& random) { return physics::turnAlong(random.direction() * random.between(0, M_PI)); }

std::vector<double> randomAngles(Random& random) {
    const Robot& robot = armFiles().arm.robot;
    std::vector<double> angles(robot.joints.size());
    for (size_t i = 0; i < angles.size(); ++i) {
        if (robot.joints[i].type == JointType::Revolute) angles[i] = random.between(0.9 * robot.joints[i].lower, 0.9 * robot.joints[i].upper);
    }
    return angles;
}

double lowestOf(const ArmScene& scene) {
    double lowest = 1;
    for (int i = 0; i < scene.world.pieceCount(); ++i) {
        const int body = scene.world.bodyOfPiece(i);
        if (scene.isOfArm(body) && body != scene.arm.base) lowest = std::min(lowest, FINITE(scene.world.placed(i).farthest({0, 0, -1}).z));
    }
    return lowest;
}

double gapToArm(const ArmScene& scene, int body, bool withBase = true) {
    double least = 1;
    FINITE(length(scene.world.pose(body).position));
    for (int i = 0; i < scene.world.pieceCount(); ++i) {
        if (scene.world.bodyOfPiece(i) != body) continue;
        for (int k = 0; k < scene.world.pieceCount(); ++k) {
            const int other = scene.world.bodyOfPiece(k);
            if (!scene.isOfArm(other) || (!withBase && other == scene.arm.base)) continue;
            least = std::min(least, FINITE(nearest(scene.world.placed(i), scene.world.placed(k), {}).gap));
        }
    }
    return least;
}

double orInfinite(double value) { return std::isfinite(value) ? value : INFINITY; }

double fastestOfArm(const World& world, const ArmScene& scene) {
    double fastest = 0;
    for (int i = 0; i < world.pieceCount(); ++i) {
        const int body = world.bodyOfPiece(i);
        if (!scene.isOfArm(body)) continue;
        for (Vec3 way : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0, 0, 1}, Vec3{0, 0, -1}}) {
            const Vec3 arm = world.placed(i).farthest(way) - world.pose(body).position;
            fastest = std::max(fastest, orInfinite(length(world.velocity(body) + cross(world.spin(body), arm))));
        }
    }
    return fastest;
}

double fastestIn(ArmScene& scene, double seconds) {
    double fastest = 0;
    for (long i = stepsIn(seconds); i > 0; --i) {
        scene.world.step();
        fastest = std::max(fastest, fastestOfArm(scene.world, scene));
    }
    return fastest;
}

bool isCalmAlone(const std::vector<double>& angles, Motion base, bool hasFloor) {
    ArmScene alone(angles, kArmMotors, false, armFiles().arm.robot, hasFloor, base);
    return fastestIn(alone, 1.5) < kThrown / 2;
}

struct Inside {
    int thrown = 0, stillInside = 0;
    double fastest = 0;
};

Inside armsInBoxes(int count, Motion base, Motion box) {
    Inside inside;
    Random random(4100);
    for (int done = 0; done < count;) {
        const std::vector<double> angles = randomAngles(random);
        ArmScene scene(angles, kArmMotors, false, armFiles().arm.robot, true, base);
        if (lowestOf(scene) < 0.002) continue;
        const Vec3 size{random.between(0.03, 0.1), random.between(0.03, 0.1), random.between(0.03, 0.1)};
        const int near = static_cast<int>(random.between(1, scene.world.pieceCount()));
        const Vec3 at = scene.world.placed(near).position + random.direction() * random.between(0, 0.04);
        const int body = scene.world.add(bodyOf(physics::box(size), {at, randomTurn(random)}, physicsOf(kPlastic), box));
        const Placed placed = scene.world.placed(scene.world.pieceCount() - 1);
        const bool standsOnIt = placed.farthest({0, 0, -1}).z < 0.001;
        if (standsOnIt || gapToArm(scene, body) > -0.003 || nearest(scene.world.placed(1), placed, {}).gap < 0) continue;
        if (!isCalmAlone(angles, base, true)) continue;
        ++done;
        scene.world.letPassUntilApart(scene.arm.base);
        const double fastest = FINITE(fastestIn(scene, 1.5));
        inside.thrown += !(fastest < kThrown), inside.fastest = std::max(inside.fastest, fastest);
        inside.stillInside += gapToArm(scene, body) < -0.002;
    }
    return inside;
}

void testArmInBox() {
    test("began inside: an arm that begins inside a loose box is not thrown, and nearly every box comes out of it");
    const int kScenes = 80;
    const Inside loose = armsInBoxes(kScenes, Motion::Still, Motion::Free);
    CHECK_MSG(loose.thrown <= 1, number(loose.thrown) + " of 80 were thrown, the fastest at " + number(loose.fastest) + " m/s");
    CHECK_MSG(loose.stillInside <= 8, number(loose.stillInside) + " of 80 are still inside");
    test("began inside: an arm that begins inside an anchored box stays calm");
    const Inside anchored = armsInBoxes(kScenes, Motion::Still, Motion::Still);
    CHECK_MSG(anchored.thrown == 0, number(anchored.thrown) + " of 80 were thrown, the fastest at " + number(anchored.fastest) + " m/s");
    test("began inside: a loose arm that begins inside a loose box is not thrown");
    const Inside both = armsInBoxes(kScenes, Motion::Free, Motion::Free);
    CHECK_MSG(both.thrown <= 6, number(both.thrown) + " of 80 went faster than 0.5 m/s, the fastest at " + number(both.fastest) + " m/s");
}

bool holdsBlock(double side, const PartMaterial& material, double metresInJaw, double metresInFinger) {
    const Arm& model = armFiles().arm;
    const int jaw = model.jointMaps[kGripper].modelJoint;
    const std::vector<double> low = modelJointsFor(model, poseFromDegrees({0, 0, 20, 70, 0, 0.35}));
    const std::vector<double> high = modelJointsFor(model, poseFromDegrees({0, -15, 20, 85, 0, 0.35}));
    const Pose gripper = armFiles().onFloor * physics::poseOf(forwardKinematics(model.robot, low)[model.gripperLink]);
    const Vec3 kInnerSideOfFinger{-0.0085, 0, -0.092};
    const Vec3 at = (gripper * Pose{kInnerSideOfFinger + Vec3{side / 2 - metresInFinger, 0, 0}, {}}).position, across = mat3Of(gripper.turn).x;
    const Pose placed{at, physics::turnAlong({0, 0, std::atan2(across.y, across.x)})};
    const auto addBlock = [&](ArmScene& scene) { return scene.world.add(bodyOf(physics::box({side, side, side}), placed, physicsOf(material))); };
    std::vector<double> angles = low;
    const auto deepInJaw = [&](double angle) {
        angles[jaw] = angle;
        ArmScene scene(angles);
        addBlock(scene);
        const Placed block = scene.world.placed(scene.world.pieceCount() - 1);
        double least = 1;
        for (int i = 0; i < scene.world.pieceCount() - 1; ++i) {
            if (scene.world.bodyOfPiece(i) == scene.arm.bodyOfLink[model.robot.joints[jaw].child]) least = std::min(least, nearest(scene.world.placed(i), block, {}).gap);
        }
        return -least;
    };
    double shut = model.robot.joints[jaw].lower, open = 1.4;
    for (int i = 0; i < 30; ++i) (deepInJaw((shut + open) / 2) > metresInJaw ? shut : open) = (shut + open) / 2;
    angles[jaw] = open;
    ArmScene scene(angles);
    const double top = at.z - side / 2;
    scene.world.add(bodyOf(physics::box({0.01, 0.01, top}), {{at.x, at.y, top / 2}, placed.turn}, physicsOf(kWood), Motion::Still));
    const int block = addBlock(scene);
    scene.world.letPassUntilApart(scene.arm.base);
    for (long i = 0; i < stepsIn(4); ++i) {
        const double seconds = i * kStep, up = std::clamp(seconds - 1.5, 0.0, 1.0), closed = std::min(seconds * 1.5, 1.0);
        for (int joint = 0; joint < static_cast<int>(angles.size()); ++joint) {
            const double from = joint == jaw ? open : low[joint], to = joint == jaw ? model.robot.joints[jaw].lower : high[joint];
            if (scene.arm.hingeOfJoint[joint] >= 0) scene.world.setGoal(scene.arm.hingeOfJoint[joint], {from + (to - from) * (joint == jaw ? closed : up), 0});
        }
        scene.world.step();
    }
    return scene.world.pose(block).position.z > at.z + 0.01;
}

void testArmInTable() {
    test("began inside: an arm that begins deep in the table it stands on comes out of it slower than 0.5 m/s");
    const std::pair<bool, std::vector<double>> poses[] = {{true, {1.3791, 1.0743, 0.4786, 1.4354, -1.9215, 0, 0.1105}},
                                                          {true, {1.6206, 0.3839, 0.7289, 1.4276, 2.5059, 0, 0.2870}},
                                                          {false, {1.1809, 0.5647, 1.4632, -1.4130, 0.2122, 0, 0.4963}},
                                                          {false, {-1.5277, 1.1988, -0.2003, -0.8434, -0.0016, 0, 0.4971}},
                                                          {false, {0.4280, 1.2662, -0.5138, -0.4410, -0.3330, 0, 1.5404}}};
    for (const auto& [isInItselfToo, pose] : poses) {
        ArmScene scene(pose, kArmMotors, false, armFiles().arm.robot, false);
        const int table = scene.world.add(bodyOf(physics::table({1.2, 1.2, 0.03}, 0.03), {{0, 0, -0.015}, {}}, physicsOf(kTableTop), Motion::Still));
        const double deep = gapToArm(scene, table, false) * -1000;
        scene.world.letPassUntilApart(scene.arm.base);
        const double fastest = FINITE(fastestIn(scene, 1.5));
        const std::string name = "one that is " + number(deep) + " mm deep in it";
        CHECK_MSG(deep > 5, name);
        CHECK_MSG(fastest < kThrown, name + " went at " + number(fastest) + " m/s");
        const double after = gapToArm(scene, table, false) * -1000;
        CHECK_MSG(isInItselfToo || after < 1, name + " is still " + number(after) + " mm deep");
    }
}

void testArmDrivenDown() {
    test("began inside: an arm that begins a little inside the table does not go through it when its motors press it down");
    Random random(4300);
    int deep = 0;
    double deepest = 0;
    for (int done = 0; done < 60;) {
        const std::vector<double> angles = randomAngles(random);
        ArmScene scene(angles);
        const double lowest = lowestOf(scene);
        if (lowest > -0.0002 || lowest < -0.004 || !isCalmAlone(angles, Motion::Still, false)) continue;
        const std::vector<double> goals = randomAngles(random);
        if (lowestOf(ArmScene(goals)) > -0.03) continue;
        ++done;
        scene.world.letPassUntilApart(scene.arm.base);
        std::vector<double> starts;
        for (int hinge = 0; hinge < scene.world.hingeCount(); ++hinge) starts.push_back(scene.world.angle(hinge));
        const long steps = stepsIn(2);
        for (long i = 0; i < steps; ++i) {
            for (size_t joint = 0; joint < goals.size(); ++joint) {
                const int hinge = scene.arm.hingeOfJoint[joint];
                if (hinge >= 0) scene.world.setGoal(hinge, {starts[hinge] + (goals[joint] - starts[hinge]) * std::min(1.0, 2.0 * i / steps), 0});
            }
            scene.world.step();
        }
        const double after = lowestOf(scene) * -1000;
        deep += after > 2, deepest = std::max(deepest, after);
    }
    CHECK_MSG(deep == 0, number(deep) + " of 60 are more than 2 mm deep, the deepest " + number(deepest) + " mm");
}

int throughLid(int count, double speed) {
    Random random(4400);
    int through = 0;
    for (int done = 0; done < count;) {
        const Vec3 size{random.between(0.08, 0.2), random.between(0.08, 0.2), random.between(0.05, 0.15)};
        const double wall = random.between(0.003, 0.01);
        const physics::OpenableForm form = physics::formOf(physics::OpenableKind::BoxWithLid, size, wall);
        const physics::Openable plan = physics::openable(form, physicsOf(kWood));
        World world(physics::Settings{{0, 0, -kGravity}, false});
        BodyPlan frame = plan.frame;
        frame.motion = Motion::Still;
        frame.pose = {{0, 0, size.z / 2}, {}};
        physics::HingePlan hinge = plan.hinge;
        hinge.bodyA = world.add(frame), hinge.bodyB = world.add(plan.moving);
        hinge.angle = random.between(0.3, 1) * form.highest, hinge.speed = -speed / size.x;
        world.addHinge(hinge);
        const double across = random.between(0.008, 0.03), longer = across * random.between(0.5, 2);
        const ShapePtr shapes[] = {physics::ball({across, across, across}), physics::box({across, longer, across}),
                                   physics::cylinder({across, across, longer})};
        const ShapePtr shape = shapes[static_cast<int>(random.between(0, 3))];
        const double far = random.between(0.15, 0.95) * size.x, up = random.between(-0.3, 1) * hinge.angle;
        const Vec3 at{size.x / 2 - far * std::cos(up), random.between(-0.45, 0.45) * size.y, size.z - wall + far * std::sin(up)};
        const int thing = world.add(bodyOf(shape, {at, randomTurn(random)}, physicsOf(kWood)));
        const auto inLid = [&] { return (opposite(world.pose(hinge.bodyB)) * world.pose(thing)).position - form.front.at.position; };
        double least = 1;
        for (int i = 0; i + 1 < world.pieceCount(); ++i) {
            least = std::min(least, nearest(world.placed(i), world.placed(world.pieceCount() - 1), {}).gap);
        }
        Vec3 before = inLid();
        if (least < 0.001 || before.z > 0) continue;
        ++done;
        bool isThrough = false;
        for (long i = stepsIn(0.4); i > 0; --i) {
            world.step();
            const Vec3 now = inLid();
            FINITE(length(now));
            if (before.z < 0 && now.z >= 0) {
                const Vec3 there = before + (now - before) * (before.z / (before.z - now.z));
                isThrough |= std::fabs(there.x) < size.x / 2 - 0.001 && std::fabs(there.y) < size.y / 2 - 0.001;
            }
            before = now;
        }
        through += isThrough;
    }
    return through;
}

}

int timeArmsThatBeginInside() {
    const double kFast = 17;
    std::printf("\nPhysics begins with an arm inside a box, and with 60 things beside it.\n");
    std::printf("%26s %10s %10s\n", "", "middle", "slowest");
    std::vector<double> times;
    Random random(4500);
    while (times.size() < 24) {
        const std::vector<double> angles = randomAngles(random);
        ArmScene scene(angles);
        if (lowestOf(scene) < 0.002) continue;
        for (int i = 0; i < 60; ++i) {
            const Vec3 at{-0.45 + 0.022 * (i % 4), -0.05 + 0.022 * (i / 4 % 4), 0.01 + 0.021 * (i / 16)};
            scene.world.add(bodyOf(physics::box({0.02, 0.02, 0.02}), {at, {}}, physicsOf(kWood)));
        }
        const int near = static_cast<int>(random.between(1, 8));
        const Vec3 at = scene.world.pose(scene.arm.bodyOfLink[near]).position + random.direction() * random.between(0, 0.03);
        const int box = scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), {at, randomTurn(random)}, physicsOf(kPlastic)));
        if (at.z < 0.04 || gapToArm(scene, box) > -0.003) continue;
        double least = 1e300;
        for (int time = 0; time < 5; ++time) {
            World world = scene.world;
            const auto start = std::chrono::steady_clock::now();
            world.letPassUntilApart(scene.arm.base);
            least = std::min(least, secondsSince(start) * 1000);
        }
        times.push_back(least);
    }
    std::sort(times.begin(), times.end());
    std::printf("%26s %10.3f %10.3f\n", "until the first step", times[times.size() / 2], times.back());
    return times.back() < kFast ? 0 : 1;
}

void testGripOnWhatBeganInside() {
    test("held from inside: the gripper holds and raises a block that begins up to 8 mm inside its jaw, and also inside both of its fingers");
    for (const double side : {0.02, 0.03}) {
        for (const PartMaterial& material : {kWood, kRubber}) {
            for (const double millimetres : {0.0, 1.0, 2.0, 2.5, 4.0, 8.0}) {
                for (const bool isInBoth : {false, true}) {
                    const double deep = millimetres / 1000;
                    CHECK_MSG(holdsBlock(side, material, deep, isInBoth ? deep : -0.001),
                              number(side) + " m of " + material.name + ", " + number(millimetres) + " mm inside " + (isInBoth ? "both" : "the jaw"));
                }
            }
        }
    }
}

void testLidOnThings() {
    test("lid on things: next to nothing goes through a lid that swings shut on it, with its edge at 5, 10 and 20 m/s");
    for (double speed : {5.0, 10.0, 20.0}) {
        const int through = throughLid(500, speed);
        CHECK_MSG(through <= 1, number(through) + " of 500 went through it at " + number(speed) + " m/s");
    }
}

void testBeganInside() {
    testArmInBox();
    testArmInTable();
    testArmDrivenDown();
}
