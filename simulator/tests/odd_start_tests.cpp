#include "odd_start_tests.h"

#include <cmath>

#include "arm_scene.h"
#include "physics/nearest.h"

namespace {

using physics::Placed;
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
        if (scene.isOfArm(body) && body != scene.arm.base) lowest = std::min(lowest, scene.world.placed(i).farthest({0, 0, -1}).z);
    }
    return lowest;
}

double gapToArm(const ArmScene& scene, int body, bool withBase = true) {
    double least = 1;
    for (int i = 0; i < scene.world.pieceCount(); ++i) {
        if (scene.world.bodyOfPiece(i) != body) continue;
        for (int k = 0; k < scene.world.pieceCount(); ++k) {
            const int other = scene.world.bodyOfPiece(k);
            if (!scene.isOfArm(other) || (!withBase && other == scene.arm.base)) continue;
            least = std::min(least, nearest(scene.world.placed(i), scene.world.placed(k), {}).gap);
        }
    }
    return least;
}

double fastestOfArm(const World& world, const ArmScene& scene) {
    double fastest = 0;
    for (int i = 0; i < world.pieceCount(); ++i) {
        const int body = world.bodyOfPiece(i);
        if (!scene.isOfArm(body)) continue;
        for (Vec3 way : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0, 0, 1}, Vec3{0, 0, -1}}) {
            const Vec3 arm = world.placed(i).farthest(way) - world.pose(body).position;
            fastest = std::max(fastest, length(world.velocity(body) + cross(world.spin(body), arm)));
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
        const double fastest = fastestIn(scene, 1.5);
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
        const double fastest = fastestIn(scene, 1.5);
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

}

void testBeganInside() {
    testArmInBox();
    testArmInTable();
    testArmDrivenDown();
}
