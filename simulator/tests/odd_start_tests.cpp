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

const double kThrownMetresPerSecond = 0.5;

Quat randomTurn(Random& random) { return physics::turnAlong(random.direction() * random.between(0, M_PI)); }

std::vector<double> randomAngles(Random& random) {
    const std::vector<Joint>& joints = armFiles().arm.robot.joints;
    std::vector<double> angles(joints.size());
    for (size_t i = 0; i < angles.size(); ++i) {
        if (joints[i].type != JointType::Revolute) continue;
        angles[i] = random.between(0.9 * joints[i].lower, 0.9 * joints[i].upper);
    }
    return angles;
}

double lowestPointOfMovingLinks(const ArmScene& scene) {
    double lowestZ = 1;
    for (int i = 0; i < scene.world.pieceCount(); ++i) {
        const int body = scene.world.bodyOfPiece(i);
        if (!scene.isOfArm(body) || body == scene.arm.base) continue;
        lowestZ = std::min(lowestZ, FINITE(scene.world.placed(i).farthest({0, 0, -1}).z));
    }
    return lowestZ;
}

double gapToArm(const ArmScene& scene, int body, bool withBase = true) {
    const World& world = scene.world;
    double smallestGap = 1;
    FINITE(length(world.pose(body).position));
    for (int i = 0; i < world.pieceCount(); ++i) {
        if (world.bodyOfPiece(i) != body) continue;
        for (int j = 0; j < world.pieceCount(); ++j) {
            const int other = world.bodyOfPiece(j);
            if (!scene.isOfArm(other) || (!withBase && other == scene.arm.base)) continue;
            smallestGap = std::min(smallestGap, FINITE(nearest(world.placed(i), world.placed(j), {}).gap));
        }
    }
    return smallestGap;
}

double infiniteUnlessFinite(double value) { return std::isfinite(value) ? value : INFINITY; }

double topSpeedOfArm(const ArmScene& scene) {
    const Vec3 kDirections[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    const World& world = scene.world;
    double fastest = 0;
    for (int i = 0; i < world.pieceCount(); ++i) {
        const int body = world.bodyOfPiece(i);
        if (!scene.isOfArm(body)) continue;
        for (Vec3 direction : kDirections) {
            const Vec3 lever = world.placed(i).farthest(direction) - world.pose(body).position;
            const Vec3 velocity = world.velocity(body) + cross(world.spin(body), lever);
            fastest = std::max(fastest, infiniteUnlessFinite(length(velocity)));
        }
    }
    return fastest;
}

double topSpeedDuring(ArmScene& scene, double seconds) {
    double fastest = 0;
    for (long i = stepsIn(seconds); i > 0; --i) {
        scene.world.step();
        fastest = std::max(fastest, topSpeedOfArm(scene));
    }
    return fastest;
}

bool isCalmAlone(const std::vector<double>& angles, Motion base, bool hasFloor) {
    ArmScene alone(angles, kArmMotors, false, armFiles().arm.robot, hasFloor, base);
    return topSpeedDuring(alone, 1.5) < kThrownMetresPerSecond / 2;
}

struct InsideCounts {
    int thrown = 0, stillInside = 0;
    double fastest = 0;
};

InsideCounts armsInBoxes(int count, Motion motionOfBase, Motion motionOfBox) {
    const int kFootPiece = 1;
    InsideCounts result;
    Random random(4100);
    for (int done = 0; done < count;) {
        const std::vector<double> angles = randomAngles(random);
        ArmScene scene(angles, kArmMotors, false, armFiles().arm.robot, true, motionOfBase);
        World& world = scene.world;
        if (lowestPointOfMovingLinks(scene) < 0.002) continue;
        const Vec3 size{random.between(0.03, 0.1), random.between(0.03, 0.1), random.between(0.03, 0.1)};
        const int nearPiece = static_cast<int>(random.between(1, world.pieceCount()));
        const Vec3 at = world.placed(nearPiece).position + random.direction() * random.between(0, 0.04);
        const Pose place{at, randomTurn(random)};
        const int box = world.add(bodyOf(physics::box(size), place, physicsOf(kPlastic), motionOfBox));
        const Placed placedBox = world.placed(world.pieceCount() - 1);
        const bool isInFloor = placedBox.farthest({0, 0, -1}).z < 0.001;
        if (isInFloor || gapToArm(scene, box) > -0.003) continue;
        if (nearest(world.placed(kFootPiece), placedBox, {}).gap < 0) continue;
        if (!isCalmAlone(angles, motionOfBase, true)) continue;
        ++done;
        world.letPassUntilApart(scene.arm.base);
        const double fastest = FINITE(topSpeedDuring(scene, 1.5));
        result.thrown += !(fastest < kThrownMetresPerSecond);
        result.fastest = std::max(result.fastest, fastest);
        result.stillInside += gapToArm(scene, box) < -0.002;
    }
    return result;
}

void testArmInBox() {
    test("began inside: an arm that begins inside a loose box is not thrown, and nearly every box comes out of it");
    const int kScenes = 80;
    const InsideCounts loose = armsInBoxes(kScenes, Motion::Still, Motion::Free);
    CHECK_MSG(loose.thrown <= 1,
              number(loose.thrown) + " of 80 were thrown, the fastest at " + number(loose.fastest) + " m/s");
    CHECK_MSG(loose.stillInside <= 8, number(loose.stillInside) + " of 80 are still inside");
    test("began inside: an arm that begins inside an anchored box stays calm");
    const InsideCounts anchored = armsInBoxes(kScenes, Motion::Still, Motion::Still);
    CHECK_MSG(anchored.thrown == 0,
              number(anchored.thrown) + " of 80 were thrown, the fastest at " + number(anchored.fastest) + " m/s");
    test("began inside: a loose arm that begins inside a loose box is not thrown");
    const InsideCounts both = armsInBoxes(kScenes, Motion::Free, Motion::Free);
    CHECK_MSG(both.thrown <= 6, number(both.thrown) + " of 80 went faster than 0.5 m/s, the fastest at " +
                                    number(both.fastest) + " m/s");
}

struct Block {
    double side;
    Pose pose;
    PartMaterial material;

    int addTo(World& world) const {
        return world.add(bodyOf(physics::box({side, side, side}), pose, physicsOf(material)));
    }
};

Block blockBetweenFingers(const std::vector<double>& joints, double side, const PartMaterial& material,
                          double metresInFinger) {
    const Arm& model = armFiles().arm;
    const Mat4 gripperFromBase = forwardKinematics(model.robot, joints)[model.gripperLink];
    const Pose gripper = armFiles().onFloor * physics::poseOf(gripperFromBase);
    const Vec3 kInnerSideOfFinger{-0.0085, 0, -0.092};
    const Vec3 middleInGripper = kInnerSideOfFinger + Vec3{side / 2 - metresInFinger, 0, 0};
    const Vec3 closingDirection = mat3Of(gripper.turn).x;
    const Quat turn = physics::turnAlong({0, 0, std::atan2(closingDirection.y, closingDirection.x)});
    return {side, {(gripper * Pose{middleInGripper, {}}).position, turn}, material};
}

double depthInJaw(const Block& block, const std::vector<double>& joints) {
    const Arm& model = armFiles().arm;
    ArmScene scene(joints);
    block.addTo(scene.world);
    const int jawBody = scene.arm.bodyOfLink[model.robot.joints[model.jointMaps[kGripper].modelJoint].child];
    const int blockPiece = scene.world.pieceCount() - 1;
    const Placed placedBlock = scene.world.placed(blockPiece);
    double smallestGap = 1;
    for (int i = 0; i < blockPiece; ++i) {
        if (scene.world.bodyOfPiece(i) != jawBody) continue;
        smallestGap = std::min(smallestGap, nearest(scene.world.placed(i), placedBlock, {}).gap);
    }
    return -smallestGap;
}

double jawAngleAtDepth(const Block& block, std::vector<double> joints, double metresInJaw) {
    const Arm& model = armFiles().arm;
    const int jawJoint = model.jointMaps[kGripper].modelJoint;
    double tooFarShut = model.robot.joints[jawJoint].lower, openEnough = 1.4;
    for (int i = 0; i < 30; ++i) {
        const double middle = (tooFarShut + openEnough) / 2;
        joints[jawJoint] = middle;
        if (depthInJaw(block, joints) > metresInJaw) {
            tooFarShut = middle;
        } else {
            openEnough = middle;
        }
    }
    return openEnough;
}

void addPostUnder(const Block& block, World& world) {
    const Vec3 middle = block.pose.position;
    const double height = middle.z - block.side / 2;
    const Pose place{{middle.x, middle.y, height / 2}, block.pose.turn};
    world.add(bodyOf(physics::box({0.01, 0.01, height}), place, physicsOf(kWood), Motion::Still));
}

bool holdsBlock(double side, const PartMaterial& material, double metresInJaw, double metresInFinger) {
    const Arm& model = armFiles().arm;
    const int jawJoint = model.jointMaps[kGripper].modelJoint;
    std::vector<double> start = modelJointsFor(model, poseFromDegrees({0, 0, 20, 70, 0, 0.35}));
    std::vector<double> end = modelJointsFor(model, poseFromDegrees({0, -15, 20, 85, 0, 0.35}));
    const Block block = blockBetweenFingers(start, side, material, metresInFinger);
    start[jawJoint] = jawAngleAtDepth(block, start, metresInJaw);
    end[jawJoint] = model.robot.joints[jawJoint].lower;

    ArmScene scene(start);
    addPostUnder(block, scene.world);
    const int blockBody = block.addTo(scene.world);
    scene.world.letPassUntilApart(scene.arm.base);
    for (long i = 0; i < stepsIn(4); ++i) {
        const double seconds = i * kStep;
        const double raisedShare = std::clamp(seconds - 1.5, 0.0, 1.0), shutShare = std::min(seconds * 1.5, 1.0);
        for (int joint = 0; joint < static_cast<int>(start.size()); ++joint) {
            const int hinge = scene.arm.hingeOfJoint[joint];
            const double share = joint == jawJoint ? shutShare : raisedShare;
            if (hinge >= 0) scene.world.setGoal(hinge, {start[joint] + (end[joint] - start[joint]) * share, 0});
        }
        scene.world.step();
    }
    return scene.world.pose(blockBody).position.z > block.pose.position.z + 0.01;
}

void testArmInTable() {
    test("began inside: an arm that begins deep in the table it stands on comes out of it slower than 0.5 m/s");
    const struct {
        bool isInItselfToo;
        std::vector<double> angles;
    } starts[] = {{true, {1.3791, 1.0743, 0.4786, 1.4354, -1.9215, 0, 0.1105}},
                  {true, {1.6206, 0.3839, 0.7289, 1.4276, 2.5059, 0, 0.2870}},
                  {false, {1.1809, 0.5647, 1.4632, -1.4130, 0.2122, 0, 0.4963}},
                  {false, {-1.5277, 1.1988, -0.2003, -0.8434, -0.0016, 0, 0.4971}},
                  {false, {0.4280, 1.2662, -0.5138, -0.4410, -0.3330, 0, 1.5404}}};
    const physics::ShapePtr tableShape = physics::table({1.2, 1.2, 0.03}, 0.03);
    for (const auto& [isInItselfToo, angles] : starts) {
        ArmScene scene(angles, kArmMotors, false, armFiles().arm.robot, false);
        const int table =
            scene.world.add(bodyOf(tableShape, {{0, 0, -0.015}, {}}, physicsOf(kTableTop), Motion::Still));
        const double depthAtStart = gapToArm(scene, table, false) * -1000;
        scene.world.letPassUntilApart(scene.arm.base);
        const double fastest = FINITE(topSpeedDuring(scene, 1.5));
        const std::string name = "one that is " + number(depthAtStart) + " mm deep in it";
        CHECK_MSG(depthAtStart > 5, name);
        CHECK_MSG(fastest < kThrownMetresPerSecond, name + " went at " + number(fastest) + " m/s");
        const double depthAtEnd = gapToArm(scene, table, false) * -1000;
        CHECK_MSG(isInItselfToo || depthAtEnd < 1, name + " is still " + number(depthAtEnd) + " mm deep");
    }
}

void driveTo(ArmScene& scene, const std::vector<double>& goals, double seconds) {
    std::vector<double> startAngles;
    for (int hinge = 0; hinge < scene.world.hingeCount(); ++hinge) startAngles.push_back(scene.world.angle(hinge));
    const long steps = stepsIn(seconds);
    for (long i = 0; i < steps; ++i) {
        const double share = std::min(1.0, 2.0 * i / steps);
        for (size_t joint = 0; joint < goals.size(); ++joint) {
            const int hinge = scene.arm.hingeOfJoint[joint];
            if (hinge < 0) continue;
            const double start = startAngles[hinge];
            scene.world.setGoal(hinge, {start + (goals[joint] - start) * share, 0});
        }
        scene.world.step();
    }
}

void testArmDrivenDown() {
    test("began inside: an arm that begins a little inside the table does not go through it when its motors press it down");
    Random random(4300);
    int countTooDeep = 0;
    double deepest = 0;
    for (int done = 0; done < 60;) {
        const std::vector<double> angles = randomAngles(random);
        ArmScene scene(angles);
        const double lowest = lowestPointOfMovingLinks(scene);
        if (lowest > -0.0002 || lowest < -0.004 || !isCalmAlone(angles, Motion::Still, false)) continue;
        const std::vector<double> goals = randomAngles(random);
        if (lowestPointOfMovingLinks(ArmScene(goals)) > -0.03) continue;
        ++done;
        scene.world.letPassUntilApart(scene.arm.base);
        driveTo(scene, goals, 2);
        const double depthMillimetres = lowestPointOfMovingLinks(scene) * -1000;
        countTooDeep += depthMillimetres > 2;
        deepest = std::max(deepest, depthMillimetres);
    }
    CHECK_MSG(countTooDeep == 0,
              number(countTooDeep) + " of 60 are more than 2 mm deep, the deepest " + number(deepest) + " mm");
}

ShapePtr randomSmallShape(Random& random) {
    const double width = random.between(0.008, 0.03), length = width * random.between(0.5, 2);
    const ShapePtr shapes[] = {physics::ball({width, width, width}), physics::box({width, length, width}),
                               physics::cylinder({width, width, length})};
    return shapes[static_cast<int>(random.between(0, 3))];
}

struct ThingUnderLid {
    World world;
    Vec3 boxSize, lidMiddle;
    int lid = -1, thing = -1;

    ThingUnderLid(Random& random, double lidEdgeSpeed) : world(physics::Settings{{0, 0, -kGravity}, false}) {
        boxSize = {random.between(0.08, 0.2), random.between(0.08, 0.2), random.between(0.05, 0.15)};
        const double wall = random.between(0.003, 0.01);
        const physics::OpenableForm form = physics::formOf(physics::OpenableKind::BoxWithLid, boxSize, wall);
        const physics::Openable plan = physics::openable(form, physicsOf(kWood));
        lidMiddle = form.front.at.position;
        BodyPlan frame = plan.frame;
        frame.motion = Motion::Still;
        frame.pose = {{0, 0, boxSize.z / 2}, {}};
        physics::HingePlan hinge = plan.hinge;
        hinge.bodyA = world.add(frame);
        hinge.bodyB = lid = world.add(plan.moving);
        hinge.angle = random.between(0.3, 1) * form.highest;
        hinge.speed = -lidEdgeSpeed / boxSize.x;
        world.addHinge(hinge);

        const ShapePtr shape = randomSmallShape(random);
        const double distance = random.between(0.15, 0.95) * boxSize.x;
        const double angleAboveBox = random.between(-0.3, 1) * hinge.angle;
        const Vec3 at{boxSize.x / 2 - distance * std::cos(angleAboveBox), random.between(-0.45, 0.45) * boxSize.y,
                      boxSize.z - wall + distance * std::sin(angleAboveBox)};
        thing = world.add(bodyOf(shape, {at, randomTurn(random)}, physicsOf(kWood)));
    }
    Vec3 positionInLid() const {
        return (opposite(world.pose(lid)) * world.pose(thing)).position - lidMiddle;
    }
    bool touchesSomethingOrIsAboveLid() const {
        const int thingPiece = world.pieceCount() - 1;
        double smallestGap = 1;
        for (int i = 0; i < thingPiece; ++i) {
            smallestGap = std::min(smallestGap, nearest(world.placed(i), world.placed(thingPiece), {}).gap);
        }
        return smallestGap < 0.001 || positionInLid().z > 0;
    }
    bool goesThroughLid(double seconds) {
        bool wentThrough = false;
        Vec3 before = positionInLid();
        for (long i = stepsIn(seconds); i > 0; --i) {
            world.step();
            const Vec3 now = positionInLid();
            FINITE(length(now));
            wentThrough |= before.z < 0 && now.z >= 0 && crossesWithinEdges(before, now);
            before = now;
        }
        return wentThrough;
    }

private:
    bool crossesWithinEdges(Vec3 before, Vec3 now) const {
        const Vec3 crossing = before + (now - before) * (before.z / (before.z - now.z));
        return std::fabs(crossing.x) < boxSize.x / 2 - 0.001 && std::fabs(crossing.y) < boxSize.y / 2 - 0.001;
    }
};

int countThroughLid(int count, double lidEdgeSpeed) {
    Random random(4400);
    int through = 0;
    for (int done = 0; done < count;) {
        ThingUnderLid scene(random, lidEdgeSpeed);
        if (scene.touchesSomethingOrIsAboveLid()) continue;
        ++done;
        through += scene.goesThroughLid(0.4);
    }
    return through;
}

void addSixtyCubesBesideArm(World& world) {
    for (int i = 0; i < 60; ++i) {
        const Vec3 at{-0.45 + 0.022 * (i % 4), -0.05 + 0.022 * (i / 4 % 4), 0.01 + 0.021 * (i / 16)};
        world.add(bodyOf(physics::box({0.02, 0.02, 0.02}), {at, {}}, physicsOf(kWood)));
    }
}

}

int timeArmsThatBeginInside() {
    const double kSlowestAllowedMs = 17;
    std::printf("\nPhysics begins with an arm inside a box, and with 60 things beside it.\n");
    std::printf("%26s %10s %10s\n", "", "middle", "slowest");
    std::vector<double> milliseconds;
    Random random(4500);
    while (milliseconds.size() < 24) {
        ArmScene scene(randomAngles(random));
        if (lowestPointOfMovingLinks(scene) < 0.002) continue;
        addSixtyCubesBesideArm(scene.world);
        const int nearLink = static_cast<int>(random.between(1, 8));
        const Vec3 linkPosition = scene.world.pose(scene.arm.bodyOfLink[nearLink]).position;
        const Vec3 at = linkPosition + random.direction() * random.between(0, 0.03);
        const physics::Pose place{at, randomTurn(random)};
        const int box = scene.world.add(bodyOf(physics::box({0.04, 0.04, 0.04}), place, physicsOf(kPlastic)));
        if (at.z < 0.04 || gapToArm(scene, box) > -0.003) continue;
        double fastestMs = 1e300;
        for (int repetition = 0; repetition < 5; ++repetition) {
            World world = scene.world;
            const auto start = std::chrono::steady_clock::now();
            world.letPassUntilApart(scene.arm.base);
            fastestMs = std::min(fastestMs, secondsSince(start) * 1000);
        }
        milliseconds.push_back(fastestMs);
    }
    std::sort(milliseconds.begin(), milliseconds.end());
    const double median = milliseconds[milliseconds.size() / 2], slowest = milliseconds.back();
    std::printf("%26s %10.3f %10.3f\n", "until the first step", median, slowest);
    return slowest < kSlowestAllowedMs ? 0 : 1;
}

void testGripOnWhatBeganInside() {
    test("held from inside: the gripper holds and raises a block that begins up to 8 mm inside its jaw, and also inside both of its fingers");
    const double kGapToFinger = 0.001;
    for (const double side : {0.02, 0.03}) {
        for (const PartMaterial& material : {kWood, kRubber}) {
            for (const double millimetres : {0.0, 1.0, 2.0, 2.5, 4.0, 8.0}) {
                for (const bool isInBoth : {false, true}) {
                    const double metresInJaw = millimetres / 1000;
                    CHECK_MSG(holdsBlock(side, material, metresInJaw, isInBoth ? metresInJaw : -kGapToFinger),
                              number(side) + " m of " + material.name + ", " + number(millimetres) + " mm inside " +
                                  (isInBoth ? "both" : "the jaw"));
                }
            }
        }
    }
}

void testLidOnThings() {
    test("lid on things: next to nothing goes through a lid that swings shut on it, with its edge at 5, 10 and 20 m/s");
    for (double speed : {5.0, 10.0, 20.0}) {
        const int through = countThroughLid(500, speed);
        CHECK_MSG(through <= 1, number(through) + " of 500 went through it at " + number(speed) + " m/s");
    }
}

void testBeganInside() {
    testArmInBox();
    testArmInTable();
    testArmDrivenDown();
}
