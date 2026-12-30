
#include "loose_tests.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <functional>

#include "app/part_touches.h"
#include "arm_scene.h"

namespace {
using namespace physics;
using physics::Material;
using physics::Pose;

const Quat kHingeAboutY = turnAlong({-M_PI / 2, 0, 0});

Mass massOfBox(double kg, Vec3 size, Vec3 centre) {
    const double xSquared = size.x * size.x, ySquared = size.y * size.y, zSquared = size.z * size.z;
    return {kg, centre, {{kg * (ySquared + zSquared) / 12, 0, 0}, {0, kg * (xSquared + zSquared) / 12, 0}, {0, 0, kg * (xSquared + ySquared) / 12}}};
}

struct Totals {
    double kg = 0, energy = 0;
    Vec3 centre, momentum, angularMomentum;
};
struct BodyWithMass {
    int body;
    Mass mass;
};
Totals totalsOf(const World& world, const std::vector<BodyWithMass>& bodies) {
    Totals totals;
    for (const auto& [body, mass] : bodies) {
        const Pose pose = world.pose(body);
        totals.kg += mass.kg;
        totals.centre = totals.centre + (pose.position + mat3Of(pose.turn) * mass.centre) * mass.kg;
        totals.momentum = totals.momentum + world.velocity(body) * mass.kg;
    }
    totals.centre = totals.centre * (1 / totals.kg);
    for (const auto& [body, mass] : bodies) {
        const Pose pose = world.pose(body);
        const Mat3 turn = mat3Of(pose.turn);
        const Vec3 fromCentre = pose.position + turn * mass.centre - totals.centre, velocity = world.velocity(body);
        const Vec3 spinInBody = intoAxesOf(turn, world.spin(body)), spinMomentumInBody = mass.inertia * spinInBody;
        totals.angularMomentum = totals.angularMomentum + cross(fromCentre, velocity * mass.kg) + turn * spinMomentumInBody;
        totals.energy += (mass.kg * dot(velocity, velocity) + dot(spinInBody, spinMomentumInBody)) / 2 -
                       mass.kg * dot(world.settings().gravity, pose.position + turn * mass.centre);
    }
    return totals;
}

struct Tumbler {
    World world;
    std::vector<BodyWithMass> bodiesWithMass;
    std::vector<HingePlan> plans;

    Tumbler(Vec3 gravity, Vec3 velocity, Vec3 spin, double jointSpeed) : world(Settings{gravity, false}) {
        BodyPlan base;
        base.mass = massOfBox(0.15, {0.1, 0.08, 0.05}, {0.01, 0, 0.005});
        base.pieces = {{box({0.02, 0.02, 0.02}), {}, {}}};
        base.pose = {{0.3, 0.1, 2}, turnAlong({0.3, -0.5, 0.2})};
        base.velocity = velocity, base.spin = spin;
        add(base);
        for (int side : {-1, 1}) {
            int parent = 0;
            for (int i = 0; i < 2; ++i) {
                BodyPlan rod;
                rod.mass = massOfBox(0.1 + 0.02 * i, {0.12, 0.03, 0.02}, {0.06, 0, 0});
                rod.pieces = {{box({0.001, 0.001, 0.001}), {{0, 0, 10.0 * side * (i + 1)}, {}}, {}}};
                HingePlan hinge;
                hinge.bodyA = parent, hinge.bodyB = parent = add(rod);
                const Quat axisTurn = i ? Quat{} : kHingeAboutY;
                hinge.inA = {i ? Vec3{0.12, 0, 0} : Vec3{0.05 * side, 0.02, 0}, turnAlong({0, 0, side < 0 ? M_PI : 0}) * axisTurn};
                hinge.inB = {{}, axisTurn};
                hinge.angle = 0.4 + 0.3 * i, hinge.speed = jointSpeed * (side + i);
                CHECK(world.addHinge(hinge) == static_cast<int>(plans.size()));
                plans.push_back(hinge);
            }
        }
    }
    int add(const BodyPlan& plan) {
        bodiesWithMass.push_back({world.add(plan), *plan.mass});
        return bodiesWithMass.back().body;
    }
    double widestHingeGap() const {
        double largest = 0;
        for (const HingePlan& plan : plans) {
            const Pose a = world.pose(plan.bodyA) * plan.inA, b = world.pose(plan.bodyB) * plan.inB;
            largest = std::max({largest, length(a.position - b.position), length(cross(mat3Of(a.turn).z, mat3Of(b.turn).z))});
        }
        return largest;
    }
    Totals totals() const { return totalsOf(world, bodiesWithMass); }
};

void testTumbling() {
    test("loose: what tumbles in the air on hinges keeps its momentum and turning momentum, and falls as a stone does");
    for (double gravity : {0.0, kGravity}) {
        for (double jointSpeed : {0.0, 6.0}) {
            Tumbler tumbler({0, 0, -gravity}, {1, -2, 3}, {2, 5, -3}, jointSpeed);
            const Totals atStart = tumbler.totals();
            double widestGap = 0, pathError = 0, momentumError = 0, angularMomentumError = 0, energyError = 0;
            for (long i = stepsIn(5); i > 0; --i) {
                tumbler.world.step();
                const double t = tumbler.world.seconds();
                const Totals now = tumbler.totals();
                const Vec3 fallVelocity{0, 0, -gravity * t};
                widestGap = std::max(widestGap, tumbler.widestHingeGap());
                pathError = std::max(pathError, length(now.centre - atStart.centre - atStart.momentum * (t / atStart.kg) - fallVelocity * (t / 2)));
                momentumError = std::max(momentumError, length(now.momentum - atStart.momentum - fallVelocity * atStart.kg) / length(atStart.momentum));
                angularMomentumError = std::max(angularMomentumError, length(now.angularMomentum - atStart.angularMomentum) / length(atStart.angularMomentum));
                const double kineticEnergy = atStart.energy - atStart.kg * gravity * atStart.centre.z;
                energyError = std::max(energyError, std::fabs(now.energy - atStart.energy) / kineticEnergy);
            }
            CHECK_MSG(widestGap < 1e-9, "a hinge opened by " + number(widestGap));
            CHECK_MSG(pathError < 1e-9, "its middle is " + number(pathError) + " m off");
            CHECK_MSG(momentumError < 1e-10, "its momentum is off by a share of " + number(momentumError));
            CHECK_MSG(angularMomentumError < 1e-10, "its turning momentum is off by a share of " + number(angularMomentumError));
            CHECK_MSG(energyError < 0.01, "its energy is off by a share of " + number(energyError));
            std::printf("      off by %.1e m, %.1e and %.1e of the momenta, %.1e of the energy\n", pathError, momentumError, angularMomentumError, energyError);
        }
    }
}

Motor someMotor() {
    Motor motor;
    motor.volts = 6, motor.torquePerVolt = 0.25, motor.speedPerVolt = 0.7;
    motor.rotorInertia = 0.03;
    motor.drivePerRadian = 25, motor.drivePerRadianPerSecond = 1.5;
    return motor;
}

void testLooseFormulas() {
    test("loose: a motor that turns a wheel turns what holds it the other way, by the share of their inertias");
    for (double kg : {0.05, 0.2, 1.0}) {
        World world(Settings{{}, false});
        const Vec3 size{0.1, 0.1, 0.02};
        BodyPlan base = bodyOf(box(size), {}), wheel = bodyOf(box(size), {});
        base.mass = massOfBox(0.2, size, {}), wheel.mass = massOfBox(kg, size, {});
        HingePlan axle;
        axle.bodyA = world.add(base), axle.bodyB = world.add(wheel);
        axle.inA.position = {0, 0, 0.03};
        axle.motor = someMotor();
        const int hinge = world.addHinge(axle);
        world.setGoal(hinge, {1, 0});
        for (long i = stepsIn(3); i > 0; --i) world.step();
        const double turned = 2 * std::atan2(world.pose(axle.bodyA).turn.z, world.pose(axle.bodyA).turn.w);
        CHECK_NEAR(world.angle(hinge), 1, 1e-3);
        CHECK_NEAR(turned / (-world.angle(hinge) * kg / (kg + 0.2)), 1, 1e-6);
        CHECK_VEC(world.velocity(axle.bodyA), Vec3{}, 1e-12);
    }

    test("loose: a pendulum on a cart that slides without friction swings with the period of the formula");
    for (double cartKg : {0.1, 0.5, 5.0}) {
        World world(Settings{{0, 0, -kGravity}, false});
        Material smooth;
        smooth.friction = 0;
        world.add(bodyOf(floorBelow(), {}, smooth, Motion::Still));
        const Vec3 cartSize{0.4, 0.2, 0.04}, rodSize{0.02, 0.02, 0.2};
        BodyPlan cart = bodyOf(box(cartSize), {{0, 0, 0.02}, {}}, smooth), rod;
        cart.mass = massOfBox(cartKg, cartSize, {});
        rod.pieces = {{box({0.001, 0.001, 0.001}), {{0, 5, 5}, {}}, smooth}};
        rod.mass = massOfBox(0.2, rodSize, {0, 0, -0.1});
        HingePlan pin;
        pin.bodyA = world.add(cart), pin.bodyB = world.add(rod);
        pin.inA.turn = pin.inB.turn = kHingeAboutY;
        const double startAngle = 0.05;
        pin.angle = startAngle;
        const int hinge = world.addHinge(pin);
        const double lever = 0.1, inertiaAboutPin = rod.mass->inertia.y.y + 0.2 * lever * lever;
        const double period = 2 * M_PI * std::sqrt((inertiaAboutPin - 0.2 * lever * 0.2 * lever / (cartKg + 0.2)) / (0.2 * kGravity * lever));
        double angleBefore = world.angle(hinge), firstRise = -1, lastRise = -1;
        int rises = 0;
        for (long i = stepsIn(10.5 * period); i > 0; --i) {
            world.step();
            const double angleNow = world.angle(hinge);
            if (angleBefore < 0 && angleNow >= 0) {
                lastRise = world.seconds() - kStep * angleNow / (angleNow - angleBefore);
                if (firstRise < 0) firstRise = lastRise;
                ++rises;
            }
            angleBefore = angleNow;
        }
        CHECK(rises >= 9);
        CHECK_NEAR((lastRise - firstRise) / (rises - 1) / period, 1, 0.01);
        CHECK_NEAR(world.pose(pin.bodyA).position.z, 0.02, 0.0001);
        std::printf("      %.1f kg: %.4f s and not %.4f s\n", cartKg, (lastRise - firstRise) / (rises - 1), period);
    }

    test("loose: what lay asleep on a base falls when that is held somewhere else, and all goes on when it is let go");
    World world;
    world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
    HingePlan pin;
    pin.bodyA = world.add(bodyOf(box({0.2, 0.2, 0.1}), {{0, 0, 0.05}, {}})), pin.bodyB = world.add(bodyOf(box({0.02, 0.02, 0.1}), {}));
    pin.inA = {{0.15, 0, 0.1}, kHingeAboutY}, pin.inB = {{0, 0, 0.05}, kHingeAboutY};
    world.addHinge(pin);
    const int lying = world.add(bodyOf(box({0.05, 0.05, 0.05}), {{0, 0, 0.125}, {}}));
    const auto run = [&](double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    };
    run(20);
    CHECK(world.isAsleep(lying) && world.isAsleep(pin.bodyA) && world.isAsleep(pin.bodyB));
    CHECK_NEAR(world.pose(lying).position.z, 0.125, 1e-4);
    world.holdAt(pin.bodyA, {{1, 0, 0.5}, {}});
    run(1);
    CHECK_NEAR(world.pose(lying).position.z, 0.025, 1e-4);
    CHECK_VEC(world.pose(pin.bodyA).position, (Vec3{1, 0, 0.5}), 1e-12);
    CHECK_NEAR(world.pose(pin.bodyB).position.x, 1.15, 0.06);
    world.letGo(pin.bodyA);
    run(1);
    CHECK_MSG(world.pose(pin.bodyA).position.z < 0.2, number(world.pose(pin.bodyA).position.z));
}

const std::vector<double> kFolded;

std::vector<double> anglesOf(const std::vector<double>& degrees) {
    return degrees.empty() ? modelJointsFor(armFiles().arm, kFoldedPose) : modelAngles(degrees);
}

ArmScene looseArm(const std::vector<double>& degrees, bool letsThingsSleep = false, const Robot& robot = armFiles().arm.robot,
                  bool hasFloor = true) {
    return ArmScene(anglesOf(degrees), kArmMotors, letsThingsSleep, robot, hasFloor, Motion::Free);
}

double baseMovedMetres(const ArmScene& scene) {
    const Vec3 moved = scene.world.pose(scene.arm.base).position - armFiles().onFloor.position;
    return length(moved);
}
double leanDegrees(const ArmScene& scene) {
    return std::acos(std::min(mat3Of(scene.world.pose(scene.arm.base).turn).z.z, 1.0)) / kRadiansPerDegree;
}

std::vector<BodyWithMass> linkBodiesWithMass(const ArmInWorld& arm) {
    const Robot& robot = armFiles().arm.robot;
    std::vector<Pose> poseInBody(robot.links.size());
    for (const Joint& joint : robot.joints) {
        if (joint.type == JointType::Fixed) poseInBody[joint.child] = poseInBody[joint.parent] * poseOf(joint.origin);
    }
    std::map<int, Mass> masses;
    for (size_t link = 0; link < robot.links.size(); ++link) {
        Mass& mass = masses[arm.bodyOfLink[link]];
        if (robot.links[link].mass.kg > 0) mass = together(mass, movedBy(robot.links[link].mass, poseInBody[link]));
    }
    std::vector<BodyWithMass> bodies;
    for (const auto& [body, mass] : masses) bodies.push_back({body, mass});
    return bodies;
}

struct TippingLimits {
    double marginMetres = 0, lowerTippingAngle = 0, upperTippingAngle = 0;
};
TippingLimits tippingLimitsFromScript(const ArmScene& scene, double loadKg, int hinge) {
    std::string command = "\"" TEST_PYTHON "\" \"" TEST_ARM_TIPPING "\" \"" TEST_URDF "\" " + number(loadKg) + " " + number(hinge);
    for (int i = 0; i < 6; ++i) command += " " + number(scene.world.angle(i));
    TippingLimits limits;
    FILE* const script = popen(command.c_str(), "r");
    CHECK(script && std::fscanf(script, "%lf %lf %lf", &limits.marginMetres, &limits.lowerTippingAngle, &limits.upperTippingAngle) == 3);
    if (script) CHECK(pclose(script) == 0);
    return limits;
}

void testLooseArmInAir() {
    test("loose arm: in the air it falls as a stone does, and its motors push it nowhere, also when its links hit each other");
    const struct {
        double gravity, seconds;
    } falls[] = {{kGravity, 3}, {0, 20}};
    for (const auto& [gravity, seconds] : falls) {
        World world(Settings{{0, 0, -gravity}, false});
        const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, {}, modelAngles({0, -60, 0, 30, 0, 0}), kArmMotors, Motion::Free);
        const std::vector<BodyWithMass> bodiesWithMass = linkBodiesWithMass(arm);
        const Totals atStart = totalsOf(world, bodiesWithMass);
        Random random(3);
        double pathError = 0, largestAngularMomentum = 0, fastestJoint = 0;
        int stepsWithTouches = 0;
        for (long i = 0; i < stepsIn(seconds); ++i) {
            for (int hinge = 0; i % 120 == 0 && hinge < world.hingeCount(); ++hinge) world.setGoal(hinge, {random.between(-1.8, 1.8), 0});
            world.step();
            const double t = world.seconds();
            const Totals now = totalsOf(world, bodiesWithMass);
            stepsWithTouches += !world.touches().empty();
            pathError = std::max(pathError, length(now.centre - atStart.centre - Vec3{0, 0, -gravity * t * t / 2}));
            largestAngularMomentum = std::max(largestAngularMomentum, length(now.angularMomentum));
            for (int hinge = 0; hinge < world.hingeCount(); ++hinge) fastestJoint = std::max(fastestJoint, std::fabs(world.turningSpeed(hinge)));
        }
        CHECK_MSG(pathError < 1e-9, "its middle is " + number(pathError) + " m off");
        CHECK_MSG(largestAngularMomentum < 1e-11, "it turns with " + number(largestAngularMomentum) + " kg m2/s");
        CHECK_MSG(fastestJoint > 2, "its motors only turned with " + number(fastestJoint));
        CHECK_MSG(stepsWithTouches > 20, "its links hit each other in " + number(stepsWithTouches) + " steps");
        std::printf("      after %.0f s its middle is %.1e m off, its turning momentum %.1e kg m2/s; its links hit each other in %d steps\n",
                    seconds, pathError, largestAngularMomentum, stepsWithTouches);
    }
}

const std::vector<std::vector<double>> kPosesThatStand = {
    kFolded, {0, -30, -75, -5, 0, 0}, {-100, -60, 0, 30, 0, 0}, {100, -90, 80, 40, 0, 0}, {-80, -60, 20, 60, 45, 60}};

void testStanding() {
    test("loose arm: folded and in four other poses it stands a minute without creeping, shaking or tipping, and falls asleep");
    for (const std::vector<double>& degrees : kPosesThatStand) {
        for (bool letsThingsSleep : {false, true}) {
            ArmScene scene = looseArm(degrees, letsThingsSleep);
            scene.run(2);
            const physics::Pose settled = scene.world.pose(scene.arm.base);
            std::vector<double> settledAngles;
            for (int hinge = 0; hinge < 6; ++hinge) settledAngles.push_back(scene.world.angle(hinge));
            const TippingLimits limits = tippingLimitsFromScript(scene, 0, 1);
            CHECK_MSG(limits.marginMetres > 0.005, "the script says that it stands with " + number(limits.marginMetres * 1000) + " mm to spare");
            double topSpeed = 0, farthestJointTurn = 0, asleepAt = -1;
            for (long i = stepsIn(58); i > 0; --i) {
                scene.world.step();
                for (int body : scene.arm.bodyOfLink) {
                    if (body >= 0) topSpeed = std::max(topSpeed, length(scene.world.velocity(body)) + 0.1 * length(scene.world.spin(body)));
                }
                if (asleepAt < 0 && scene.world.isAsleep(scene.arm.base)) asleepAt = scene.world.seconds();
            }
            for (int hinge = 0; hinge < 6; ++hinge) farthestJointTurn = std::max(farthestJointTurn, std::fabs(scene.world.angle(hinge) - settledAngles[hinge]));
            const physics::Pose atEnd = scene.world.pose(scene.arm.base);
            const double creptMetres = length(atEnd.position - settled.position), leanedRadians = length(wayBetween(settled.turn, atEnd.turn));
            std::printf("      %.0f mm to spare: went %.4f mm at first, crept %.6f mm, %.1e rad, joints %.1e rad, at most %.1e m/s, asleep at %.1f s\n",
                        limits.marginMetres * 1000, length(settled.position - armFiles().onFloor.position) * 1000, creptMetres * 1000, leanedRadians, farthestJointTurn, topSpeed, asleepAt);
            CHECK_MSG(baseMovedMetres(scene) < 0.0005, "it went " + number(baseMovedMetres(scene) * 1000) + " mm");
            CHECK_MSG(creptMetres < 0.00001 && leanedRadians < 0.0001, "it crept " + number(creptMetres * 1000) + " mm");
            CHECK_MSG(leanDegrees(scene) < 0.1, number(leanDegrees(scene)));
            CHECK_MSG(topSpeed < 0.001, "it shook with " + number(topSpeed) + " m/s");
            CHECK(!letsThingsSleep || (asleepAt > 0 && asleepAt < 5));
        }
    }
}

void testTipping() {
    test("loose arm: reaching out slowly it tips within 1 degree of where the script says that its middle leaves its base");
    const double kDegreesPerSecond = 1, kTippedDegrees = 0.1;
    double largestError = 0;
    for (double loadKg : {0.0, 0.05, 0.15}) {
        for (double pan : {0.0, 90.0, -35.0}) {
            for (int direction : {1, -1}) {
                Robot robot = armFiles().arm.robot;
                const double inertia = loadKg * 0.02 * 0.02 / 6;
                if (loadKg > 0) robot.links[armFiles().arm.tipLink].mass = {loadKg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
                const std::vector<double> startDegrees{pan, -22, -75, -5, 0, 0};
                ArmScene scene = looseArm(startDegrees, false, robot);
                scene.run(2);
                const int liftHinge = scene.hinge(1);
                const std::string caseName = number(loadKg * 1000) + " g, turned by " + number(pan) + (direction > 0 ? ", forward: " : ", back: ");
                CHECK_MSG(leanDegrees(scene) < kTippedDegrees / 10, caseName + "it leans before it reaches out");
                const double startAngle = startDegrees[1] * kRadiansPerDegree, liftSpeed = direction * kDegreesPerSecond * kRadiansPerDegree;
                const double beganAt = scene.world.seconds();
                while (leanDegrees(scene) < kTippedDegrees && scene.world.seconds() < beganAt + 80 / kDegreesPerSecond) {
                    scene.world.setGoal(liftHinge, {startAngle + liftSpeed * (scene.world.seconds() - beganAt), liftSpeed});
                    scene.world.step();
                }
                const TippingLimits limits = tippingLimitsFromScript(scene, loadKg, liftHinge);
                const double tippedAt = scene.world.angle(liftHinge), expectedAt = tippedAt - limits.lowerTippingAngle < limits.upperTippingAngle - tippedAt ? limits.lowerTippingAngle : limits.upperTippingAngle;
                const double degreesLate = (tippedAt - expectedAt) * direction / kRadiansPerDegree;
                CHECK_MSG(leanDegrees(scene) >= kTippedDegrees, caseName + "it did not tip");
                CHECK_MSG(std::fabs(degreesLate) < 1, caseName + "it tipped " + number(degreesLate) + " degrees late");
                largestError = std::max(largestError, std::fabs(degreesLate));
                std::printf("      %stips at %.2f degrees, the script says %.2f\n", caseName.c_str(), tippedAt / kRadiansPerDegree, expectedAt / kRadiansPerDegree);
                scene.world.setGoal(liftHinge, {tippedAt, 0});
                scene.run(3);
                CHECK_MSG(leanDegrees(scene) > 45, caseName + "it only leans by " + number(leanDegrees(scene)));
            }
        }
    }
    std::printf("      off by at most %.2f degrees\n", largestError);
}

void testArmOnSlope() {
    test("loose arm: on a slope it slides within 1 degree of the angle that its friction gives");
    for (const PartMaterial& material : {kTableTop, kWood, kIce}) {
        for (double headingDegrees : {180.0, 90.0}) {
            const double friction = frictionBetween(physicsOf(kPlastic), physicsOf(material));
            const auto slideMetres = [&](double degrees, double fromSecond, double toSecond) {
                World world(Settings{{0, 0, -kGravity}, false});
                const Quat slope = turnAlong(Vec3{0, 1, 0} * (degrees * kRadiansPerDegree));
                const Mat3 slopeAxes = mat3Of(slope);
                world.add(bodyOf(box({6, 6, 0.1}), {slopeAxes.z * -0.05, slope}, physicsOf(material), Motion::Still));
                const Pose start{slopeAxes.z * armFiles().onFloor.position.z, slope * turnAlong({0, 0, headingDegrees * kRadiansPerDegree})};
                const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, start, anglesOf(kFolded),
                                              kArmMotors, Motion::Free);
                const auto runTo = [&](double seconds) {
                    while (world.seconds() < seconds - kStep / 2) world.step();
                    return world.pose(arm.base);
                };
                const Pose from = runTo(fromSecond), to = runTo(toSecond);
                CHECK_MSG(std::acos(std::min(dot(mat3Of(to.turn).z, slopeAxes.z), 1.0)) < 0.02, "it tipped on " + std::string(material.name));
                return dot(to.position - from.position, slopeAxes.x);
            };
            const double slipDegrees = std::atan(friction) / kRadiansPerDegree, steeperRadians = (slipDegrees + 1) * kRadiansPerDegree;
            const double slideAtFirst = slideMetres(slipDegrees - 1, 0, 1), slideBelow = slideMetres(slipDegrees - 1, 1, 20), slideAbove = slideMetres(slipDegrees + 1, 0, 1.5);
            const double expectedSlide = kGravity * (std::sin(steeperRadians) - friction * std::cos(steeperRadians)) * 1.5 * 1.5 / 2;
            const std::string caseName = std::string(material.name) + ", turned by " + number(headingDegrees) + ": ";
            std::printf("      %sslides at %.1f degrees: a degree below it %.2f mm at first and then %.4f mm in 19 s, a degree above it"
                        " %.1f mm where the formula says %.1f\n",
                        caseName.c_str(), slipDegrees, slideAtFirst * 1000, slideBelow * 1000, slideAbove * 1000, expectedSlide * 1000);
            CHECK_MSG(std::fabs(slideAtFirst) < 0.002 && std::fabs(slideBelow) < 0.0001, caseName + "it slid " + number(slideBelow * 1000) + " mm where it should stay");
            CHECK_MSG(std::fabs(slideAbove / expectedSlide - 1) < 0.1, caseName + "slid " + number(slideAbove) + " m, formula " + number(expectedSlide));
        }
    }
}

void testQuickMoves() {
    test("loose arm: a quick move makes its base slide or rock, a slow one of the same way does not");
    const struct {
        const char* what;
        std::vector<double> from, to;
    } moves[] = {{"turning", {-80, -60, 0, 30, 0, 0}, {80, -60, 0, 30, 0, 0}},
                 {"unfolding", {0, -90, 60, 30, 0, 0}, {0, -30, -75, -5, 0, 0}}};
    for (const auto& [what, from, to] : moves) {
        const std::vector<double> start = modelAngles(from), end = modelAngles(to);
        const auto farthestBaseMove = [&, &from = from](double seconds, double& lean) {
            ArmScene scene = looseArm(from);
            scene.run(2);
            const Pose before = scene.world.pose(scene.arm.base);
            double farthest = 0;
            lean = 0;
            for (long i = stepsIn(seconds + 2); i > 0; --i) {
                const double t = scene.world.seconds() - 2, share = seconds > 0 ? std::clamp(t / seconds, 0.0, 1.0) : 1;
                const double smooth = share * share * (3 - 2 * share), smoothSpeed = seconds > 0 ? 6 * share * (1 - share) / seconds : 0;
                for (int k = 0; k < kJointCount; ++k) {
                    const int joint = armFiles().arm.jointMaps[k].modelJoint;
                    const double distance = end[joint] - start[joint];
                    scene.world.setGoal(scene.hinge(k), {start[joint] + distance * smooth, distance * smoothSpeed});
                }
                scene.world.step();
                const Pose now = scene.world.pose(scene.arm.base);
                farthest = std::max(farthest, length(now.position - before.position) + 0.05 * length(wayBetween(before.turn, now.turn)));
                lean = std::max(lean, leanDegrees(scene));
            }
            return farthest;
        };
        double quickLean = 0, slowLean = 0;
        const double quick = farthestBaseMove(0, quickLean), slow = farthestBaseMove(6, slowLean);
        std::printf("      %s at once moves the base by %.1f mm and leans it by %.1f degrees, in 6 s by %.3f mm and %.3f degrees\n",
                    what, quick * 1000, quickLean, slow * 1000, slowLean);
        CHECK_MSG(quick > 0.002, std::string(what) + ": " + number(quick * 1000) + " mm");
        CHECK_MSG(slow < 0.0001 && slowLean < 0.05, std::string(what) + ": " + number(slow * 1000) + " mm");
    }
}

void testDropping() {
    test("loose arm: thrown down in any way it is not thrown back up, sinks into nothing and comes to rest");
    Random random(11);
    double highestRebound = 0, deepestMetres = 0, latestRest = 0, fastestJoint = 0;
    for (int i = 0; i < 12; ++i) {
        World world;
        world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
        const Pose start{{0, 0, 0.6}, i ? turnAlong(random.direction() * random.between(0, M_PI)) : Quat{}};
        const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, start,
                                      anglesOf(i % 2 ? std::vector<double>{30, 40, -30, 20, 0, 30} : kFolded), kArmMotors, Motion::Free);
        const std::vector<BodyWithMass> bodiesWithMass = linkBodiesWithMass(arm);
        const double startHeight = totalsOf(world, bodiesWithMass).centre.z;
        double lowest = startHeight;
        while (!world.isAsleep(arm.base) && world.seconds() < 30) {
            world.step();
            const Totals now = totalsOf(world, bodiesWithMass);
            lowest = std::min(lowest, now.centre.z);
            highestRebound = std::max(highestRebound, now.centre.z - lowest);
            for (const Touch& touch : world.touches()) deepestMetres = std::max(deepestMetres, -touch.gapMetres);
            for (int hinge = 0; hinge < 6; ++hinge) fastestJoint = std::max(fastestJoint, std::fabs(world.turningSpeed(hinge)));
        }
        CHECK_MSG(world.isAsleep(arm.base), "throw " + number(i) + " is still awake after 30 s");
        latestRest = std::max(latestRest, world.seconds());
    }
    std::printf("      its middle came up again by at most %.0f mm, %.2f mm deep, joints at most %.1f rad/s, at rest after %.1f s\n",
                highestRebound * 1000, deepestMetres * 1000, fastestJoint, latestRest);
    CHECK_MSG(highestRebound < 0.3, number(highestRebound));
    CHECK_MSG(deepestMetres < 0.003, number(deepestMetres));
    CHECK_MSG(fastestJoint < 30, number(fastestJoint));
}

void testArmsTogether() {
    test("loose arm: one falls onto another, they push each other, sink into nothing and come to rest");
    World world;
    world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
    const auto addArmAt = [&](Vec3 offset, double headingDegrees, const std::vector<double>& degrees) {
        const Pose base{offset + armFiles().onFloor.position, turnAlong({0, 0, headingDegrees * kRadiansPerDegree})};
        return addArm(world, armFiles().arm.robot, armFiles().pieces, base, modelAngles(degrees), kArmMotors, Motion::Free);
    };
    const ArmInWorld standing = addArmAt({}, 0, {0, -30, -75, -5, 0, 0}), swinging = addArmAt({-0.3, 0.02, 0}, 0, {0, -25, -75, -5, 0, 0});
    for (long i = stepsIn(2); i > 0; --i) world.step();
    const Pose poseBeforeHit = world.pose(standing.base);
    const auto leanOf = [&](int body) { return std::acos(std::min(mat3Of(world.pose(body).turn).z.z, 1.0)) / kRadiansPerDegree; };
    CHECK(leanOf(standing.base) < 0.1 && leanOf(swinging.base) < 0.1);
    const Arm& model = armFiles().arm;
    world.setGoal(swinging.hingeOfJoint[model.jointMaps[1].modelJoint], {60 * kRadiansPerDegree, 0});
    bool haveMet = false;
    double deepestMetres = 0;
    while (world.seconds() < 25 && !(world.seconds() > 5 && world.isAsleep(standing.base) && world.isAsleep(swinging.base))) {
        world.step();
        const auto isOf = [](const ArmInWorld& arm, int body) {
            return std::find(arm.bodyOfLink.begin(), arm.bodyOfLink.end(), body) != arm.bodyOfLink.end();
        };
        for (const Touch& touch : world.touches()) {
            haveMet |= (isOf(standing, touch.bodyA) && isOf(swinging, touch.bodyB)) || (isOf(standing, touch.bodyB) && isOf(swinging, touch.bodyA));
            deepestMetres = std::max(deepestMetres, -touch.gapMetres);
        }
    }
    CHECK(haveMet);
    CHECK_MSG(deepestMetres < 0.003, number(deepestMetres));
    CHECK(world.isAsleep(standing.base) && world.isAsleep(swinging.base));
    std::printf("      the one that was hit leans by %.0f degrees and went %.0f mm, the other leans by %.0f; at rest after %.1f s\n",
                leanOf(standing.base), length(world.pose(standing.base).position - poseBeforeHit.position) * 1000, leanOf(swinging.base),
                world.seconds());
}

void testHolding() {
    test("loose arm: held it stands still in its place whatever its joints do, and let go it is loose again");
    ArmScene scene = looseArm({0, 0, 0, 0, 0, 0}, true);
    scene.run(1);
    CHECK_MSG(leanDegrees(scene) > 5, "it falls at once");
    scene.world.holdAt(scene.arm.base, armFiles().onFloor);
    const auto isInPlace = [&] {
        const Pose now = scene.world.pose(scene.arm.base);
        return length(now.position - armFiles().onFloor.position) < 1e-12 && length(wayBetween(now.turn, {})) < 1e-12;
    };
    CHECK(isInPlace());
    for (int k = 0; k < kGripper; ++k) scene.world.setOnPath(scene.hinge(k), true);
    for (long i = stepsIn(2); i > 0; --i) {
        const double t = scene.world.seconds();
        scene.world.setGoal(scene.hinge(0), {std::sin(8 * t), 8 * std::cos(8 * t)});
        scene.world.step();
    }
    CHECK(isInPlace());
    CHECK(scene.world.velocity(scene.arm.base).x == 0 && scene.world.massKg(scene.arm.base) == 0);
    const ArmScene anchored(modelAngles({0, 0, 0, 0, 0, 0}));
    const std::vector<Mat4> linkPoses = [&] {
        std::vector<double> angles(armFiles().arm.robot.joints.size());
        for (size_t joint = 0; joint < angles.size(); ++joint) {
            if (anchored.arm.hingeOfJoint[joint] >= 0) angles[joint] = scene.world.angle(anchored.arm.hingeOfJoint[joint]);
        }
        return forwardKinematics(armFiles().arm.robot, angles);
    }();
    const Mat4 expectedGripper = matrixOf(armFiles().onFloor) * linkPoses[armFiles().arm.gripperLink];
    const Mat4 foundGripper = matrixOf(scene.world.pose(scene.body("gripper_link")));
    for (int n = 0; n < 12; ++n) CHECK_NEAR(foundGripper.at(n / 4, n % 4), expectedGripper.at(n / 4, n % 4), 1e-9);
    scene.world.letGo(scene.arm.base);
    for (int k = 0; k < kGripper; ++k) scene.world.setOnPath(scene.hinge(k), false);
    scene.run(2);
    CHECK_MSG(leanDegrees(scene) > 5, "let go it falls again");
}

void testSamenessOfLoose() {
    test("loose arm: the same start gives the same motion to the last bit, also from a saved state");
    const auto sceneInMotion = [] {
        ArmScene scene = looseArm({-40, 45, -30, 30, 0, 45}, true);
        for (int i = 0; i < 4; ++i) scene.world.add(bodyOf(box({0.04, 0.04, 0.04}), {{0.36, -0.1 + 0.045 * i, 0.02}, {}}, physicsOf(kWood)));
        scene.world.setGoal(scene.hinge(0), {40 * kRadiansPerDegree, 0});
        return scene;
    };
    const auto isSame = [](const World& a, const World& b) {
        for (int body = 0; body < a.bodyCount(); ++body) {
            const Pose poseA = a.pose(body), poseB = b.pose(body);
            if (std::memcmp(&poseA, &poseB, sizeof poseA) != 0) return false;
        }
        return true;
    };
    ArmScene one = sceneInMotion(), two = sceneInMotion();
    one.run(0.7), two.run(0.7);
    World resumed = one.world;
    one.run(1.5), two.run(1.5);
    for (long i = stepsIn(1.5); i > 0; --i) resumed.step();
    CHECK(isSame(one.world, two.world) && isSame(one.world, resumed));
}

uint64_t markOf(const World& world, uint64_t mark) {
    for (int body = 0; body < world.bodyCount(); ++body) {
        const Pose pose = world.pose(body);
        unsigned char bytes[sizeof pose];
        std::memcpy(bytes, &pose, sizeof pose);
        for (unsigned char byte : bytes) mark = (mark ^ byte) * 1099511628211ull;
    }
    return mark;
}

void testDemoOnLooseArm() {
    test("loose arm: the demo recording played on it throws nothing about");
    const std::vector<Sample> samples = samplesOf(TEST_DEMO);
    CHECK(samples.size() > 5000);
    ArmScene scene(samples[0].angles, kArmMotors, true, armFiles().arm.robot, true, Motion::Free);
    size_t next = 1;
    double tippedAt = -1, topSpeed = 0, shoulderAtTipping = 0, movedWhileUpright = 0, slidBeforeTipping = 0;
    while (scene.world.seconds() < samples.back().seconds) {
        const double now = scene.world.seconds();
        while (next + 1 < samples.size() && samples[next].seconds < now) ++next;
        const Sample &a = samples[next - 1], &b = samples[next];
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double speed = (b.angles[joint] - a.angles[joint]) / (b.seconds - a.seconds);
            scene.world.setGoal(scene.hinge(k), {a.angles[joint] + speed * (now - a.seconds), speed});
        }
        scene.world.step();
        if (leanDegrees(scene) < 1 && tippedAt < 0) movedWhileUpright = baseMovedMetres(scene);
        if (tippedAt < 0 && leanDegrees(scene) > 30) {
            tippedAt = scene.world.seconds(), shoulderAtTipping = scene.world.angle(scene.hinge(1)) / kRadiansPerDegree, slidBeforeTipping = movedWhileUpright;
        }
        topSpeed = std::max(topSpeed, length(scene.world.velocity(scene.arm.base)));
    }
    std::printf("      it tipped at %.1f of %.1f s with the shoulder at %.0f degrees, having slid %.1f mm; at the end it leans by %.0f degrees,"
                " %.0f mm from its place; its base went at most %.1f m/s\n", tippedAt, samples.back().seconds, shoulderAtTipping, slidBeforeTipping * 1000,
                leanDegrees(scene), baseMovedMetres(scene) * 1000, topSpeed);
    CHECK_MSG(topSpeed < 3, number(topSpeed));
}

}

void lookAtTouches(const World& world) {
    static volatile size_t seen = 0;
    seen = seen + touchesOf(world, std::vector<BodyOwner>(world.bodyCount()), {world, {0.5, -0.8, 0.6}}).size();
}

namespace {
void testArmThatTouchesNothing() {
    test("loose arm: one that touches nothing, fixed or loose, falling or not, moves to the last bit as it always did");
    uint64_t mark = 14695981039346656037ull;
    for (Motion base : {Motion::Still, Motion::Free}) {
        for (double gravity : {kGravity, 0.0}) {
            World world(Settings{{0, 0, -gravity}, true});
            addArm(world, armFiles().arm.robot, armFiles().pieces, {armFiles().onFloor.position, turnAlong({0.7, 0.3, 0.2})},
                   modelAngles({-40, 45, -30, 30, 0, 45}), kArmMotors, base);
            Random random(5);
            size_t touches = 0;
            for (long i = 0; i < stepsIn(3.5); ++i) {
                for (int hinge = 0; i % 160 == 0 && hinge < world.hingeCount(); ++hinge) world.setGoal(hinge, {random.between(-1.5, 1.5), 0});
                world.step();
                touches += world.touches().size();
            }
            CHECK(touches == 0);
            mark = markOf(world, mark);
        }
    }
    std::printf("      its mark is %llu\n", static_cast<unsigned long long>(mark));
#ifdef _WIN32
    CHECK(mark == 16177187334009904512ull);
#endif
}

}

uint64_t markOfHinges(bool readsTouches) {
    uint64_t mark = 14695981039346656037ull;
    for (Motion base : {Motion::Still, Motion::Free}) {
        for (const auto& [gravity, height] : {std::pair(kGravity, 0.0), std::pair(kGravity, 0.4), std::pair(0.0, 1.0)}) {
            World world(Settings{{0, 0, -gravity}, true});
            world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
            const physics::Pose at{Vec3{0, 0, height} + armFiles().onFloor.position, height > 0 ? turnAlong({0.7, 0.3, 0.2}) : Quat{}};
            addArm(world, armFiles().arm.robot, armFiles().pieces, at, modelAngles({-40, 45, -30, 30, 0, 45}), kArmMotors, base);
            for (int i = 0; i < 6; ++i) {
                world.add(bodyOf(box({0.04, 0.04, 0.04}), {{0.36, -0.1 + 0.045 * i, 0.02 + height}, {}}, physicsOf(kWood)));
            }
            Random random(5);
            for (long i = 0; i < stepsIn(4); ++i) {
                for (int hinge = 0; i % 160 == 0 && hinge < world.hingeCount(); ++hinge) {
                    world.setGoal(hinge, {random.between(-1.5, 1.5), 0});
                }
                world.step();
                if (readsTouches) lookAtTouches(world);
            }
            mark = markOf(world, mark);
        }
    }
    return mark;
}

void testLooseHinges() {
    testTumbling();
    testLooseFormulas();
}

void testLooseArm() {
    testArmThatTouchesNothing();
    testLooseArmInAir();
    testStanding();
    testTipping();
    testArmOnSlope();
    testQuickMoves();
    testDropping();
    testArmsTogether();
    testHolding();
    testSamenessOfLoose();
    testDemoOnLooseArm();
}

int timeLooseArms() {
    const int kRepetitions = 5;
    const double kSlowestAllowedMs = 2;
    std::printf("\nThree loose arms, all awake, as above.\n");
    struct Placement {
        double x, y, up, turnDegrees;
    };
    struct Scene {
        const char* name;
        double seconds, gravity;
        std::vector<Placement> arms;
        std::function<std::vector<double>(int arm, double seconds)> angles;
        double tableHeight = 0;
        bool hasBoxes = false;
        bool beginsInside = false;
    };
    const std::vector<Sample> demo = samplesOf(TEST_DEMO);
    const std::vector<double> folded = modelJointsFor(armFiles().arm, kFoldedPose);
    const auto swinging = [](std::vector<double> degrees, std::vector<double> sweep) {
        return [degrees, sweep](int, double seconds) {
            std::vector<double> now = degrees;
            for (int k = 0; k < kJointCount; ++k) now[k] += sweep[k] * std::sin(seconds * M_PI / 2);
            return modelAngles(now);
        };
    };
    const auto firstPlaysDemo = [&demo](std::vector<double> others) {
        return [&demo, others](int arm, double seconds) { return arm == 0 ? anglesAt(demo, seconds) : others; };
    };
    const auto around = [](double fromMiddle) {
        std::vector<Placement> arms;
        for (int i = 0; i < 3; ++i) {
            const double turn = 2 * M_PI * i / 3;
            arms.push_back({-fromMiddle * std::cos(turn), -fromMiddle * std::sin(turn), 0, 120.0 * i});
        }
        return arms;
    };
    const auto fallingOver = swinging({0, 10, -30, 20, 0, 30}, {30, 40, 0, 30, 0, 30});
    const std::vector<Placement> sideBySide{{-0.1, 0, 0.2, 0}, {-0.1, 0.16, 0.2, 0}, {-0.1, -0.16, 0.2, 0}};
    const std::vector<Placement> oneBehind{{-0.2, 0, 0.2, 0}, {0.08, 0.075, 0.2, 0}, {0.08, -0.075, 0.2, 0}};
    const std::vector<Placement> oneOverAnother{{-0.21756, -0.04949, 0.23534, 0}, {-0.25, -0.37, 0, 0}, {-0.23, -0.07, 0, 0}};
    const std::vector<double> asSaved{0.02762, -1.776303, 1.556909, 1.408927, 1.769299, 0, 0.103199};
    const Scene scenes[] = {
        {"stand and turn around ten boxes", 8, kGravity, around(0.3), swinging({0, -60, 0, 30, 0, 0}, {60, 0, 0, 0, 0, 0}), 0, true},
        {"fall over, inside each other at first", 8, kGravity, around(0.3), fallingOver, 0, true, true},
        {"fall over onto the boxes", 8, kGravity, around(0.41), fallingOver, 0, true},
        {"fall onto them and each other", 8, kGravity, around(0.35), swinging({0, -30, -75, -5, 0, 30}, {30, 90, 30, 30, 40, 30}), 0, true},
        {"stand side by side on a table", 8, kGravity, sideBySide, [&](int, double) { return folded; }, 0.2},
        {"the same, one plays the demo", 45, kGravity, sideBySide, firstPlaysDemo(folded), 0.2},
        {"the demo with two arms in the way", 45, kGravity, oneBehind, firstPlaysDemo(folded), 0.2},
        {"the demo on top of another arm", 45, 24.8, oneOverAnother, firstPlaysDemo(asSaved)},
    };
    bool areFast = true;
    for (const Scene& scene : scenes) {
        std::vector<double> milliseconds(std::lround(scene.seconds * 60), 1e300);
        double slowestOfFirstRun = 0;
        size_t touches = 0;
        bool isInside = false, meetsBox = false, meetsArm = false;
        for (int repetition = 0; repetition < kRepetitions; ++repetition) {
            World world(Settings{{0, 0, -scene.gravity}, false});
            world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
            if (scene.tableHeight > 0) {
                world.add(bodyOf(box({0.8, 0.8, scene.tableHeight}), {{0, 0, scene.tableHeight / 2}, {}}, physicsOf(kTableTop), Motion::Still));
            }
            std::vector<int> armOf(world.bodyCount(), -1);
            std::vector<ArmInWorld> arms;
            for (const Placement& at : scene.arms) {
                const int arm = static_cast<int>(arms.size());
                const physics::Pose base{Vec3{at.x, at.y, at.up} + armFiles().onFloor.position, turnAlong({0, 0, at.turnDegrees * kRadiansPerDegree})};
                arms.push_back(addArm(world, armFiles().arm.robot, armFiles().pieces, base, scene.angles(arm, 0), kArmMotors, Motion::Free));
                armOf.resize(world.bodyCount(), arm);
            }
            const int firstBox = world.bodyCount();
            for (int i = 0; scene.hasBoxes && i < 10; ++i) {
                const Vec3 at{0.045 * (i % 3) - 0.045, 0.045 * (i / 3 % 3) - 0.045, 0.02 + 0.041 * (i / 9)};
                world.add(bodyOf(box({0.04, 0.04, 0.04}), {at, {}}, physicsOf(kWood)));
            }
            armOf.resize(world.bodyCount(), -1);
            for (size_t frame = 0; frame < milliseconds.size(); ++frame) {
                const auto start = std::chrono::steady_clock::now();
                for (size_t arm = 0; arm < arms.size(); ++arm) {
                    const std::vector<double> goals = scene.angles(static_cast<int>(arm), frame / 60.0);
                    for (size_t joint = 0; joint < goals.size(); ++joint) {
                        if (arms[arm].hingeOfJoint[joint] >= 0) world.setGoal(arms[arm].hingeOfJoint[joint], {goals[joint], 0});
                    }
                }
                for (long i = stepsIn(1.0 / 60); i > 0; --i) world.step();
                const double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                milliseconds[frame] = std::min(milliseconds[frame], elapsedMs);
                if (repetition > 0) continue;
                slowestOfFirstRun = std::max(slowestOfFirstRun, elapsedMs), touches = std::max(touches, world.touches().size());
                for (const Touch& touch : world.touches()) {
                    const int armA = armOf[touch.bodyA], armB = armOf[touch.bodyB];
                    const bool areArms = armA >= 0 && armB >= 0 && armA != armB;
                    const bool areArmAndBox = (armA >= 0 && touch.bodyB >= firstBox) || (armB >= 0 && touch.bodyA >= firstBox);
                    meetsArm |= areArms, meetsBox |= areArmAndBox;
                    isInside |= frame == 0 && (areArms || areArmAndBox) && touch.gapMetres < -0.002;
                }
            }
        }
        const double slowestAt = (std::max_element(milliseconds.begin(), milliseconds.end()) - milliseconds.begin()) / 60.0;
        const auto tooSlowPictures = std::count_if(milliseconds.begin(), milliseconds.end(), [&](double elapsedMs) { return elapsedMs >= kSlowestAllowedMs; });
        std::sort(milliseconds.begin(), milliseconds.end());
        std::printf("%38s %6.3f %10.3f %10.3f %10.2f %14.3f   (%zu touches%s%s; %d of %zu over %.0f ms)\n", scene.name,
                    milliseconds[milliseconds.size() / 2], milliseconds[milliseconds.size() * 99 / 100], milliseconds.back(), slowestAt, slowestOfFirstRun, touches,
                    meetsArm ? ", arm on arm" : "", meetsBox ? ", arm on box" : "", static_cast<int>(tooSlowPictures), milliseconds.size(), kSlowestAllowedMs);
        if (isInside != scene.beginsInside) std::printf("%38s begins inside another thing, or does no longer\n", ""), areFast = false;
        if (!scene.beginsInside) areFast &= milliseconds.back() < kSlowestAllowedMs;
    }
    return areFast ? 0 : 1;
}
