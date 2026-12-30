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
    const Vec3 inertia{kg * (ySquared + zSquared) / 12, kg * (xSquared + zSquared) / 12,
                       kg * (xSquared + ySquared) / 12};
    return {kg, centre, {{inertia.x, 0, 0}, {0, inertia.y, 0}, {0, 0, inertia.z}}};
}

void stepFor(World& world, double seconds) {
    for (long i = stepsIn(seconds); i > 0; --i) world.step();
}

double degreesFromUpright(const Pose& pose) {
    return std::acos(std::min(mat3Of(pose.turn).z.z, 1.0)) / kRadiansPerDegree;
}

double fastestJointOf(const World& world) {
    double fastest = 0;
    for (int hinge = 0; hinge < world.hingeCount(); ++hinge) {
        fastest = std::max(fastest, std::fabs(world.turningSpeed(hinge)));
    }
    return fastest;
}

double deepestTouchOf(const World& world) {
    double deepestMetres = 0;
    for (const Touch& touch : world.touches()) deepestMetres = std::max(deepestMetres, -touch.gapMetres);
    return deepestMetres;
}

void setRandomGoals(World& world, Random& random, double farthestRadians) {
    for (int hinge = 0; hinge < world.hingeCount(); ++hinge) {
        world.setGoal(hinge, {random.between(-farthestRadians, farthestRadians), 0});
    }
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
        const Vec3 centre = pose.position + turn * mass.centre, velocity = world.velocity(body);
        const Vec3 spinInBody = intoAxesOf(turn, world.spin(body)), spinMomentumInBody = mass.inertia * spinInBody;
        const Vec3 orbitalMomentum = cross(centre - totals.centre, velocity * mass.kg);
        totals.angularMomentum = totals.angularMomentum + orbitalMomentum + turn * spinMomentumInBody;
        const double kineticEnergy = (mass.kg * dot(velocity, velocity) + dot(spinInBody, spinMomentumInBody)) / 2;
        const double potentialEnergy = -mass.kg * dot(world.settings().gravity, centre);
        totals.energy += kineticEnergy + potentialEnergy;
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
        base.velocity = velocity;
        base.spin = spin;
        const int baseBody = add(base);
        for (int side : {-1, 1}) hangTwoRodsOn(baseBody, side, jointSpeed);
    }
    double widestHingeGap() const {
        double widest = 0;
        for (const HingePlan& plan : plans) {
            const Pose a = world.pose(plan.bodyA) * plan.hingeInA, b = world.pose(plan.bodyB) * plan.hingeInB;
            const double apart = length(a.position - b.position);
            const double tilted = length(cross(mat3Of(a.turn).z, mat3Of(b.turn).z));
            widest = std::max({widest, apart, tilted});
        }
        return widest;
    }
    Totals totals() const { return totalsOf(world, bodiesWithMass); }

private:
    int add(const BodyPlan& plan) {
        bodiesWithMass.push_back({world.add(plan), *plan.mass});
        return bodiesWithMass.back().body;
    }
    void hangTwoRodsOn(int parent, int side, double jointSpeed) {
        const double kRodLength = 0.12;
        for (int i = 0; i < 2; ++i) {
            const bool isOuter = i == 1;
            const Vec3 pieceOutOfTheWay{0, 0, 10.0 * side * (i + 1)};
            BodyPlan rod;
            rod.mass = massOfBox(0.1 + 0.02 * i, {kRodLength, 0.03, 0.02}, {kRodLength / 2, 0, 0});
            rod.pieces = {{box({0.001, 0.001, 0.001}), {pieceOutOfTheWay, {}}, {}}};
            const Quat axisTurn = isOuter ? Quat{} : kHingeAboutY;
            const Vec3 placeOnParent = isOuter ? Vec3{kRodLength, 0, 0} : Vec3{0.05 * side, 0.02, 0};
            HingePlan hinge;
            hinge.bodyA = parent;
            hinge.bodyB = add(rod);
            hinge.hingeInA = {placeOnParent, turnAlong({0, 0, side < 0 ? M_PI : 0}) * axisTurn};
            hinge.hingeInB = {{}, axisTurn};
            hinge.angle = 0.4 + 0.3 * i;
            hinge.speed = jointSpeed * (side + i);
            CHECK(world.addHinge(hinge) == static_cast<int>(plans.size()));
            plans.push_back(hinge);
            parent = hinge.bodyB;
        }
    }
};

void checkTumbling(double gravity, double jointSpeed) {
    Tumbler tumbler({0, 0, -gravity}, {1, -2, 3}, {2, 5, -3}, jointSpeed);
    const Totals start = tumbler.totals();
    const double kineticEnergyAtStart = start.energy - start.kg * gravity * start.centre.z;
    double widestGap = 0, pathError = 0, momentumError = 0, angularMomentumError = 0, energyError = 0;
    for (long i = stepsIn(5); i > 0; --i) {
        tumbler.world.step();
        const double t = tumbler.world.seconds();
        const Totals now = tumbler.totals();
        const Vec3 fallVelocity{0, 0, -gravity * t};
        const Vec3 drifted = start.momentum * (t / start.kg), fallen = fallVelocity * (t / 2);
        const Vec3 offPath = now.centre - start.centre - drifted - fallen;
        const Vec3 offMomentum = now.momentum - start.momentum - fallVelocity * start.kg;
        const double offAngularMomentum = length(now.angularMomentum - start.angularMomentum);
        widestGap = std::max(widestGap, tumbler.widestHingeGap());
        pathError = std::max(pathError, length(offPath));
        momentumError = std::max(momentumError, length(offMomentum) / length(start.momentum));
        angularMomentumError = std::max(angularMomentumError, offAngularMomentum / length(start.angularMomentum));
        energyError = std::max(energyError, std::fabs(now.energy - start.energy) / kineticEnergyAtStart);
    }
    CHECK_MSG(widestGap < 1e-9, "a hinge opened by " + number(widestGap));
    CHECK_MSG(pathError < 1e-9, "its middle is " + number(pathError) + " m off");
    CHECK_MSG(momentumError < 1e-10, "its momentum is off by a share of " + number(momentumError));
    CHECK_MSG(angularMomentumError < 1e-10,
              "its turning momentum is off by a share of " + number(angularMomentumError));
    CHECK_MSG(energyError < 0.01, "its energy is off by a share of " + number(energyError));
    std::printf("      off by %.1e m, %.1e and %.1e of the momenta, %.1e of the energy\n", pathError, momentumError,
                angularMomentumError, energyError);
}

void testTumbling() {
    test("loose: what tumbles in the air on hinges keeps its momentum and turning momentum, and falls as a stone does");
    for (double gravity : {0.0, kGravity}) {
        for (double jointSpeed : {0.0, 6.0}) checkTumbling(gravity, jointSpeed);
    }
}

Motor someMotor() {
    Motor motor;
    motor.volts = 6;
    motor.torquePerVolt = 0.25;
    motor.speedPerVolt = 0.7;
    motor.rotorInertia = 0.03;
    motor.drivePerRadian = 25;
    motor.drivePerRadianPerSecond = 1.5;
    return motor;
}

void testWheelTurnsItsBase() {
    test("loose: a motor that turns a wheel turns what holds it the other way, by the share of their inertias");
    const double kBaseKg = 0.2;
    for (double wheelKg : {0.05, 0.2, 1.0}) {
        World world(Settings{{}, false});
        const Vec3 size{0.1, 0.1, 0.02};
        BodyPlan base = bodyOf(box(size), {}), wheel = bodyOf(box(size), {});
        base.mass = massOfBox(kBaseKg, size, {});
        wheel.mass = massOfBox(wheelKg, size, {});
        HingePlan axle;
        axle.bodyA = world.add(base);
        axle.bodyB = world.add(wheel);
        axle.hingeInA.position = {0, 0, 0.03};
        axle.motor = someMotor();
        const int hinge = world.addHinge(axle);
        world.setGoal(hinge, {1, 0});
        stepFor(world, 3);
        const Quat baseTurn = world.pose(axle.bodyA).turn;
        const double baseTurned = 2 * std::atan2(baseTurn.z, baseTurn.w);
        const double expectedTurned = -world.angle(hinge) * wheelKg / (wheelKg + kBaseKg);
        CHECK_NEAR(world.angle(hinge), 1, 1e-3);
        CHECK_NEAR(baseTurned / expectedTurned, 1, 1e-6);
        CHECK_VEC(world.velocity(axle.bodyA), Vec3{}, 1e-12);
    }
}

struct Swinging {
    int rises = 0;
    double meanPeriod = 0;
};
Swinging watchSwinging(World& world, int hinge, double seconds) {
    double angleBefore = world.angle(hinge), firstRise = -1, lastRise = -1;
    Swinging result;
    for (long i = stepsIn(seconds); i > 0; --i) {
        world.step();
        const double angleNow = world.angle(hinge);
        if (angleBefore < 0 && angleNow >= 0) {
            lastRise = world.seconds() - kStep * angleNow / (angleNow - angleBefore);
            if (firstRise < 0) firstRise = lastRise;
            ++result.rises;
        }
        angleBefore = angleNow;
    }
    result.meanPeriod = (lastRise - firstRise) / (result.rises - 1);
    return result;
}

void testPendulumOnCart() {
    test("loose: a pendulum on a cart that slides without friction swings with the period of the formula");
    const double kRodKg = 0.2, kRodLength = 0.2, kLever = kRodLength / 2;
    for (double cartKg : {0.1, 0.5, 5.0}) {
        World world(Settings{{0, 0, -kGravity}, false});
        Material smooth;
        smooth.friction = 0;
        world.add(bodyOf(floorBelow(), {}, smooth, Motion::Still));
        const Vec3 cartSize{0.4, 0.2, 0.04}, rodSize{0.02, 0.02, kRodLength};
        const double cartHeight = cartSize.z / 2;
        BodyPlan cart = bodyOf(box(cartSize), {{0, 0, cartHeight}, {}}, smooth);
        cart.mass = massOfBox(cartKg, cartSize, {});
        const Vec3 pieceBesideCart{0, 5, 5};
        BodyPlan rod;
        rod.pieces = {{box({0.001, 0.001, 0.001}), {pieceBesideCart, {}}, smooth}};
        rod.mass = massOfBox(kRodKg, rodSize, {0, 0, -kLever});
        HingePlan pin;
        pin.bodyA = world.add(cart);
        pin.bodyB = world.add(rod);
        pin.hingeInA.turn = kHingeAboutY;
        pin.hingeInB.turn = kHingeAboutY;
        pin.angle = 0.05;
        const int hinge = world.addHinge(pin);

        const double inertiaAboutPin = rod.mass->inertia.y.y + kRodKg * kLever * kLever;
        const double inertiaTheCartGivesWayTo = kRodKg * kLever * kRodKg * kLever / (cartKg + kRodKg);
        const double restoringTorquePerRadian = kRodKg * kGravity * kLever;
        const double inertia = inertiaAboutPin - inertiaTheCartGivesWayTo;
        const double period = 2 * M_PI * std::sqrt(inertia / restoringTorquePerRadian);

        const Swinging swinging = watchSwinging(world, hinge, 10.5 * period);
        CHECK(swinging.rises >= 9);
        CHECK_NEAR(swinging.meanPeriod / period, 1, 0.01);
        CHECK_NEAR(world.pose(pin.bodyA).position.z, cartHeight, 0.0001);
        std::printf("      %.1f kg: %.4f s and not %.4f s\n", cartKg, swinging.meanPeriod, period);
    }
}

void testSleeperOnHeldBase() {
    test("loose: what lay asleep on a base falls when that is held somewhere else, and all goes on when it is let go");
    World world;
    world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
    const int base = world.add(bodyOf(box({0.2, 0.2, 0.1}), {{0, 0, 0.05}, {}}));
    const int rod = world.add(bodyOf(box({0.02, 0.02, 0.1}), {}));
    HingePlan pin;
    pin.bodyA = base;
    pin.bodyB = rod;
    pin.hingeInA = {{0.15, 0, 0.1}, kHingeAboutY};
    pin.hingeInB = {{0, 0, 0.05}, kHingeAboutY};
    world.addHinge(pin);
    const int lying = world.add(bodyOf(box({0.05, 0.05, 0.05}), {{0, 0, 0.125}, {}}));
    stepFor(world, 20);
    CHECK(world.isAsleep(lying) && world.isAsleep(base) && world.isAsleep(rod));
    CHECK_NEAR(world.pose(lying).position.z, 0.125, 1e-4);
    world.holdAt(base, {{1, 0, 0.5}, {}});
    stepFor(world, 1);
    CHECK_NEAR(world.pose(lying).position.z, 0.025, 1e-4);
    CHECK_VEC(world.pose(base).position, (Vec3{1, 0, 0.5}), 1e-12);
    CHECK_NEAR(world.pose(rod).position.x, 1.15, 0.06);
    world.letGo(base);
    stepFor(world, 1);
    CHECK_MSG(world.pose(base).position.z < 0.2, number(world.pose(base).position.z));
}

const std::vector<double> kFolded;

std::vector<double> anglesOf(const std::vector<double>& degrees) {
    return degrees == kFolded ? modelJointsFor(armFiles().arm, kFoldedPose) : modelAngles(degrees);
}

ArmScene looseArm(const std::vector<double>& degrees, bool letsThingsSleep = false,
                  const Robot& robot = armFiles().arm.robot) {
    return ArmScene(anglesOf(degrees), kArmMotors, letsThingsSleep, robot, true, Motion::Free);
}

ArmInWorld addLooseArm(World& world, const Pose& base, const std::vector<double>& angles) {
    return addArm(world, armFiles().arm.robot, armFiles().pieces, base, angles, kArmMotors, Motion::Free);
}

void addFloor(World& world) { world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still)); }

double baseMovedMetres(const ArmScene& scene) {
    return length(scene.world.pose(scene.arm.base).position - armFiles().onFloor.position);
}
double leanDegrees(const ArmScene& scene) { return degreesFromUpright(scene.world.pose(scene.arm.base)); }

std::vector<BodyWithMass> bodiesWithMassOf(const ArmInWorld& arm) {
    const Robot& robot = armFiles().arm.robot;
    std::vector<Pose> linkInBody(robot.links.size());
    for (const Joint& joint : robot.joints) {
        if (joint.type == JointType::Fixed) linkInBody[joint.child] = linkInBody[joint.parent] * poseOf(joint.origin);
    }
    std::map<int, Mass> masses;
    for (size_t link = 0; link < robot.links.size(); ++link) {
        Mass& mass = masses[arm.bodyOfLink[link]];
        if (robot.links[link].mass.kg > 0) mass = combined(mass, movedBy(robot.links[link].mass, linkInBody[link]));
    }
    std::vector<BodyWithMass> bodies;
    for (const auto& [body, mass] : masses) bodies.push_back({body, mass});
    return bodies;
}

struct TippingLimits {
    double marginMetres = 0, lowerAngle = 0, upperAngle = 0;

    double nearestTo(double angle) const { return angle - lowerAngle < upperAngle - angle ? lowerAngle : upperAngle; }
};
TippingLimits tippingLimitsFromScript(const ArmScene& scene, double loadKg, int hinge) {
    std::string command = "\"" TEST_PYTHON "\" \"" TEST_ARM_TIPPING "\" \"" TEST_URDF "\"";
    command += " " + number(loadKg) + " " + number(hinge);
    for (int i = 0; i < kJointCount; ++i) command += " " + number(scene.world.angle(i));
    TippingLimits limits;
    FILE* const script = popen(command.c_str(), "r");
    CHECK(script && std::fscanf(script, "%lf %lf %lf", &limits.marginMetres, &limits.lowerAngle,
                                &limits.upperAngle) == 3);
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
        const ArmInWorld arm = addLooseArm(world, {}, modelAngles({0, -60, 0, 30, 0, 0}));
        const std::vector<BodyWithMass> bodiesWithMass = bodiesWithMassOf(arm);
        const Totals start = totalsOf(world, bodiesWithMass);
        Random random(3);
        double pathError = 0, largestAngularMomentum = 0, fastestJoint = 0;
        int stepsWithTouches = 0;
        for (long i = 0; i < stepsIn(seconds); ++i) {
            if (i % 120 == 0) setRandomGoals(world, random, 1.8);
            world.step();
            const double t = world.seconds();
            const Totals now = totalsOf(world, bodiesWithMass);
            const Vec3 fallen{0, 0, -gravity * t * t / 2};
            stepsWithTouches += !world.touches().empty();
            pathError = std::max(pathError, length(now.centre - start.centre - fallen));
            largestAngularMomentum = std::max(largestAngularMomentum, length(now.angularMomentum));
            fastestJoint = std::max(fastestJoint, fastestJointOf(world));
        }
        CHECK_MSG(pathError < 1e-9, "its middle is " + number(pathError) + " m off");
        CHECK_MSG(largestAngularMomentum < 1e-11, "it turns with " + number(largestAngularMomentum) + " kg m2/s");
        CHECK_MSG(fastestJoint > 2, "its motors only turned with " + number(fastestJoint));
        CHECK_MSG(stepsWithTouches > 20, "its links hit each other in " + number(stepsWithTouches) + " steps");
        std::printf("      after %.0f s its middle is %.1e m off, its turning momentum %.1e kg m2/s; its links hit each other in %d steps\n",
                    seconds, pathError, largestAngularMomentum, stepsWithTouches);
    }
}

double fastestLinkOf(const ArmScene& scene) {
    const double kSpinLeverMetres = 0.1;
    double fastest = 0;
    for (int body : scene.arm.bodyOfLink) {
        if (body < 0) continue;
        const double speed = length(scene.world.velocity(body)) + kSpinLeverMetres * length(scene.world.spin(body));
        fastest = std::max(fastest, speed);
    }
    return fastest;
}

void checkStandsStill(const std::vector<double>& degrees, bool letsThingsSleep) {
    ArmScene scene = looseArm(degrees, letsThingsSleep);
    const double kSecondsToSag = 2;
    scene.run(kSecondsToSag);
    const Pose settled = scene.world.pose(scene.arm.base);
    std::vector<double> settledAngles;
    for (int hinge = 0; hinge < kJointCount; ++hinge) settledAngles.push_back(scene.world.angle(hinge));
    const double marginMetres = tippingLimitsFromScript(scene, 0, 1).marginMetres;
    CHECK_MSG(marginMetres > 0.005,
              "the script says that it stands with " + number(marginMetres * 1000) + " mm to spare");
    double topSpeed = 0, asleepAt = -1;
    for (long i = stepsIn(60 - kSecondsToSag); i > 0; --i) {
        scene.world.step();
        topSpeed = std::max(topSpeed, fastestLinkOf(scene));
        if (asleepAt < 0 && scene.world.isAsleep(scene.arm.base)) asleepAt = scene.world.seconds();
    }
    double farthestJointTurn = 0;
    for (int hinge = 0; hinge < kJointCount; ++hinge) {
        farthestJointTurn = std::max(farthestJointTurn, std::fabs(scene.world.angle(hinge) - settledAngles[hinge]));
    }
    const Pose end = scene.world.pose(scene.arm.base);
    const double movedAtFirst = length(settled.position - armFiles().onFloor.position);
    const double creptMetres = length(end.position - settled.position);
    const double creptRadians = length(rotationVectorBetween(settled.turn, end.turn));
    std::printf("      %.0f mm to spare: went %.4f mm at first, crept %.6f mm, %.1e rad, joints %.1e rad, at most %.1e m/s, asleep at %.1f s\n",
                marginMetres * 1000, movedAtFirst * 1000, creptMetres * 1000, creptRadians, farthestJointTurn, topSpeed,
                asleepAt);
    CHECK_MSG(baseMovedMetres(scene) < 0.0005, "it went " + number(baseMovedMetres(scene) * 1000) + " mm");
    CHECK_MSG(creptMetres < 0.00001 && creptRadians < 0.0001, "it crept " + number(creptMetres * 1000) + " mm");
    CHECK_MSG(leanDegrees(scene) < 0.1, number(leanDegrees(scene)));
    CHECK_MSG(topSpeed < 0.001, "it shook with " + number(topSpeed) + " m/s");
    CHECK(!letsThingsSleep || (asleepAt > 0 && asleepAt < 5));
}

void testStanding() {
    test("loose arm: folded and in four other poses it stands a minute without creeping, shaking or tipping, and falls asleep");
    const std::vector<std::vector<double>> posesThatStand = {
        kFolded,
        {0, -30, -75, -5, 0, 0},
        {-100, -60, 0, 30, 0, 0},
        {100, -90, 80, 40, 0, 0},
        {-80, -60, 20, 60, 45, 60}};
    for (const std::vector<double>& degrees : posesThatStand) {
        for (bool letsThingsSleep : {false, true}) checkStandsStill(degrees, letsThingsSleep);
    }
}

double degreesOffScriptWhenTipping(double loadKg, double panDegrees, int direction) {
    const double kDegreesPerSecond = 1, kTippedDegrees = 0.1, kStartLiftDegrees = -22;
    const std::string caseName =
        number(loadKg * 1000) + " g, turned by " + number(panDegrees) + (direction > 0 ? ", forward: " : ", back: ");
    ArmScene scene = looseArm({panDegrees, kStartLiftDegrees, -75, -5, 0, 0}, false,
                              loadKg > 0 ? robotHolding(loadKg) : armFiles().arm.robot);
    World& world = scene.world;
    const int liftHinge = scene.hinge(1);
    scene.run(2);
    CHECK_MSG(leanDegrees(scene) < kTippedDegrees / 10, caseName + "it leans before it reaches out");

    const double startAngle = kStartLiftDegrees * kRadiansPerDegree;
    const double liftSpeed = direction * kDegreesPerSecond * kRadiansPerDegree;
    const double beganAt = world.seconds();
    while (leanDegrees(scene) < kTippedDegrees && world.seconds() < beganAt + 80 / kDegreesPerSecond) {
        world.setGoal(liftHinge, {startAngle + liftSpeed * (world.seconds() - beganAt), liftSpeed});
        world.step();
    }
    const double tippedAt = world.angle(liftHinge);
    const double expectedAt = tippingLimitsFromScript(scene, loadKg, liftHinge).nearestTo(tippedAt);
    const double degreesLate = (tippedAt - expectedAt) * direction / kRadiansPerDegree;
    CHECK_MSG(leanDegrees(scene) >= kTippedDegrees, caseName + "it did not tip");
    CHECK_MSG(std::fabs(degreesLate) < 1, caseName + "it tipped " + number(degreesLate) + " degrees late");
    std::printf("      %stips at %.2f degrees, the script says %.2f\n", caseName.c_str(), tippedAt / kRadiansPerDegree,
                expectedAt / kRadiansPerDegree);

    world.setGoal(liftHinge, {tippedAt, 0});
    scene.run(3);
    CHECK_MSG(leanDegrees(scene) > 45, caseName + "it only leans by " + number(leanDegrees(scene)));
    return std::fabs(degreesLate);
}

void testTipping() {
    test("loose arm: reaching out slowly it tips within 1 degree of where the script says that its middle leaves its base");
    double largestError = 0;
    for (double loadKg : {0.0, 0.05, 0.15}) {
        for (double panDegrees : {0.0, 90.0, -35.0}) {
            for (int direction : {1, -1}) {
                largestError = std::max(largestError, degreesOffScriptWhenTipping(loadKg, panDegrees, direction));
            }
        }
    }
    std::printf("      off by at most %.2f degrees\n", largestError);
}

double slideDownSlope(const PartMaterial& material, double headingDegrees, double slopeDegrees, double fromSecond,
                      double toSecond) {
    World world(Settings{{0, 0, -kGravity}, false});
    const Quat slope = turnAlong(Vec3{0, 1, 0} * (slopeDegrees * kRadiansPerDegree));
    const Mat3 slopeAxes = mat3Of(slope);
    world.add(bodyOf(box({6, 6, 0.1}), {slopeAxes.z * -0.05, slope}, physicsOf(material), Motion::Still));
    const Quat heading = turnAlong({0, 0, headingDegrees * kRadiansPerDegree});
    const Pose start{slopeAxes.z * armFiles().onFloor.position.z, slope * heading};
    const ArmInWorld arm = addLooseArm(world, start, anglesOf(kFolded));
    const auto runTo = [&](double seconds) {
        while (world.seconds() < seconds - kStep / 2) world.step();
        return world.pose(arm.base);
    };
    const Pose from = runTo(fromSecond), to = runTo(toSecond);
    const double tiltFromSlope = std::acos(std::min(dot(mat3Of(to.turn).z, slopeAxes.z), 1.0));
    CHECK_MSG(tiltFromSlope < 0.02, "it tipped on " + std::string(material.name));
    return dot(to.position - from.position, slopeAxes.x);
}

void checkSlidesAtFrictionAngle(const PartMaterial& material, double headingDegrees) {
    const double friction = frictionBetween(physicsOf(kPlastic), physicsOf(material));
    const double slipDegrees = std::atan(friction) / kRadiansPerDegree;
    const double flatter = slipDegrees - 1, steeper = slipDegrees + 1;

    const double kSlideSeconds = 1.5;
    const double slideWhileSagging = slideDownSlope(material, headingDegrees, flatter, 0, 1);
    const double slideBelow = slideDownSlope(material, headingDegrees, flatter, 1, 20);
    const double slideAbove = slideDownSlope(material, headingDegrees, steeper, 0, kSlideSeconds);

    const double steeperRadians = steeper * kRadiansPerDegree;
    const double acceleration = kGravity * (std::sin(steeperRadians) - friction * std::cos(steeperRadians));
    const double expectedSlide = acceleration * kSlideSeconds * kSlideSeconds / 2;

    const std::string caseName = std::string(material.name) + ", turned by " + number(headingDegrees) + ": ";
    std::printf("      %sslides at %.1f degrees: a degree below it %.2f mm at first and then %.4f mm in 19 s, a degree above it"
                " %.1f mm where the formula says %.1f\n",
                caseName.c_str(), slipDegrees, slideWhileSagging * 1000, slideBelow * 1000, slideAbove * 1000,
                expectedSlide * 1000);
    CHECK_MSG(std::fabs(slideWhileSagging) < 0.002 && std::fabs(slideBelow) < 0.0001,
              caseName + "it slid " + number(slideBelow * 1000) + " mm where it should stay");
    CHECK_MSG(std::fabs(slideAbove / expectedSlide - 1) < 0.1,
              caseName + "slid " + number(slideAbove) + " m, formula " + number(expectedSlide));
}

void testArmOnSlope() {
    test("loose arm: on a slope it slides within 1 degree of the angle that its friction gives");
    const double kUphill = 180, kAcross = 90;
    for (const PartMaterial& material : {kTableTop, kWood, kIce}) {
        for (double headingDegrees : {kUphill, kAcross}) checkSlidesAtFrictionAngle(material, headingDegrees);
    }
}

struct SmoothMove {
    double share, sharePerSecond;
};
SmoothMove smoothMoveAt(double now, double seconds) {
    if (seconds == 0) return {1, 0};
    const double timeShare = std::clamp(now / seconds, 0.0, 1.0);
    return {timeShare * timeShare * (3 - 2 * timeShare), 6 * timeShare * (1 - timeShare) / seconds};
}

struct BaseMotion {
    double farthestMetres = 0, largestLeanDegrees = 0;
};
BaseMotion baseMotionDuring(const std::vector<double>& from, const std::vector<double>& to, double seconds) {
    const std::vector<double> start = modelAngles(from), end = modelAngles(to);
    const double kSecondsToSag = 2, kSecondsAfter = 2, kTurnLeverMetres = 0.05;
    ArmScene scene = looseArm(from);
    scene.run(kSecondsToSag);
    const Pose before = scene.world.pose(scene.arm.base);
    BaseMotion motion;
    for (long i = stepsIn(seconds + kSecondsAfter); i > 0; --i) {
        const SmoothMove move = smoothMoveAt(scene.world.seconds() - kSecondsToSag, seconds);
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double distance = end[joint] - start[joint];
            scene.world.setGoal(scene.hinge(k), {start[joint] + distance * move.share, distance * move.sharePerSecond});
        }
        scene.world.step();
        const Pose now = scene.world.pose(scene.arm.base);
        const double moved = length(now.position - before.position), turned = length(rotationVectorBetween(before.turn, now.turn));
        motion.farthestMetres = std::max(motion.farthestMetres, moved + kTurnLeverMetres * turned);
        motion.largestLeanDegrees = std::max(motion.largestLeanDegrees, leanDegrees(scene));
    }
    return motion;
}

void testQuickMoves() {
    test("loose arm: a quick move makes its base slide or rock, a slow one of the same way does not");
    const struct {
        std::string name;
        std::vector<double> from, to;
    } moves[] = {{"turning", {-80, -60, 0, 30, 0, 0}, {80, -60, 0, 30, 0, 0}},
                 {"unfolding", {0, -90, 60, 30, 0, 0}, {0, -30, -75, -5, 0, 0}}};
    for (const auto& [name, from, to] : moves) {
        const BaseMotion quick = baseMotionDuring(from, to, 0), slow = baseMotionDuring(from, to, 6);
        const double quickMillimetres = quick.farthestMetres * 1000, slowMillimetres = slow.farthestMetres * 1000;
        std::printf("      %s at once moves the base by %.1f mm and leans it by %.1f degrees, in 6 s by %.3f mm and %.3f degrees\n",
                    name.c_str(), quickMillimetres, quick.largestLeanDegrees, slowMillimetres, slow.largestLeanDegrees);
        CHECK_MSG(quick.farthestMetres > 0.002, name + ": " + number(quickMillimetres) + " mm");
        CHECK_MSG(slow.farthestMetres < 0.0001 && slow.largestLeanDegrees < 0.05,
                  name + ": " + number(slowMillimetres) + " mm");
    }
}

void testDropping() {
    test("loose arm: thrown down in any way it is not thrown back up, sinks into nothing and comes to rest");
    Random random(11);
    double highestRebound = 0, deepestMetres = 0, latestRest = 0, fastestJoint = 0;
    for (int i = 0; i < 12; ++i) {
        World world;
        addFloor(world);
        const Pose start{{0, 0, 0.6}, i ? turnAlong(random.direction() * random.between(0, M_PI)) : Quat{}};
        const std::vector<double> kUnfolded{30, 40, -30, 20, 0, 30};
        const ArmInWorld arm = addLooseArm(world, start, anglesOf(i % 2 ? kUnfolded : kFolded));
        const std::vector<BodyWithMass> bodiesWithMass = bodiesWithMassOf(arm);
        double lowest = totalsOf(world, bodiesWithMass).centre.z;
        while (!world.isAsleep(arm.base) && world.seconds() < 30) {
            world.step();
            const double height = totalsOf(world, bodiesWithMass).centre.z;
            lowest = std::min(lowest, height);
            highestRebound = std::max(highestRebound, height - lowest);
            deepestMetres = std::max(deepestMetres, deepestTouchOf(world));
            fastestJoint = std::max(fastestJoint, fastestJointOf(world));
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

bool areTouching(const World& world, const ArmInWorld& armA, const ArmInWorld& armB) {
    const auto isOf = [](const ArmInWorld& arm, int body) {
        return std::find(arm.bodyOfLink.begin(), arm.bodyOfLink.end(), body) != arm.bodyOfLink.end();
    };
    const std::vector<Touch> touches = world.touches();
    return std::any_of(touches.begin(), touches.end(), [&](const Touch& touch) {
        return (isOf(armA, touch.bodyA) && isOf(armB, touch.bodyB)) ||
               (isOf(armA, touch.bodyB) && isOf(armB, touch.bodyA));
    });
}

void testArmsTogether() {
    test("loose arm: one falls onto another, they push each other, sink into nothing and come to rest");
    World world;
    addFloor(world);
    const Vec3 onFloor = armFiles().onFloor.position;
    const ArmInWorld standing = addLooseArm(world, {onFloor, {}}, modelAngles({0, -30, -75, -5, 0, 0}));
    const Vec3 behind{-0.3, 0.02, 0};
    const ArmInWorld falling = addLooseArm(world, {behind + onFloor, {}}, modelAngles({0, -25, -75, -5, 0, 0}));
    const auto leanOf = [&](const ArmInWorld& arm) { return degreesFromUpright(world.pose(arm.base)); };
    const auto areAsleep = [&] { return world.isAsleep(standing.base) && world.isAsleep(falling.base); };
    stepFor(world, 2);
    const Vec3 standingBefore = world.pose(standing.base).position;
    CHECK(leanOf(standing) < 0.1 && leanOf(falling) < 0.1);

    const int liftHinge = falling.hingeOfJoint[armFiles().arm.jointMaps[1].modelJoint];
    world.setGoal(liftHinge, {60 * kRadiansPerDegree, 0});
    bool haveMet = false;
    double deepestMetres = 0;
    while (world.seconds() < 25 && !(world.seconds() > 5 && areAsleep())) {
        world.step();
        haveMet = haveMet || areTouching(world, standing, falling);
        deepestMetres = std::max(deepestMetres, deepestTouchOf(world));
    }
    CHECK(haveMet);
    CHECK_MSG(deepestMetres < 0.003, number(deepestMetres));
    CHECK(areAsleep());
    const double standingMoved = length(world.pose(standing.base).position - standingBefore);
    std::printf("      the one that was hit leans by %.0f degrees and went %.0f mm, the other leans by %.0f; at rest after %.1f s\n",
                leanOf(standing), standingMoved * 1000, leanOf(falling), world.seconds());
}

Mat4 gripperByForwardKinematics(const ArmScene& scene) {
    const Arm& arm = armFiles().arm;
    std::vector<double> angles(arm.robot.joints.size());
    for (size_t joint = 0; joint < angles.size(); ++joint) {
        const int hinge = scene.arm.hingeOfJoint[joint];
        if (hinge >= 0) angles[joint] = scene.world.angle(hinge);
    }
    return matrixOf(armFiles().onFloor) * forwardKinematics(arm.robot, angles)[arm.gripperLink];
}

void testHolding() {
    test("loose arm: held it stands still in its place whatever its joints do, and let go it is loose again");
    ArmScene scene = looseArm({0, 0, 0, 0, 0, 0}, true);
    World& world = scene.world;
    const int base = scene.arm.base;
    scene.run(1);
    CHECK_MSG(leanDegrees(scene) > 5, "it falls at once");

    world.holdAt(base, armFiles().onFloor);
    const auto isInPlace = [&] {
        const Pose now = world.pose(base);
        return length(now.position - armFiles().onFloor.position) < 1e-12 && length(rotationVectorBetween(now.turn, {})) < 1e-12;
    };
    CHECK(isInPlace());
    for (int k = 0; k < kGripper; ++k) world.setOnPath(scene.hinge(k), true);
    for (long i = stepsIn(2); i > 0; --i) {
        const double t = world.seconds();
        world.setGoal(scene.hinge(0), {std::sin(8 * t), 8 * std::cos(8 * t)});
        world.step();
    }
    CHECK(isInPlace());
    CHECK(world.velocity(base).x == 0 && world.massKg(base) == 0);
    const Mat4 expected = gripperByForwardKinematics(scene);
    const Mat4 found = matrixOf(world.pose(scene.body("gripper_link")));
    for (int n = 0; n < 12; ++n) CHECK_NEAR(found.at(n / 4, n % 4), expected.at(n / 4, n % 4), 1e-9);

    world.letGo(base);
    for (int k = 0; k < kGripper; ++k) world.setOnPath(scene.hinge(k), false);
    scene.run(2);
    CHECK_MSG(leanDegrees(scene) > 5, "let go it falls again");
}

void testSamenessOfLoose() {
    test("loose arm: the same start gives the same motion to the last bit, also from a saved state");
    const auto armThatHitsBoxes = [] {
        ArmScene scene = looseArm({-40, 45, -30, 30, 0, 45}, true);
        for (int i = 0; i < 4; ++i) {
            const Vec3 place{0.36, -0.1 + 0.045 * i, 0.02};
            scene.world.add(bodyOf(box({0.04, 0.04, 0.04}), {place, {}}, physicsOf(kWood)));
        }
        scene.world.setGoal(scene.hinge(0), {40 * kRadiansPerDegree, 0});
        return scene;
    };
    ArmScene one = armThatHitsBoxes(), two = armThatHitsBoxes();
    one.run(0.7);
    two.run(0.7);
    World resumed = one.world;
    one.run(1.5);
    two.run(1.5);
    stepFor(resumed, 1.5);
    CHECK(haveSamePoses(one.world, two.world) && haveSamePoses(one.world, resumed));
}

void testDemoOnLooseArm() {
    test("loose arm: the demo recording played on it throws nothing about");
    const std::vector<Sample> samples = samplesOf(TEST_DEMO);
    CHECK(samples.size() > 5000);
    ArmScene scene(samples[0].angles, kArmMotors, true, armFiles().arm.robot, true, Motion::Free);
    RecordingGoals recording(samples);
    double tippedAt = -1, topSpeed = 0, shoulderAtTipping = 0, movedWhileUpright = 0;
    while (scene.world.seconds() < samples.back().seconds) {
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            scene.world.setGoal(scene.hinge(k), recording.goalAt(scene.world.seconds(), joint));
        }
        scene.world.step();
        const bool hadTippedBefore = tippedAt >= 0;
        if (!hadTippedBefore && leanDegrees(scene) < 1) movedWhileUpright = baseMovedMetres(scene);
        if (!hadTippedBefore && leanDegrees(scene) > 30) {
            tippedAt = scene.world.seconds();
            shoulderAtTipping = scene.world.angle(scene.hinge(1)) / kRadiansPerDegree;
        }
        topSpeed = std::max(topSpeed, length(scene.world.velocity(scene.arm.base)));
    }
    const double slidBeforeTipping = tippedAt < 0 ? 0 : movedWhileUpright;
    std::printf("      it tipped at %.1f of %.1f s with the shoulder at %.0f degrees, having slid %.1f mm; at the end it leans by %.0f degrees,"
                " %.0f mm from its place; its base went at most %.1f m/s\n",
                tippedAt, samples.back().seconds, shoulderAtTipping, slidBeforeTipping * 1000, leanDegrees(scene),
                baseMovedMetres(scene) * 1000, topSpeed);
    CHECK_MSG(topSpeed < 3, number(topSpeed));
}

const uint64_t kFnvOffsetBasis = 14695981039346656037ull, kFnvPrime = 1099511628211ull;

uint64_t fnvHashOfPoses(const World& world, uint64_t hash) {
    for (int body = 0; body < world.bodyCount(); ++body) {
        const Pose pose = world.pose(body);
        unsigned char bytes[sizeof pose];
        std::memcpy(bytes, &pose, sizeof pose);
        for (unsigned char byte : bytes) hash = (hash ^ byte) * kFnvPrime;
    }
    return hash;
}

const Quat kAskew = turnAlong({0.7, 0.3, 0.2});
constexpr long kStepsBetweenRandomGoals = 160;

void testArmThatTouchesNothing() {
    test("loose arm: one that touches nothing, fixed or loose, falling or not, moves to the last bit as it always did");
    uint64_t mark = kFnvOffsetBasis;
    for (Motion motionOfBase : {Motion::Still, Motion::Free}) {
        for (double gravity : {kGravity, 0.0}) {
            World world(Settings{{0, 0, -gravity}, true});
            addArm(world, armFiles().arm.robot, armFiles().pieces, {armFiles().onFloor.position, kAskew},
                   modelAngles({-40, 45, -30, 30, 0, 45}), kArmMotors, motionOfBase);
            Random random(5);
            size_t touches = 0;
            for (long i = 0; i < stepsIn(3.5); ++i) {
                if (i % kStepsBetweenRandomGoals == 0) setRandomGoals(world, random, 1.5);
                world.step();
                touches += world.touches().size();
            }
            CHECK(touches == 0);
            mark = fnvHashOfPoses(world, mark);
        }
    }
    std::printf("      its mark is %llu\n", static_cast<unsigned long long>(mark));
#ifdef _WIN32
    const uint64_t kMarkOnWindows = 16177187334009904512ull;
    CHECK(mark == kMarkOnWindows);
#endif
}

struct ArmPlacement {
    double x, y, up, turnDegrees;
};
struct TimedScene {
    const char* name;
    double seconds, gravity;
    std::vector<ArmPlacement> arms;
    std::function<std::vector<double>(int arm, double seconds)> anglesOfArm;
    double tableHeight = 0;
    bool hasBoxes = false;
    bool beginsInside = false;
};

std::vector<ArmPlacement> threeArmsAround(double fromMiddle) {
    std::vector<ArmPlacement> arms;
    for (int i = 0; i < 3; ++i) {
        const double turn = 2 * M_PI * i / 3;
        arms.push_back({-fromMiddle * std::cos(turn), -fromMiddle * std::sin(turn), 0, 120.0 * i});
    }
    return arms;
}

std::vector<TimedScene> timedScenes(const std::vector<Sample>& demo) {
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
    const std::vector<double> folded = anglesOf(kFolded);
    const auto turningAround = swinging({0, -60, 0, 30, 0, 0}, {60, 0, 0, 0, 0, 0});
    const auto fallingOver = swinging({0, 10, -30, 20, 0, 30}, {30, 40, 0, 30, 0, 30});
    const auto fallingFar = swinging({0, -30, -75, -5, 0, 30}, {30, 90, 30, 30, 40, 30});
    const auto resting = [folded](int, double) { return folded; };
    const std::vector<ArmPlacement> sideBySide{{-0.1, 0, 0.2, 0}, {-0.1, 0.16, 0.2, 0}, {-0.1, -0.16, 0.2, 0}};
    const std::vector<ArmPlacement> oneBehind{{-0.2, 0, 0.2, 0}, {0.08, 0.075, 0.2, 0}, {0.08, -0.075, 0.2, 0}};
    const std::vector<ArmPlacement> savedOneOnAnother{
        {-0.21756, -0.04949, 0.23534, 0}, {-0.25, -0.37, 0, 0}, {-0.23, -0.07, 0, 0}};
    const std::vector<double> savedAngles{0.02762, -1.776303, 1.556909, 1.408927, 1.769299, 0, 0.103199};
    const double kGravityOfJupiter = 24.8;
    return {
        {"stand and turn around ten boxes", 8, kGravity, threeArmsAround(0.3), turningAround, 0, true},
        {"fall over, inside each other at first", 8, kGravity, threeArmsAround(0.3), fallingOver, 0, true, true},
        {"fall over onto the boxes", 8, kGravity, threeArmsAround(0.41), fallingOver, 0, true},
        {"fall onto them and each other", 8, kGravity, threeArmsAround(0.35), fallingFar, 0, true},
        {"stand side by side on a table", 8, kGravity, sideBySide, resting, 0.2},
        {"the same, one plays the demo", 45, kGravity, sideBySide, firstPlaysDemo(folded), 0.2},
        {"the demo with two arms in the way", 45, kGravity, oneBehind, firstPlaysDemo(folded), 0.2},
        {"the demo on top of another arm", 45, kGravityOfJupiter, savedOneOnAnother, firstPlaysDemo(savedAngles)},
    };
}

struct TimedWorld {
    static constexpr int kNoArm = -1;

    World world;
    std::vector<ArmInWorld> arms;
    std::vector<int> armOfBody;
    int firstBox = 0;

    explicit TimedWorld(const TimedScene& scene) : world(Settings{{0, 0, -scene.gravity}, false}) {
        addFloor(world);
        if (scene.tableHeight > 0) {
            const ShapePtr table = box({0.8, 0.8, scene.tableHeight});
            world.add(bodyOf(table, {{0, 0, scene.tableHeight / 2}, {}}, physicsOf(kTableTop), Motion::Still));
        }
        armOfBody.resize(world.bodyCount(), kNoArm);
        for (const ArmPlacement& at : scene.arms) {
            const int arm = static_cast<int>(arms.size());
            const Vec3 position = Vec3{at.x, at.y, at.up} + armFiles().onFloor.position;
            const Pose base{position, turnAlong({0, 0, at.turnDegrees * kRadiansPerDegree})};
            arms.push_back(addLooseArm(world, base, scene.anglesOfArm(arm, 0)));
            armOfBody.resize(world.bodyCount(), arm);
        }
        firstBox = world.bodyCount();
        if (scene.hasBoxes) addTenBoxes();
        armOfBody.resize(world.bodyCount(), kNoArm);
    }
    void advanceOnePicture(const TimedScene& scene, double seconds) {
        for (size_t arm = 0; arm < arms.size(); ++arm) {
            const std::vector<double> goals = scene.anglesOfArm(static_cast<int>(arm), seconds);
            for (size_t joint = 0; joint < goals.size(); ++joint) {
                if (arms[arm].hingeOfJoint[joint] >= 0) world.setGoal(arms[arm].hingeOfJoint[joint], {goals[joint], 0});
            }
        }
        stepFor(world, 1.0 / 60);
    }

private:
    void addTenBoxes() {
        for (int i = 0; i < 10; ++i) {
            const Vec3 at{0.045 * (i % 3) - 0.045, 0.045 * (i / 3 % 3) - 0.045, 0.02 + 0.041 * (i / 9)};
            world.add(bodyOf(box({0.04, 0.04, 0.04}), {at, {}}, physicsOf(kWood)));
        }
    }
};

struct Meetings {
    size_t mostTouches = 0;
    bool beganInside = false, armMetBox = false, armMetArm = false;

    void note(const TimedWorld& timed, bool isFirstPicture) {
        const std::vector<Touch> touches = timed.world.touches();
        mostTouches = std::max(mostTouches, touches.size());
        for (const Touch& touch : touches) {
            const int armA = timed.armOfBody[touch.bodyA], armB = timed.armOfBody[touch.bodyB];
            const bool isArmA = armA != TimedWorld::kNoArm, isArmB = armB != TimedWorld::kNoArm;
            const bool areArms = isArmA && isArmB && armA != armB;
            const bool isBoxA = touch.bodyA >= timed.firstBox, isBoxB = touch.bodyB >= timed.firstBox;
            const bool areArmAndBox = (isArmA && isBoxB) || (isArmB && isBoxA);
            armMetArm |= areArms;
            armMetBox |= areArmAndBox;
            beganInside |= isFirstPicture && (areArms || areArmAndBox) && touch.gapMetres < -0.002;
        }
    }
};

bool timeScene(const TimedScene& scene) {
    const int kRepetitions = 5;
    const double kSlowestAllowedMs = 2;
    std::vector<double> milliseconds(std::lround(scene.seconds * 60), 1e300);
    double slowestOfFirstRun = 0;
    Meetings meetings;
    for (int repetition = 0; repetition < kRepetitions; ++repetition) {
        TimedWorld timed(scene);
        for (size_t picture = 0; picture < milliseconds.size(); ++picture) {
            const auto start = std::chrono::steady_clock::now();
            timed.advanceOnePicture(scene, picture / 60.0);
            const double elapsedMs = secondsSince(start) * 1000;
            milliseconds[picture] = std::min(milliseconds[picture], elapsedMs);
            if (repetition > 0) continue;
            slowestOfFirstRun = std::max(slowestOfFirstRun, elapsedMs);
            meetings.note(timed, picture == 0);
        }
    }
    const double slowestAt = (std::max_element(milliseconds.begin(), milliseconds.end()) - milliseconds.begin()) / 60.0;
    const auto tooSlowPictures =
        std::count_if(milliseconds.begin(), milliseconds.end(), [&](double ms) { return ms >= kSlowestAllowedMs; });
    std::sort(milliseconds.begin(), milliseconds.end());
    const double median = milliseconds[milliseconds.size() / 2], slowest = milliseconds.back();
    const double percentile99 = milliseconds[milliseconds.size() * 99 / 100];
    std::printf("%38s %6.3f %10.3f %10.3f %10.2f %14.3f   (%zu touches%s%s; %d of %zu over %.0f ms)\n", scene.name, median,
                percentile99, slowest, slowestAt, slowestOfFirstRun, meetings.mostTouches,
                meetings.armMetArm ? ", arm on arm" : "", meetings.armMetBox ? ", arm on box" : "",
                static_cast<int>(tooSlowPictures), milliseconds.size(), kSlowestAllowedMs);
    const bool beginsAsPlanned = meetings.beganInside == scene.beginsInside;
    if (!beginsAsPlanned) std::printf("%38s begins inside another thing, or does no longer\n", "");
    return beginsAsPlanned && (scene.beginsInside || slowest < kSlowestAllowedMs);
}

}

void lookAtTouches(const World& world) {
    static volatile size_t seen = 0;
    seen = seen + touchesOf(world, std::vector<BodyOwner>(world.bodyCount()), {world, {0.5, -0.8, 0.6}}).size();
}

uint64_t markOfHinges(bool readsTouches) {
    const struct {
        double gravity, height;
    } drops[] = {{kGravity, 0}, {kGravity, 0.4}, {0, 1}};
    uint64_t mark = kFnvOffsetBasis;
    for (Motion motionOfBase : {Motion::Still, Motion::Free}) {
        for (const auto& [gravity, height] : drops) {
            World world(Settings{{0, 0, -gravity}, true});
            addFloor(world);
            const physics::Pose base{Vec3{0, 0, height} + armFiles().onFloor.position, height > 0 ? kAskew : Quat{}};
            addArm(world, armFiles().arm.robot, armFiles().pieces, base, modelAngles({-40, 45, -30, 30, 0, 45}),
                   kArmMotors, motionOfBase);
            for (int i = 0; i < 6; ++i) {
                const Vec3 place{0.36, -0.1 + 0.045 * i, 0.02 + height};
                world.add(bodyOf(box({0.04, 0.04, 0.04}), {place, {}}, physicsOf(kWood)));
            }
            Random random(5);
            for (long i = 0; i < stepsIn(4); ++i) {
                if (i % kStepsBetweenRandomGoals == 0) setRandomGoals(world, random, 1.5);
                world.step();
                if (readsTouches) lookAtTouches(world);
            }
            mark = fnvHashOfPoses(world, mark);
        }
    }
    return mark;
}

void testLooseHinges() {
    testTumbling();
    testWheelTurnsItsBase();
    testPendulumOnCart();
    testSleeperOnHeldBase();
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
    std::printf("\nThree loose arms, all awake, as above.\n");
    const std::vector<Sample> demo = samplesOf(TEST_DEMO);
    bool areFast = true;
    for (const TimedScene& scene : timedScenes(demo)) areFast &= timeScene(scene);
    return areFast ? 0 : 1;
}
