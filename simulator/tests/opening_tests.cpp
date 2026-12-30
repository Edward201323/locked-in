#include "opening_tests.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "arm_opens.h"
#include "physics/nearest.h"

namespace {
using namespace physics;
using physics::Material;
using physics::Pose;

const Settings kAlwaysAwake{{0, 0, -kGravity}, false}, kMayFallAsleep{{0, 0, -kGravity}, true};

Quat rotationAbout(Vec3 axis, double degrees) { return turnAlong(normalize(axis) * (degrees * kRadiansPerDegree)); }

const Quat kZAlongX = rotationAbout({0, 1, 0}, 90), kZAlongY = rotationAbout({1, 0, 0}, -90);

double degreesFromUpright(const Pose& pose) {
    return std::acos(std::min(mat3Of(pose.turn).z.z, 1.0)) / kRadiansPerDegree;
}

void run(World& world, double seconds) {
    for (long i = stepsIn(seconds); i > 0; --i) world.step();
}

void addFloor(World& world) { world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still)); }

Mass massOfBox(double kg, Vec3 size, Vec3 centre = {}) {
    const double xx = size.x * size.x, yy = size.y * size.y, zz = size.z * size.z;
    return {kg, centre, {{kg * (yy + zz) / 12, 0, 0}, {0, kg * (xx + zz) / 12, 0}, {0, 0, kg * (xx + yy) / 12}}};
}

double inertiaAbout(const Mass& mass, Vec3 axis) {
    const Vec3 lever = cross(axis, mass.centre);
    return dot(axis, mass.inertia * axis) + mass.kg * dot(lever, lever);
}

BodyPlan bodyThatTouchesNothing(const Mass& mass, const Pose& pose = {}) {
    static int number = 0;
    const double farAbove = 50.0 + ++number;
    BodyPlan plan;
    plan.pieces = {{box({0.001, 0.001, 0.001}), {{0, 0, farAbove}, {}}, {}}};
    plan.mass = mass;
    plan.pose = pose;
    return plan;
}

BodyPlan stillBodyThatTouchesNothing(const Pose& pose) {
    BodyPlan plan = bodyThatTouchesNothing({}, pose);
    plan.motion = Motion::Still;
    plan.mass.reset();
    return plan;
}

HingePlan hingePlan(int bodyA, int bodyB, const Pose& hingeInA = {}, const Pose& hingeInB = {}) {
    HingePlan plan;
    plan.bodyA = bodyA;
    plan.bodyB = bodyB;
    plan.hingeInA = hingeInA;
    plan.hingeInB = hingeInB;
    return plan;
}

HingePlan slidePlan(int bodyA, int bodyB, const Pose& hingeInA = {}, const Pose& hingeInB = {}) {
    HingePlan plan = hingePlan(bodyA, bodyB, hingeInA, hingeInB);
    plan.slides = true;
    return plan;
}

struct Mechanism {
    World world;
    std::vector<std::pair<int, Mass>> bodyMasses;
    std::vector<HingePlan> plans;

    explicit Mechanism(Vec3 gravity) : world(Settings{gravity, false}) {}

    int addStill(const Pose& pose = {}) { return world.add(stillBodyThatTouchesNothing(pose)); }
    int add(const BodyPlan& plan) {
        const int body = world.add(plan);
        bodyMasses.push_back({body, *plan.mass});
        return body;
    }
    int addHinge(const HingePlan& plan) {
        plans.push_back(plan);
        return world.addHinge(plan);
    }
    void run(double seconds) { ::run(world, seconds); }

    double worstHingeError() const {
        double worst = 0;
        for (const HingePlan& plan : plans) {
            const Pose a = world.pose(plan.bodyA) * plan.hingeInA, b = world.pose(plan.bodyB) * plan.hingeInB;
            const Vec3 axis = mat3Of(a.turn).z, apart = b.position - a.position, turned = rotationVectorBetween(a.turn, b.turn);
            const auto acrossAxis = [&](Vec3 v) { return v - axis * dot(axis, v); };
            const double metres = length(plan.slides ? acrossAxis(apart) : apart);
            const double radians = length(plan.slides ? turned : acrossAxis(turned));
            worst = std::max({worst, metres, radians});
        }
        return worst;
    }

    struct Totals {
        double kg = 0, energy = 0;
        Vec3 centre, momentum, angularMomentum;
    };
    Totals totals() const {
        Totals totals;
        for (const auto& [body, mass] : bodyMasses) {
            const Pose pose = world.pose(body);
            totals.kg += mass.kg;
            totals.centre = totals.centre + (pose.position + mat3Of(pose.turn) * mass.centre) * mass.kg;
            totals.momentum = totals.momentum + world.velocity(body) * mass.kg;
        }
        totals.centre = totals.centre * (1 / totals.kg);
        for (const auto& [body, mass] : bodyMasses) {
            const Pose pose = world.pose(body);
            const Mat3 turn = mat3Of(pose.turn);
            const Vec3 centre = pose.position + turn * mass.centre, lever = centre - totals.centre;
            const Vec3 velocity = world.velocity(body);
            const Vec3 ownSpin = intoAxesOf(turn, world.spin(body)), ownSpinMomentum = mass.inertia * ownSpin;
            const Vec3 orbiting = cross(lever, velocity * mass.kg);
            totals.angularMomentum = totals.angularMomentum + orbiting + turn * ownSpinMomentum;
            const double kinetic = (mass.kg * dot(velocity, velocity) + dot(ownSpin, ownSpinMomentum)) / 2;
            totals.energy += kinetic - mass.kg * dot(world.settings().gravity, centre);
        }
        return totals;
    }
};

struct MomentumDrift {
    double centreMetres = 0, momentumShare = 0, angularMomentumShare = 0;

    void note(const Mechanism::Totals& first, const Mechanism::Totals& now, double seconds, double gravity = 0) {
        const Vec3 fallingSpeed{0, 0, -gravity * seconds};
        const Vec3 withoutFalling = first.momentum * (seconds / first.kg);
        const Vec3 centreOff = now.centre - first.centre - withoutFalling - fallingSpeed * (seconds / 2);
        const Vec3 momentumOff = now.momentum - first.momentum - fallingSpeed * first.kg;
        const Vec3 angularOff = now.angularMomentum - first.angularMomentum;
        centreMetres = std::max(centreMetres, length(centreOff));
        momentumShare = std::max(momentumShare, length(momentumOff) / length(first.momentum));
        angularMomentumShare = std::max(angularMomentumShare, length(angularOff) / length(first.angularMomentum));
    }
};

class SwingTimer {
public:
    explicit SwingTimer(double angle) : angleBefore_(angle) {}

    void note(double seconds, double angle) {
        if (angleBefore_ < 0 && angle >= 0) {
            lastRise_ = seconds - kStep * angle / (angle - angleBefore_);
            if (firstRise_ < 0) firstRise_ = lastRise_;
            ++rises_;
        }
        angleBefore_ = angle;
    }
    int rises() const { return rises_; }
    double period() const { return (lastRise_ - firstRise_) / (rises_ - 1); }

private:
    double angleBefore_, firstRise_ = -1, lastRise_ = -1;
    int rises_ = 0;
};

const Vec3 kDrawerSize{0.1, 0.1, 0.05};

void testDrawerSlidesDownSlope() {
    test("slide: without friction a drawer goes down a slope as fast as the formula says, and does not turn");
    for (double degrees : {0.0, 5.0, 30.0, 90.0}) {
        for (double kg : {0.02, 1.0}) {
            Mechanism mechanism({0, 0, -kGravity});
            const Quat slope = rotationAbout({0, 1, 0}, degrees);
            const Vec3 downhill = mat3Of(slope).x, postAt{0.1, 0.2, 1};
            const int post = mechanism.addStill({postAt, slope});
            const int drawer = mechanism.add(bodyThatTouchesNothing(massOfBox(kg, kDrawerSize, {0.03, 0.01, -0.02})));
            HingePlan plan = slidePlan(post, drawer, {{0.02, 0, 0}, kZAlongX}, {{0.01, 0, 0}, kZAlongX});
            plan.angle = 0.05;
            plan.speed = 0.3;
            const int slide = mechanism.addHinge(plan);
            const Vec3 start = mechanism.world.pose(drawer).position;
            CHECK_VEC(start, (postAt + downhill * 0.06), 1e-12);
            mechanism.run(1);
            const double way = 0.3 + kGravity * std::sin(degrees * kRadiansPerDegree) / 2;
            CHECK_VEC(mechanism.world.pose(drawer).position - start, downhill * way, 1e-6 * way);
            CHECK_NEAR(mechanism.world.angle(slide), 0.05 + way, 1e-6 * way);
            CHECK_VEC(rotationVectorBetween(slope, mechanism.world.pose(drawer).turn), Vec3{}, 1e-12);
            CHECK(mechanism.worstHingeError() < 1e-12);
        }
    }
}

struct BeadOnDrivenRod {
    Mechanism mechanism{Vec3{}};
    int slide;

    BeadOnDrivenRod(double radiansPerSecond, double frictionPerLoad) {
        const int post = mechanism.addStill();
        const int rod = mechanism.add(bodyThatTouchesNothing(massOfBox(0.1, {0.2, 0.02, 0.02})));
        const int bead = mechanism.add(bodyThatTouchesNothing(massOfBox(0.05, {0.01, 0.01, 0.01})));
        const int axle = mechanism.addHinge(hingePlan(post, rod));
        HingePlan plan = slidePlan(rod, bead, {{}, kZAlongX}, {{}, kZAlongX});
        plan.angle = 0.02;
        plan.friction.perLoad = frictionPerLoad;
        slide = mechanism.addHinge(plan);
        mechanism.world.setOnPath(axle, true);
        mechanism.world.setGoal(axle, {0, radiansPerSecond});
    }
};

void testBeadOnDrivenRod() {
    test("slide: on a rod that turns evenly a bead goes outwards as the formula says");
    for (double turnsPerSecond : {0.5, 2.0}) {
        const double spin = 2 * M_PI * turnsPerSecond;
        BeadOnDrivenRod bead(spin, 0);
        const World& world = bead.mechanism.world;
        bead.mechanism.run(kStep);
        const double startRadius = world.angle(bead.slide), startSpeed = world.turningSpeed(bead.slide);
        const double seconds = 2 / spin;
        bead.mechanism.run(seconds);
        const double turned = spin * (stepsIn(seconds) * kStep);
        const double expected = startRadius * std::cosh(turned) + startSpeed / spin * std::sinh(turned);
        CHECK_NEAR(world.angle(bead.slide) / expected, 1, 0.01);
        CHECK(bead.mechanism.worstHingeError() < 1e-9);
    }
}

void testBeadSlowsFreeRod() {
    test("slide: a bead that goes outwards on a rod that turns freely slows it, by what the formula says");
    const double kStartSpin = 10, kStartRadius = 0.03;
    Mechanism mechanism({});
    const Mass rodMass = massOfBox(0.1, {0.3, 0.02, 0.02}), beadMass = massOfBox(0.05, {0.02, 0.02, 0.02});
    const int post = mechanism.addStill();
    const int rod = mechanism.add(bodyThatTouchesNothing(rodMass));
    const int bead = mechanism.add(bodyThatTouchesNothing(beadMass));
    HingePlan axlePlan = hingePlan(post, rod);
    axlePlan.speed = kStartSpin;
    const int axle = mechanism.addHinge(axlePlan);
    HingePlan plan = slidePlan(rod, bead, {{}, kZAlongX}, {{}, kZAlongX});
    plan.angle = kStartRadius;
    const int slide = mechanism.addHinge(plan);
    const auto inertiaWithBeadAt = [&](double radius) {
        return rodMass.inertia.z.z + beadMass.inertia.z.z + beadMass.kg * radius * radius;
    };
    const double energy = mechanism.totals().energy;
    mechanism.run(0.3);
    const double radius = mechanism.world.angle(slide);
    const double expectedSpin = kStartSpin * inertiaWithBeadAt(kStartRadius) / inertiaWithBeadAt(radius);
    CHECK_MSG(radius > 0.1, number(radius));
    CHECK_NEAR(mechanism.world.turningSpeed(axle) / expectedSpin, 1, 0.002);
    CHECK_NEAR(mechanism.totals().energy / energy, 1, 0.002);
}

void testPendulumOnCart() {
    test("slide: a pendulum on a cart that slides swings with the period of the formula");
    const double kRodKg = 0.2, kLever = 0.1, kStartAngle = 0.05;
    for (double cartKg : {0.1, 0.5, 5.0}) {
        Mechanism mechanism({0, 0, -kGravity});
        const Mass rodMass = massOfBox(kRodKg, {0.02, 0.02, 0.2}, {0, 0, -kLever});
        const int rail = mechanism.addStill();
        const int cart = mechanism.add(bodyThatTouchesNothing(massOfBox(cartKg, {0.1, 0.1, 0.1})));
        const int rod = mechanism.add(bodyThatTouchesNothing(rodMass));
        const int slide = mechanism.addHinge(slidePlan(rail, cart, {{}, kZAlongX}, {{}, kZAlongX}));
        HingePlan pinPlan = hingePlan(cart, rod, {{}, kZAlongY}, {{}, kZAlongY});
        pinPlan.angle = kStartAngle;
        const int pin = mechanism.addHinge(pinPlan);

        const double inertiaAboutPin = rodMass.inertia.y.y + kRodKg * kLever * kLever;
        const double givenByCart = kRodKg * kLever * kRodKg * kLever / (cartKg + kRodKg);
        const double period = 2 * M_PI * std::sqrt((inertiaAboutPin - givenByCart) / (kRodKg * kGravity * kLever));
        const double cartTravel = 2 * kStartAngle * kRodKg * kLever / (cartKg + kRodKg);
        SwingTimer timer(mechanism.world.angle(pin));
        double farthest = 0;
        for (long i = stepsIn(10.5 * period); i > 0; --i) {
            mechanism.world.step();
            farthest = std::max(farthest, std::fabs(mechanism.world.angle(slide)));
            timer.note(mechanism.world.seconds(), mechanism.world.angle(pin));
        }
        CHECK(timer.rises() >= 9);
        CHECK_NEAR(timer.period() / period, 1, 0.001);
        CHECK_NEAR(farthest / cartTravel, 1, 0.01);
    }
}

const double kPushingNewtons = 3, kPushingMetresPerSecond = 0.3, kPushingDrivePerMetre = 100;

Motor pushingMotor() {
    Motor motor;
    motor.volts = 6;
    motor.torquePerVolt = 0.5;
    motor.speedPerVolt = 0.05;
    motor.drivePerRadian = kPushingDrivePerMetre;
    motor.drivePerRadianPerSecond = 5;
    return motor;
}

void testMotorOnSlide() {
    test("slide: a motor on it holds what the formula says, and pushes with all it can");
    for (double kg : {0.1, 0.25, 0.5}) {
        Mechanism lift({0, 0, -kGravity});
        const int post = lift.addStill();
        HingePlan plan = slidePlan(post, lift.add(bodyThatTouchesNothing(massOfBox(kg, kDrawerSize))));
        plan.motor = pushingMotor();
        const int slide = lift.addHinge(plan);
        lift.run(3);
        const double weight = kg * kGravity;
        if (weight < kPushingNewtons) {
            CHECK_NEAR(lift.world.angle(slide) / (-weight / (kPushingNewtons * kPushingDrivePerMetre)), 1, 0.001);
            CHECK_NEAR(lift.world.motorTorque(slide) / weight, 1, 0.001);
        } else {
            const double sinkingSpeed = -kPushingMetresPerSecond * (weight / kPushingNewtons - 1);
            CHECK_NEAR(lift.world.turningSpeed(slide) / sinkingSpeed, 1, 0.001);
        }
    }
}

const int kFirstHinge = 0;

Mechanism drawerOnRails(double slopeDegrees, double speed, double kg, double frictionPerLoad, bool carriesLoad) {
    Mechanism mechanism({0, 0, -kGravity});
    const int post = mechanism.addStill({{}, rotationAbout({0, 1, 0}, slopeDegrees)});
    const int drawer = mechanism.add(bodyThatTouchesNothing(massOfBox(kg, kDrawerSize)));
    HingePlan plan = slidePlan(post, drawer, {{}, kZAlongX}, {{}, kZAlongX});
    plan.friction.perLoad = frictionPerLoad;
    plan.speed = speed;
    mechanism.addHinge(plan);
    if (carriesLoad) {
        const int load = mechanism.add(bodyThatTouchesNothing(massOfBox(3 * kg, kDrawerSize)));
        HingePlan tightHinge = hingePlan(drawer, load);
        tightHinge.friction.dry = 1000;
        mechanism.addHinge(tightHinge);
    }
    return mechanism;
}

void checkFrictionByLoad(double friction, double kg, bool carriesLoad) {
    const double steepest = std::atan(friction) / kRadiansPerDegree, weight = kg * (carriesLoad ? 4 : 1) * kGravity;
    const double steeper = 1.5 * steepest, slidingSeconds = 0.5, levelSpeed = 0.5;
    Mechanism held = drawerOnRails(0.999 * steepest, 0, kg, friction, carriesLoad);
    Mechanism slides = drawerOnRails(steeper, 0, kg, friction, carriesLoad);
    Mechanism level = drawerOnRails(0, levelSpeed, kg, friction, carriesLoad);
    held.run(2);
    slides.run(slidingSeconds);
    level.run(0.1);
    CHECK_NEAR(held.world.angle(kFirstHinge), 0, 1e-12);
    const double angle = steeper * kRadiansPerDegree;
    const double acceleration = kGravity * (std::sin(angle) - friction * std::cos(angle));
    const double slidWay = acceleration * (slidingSeconds * slidingSeconds) / 2;
    CHECK_NEAR(slides.world.angle(kFirstHinge) / slidWay, 1, 0.01);
    CHECK_NEAR(level.world.frictionTorque(kFirstHinge) / (-friction * weight), 1, 1e-6);
    level.run(2);
    const double stoppingWay = levelSpeed * levelSpeed / (2 * friction * kGravity);
    CHECK_NEAR(level.world.angle(kFirstHinge) / stoppingWay, 1, 0.01);
    CHECK_NEAR(level.world.turningSpeed(kFirstHinge), 0, 1e-12);
}

void testFrictionByLoad() {
    test("slide: friction by the load holds up to the angle whose tangent it is, and what runs out stops where the "
         "formula says");
    for (double friction : {0.1, 0.36}) {
        for (double kg : {0.05, 2.0}) {
            for (bool carriesLoad : {false, true}) checkFrictionByLoad(friction, kg, carriesLoad);
        }
    }
}

void testUprightRailRubsNothing() {
    test("slide: along an upright rail, and where nothing weighs, friction by the load holds nothing");
    for (double gravity : {kGravity, 0.0}) {
        Mechanism mechanism({0, 0, -gravity});
        const int post = mechanism.addStill();
        const int drawer = mechanism.add(bodyThatTouchesNothing(massOfBox(0.3, kDrawerSize)));
        HingePlan plan = slidePlan(post, drawer, {{}, rotationAbout({1, 0, 0}, 180)});
        plan.friction.perLoad = 0.5;
        plan.speed = 0.2;
        const int slide = mechanism.addHinge(plan);
        mechanism.run(0.5);
        CHECK_NEAR(mechanism.world.angle(slide), 0.1 + gravity * 0.125, 1e-6);
    }
}

void testBeadRubsOnDrivenRod() {
    test("slide: a bead that rubs on a rod that turns evenly goes outwards as the formula says, since only its way "
         "loads the rod");
    const double kSpin = 2 * M_PI;
    for (double friction : {0.2, 0.6}) {
        BeadOnDrivenRod bead(kSpin, friction);
        const World& world = bead.mechanism.world;
        bead.mechanism.run(4 * kStep);
        const double startRadius = world.angle(bead.slide), startSpeed = world.turningSpeed(bead.slide);
        const double seconds = 2 / kSpin;
        bead.mechanism.run(seconds);
        const double root = std::sqrt(1 + friction * friction);
        const double growthRate = kSpin * (root - friction), decayRate = -kSpin * (root + friction);
        const double growingPart = (startSpeed - decayRate * startRadius) / (growthRate - decayRate);
        const double decayingPart = startRadius - growingPart, t = stepsIn(seconds) * kStep;
        const double expected = growingPart * std::exp(growthRate * t) + decayingPart * std::exp(decayRate * t);
        CHECK_NEAR(world.angle(bead.slide) / expected, 1, 0.01);
    }
}

void checkStopsAtEnd(double kg, double speed, int way, bool isLoose) {
    const double kRail = 0.01, kEnd = 0.08;
    Mechanism mechanism({});
    const int frame = isLoose ? mechanism.add(bodyThatTouchesNothing(massOfBox(0.2, {0.12, 0.12, 0.1})))
                              : mechanism.addStill();
    const int drawer = mechanism.add(bodyThatTouchesNothing(massOfBox(kg, kDrawerSize)));
    HingePlan plan = slidePlan(frame, drawer, {{kRail, 0, 0}, kZAlongX}, {{}, kZAlongX});
    plan.lowest = 0;
    plan.highest = kEnd;
    plan.angle = way > 0 ? 0.01 : 0.07;
    plan.speed = way * speed;
    mechanism.addHinge(plan);
    const World& world = mechanism.world;
    const auto cameOutBy = [&] {
        return dot(world.pose(drawer).position - world.pose(frame).position, {1, 0, 0}) - kRail;
    };
    const Vec3 momentum = mechanism.totals().momentum;
    double energy = mechanism.totals().energy, gained = 0, farthest = 0;
    for (long i = stepsIn(0.2 / speed + 0.5); i > 0; --i) {
        mechanism.world.step();
        const double out = cameOutBy(), energyNow = mechanism.totals().energy;
        farthest = std::max({farthest, out - kEnd, -out});
        gained = std::max(gained, energyNow - energy);
        energy = energyNow;
    }
    const std::string which = number(kg) + " kg at " + number(way * speed) + (isLoose ? ", loose: " : ": ");
    CHECK_MSG(farthest < 1e-9, which + "it went " + number(farthest) + " m too far");
    CHECK_MSG(gained < 1e-12, which + "it gained " + number(gained) + " J");
    CHECK_NEAR(cameOutBy(), way > 0 ? kEnd : 0, 1e-9);
    CHECK_VEC(world.velocity(drawer) - world.velocity(frame), Vec3{}, 1e-9);
    if (isLoose) CHECK_VEC(mechanism.totals().momentum, momentum, 1e-12);
}

void testDrawerStopsAtEnd() {
    test("slide: at its end stop a drawer stops, comes no farther and gains no energy");
    for (double kg : {0.02, 1.0}) {
        for (double speed : {0.05, 0.5, 5.0}) {
            for (int way : {1, -1}) {
                for (bool isLoose : {false, true}) checkStopsAtEnd(kg, speed, way, isLoose);
            }
        }
    }
}

void testComesBackFromPastEnd() {
    test("slide: one that is past its end stop comes back slowly");
    Mechanism mechanism({});
    const int drawer = mechanism.add(bodyThatTouchesNothing(massOfBox(0.1, kDrawerSize)));
    HingePlan plan = slidePlan(mechanism.addStill(), drawer);
    plan.lowest = 0;
    plan.highest = 0.08;
    plan.angle = 0.09;
    mechanism.addHinge(plan);
    double fastest = 0;
    for (long i = stepsIn(1); i > 0; --i) {
        mechanism.world.step();
        fastest = std::max(fastest, length(mechanism.world.velocity(drawer)));
    }
    CHECK_VEC(mechanism.world.pose(drawer).position, (Vec3{0, 0, 0.08}), 1e-6);
    CHECK_MSG(fastest < 0.25, number(fastest));
}

const double kTumblingDrawerOpens = 0.08;

Mechanism tumblingCabinetWithSwingingRod(Vec3 gravity, double speed) {
    Mechanism mechanism(gravity);
    BodyPlan cabinet = bodyThatTouchesNothing(massOfBox(0.15, {0.12, 0.12, 0.1}, {0.01, 0, 0.005}),
                                              {{0.3, 0.1, 2}, turnAlong({0.3, -0.5, 0.2})});
    cabinet.velocity = {1, -2, 3};
    cabinet.spin = {2, 5, -3};
    const int frame = mechanism.add(cabinet);
    const int drawer = mechanism.add(bodyThatTouchesNothing(massOfBox(0.1, kDrawerSize, {0.01, 0.005, -0.01})));
    const int rod = mechanism.add(bodyThatTouchesNothing(massOfBox(0.05, {0.1, 0.02, 0.02}, {0.05, 0, 0})));
    const Pose railInFrame{{0.01, 0.01, 0}, rotationAbout({0, 1, 0.1}, 90)};
    HingePlan slide = slidePlan(frame, drawer, railInFrame, {{0.02, 0, 0}, kZAlongX});
    slide.lowest = 0;
    slide.highest = kTumblingDrawerOpens;
    slide.angle = 0.03;
    slide.speed = speed;
    mechanism.addHinge(slide);
    HingePlan pin = hingePlan(drawer, rod, {{-0.05, 0, 0}, kZAlongY}, {{}, kZAlongY});
    pin.speed = 4 * speed;
    mechanism.addHinge(pin);
    return mechanism;
}

void checkTumblingKeepsMomentum(double gravity, double speed) {
    Mechanism mechanism = tumblingCabinetWithSwingingRod({0, 0, -gravity}, speed);
    const Mechanism::Totals first = mechanism.totals();
    const double kineticAtFirst = first.energy - first.kg * gravity * first.centre.z;
    MomentumDrift drift;
    double hingeError = 0, gained = 0, least = 1, most = 0, leastEnergy = first.energy;
    for (long i = stepsIn(5); i > 0; --i) {
        mechanism.world.step();
        const double opened = mechanism.world.angle(kFirstHinge);
        const Mechanism::Totals now = mechanism.totals();
        drift.note(first, now, mechanism.world.seconds(), gravity);
        hingeError = std::max(hingeError, mechanism.worstHingeError());
        gained = std::max(gained, (now.energy - leastEnergy) / kineticAtFirst);
        leastEnergy = std::min(leastEnergy, now.energy);
        least = std::min(least, opened);
        most = std::max(most, opened);
    }
    std::printf("      off by %.1e m, %.1e and %.1e of the momenta, gained %.1e of the energy; it slid between %.0f "
                "and %.0f mm\n", drift.centreMetres, drift.momentumShare, drift.angularMomentumShare, gained,
                least * 1000, most * 1000);
    const bool staysOnRails = least > -1e-9 && most < kTumblingDrawerOpens + 1e-9;
    CHECK_MSG(hingeError < 1e-9, "it left its rails by " + number(hingeError));
    CHECK_MSG(drift.centreMetres < 1e-9, "its middle is " + number(drift.centreMetres) + " m off");
    CHECK_MSG(drift.momentumShare < 1e-10, "its momentum is off by a share of " + number(drift.momentumShare));
    CHECK_MSG(drift.angularMomentumShare < 1e-10,
              "its turning momentum is off by a share of " + number(drift.angularMomentumShare));
    CHECK_MSG(gained < 0.01, "it gained a share of " + number(gained) + " of its energy");
    CHECK_MSG(staysOnRails && most - least > 0.04, number(least) + " to " + number(most));
}

void testTumblingKeepsMomentum() {
    test("slide: a loose cabinet with a drawer that slides to and fro keeps its momentum and turning momentum");
    for (double gravity : {0.0, kGravity}) {
        for (double speed : {0.0, 1.0}) checkTumblingKeepsMomentum(gravity, speed);
    }
}

void testMotorMovesLooseCabinetBack() {
    test("slide: a motor that pulls a drawer out moves a loose cabinet back, by the share of their masses");
    const double kFrameKg = 0.2;
    for (double kg : {0.05, 0.2, 1.0}) {
        Mechanism mechanism({});
        const int frame = mechanism.add(bodyThatTouchesNothing(massOfBox(kFrameKg, {0.1, 0.1, 0.1})));
        const int drawer = mechanism.add(bodyThatTouchesNothing(massOfBox(kg, kDrawerSize)));
        HingePlan plan = slidePlan(frame, drawer, {{}, kZAlongX}, {{}, kZAlongX});
        plan.motor = pushingMotor();
        const int slide = mechanism.addHinge(plan);
        mechanism.world.setGoal(slide, {0.1, 0});
        mechanism.run(3);
        const double opened = mechanism.world.angle(slide);
        CHECK_NEAR(opened, 0.1, 1e-4);
        CHECK_VEC(mechanism.world.pose(frame).position, (Vec3{-opened * kg / (kg + kFrameKg), 0, 0}), 1e-9);
        CHECK_VEC(rotationVectorBetween({}, mechanism.world.pose(frame).turn), Vec3{}, 1e-12);
    }
}

void testSameMotionToTheLastBit() {
    test("slide: the same start gives the same motion to the last bit, also from a saved state");
    Mechanism one = tumblingCabinetWithSwingingRod({0, 0, -kGravity}, 1);
    Mechanism two = tumblingCabinetWithSwingingRod({0, 0, -kGravity}, 1);
    one.run(0.7);
    two.run(0.7);
    World again = one.world;
    one.run(1.5);
    two.run(1.5);
    run(again, 1.5);
    const auto isSameToTheBit = [](const Pose& a, const Pose& b) { return std::memcmp(&a, &b, sizeof a) == 0; };
    for (int body = 0; body < one.world.bodyCount(); ++body) {
        const Pose expected = one.world.pose(body);
        CHECK(isSameToTheBit(expected, two.world.pose(body)) && isSameToTheBit(expected, again.pose(body)));
    }
}

const Vec3 kBoxSize{0.12, 0.12, 0.08}, kCabinetSize{0.12, 0.12, 0.10};
const double kWall = 0.004;
const struct {
    double standsOut = 0.035, length = 0.050, thickness = 0.010, endLength = 0.008;
} kHandle{};

struct Kind {
    const char* name;
    Openable (*make)(Vec3 size, double wall, const Material& material);
    Vec3 size;

    bool isLid() const { return make == boxWithLid; }
    bool isDrawer() const { return make == cabinetWithDrawer; }
};
const Kind kLid{"box", boxWithLid, kBoxSize}, kDoor{"door", cabinetWithDoor, kCabinetSize};
const Kind kDrawer{"drawer", cabinetWithDrawer, kCabinetSize};
const Kind kKinds[]{kLid, kDoor, kDrawer};

Openable planOf(const Kind& kind, const Material& material = physicsOf(kPlastic)) {
    return kind.make(kind.size, kWall, material);
}

double shownUnits(const HingePlan& hinge) { return hinge.slides ? 1000 : 1 / kRadiansPerDegree; }
const char* unitOf(const HingePlan& hinge) { return hinge.slides ? "mm" : "degrees"; }

double boxVolume(Vec3 size) { return size.x * size.y * size.z; }
double openBinVolume(Vec3 size) {
    return boxVolume(size) - boxVolume({size.x - 2 * kWall, size.y - 2 * kWall, size.z - kWall});
}

double gapBetween(const Piece& a, const Pose& atA, const Piece& b, const Pose& atB) {
    const Pose poseA = atA * a.pose, poseB = atB * b.pose;
    return nearest({a.shape.get(), poseA.position, mat3Of(poseA.turn)},
                   {b.shape.get(), poseB.position, mat3Of(poseB.turn)}, {}).gap;
}

double leastGapWithin(const BodyPlan& body) {
    double least = 1;
    for (size_t i = 0; i < body.pieces.size(); ++i) {
        for (size_t k = 0; k < i; ++k) least = std::min(least, gapBetween(body.pieces[i], {}, body.pieces[k], {}));
    }
    return least;
}

double leastGapToFrame(const Openable& plan, const Pose& movingPose) {
    double least = 1;
    for (const Piece& a : plan.frame.pieces) {
        for (const Piece& b : plan.moving.pieces) least = std::min(least, gapBetween(a, {}, b, movingPose));
    }
    return least;
}

Pose movingPoseInFrame(const Openable& plan, double opened) {
    const Pose motion = plan.hinge.slides ? Pose{{0, 0, opened}, {}} : Pose{{}, turnAlong({0, 0, opened})};
    return plan.hinge.hingeInA * motion * inverseOf(plan.hinge.hingeInB);
}

void testWeightsOfOpenables() {
    test("open: a box, a cabinet with a door and one with a drawer weigh what their walls and handles add up to");
    const double thickness = kHandle.thickness, barLength = kHandle.length - 2 * kHandle.endLength;
    const double ends = 2 * kHandle.endLength * thickness * kHandle.standsOut;
    const double handle = ends + M_PI / 4 * thickness * thickness * barLength;
    const Vec3 b = kBoxSize, c = kCabinetSize;
    const double bin = openBinVolume({b.x, b.y, b.z - kWall}), cabinet = openBinVolume({c.z, c.y, c.x - kWall});
    const double front = kWall * c.y * (c.z - kWall / 2);
    const double drawer = openBinVolume({c.x - 2 * kWall - 0.001, c.y - 2 * kWall - 0.002, c.z - 2 * kWall - 0.002});
    const struct {
        Kind kind;
        double frameVolume, movingVolume;
    } expected[]{{kLid, bin, b.x * b.y * kWall + handle},
                 {kDoor, cabinet, front + handle},
                 {kDrawer, cabinet, front + drawer + handle}};
    for (const PartMaterial& material : {kPlastic, kWood, kMetal}) {
        const double density = material.densityKgPerM3;
        for (const auto& [kind, frameVolume, movingVolume] : expected) {
            World world;
            const OpenableInWorld thing = addOpenable(world, planOf(kind, physicsOf(material)), {{0, 0, 1}, {}});
            const double frameKg = world.massKg(thing.frame), movingKg = world.massKg(thing.moving);
            CHECK_NEAR(frameKg / (frameVolume * density), 1, 1e-9);
            CHECK_NEAR(movingKg / (movingVolume * density), 1, 1e-9);
            if (density == kPlastic.densityKgPerM3) {
                std::printf("      %-6s of plastic: the frame weighs %.0f g, what opens %.0f g\n", kind.name,
                            frameKg * 1000, movingKg * 1000);
            }
        }
    }
}

double farthestBeyondSizeButForHandle(const Openable& plan, Vec3 size) {
    double farthest = 0;
    for (const BodyPlan* body : {&plan.frame, &plan.moving}) {
        for (const Piece& piece : body->pieces) {
            const Mat3 turn = mat3Of(piece.pose.turn);
            for (Vec3 way : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0, 0, -1}}) {
                const Vec3 corner = piece.pose.position + turn * piece.shape->farthest(intoAxesOf(turn, way));
                farthest = std::max(farthest, dot(corner, way) - std::fabs(dot(size, way)) / 2);
            }
        }
    }
    return farthest;
}

void testPartsStayApart() {
    test("open: none of their parts is inside another, however far they are open, and shut they leave no way out");
    for (const Kind& kind : kKinds) {
        const Openable plan = planOf(kind);
        double leastGap = std::min(leastGapWithin(plan.frame), leastGapWithin(plan.moving));
        for (int step = 0; step <= 20; ++step) {
            const Pose movingPose = movingPoseInFrame(plan, plan.hinge.highest * step / 20);
            leastGap = std::min(leastGap, leastGapToFrame(plan, movingPose));
        }
        CHECK_MSG(leastGap > -1e-6, std::string(kind.name) + ": " + number(leastGap * 1000) + " mm");
        CHECK_NEAR(farthestBeyondSizeButForHandle(plan, kind.size), 0, 1e-9);
        const Vec3 bar = plan.handle.position, outwards = mat3Of(plan.handle.turn).z;
        const double face = std::fabs(dot(kind.size, outwards)) / 2;
        CHECK_NEAR(dot(bar, outwards) - face, kHandle.standsOut - kHandle.thickness / 2, 1e-9);
    }
}

void checkPartsStayApart(OpenableKind kind, Vec3 size, HingeSide side) {
    const OpenableForm form = formOf(kind, size, kWall, side);
    const Openable plan = openable(form, physicsOf(kPlastic));
    double leastGap = leastGapWithin(plan.moving);
    for (int step = 0; step <= 20; ++step) {
        const double opened = form.highest * step / 20;
        const Pose byForm = openedBy(form, opened), byHinge = movingPoseInFrame(plan, opened);
        const double metresApart = length(byForm.position - byHinge.position);
        const double radiansApart = length(rotationVectorBetween(byForm.turn, byHinge.turn));
        CHECK(metresApart < 1e-12 && radiansApart < 1e-9);
        leastGap = std::min(leastGap, leastGapToFrame(plan, byForm));
    }
    CHECK_MSG(leastGap > -1e-6, words(size) + ": " + number(leastGap * 1000) + " mm");
    const double kg = massOf(plan.frame.pieces).kg + massOf(plan.moving.pieces).kg;
    CHECK_NEAR(kg, volumeOf(form) * kPlastic.densityKgPerM3, 1e-9);
}

void testSizesOfOpenables() {
    test("open: also the smallest, the largest and a door with its hinge on the left have no part inside another, "
         "however far open");
    const OpenableKind kinds[]{OpenableKind::BoxWithLid, OpenableKind::CabinetWithDoor,
                               OpenableKind::CabinetWithDrawer};
    for (OpenableKind kind : kinds) {
        const Vec3 smallest = smallestSizeOf(kind, kWall);
        for (Vec3 size : {smallest, Vec3{1, 1, 1}, Vec3{smallest.x, 1, smallest.z}, Vec3{0.3, smallest.y, 0.2}}) {
            for (HingeSide side : {HingeSide::Right, HingeSide::Left}) checkPartsStayApart(kind, size, side);
        }
    }
}

double pendulumPeriod(double inertia, double weightTimesLever, double amplitude) {
    double arithmeticMean = 1, geometricMean = std::cos(amplitude / 2);
    for (int i = 0; i < 20; ++i) {
        const double mean = (arithmeticMean + geometricMean) / 2;
        geometricMean = std::sqrt(arithmeticMean * geometricMean);
        arithmeticMean = mean;
    }
    return 2 * M_PI * std::sqrt(inertia / weightTimesLever) / arithmeticMean;
}

struct SwingingBoard {
    Kind kind;
    Vec3 hingeAxis, alongBoard, towardsHandle;
    double lengthAlongHinge;
};

Mass massOfBoardWithHandle(double density, double width, double lengthAlongHinge) {
    const double toHandle = width - 0.010, radius = kHandle.thickness / 2;
    const double endLength = kHandle.endLength, barLength = kHandle.length - 2 * endLength;
    const double boardKg = density * width * lengthAlongHinge * kWall;
    Mass mass = massOfBox(boardKg, {width, kWall, lengthAlongHinge}, {width / 2, kWall / 2, 0});
    for (double side : {-1.0, 1.0}) {
        const Vec3 endSize{kHandle.thickness, kHandle.standsOut, endLength};
        const Vec3 endCentre{toHandle, kWall + kHandle.standsOut / 2, side * (kHandle.length - endLength) / 2};
        mass = combined(mass, massOfBox(density * endSize.x * endSize.y * endSize.z, endSize, endCentre));
    }
    const double barKg = density * M_PI * radius * radius * barLength;
    const double inertiaAcross = barKg * (3 * radius * radius + barLength * barLength) / 12;
    const double inertiaAlong = barKg * radius * radius / 2;
    const Vec3 barCentre{toHandle, kWall + kHandle.standsOut - radius, 0};
    return combined(mass, {barKg, barCentre, {{inertiaAcross, 0, 0}, {0, inertiaAcross, 0}, {0, 0, inertiaAlong}}});
}

double swingPeriodInPhysics(const SwingingBoard& board, const Material& material, Vec3 gravity, double restAngle,
                            double amplitude, double seconds) {
    World world(Settings{gravity, false});
    Openable plan = planOf(board.kind, material);
    plan.hinge.friction = {};
    const OpenableInWorld thing = addOpenable(world, plan, {}, Motion::Still, restAngle - amplitude);
    SwingTimer timer(-amplitude);
    for (long i = stepsIn(seconds); i > 0; --i) {
        world.step();
        timer.note(world.seconds(), dot(rotationVectorBetween({}, world.pose(thing.moving).turn), board.hingeAxis) - restAngle);
    }
    CHECK(timer.rises() >= 9);
    return timer.period();
}

void testLidSwings() {
    test("open: without friction a lid and a door swing with the period of a pendulum of their shape");
    const double kRestAngle = 55 * kRadiansPerDegree;
    const SwingingBoard boards[]{{kLid, {0, 1, 0}, {-1, 0, 0}, {0, 0, 1}, kBoxSize.y},
                                 {kDoor, {0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, kCabinetSize.z - kWall / 2}};
    double farthestOff = 0;
    for (const SwingingBoard& board : boards) {
        const double width = std::fabs(dot(board.kind.size, board.alongBoard));
        for (const PartMaterial& material : {kPlastic, kMetal}) {
            const Mass mass = massOfBoardWithHandle(material.densityKgPerM3, width, board.lengthAlongHinge);
            const double lever = std::hypot(mass.centre.x, mass.centre.y);
            const Vec3 toCentreWhenShut = board.alongBoard * mass.centre.x + board.towardsHandle * mass.centre.y;
            const Vec3 toCentreAtRest = mat3Of(turnAlong(board.hingeAxis * kRestAngle)) * toCentreWhenShut;
            const Vec3 gravity = toCentreAtRest * (kGravity / lever);
            for (double swing : {5.0, 40.0}) {
                const double amplitude = swing * kRadiansPerDegree;
                const double expected =
                    pendulumPeriod(inertiaAbout(mass, {0, 0, 1}), mass.kg * kGravity * lever, amplitude);
                const double period = swingPeriodInPhysics(board, physicsOf(material), gravity, kRestAngle, amplitude,
                                                           10.5 * expected);
                farthestOff = std::max(farthestOff, std::fabs(period / expected - 1));
                CHECK_NEAR(period / expected, 1, 0.001);
            }
        }
    }
    std::printf("      the period was off by at most %.4f %%\n", farthestOff * 100);
}

Motor handAtHinge(double strength, double range) {
    Motor motor;
    motor.volts = 1;
    motor.torquePerVolt = strength;
    motor.speedPerVolt = 20 * range;
    motor.drivePerRadian = 50 / range;
    motor.drivePerRadianPerSecond = 2 / range;
    return motor;
}

bool isInside(const World& world, int body, int container, Vec3 containerSize) {
    const Vec3 at = (inverseOf(world.pose(container)) * world.pose(body)).position;
    return std::fabs(at.x) < containerSize.x / 2 && std::fabs(at.y) < containerSize.y / 2 &&
           std::fabs(at.z) < containerSize.z / 2;
}

double fastestPointSpeed(const World& world, int body) {
    const double kReachMetres = 0.05;
    return length(world.velocity(body)) + kReachMetres * length(world.spin(body));
}

struct DrawerWithLoads {
    World world;
    Openable plan = planOf(kDrawer);
    OpenableInWorld thing;
    std::vector<int> loads;

    static bool isBox(size_t load) { return load % 2 != 0; }

    explicit DrawerWithLoads(Motion standing) {
        addFloor(world);
        plan.hinge.motor = handAtHinge(3, plan.hinge.highest);
        const Pose stands{{0, 0, kCabinetSize.z / 2}, {}};
        thing = addOpenable(world, plan, stands, standing);
        const Vec3 kSide{0.02, 0.02, 0.02};
        const double height = -kCabinetSize.z / 2 + 2 * kWall + 0.002 + 0.0101;
        for (int i = 0; i < 6; ++i) {
            const Pose at{{-0.03 + 0.03 * (i % 3), i < 3 ? -0.025 : 0.025, height}, {}};
            const ShapePtr shape = isBox(i) ? box(kSide) : ball(kSide);
            loads.push_back(world.add(bodyOf(shape, stands * at, physicsOf(i < 3 ? kWood : kPlastic))));
        }
    }

    double slideAndCheckLoads(double seconds, double from, double to) {
        const double began = world.seconds();
        double cabinetMoved = 0;
        for (long i = stepsIn(seconds + 1); i > 0; --i) {
            const double share = std::min((world.seconds() - began) / seconds, 1.0);
            const double smoothShare = share * share * (3 - 2 * share);
            const double sharePerSecond = share < 1 ? 6 * share * (1 - share) / seconds : 0;
            world.setGoal(thing.hinge, {from + (to - from) * smoothShare, (to - from) * sharePerSecond});
            world.step();
            for (int body : loads) CHECK(isInside(world, body, thing.moving, kCabinetSize));
            const Vec3 cabinet = world.pose(thing.frame).position;
            cabinetMoved = std::max(cabinetMoved, length(cabinet - Vec3{0, 0, kCabinetSize.z / 2}));
        }
        return cabinetMoved;
    }
};

void checkDrawerCarries(Motion standing) {
    const double kLeastShareOfBox = 0.9, kLeastShareOfBall = 0;
    DrawerWithLoads drawer(standing);
    World& world = drawer.world;
    const int hinge = drawer.thing.hinge;
    const double open = drawer.plan.hinge.highest;
    drawer.slideAndCheckLoads(0.2, 0, 0);
    for (double seconds : {1.0, 0.3}) {
        std::vector<Vec3> before;
        for (int body : drawer.loads) before.push_back(world.pose(body).position);
        const double movedWhileOpening = drawer.slideAndCheckLoads(seconds, 0, open);
        CHECK_NEAR(world.angle(hinge), open, 0.002);
        for (size_t i = 0; i < drawer.loads.size(); ++i) {
            const Vec3 way = world.pose(drawer.loads[i]).position - before[i];
            const double leastShare = DrawerWithLoads::isBox(i) ? kLeastShareOfBox : kLeastShareOfBall;
            CHECK_MSG(-way.x > leastShare * open, number(i) + " only went " + number(way.x * 1000) + " mm");
        }
        const double movedInAll = drawer.slideAndCheckLoads(seconds, open, 0);
        CHECK_NEAR(world.angle(hinge), 0, 0.002);
        std::printf("      in %.1f s, %s: the cabinet moved %.1f mm while it opened and %.1f mm in all\n", seconds,
                    standing == Motion::Free ? "loose" : "held", movedWhileOpening * 1000, movedInAll * 1000);
    }
    run(world, 5);
    for (int body : drawer.loads) {
        const std::string awake = number(body) + " is awake at " + number(fastestPointSpeed(world, body)) + " m/s";
        CHECK_MSG(world.isAsleep(body), awake);
    }
    CHECK(world.isAsleep(drawer.thing.moving));
}

void testDrawerCarries() {
    test("open: what lies in a drawer comes along when it is pulled out and pushed in, stays in it, and comes to rest");
    for (Motion standing : {Motion::Still, Motion::Free}) checkDrawerCarries(standing);
}

const double kShakenMetres = 0.03, kShakesPerSecond[]{3.1, 3.7, 4.3};

struct ShakenBox {
    World world;
    std::vector<int> rails, loads;
    int container = -1, lid = -1;

    explicit ShakenBox(bool isHeldShut) {
        Openable plan = planOf(kLid);
        if (isHeldShut) plan.hinge.highest = 0;
        int above = world.add(stillBodyThatTouchesNothing({{0, 0, 1}, {}}));
        const Quat ways[]{kZAlongX, kZAlongY, {}};
        const BodyPlan bodies[]{bodyThatTouchesNothing(massOfBox(0.1, {0.1, 0.1, 0.1})),
                                bodyThatTouchesNothing(massOfBox(0.1, {0.1, 0.1, 0.1})), plan.frame};
        for (int i = 0; i < 3; ++i) {
            const int body = world.add(bodies[i]);
            rails.push_back(world.addHinge(slidePlan(above, body, {{}, ways[i]}, {{}, ways[i]})));
            world.setOnPath(rails.back(), true);
            above = body;
        }
        container = above;
        HingePlan hinge = plan.hinge;
        hinge.bodyA = container;
        hinge.bodyB = world.add(plan.moving);
        lid = world.addHinge(hinge);
        for (int i = 0; i < 12; ++i) {
            const Vec3 at{-0.04 + 0.025 * (i % 4), -0.03 + 0.03 * (i / 4), 0.985};
            const ShapePtr shape = i % 2 ? box({0.012, 0.012, 0.012}) : ball({0.01, 0.01, 0.01});
            loads.push_back(world.add(bodyOf(shape, {at, {}}, physicsOf(i % 3 ? kWood : kRubber))));
        }
    }

    void shakeOneStep(int shakenRails) {
        const double t = world.seconds(), amplitude = kShakenMetres * std::min(t, 1.0);
        for (int k = 0; k < shakenRails; ++k) {
            const double angularFrequency = 2 * M_PI * kShakesPerSecond[k];
            world.setGoal(rails[k], {amplitude * std::sin(angularFrequency * t),
                                     amplitude * angularFrequency * std::cos(angularFrequency * t)});
        }
        world.step();
    }
};

void testShakenBox() {
    test("open: with the lid shut nothing gets out of a box that is shaken");
    for (bool isHeldShut : {true, false}) {
        const int shakenRails = isHeldShut ? 3 : 2;
        ShakenBox shaken(isHeldShut);
        double widest = 0, fastest = 0;
        int outside = 0;
        for (long i = stepsIn(10); i > 0; --i) {
            shaken.shakeOneStep(shakenRails);
            widest = std::max(widest, shaken.world.angle(shaken.lid));
            for (int body : shaken.loads) {
                if (!isInside(shaken.world, body, shaken.container, kBoxSize)) ++outside;
                fastest = std::max(fastest, length(shaken.world.velocity(body)));
            }
        }
        const double acceleration = kShakenMetres * std::pow(2 * M_PI * kShakesPerSecond[shakenRails - 1], 2);
        std::printf("      %s: shaken with up to %.0f m/s2, what is in it went up to %.1f m/s, and the lid opened by "
                    "%.2f degrees\n", isHeldShut ? "held shut, every way" : "shut by its weight, along the floor",
                    acceleration, fastest, widest / kRadiansPerDegree);
        CHECK_MSG(outside == 0, number(outside) + " times something was outside");
        CHECK_MSG(fastest > 0.5, number(fastest));
    }
}

double tippingWayByScript(const PartMaterial& material, double loadKg, double behindFront) {
    char command[400];
    std::snprintf(command, sizeof command, "\"%s\" \"%s\" %g %g %g %g %g %g %g", TEST_PYTHON, TEST_DRAWER_TIPPING,
                  kCabinetSize.x, kCabinetSize.y, kCabinetSize.z, kWall, material.densityKgPerM3, loadKg, behindFront);
    double way = 0;
    FILE* const script = popen(command, "r");
    CHECK(script && std::fscanf(script, "%lf", &way) == 1);
    if (script) CHECK(pclose(script) == 0);
    return way;
}

double checkCabinetTips(const PartMaterial& material, double loadKg) {
    const double kLoadSide = 0.03, kLoadBehindFront = 0.055;
    const double kMetresPerSecond = 0.004, kTippedDegrees = 0.2;
    World world(kAlwaysAwake);
    addFloor(world);
    Openable plan = planOf(kDrawer, physicsOf(material));
    const double highest = plan.hinge.highest;
    plan.hinge.motor = handAtHinge(20, highest);
    const OpenableInWorld thing = addOpenable(world, plan, {{0, 0, kCabinetSize.z / 2}, {}});
    if (loadKg > 0) {
        const Vec3 size{kLoadSide, kLoadSide, kLoadSide};
        const Vec3 at{kLoadBehindFront - kCabinetSize.x / 2, 0, 2 * kWall + 0.001 + kLoadSide / 2};
        BodyPlan load = bodyOf(box(size), {at, {}}, physicsOf(kRubber));
        load.mass = massOfBox(loadKg, size);
        world.add(load);
    }
    const double byScript = tippingWayByScript(material, loadKg, kLoadBehindFront);

    const auto leanDegrees = [&] { return degreesFromUpright(world.pose(thing.frame)); };
    run(world, 1);
    const double began = world.seconds();
    while (leanDegrees() < kTippedDegrees && world.seconds() - began < 1 + highest / kMetresPerSecond) {
        const double goal = std::min(kMetresPerSecond * (world.seconds() - began), highest);
        world.setGoal(thing.hinge, {goal, goal < highest ? kMetresPerSecond : 0});
        world.step();
    }
    const double way = world.angle(thing.hinge);
    const std::string where = std::string(material.name) + ", " + number(loadKg * 1000) + " g: ";
    const bool scriptSaysItStands = std::isnan(byScript);
    if (scriptSaysItStands) {
        CHECK_MSG(leanDegrees() < kTippedDegrees && way > highest - 0.001,
                  where + "it tipped at " + number(way * 1000) + " mm");
        std::printf("      %sstands with the drawer out by %.1f mm, as the script says\n", where.c_str(), way * 1000);
        return 0;
    }
    std::printf("      %stips at %.2f mm, the script says %.2f\n", where.c_str(), way * 1000, byScript * 1000);
    CHECK_MSG(leanDegrees() >= kTippedDegrees, where + "it did not tip");
    CHECK_NEAR(way / byScript, 1, 0.02);
    run(world, 3);
    const double leanOnDrawerFront = std::atan(kWall / 2 / (world.angle(thing.hinge) + kWall)) / kRadiansPerDegree;
    CHECK_NEAR(leanDegrees(), leanOnDrawerFront, 0.05);
    return std::fabs(way / byScript - 1);
}

void testCabinetTips() {
    test("open: a loose cabinet tips over within 2 % of where the script says, when its drawer is pulled out with a "
         "weight in it");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kWood}) {
        for (double loadKg : {0.0, 0.2, 0.3, 0.6}) {
            farthestOff = std::max(farthestOff, checkCabinetTips(material, loadKg));
        }
    }
    std::printf("      off by at most %.2f %%\n", farthestOff * 100);
}

void checkOpenableKeepsMomentum(const Kind& kind, bool rubs) {
    Mechanism mechanism({});
    World& world = mechanism.world;
    Openable plan = planOf(kind);
    if (!rubs) plan.hinge.friction = {};
    plan.frame.velocity = {0.1, -0.2, 0.3};
    plan.frame.spin = {1, 2, -1.5};
    plan.hinge.speed = plan.hinge.slides ? 0.5 : 5;
    const double halfOpen = plan.hinge.highest / 2;
    const Pose stands{{0.1, 0.2, 0.3}, turnAlong({0.4, 0.2, -0.3})};
    const OpenableInWorld thing = addOpenable(world, plan, stands, Motion::Free, halfOpen);
    mechanism.bodyMasses = {{thing.frame, massOf(plan.frame.pieces)}, {thing.moving, massOf(plan.moving.pieces)}};
    const Mechanism::Totals first = mechanism.totals();
    MomentumDrift drift;
    double least = halfOpen, most = halfOpen;
    for (long i = stepsIn(5); i > 0; --i) {
        world.step();
        drift.note(first, mechanism.totals(), world.seconds());
        least = std::min(least, world.angle(thing.hinge));
        most = std::max(most, world.angle(thing.hinge));
    }
    std::printf("      %-6s %s friction went between %.3f and %.3f; its middle is %.1e m off, its momenta %.1e and "
                "%.1e of themselves\n", kind.name, rubs ? "with" : "without", least, most, drift.centreMetres,
                drift.momentumShare, drift.angularMomentumShare);
    CHECK_MSG(drift.centreMetres < 1e-9, number(drift.centreMetres));
    CHECK_MSG(drift.momentumShare < 1e-10 && drift.angularMomentumShare < 1e-10,
              number(drift.momentumShare) + " and " + number(drift.angularMomentumShare));
    const double leastSwing = (rubs ? 0.01 : 0.3) * plan.hinge.highest;
    CHECK_MSG(most - least > leastSwing, number(least) + " to " + number(most));
}

void testOpenableInAir() {
    test("open: a loose cabinet keeps its momentum and turning momentum in space while its drawer or door goes to and "
         "fro");
    for (bool rubs : {false, true}) {
        for (const Kind& kind : kKinds) checkOpenableKeepsMomentum(kind, rubs);
    }
}

double slidWayByFormula(double force, double kg, double dampingPerSpeed, double seconds) {
    if (dampingPerSpeed == 0) return force / kg * seconds * seconds / 2;
    const double settlingSeconds = kg / dampingPerSpeed;
    const double stillLagging = settlingSeconds * (1 - std::exp(-seconds / settlingSeconds));
    return force / dampingPerSpeed * (seconds - stillLagging);
}

OpenableInWorld addLeaningCabinet(World& world, const Openable& plan, double leanRadians) {
    return addOpenable(world, plan, {{}, turnAlong({0, -leanRadians, 0})}, Motion::Still);
}

void testDrawerOnSlope() {
    test("open: a drawer in a cabinet that leans begins to slide at the angle of its friction, and goes as fast as the "
         "formula says");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (double dampingPerSpeed : {0.0, 2.0}) {
            Openable plan = planOf(kDrawer, physicsOf(material));
            plan.hinge.friction.perSpeed = dampingPerSpeed;
            const double friction = plan.hinge.friction.perLoad, slidesFrom = std::atan(friction);
            const double kg = massOf(plan.moving.pieces).kg, weight = kg * kGravity;
            CHECK(friction == 0.36 && plan.hinge.friction.dry == 0);
            World below(kAlwaysAwake);
            const OpenableInWorld held = addLeaningCabinet(below, plan, 0.999 * slidesFrom);
            run(below, 5);
            CHECK_MSG(std::fabs(below.angle(held.hinge)) < 1e-9, number(below.angle(held.hinge)));
            CHECK_NEAR(below.frictionTorque(held.hinge), -weight * std::sin(0.999 * slidesFrom), 1e-6 * weight);
            for (double lean : {1.02 * slidesFrom, 1.5 * slidesFrom}) {
                const double force = weight * (std::sin(lean) - friction * std::cos(lean));
                const auto wayAfter = [&](double t) { return slidWayByFormula(force, kg, dampingPerSpeed, t); };
                double seconds = 0;
                while (wayAfter(seconds + kStep) < 0.9 * plan.hinge.highest && seconds < 3) seconds += kStep;
                World world(kAlwaysAwake);
                const OpenableInWorld thing = addLeaningCabinet(world, plan, lean);
                run(world, seconds);
                const double expected = wayAfter(world.seconds());
                const Vec3 went = (inverseOf(world.pose(thing.frame)) * world.pose(thing.moving)).position;
                farthestOff = std::max(farthestOff, std::fabs(-went.x / expected - 1));
                CHECK_NEAR(-went.x / expected, 1, 0.01);
                CHECK_MSG(std::hypot(went.y, went.z) < 1e-9, number(went.y) + " and " + number(went.z));
            }
        }
    }
    std::printf("      the way it went was off by at most %.3f %%\n", farthestOff * 100);
}

Motor evenPull(double newtons) {
    Motor motor;
    motor.volts = 1;
    motor.torquePerVolt = newtons;
    motor.speedPerVolt = 1e9;
    motor.drivePerRadian = 1e3;
    return motor;
}

struct PulledDrawer {
    World world{kAlwaysAwake};
    int hinge = -1;

    PulledDrawer(const Openable& plan, double loadKg, double newtons) {
        const double kAwayFromEndStop = 0.01, kFarBeyondEnd = 10;
        const Vec3 loadSize{0.04, 0.04, 0.04};
        hinge = addOpenable(world, plan, {}, Motion::Still, kAwayFromEndStop).hinge;
        if (loadKg > 0) {
            const Vec3 at{-kAwayFromEndStop, 0, -kCabinetSize.z / 2 + 2 * kWall + 0.001 + 0.02};
            BodyPlan load = bodyOf(box(loadSize), {at, {}}, physicsOf(kRubber));
            load.mass = massOfBox(loadKg, loadSize);
            world.add(load);
        }
        run(world, 0.5);
        world.setMotor(hinge, evenPull(newtons));
        world.setGoal(hinge, {kFarBeyondEnd, 0});
    }
    double angle() const { return world.angle(hinge); }
};

void testFullDrawer() {
    test("open: a full drawer takes more force than an empty one, by its weight times the friction, and runs out just "
         "as far");
    const double kPullSeconds = 0.2;
    for (double loadKg : {0.0, 0.1, 0.5}) {
        const Openable plan = planOf(kDrawer);
        const double friction = plan.hinge.friction.perLoad, slowing = friction * kGravity;
        const double needed = friction * (loadKg + massOf(plan.moving.pieces).kg) * kGravity;
        PulledDrawer held(plan, loadKg, 0.98 * needed);
        const double before = held.angle();
        run(held.world, 2);
        const double crept = held.angle() - before;
        CHECK_MSG(std::fabs(crept) < 1e-6, number(loadKg) + " kg: it went " + number(crept));
        CHECK_NEAR(held.world.frictionTorque(held.hinge) / (-0.98 * needed), 1, 1e-6);

        PulledDrawer pulled(plan, loadKg, 1.5 * needed);
        const double from = pulled.angle();
        run(pulled.world, kPullSeconds);
        CHECK_NEAR((pulled.angle() - from) / (0.5 * slowing * kPullSeconds * kPullSeconds / 2), 1, 0.02);
        CHECK_NEAR(pulled.world.frictionTorque(pulled.hinge) / -needed, 1, 0.02);
        const double letGoAt = pulled.angle(), speed = pulled.world.turningSpeed(pulled.hinge);
        pulled.world.setMotor(pulled.hinge, {});
        run(pulled.world, 1);
        const double ranOut = pulled.angle() - letGoAt;
        CHECK_NEAR(ranOut / (speed * speed / (2 * slowing)), 1, 0.02);
        CHECK_NEAR(pulled.world.turningSpeed(pulled.hinge), 0, 1e-9);
        std::printf("      with %.1f kg in it: %.2f N to pull it, and from %.2f m/s it ran out %.1f mm\n", loadKg,
                    needed, speed, ranOut * 1000);
    }
}

void testPlateOnLid() {
    test("open: a metal plate laid on a shut lid lies still on it and falls asleep");
    const Vec3 kSize{0.24, 0.24, 0.192}, kPlate{0.07, 0.07, 0.01};
    const Openable plan = openable(formOf(OpenableKind::BoxWithLid, kSize, 0.006), Material{}, Moves::Light);
    double mostSlid = 0, slowest = 0;
    for (const double aside : {-0.006, -0.005, -0.004}) {
        for (int i = 0; i < 9; ++i) {
            World world(kMayFallAsleep);
            const OpenableInWorld thing = addOpenable(world, plan, {}, Motion::Still);
            const double above = 0.000355 + i * 0.0000025;
            const Pose start{{aside, 0, kSize.z / 2 + above + kPlate.z / 2}, {}};
            const int plate = world.add(bodyOf(box(kPlate), start, physicsOf(kMetal)));
            double asleepAt = -1;
            for (long left = stepsIn(5); left > 0 && asleepAt < 0; --left) {
                world.step();
                if (world.isAsleep(plate) && world.isAsleep(thing.moving)) asleepAt = world.seconds();
            }
            const Vec3 lies = world.pose(plate).position;
            const double slid = std::hypot(lies.x - aside, lies.y), aboveLid = lies.z - kSize.z / 2 - kPlate.z / 2;
            const std::string where = number(aside * 1000) + " mm aside, from " + number(above * 1000) + " mm above: ";
            CHECK_MSG(asleepAt > 0, where + "still awake");
            CHECK_MSG(slid < 0.0001, where + "slid " + number(slid * 1000) + " mm");
            CHECK_MSG(std::fabs(aboveLid) < 0.0002, where + "ends " + number(aboveLid * 1000) + " mm above the lid");
            mostSlid = std::max(mostSlid, slid);
            slowest = std::max(slowest, asleepAt);
        }
    }
    std::printf("      slid by at most %.3f mm, asleep after at most %.2f s\n", mostSlid * 1000, slowest);
}

std::vector<int> putLoadsInto(World& world, const Kind& kind, const OpenableInWorld& thing) {
    const Vec3 kSide{0.02, 0.02, 0.02};
    const double floorThickness = kind.isDrawer() ? 2 * kWall + 0.001 : kWall;
    const double height = -kind.size.z / 2 + floorThickness + 0.0101;
    const Pose container = world.pose(kind.isDrawer() ? thing.moving : thing.frame);
    std::vector<int> loads;
    for (int i = 0; i < 4; ++i) {
        const Pose at{{i % 2 ? 0.025 : -0.02, i < 2 ? -0.025 : 0.025, height}, {}};
        const ShapePtr shape = i % 3 ? box(kSide) : ball(kSide);
        loads.push_back(world.add(bodyOf(shape, container * at, physicsOf(i % 2 ? kWood : kPlastic))));
    }
    return loads;
}

void checkRestsOpenBy(const Kind& kind, double share, bool sleeps) {
    World world(sleeps ? kMayFallAsleep : kAlwaysAwake);
    addFloor(world);
    const Openable plan = planOf(kind);
    const Pose stands{{0, 0, kind.size.z / 2}, {}};
    const OpenableInWorld thing = addOpenable(world, plan, stands, Motion::Free, share * plan.hinge.highest);
    std::vector<int> bodies = putLoadsInto(world, kind, thing);
    bodies.push_back(thing.frame);
    bodies.push_back(thing.moving);
    double asleepAt = -1;
    const auto stepAndNoteSleep = [&] {
        world.step();
        const auto isAsleep = [&](int body) { return world.isAsleep(body); };
        if (asleepAt < 0 && std::all_of(bodies.begin(), bodies.end(), isAsleep)) asleepAt = world.seconds();
    };
    for (long i = stepsIn(2); i > 0; --i) stepAndNoteSleep();

    std::vector<Pose> settled;
    for (int body : bodies) settled.push_back(world.pose(body));
    const double settledAngle = world.angle(thing.hinge);
    double fastest = 0, crept = 0;
    for (long i = stepsIn(58); i > 0; --i) {
        stepAndNoteSleep();
        for (int body : bodies) fastest = std::max(fastest, fastestPointSpeed(world, body));
    }
    for (size_t i = 0; i < bodies.size(); ++i) {
        crept = std::max(crept, length(world.pose(bodies[i]).position - settled[i].position));
    }
    const double openedFurther = world.angle(thing.hinge) - settledAngle;
    const std::string where = std::string(kind.name) + " open by " + number(share) + ": ";
    const std::string sleep = sleeps ? ", asleep after " + number(asleepAt) + " s" : "";
    std::printf("      %scrept %.6f mm, opened by %.1e, at most %.1e m/s%s\n", where.c_str(), crept * 1000,
                openedFurther, fastest, sleep.c_str());
    CHECK_MSG(crept < 0.00001, where + "it crept " + number(crept * 1000) + " mm");
    CHECK_MSG(std::fabs(openedFurther) < 1e-4, where + "opened by " + number(openedFurther));
    CHECK_MSG(fastest < 0.001, where + number(fastest) + " m/s");
    CHECK_NEAR(settledAngle, share * plan.hinge.highest, 0.001);
    CHECK_MSG(!sleeps || (asleepAt > 0 && asleepAt < 5), where + "asleep at " + number(asleepAt));
}

void testOpenablesRest() {
    test("open: shut, half open and wide open, with things in them, they stand a minute without a shiver and fall "
         "asleep");
    for (const Kind& kind : kKinds) {
        for (double share : {0.0, 0.5, 1.0}) {
            for (bool sleeps : {false, true}) checkRestsOpenBy(kind, share, sleeps);
        }
    }
}

void testArmOpens() {
    test("open: the SO-101 opens a drawer, a door and a lid by their handles with its motors alone, and they stay "
         "open");
    ArmOpens arm;
    World& world = arm.scene.world;
    struct Result {
        double pressedNewtons = 0, leanDegrees = 0, openedAtLetGo = 0, openedWhenArmIsBack = 0;
    };
    std::vector<Result> results(arm.things.size());
    while (world.seconds() < arm.secondsInAll() + 2) {
        arm.aim(world);
        world.step();
        for (size_t i = 0; i < arm.things.size(); ++i) {
            const ArmOpens::Thing& thing = arm.things[i];
            const OpenableInWorld& inWorld = thing.inWorld;
            Result& result = results[i];
            const double angle = world.angle(inWorld.hinge);
            result.leanDegrees = std::max(result.leanDegrees, degreesFromUpright(world.pose(inWorld.frame)));
            if (world.seconds() < thing.ended) result.openedAtLetGo = angle;
            if (world.seconds() < thing.ended + ArmOpens::kBack) result.openedWhenArmIsBack = angle;
            for (const Touch& touch : world.touches()) {
                const bool isIts = touch.bodyA == inWorld.moving || touch.bodyB == inWorld.moving;
                const bool isArms = arm.scene.isOfArm(touch.bodyA) || arm.scene.isOfArm(touch.bodyB);
                if (isIts && isArms) result.pressedNewtons = std::max(result.pressedNewtons, touch.forceNewtons);
            }
        }
    }
    for (size_t i = 0; i < arm.things.size(); ++i) {
        const ArmOpens::Thing& thing = arm.things[i];
        const Result& result = results[i];
        const HingePlan& hinge = thing.plan.hinge;
        const std::string name = thing.name;
        const double atEnd = world.angle(thing.inWorld.hinge), units = shownUnits(hinge);
        const double frameMoved = length(world.pose(thing.inWorld.frame).position - thing.stands.position);
        std::printf("      %-6s: open by %.1f %s when it let go, %.1f at the end, of %.1f; its frame moved %.1f mm and "
                    "leaned %.2f degrees; the fingers pressed with up to %.1f N\n", thing.name,
                    result.openedAtLetGo * units, unitOf(hinge), atEnd * units, thing.opens * units, frameMoved * 1000,
                    result.leanDegrees, result.pressedNewtons);
        CHECK_MSG(result.openedAtLetGo > 0.9 * thing.opens, name);
        CHECK_MSG(result.openedWhenArmIsBack > 0.9 * thing.opens, name + " was drawn along when the arm went back");
        CHECK_MSG(std::fabs(atEnd - result.openedWhenArmIsBack) < 1e-6, name + " did not stay as it was left");
        CHECK_MSG(frameMoved < 0.01, name + " moved by " + number(frameMoved));
    }
}

const struct {
    Moves moves;
    const char* name;
} kResistances[]{{Moves::Light, "light"}, {Moves::Normal, "normal"}, {Moves::Stiff, "stiff"}};

double openedAfterTwoSeconds(OpenableKind kind, Moves moves, const Quat& turn, double openedAtFirst) {
    World world(kAlwaysAwake);
    const Openable plan = openable(formOf(kind, kCabinetSize, kWall), physicsOf(kPlastic), moves);
    const OpenableInWorld thing = addOpenable(world, plan, {{0, 0, 1}, turn}, Motion::Still, openedAtFirst);
    run(world, 2);
    return world.angle(thing.hinge);
}

double lidDegreesAfterTwoSeconds(Moves moves, double degreesAtFirst) {
    const double openedAtFirst = degreesAtFirst * kRadiansPerDegree;
    return openedAfterTwoSeconds(OpenableKind::BoxWithLid, moves, {}, openedAtFirst) / kRadiansPerDegree;
}

void testLidsLetGoHalfOpen() {
    test("open: let go half open, a light lid falls shut, and a normal and a stiff one stay");
    for (const auto& [moves, name] : kResistances) {
        const double degrees = lidDegreesAfterTwoSeconds(moves, 45);
        const bool fallsShut = moves == Moves::Light;
        CHECK_MSG(fallsShut ? degrees < 1 : std::fabs(degrees - 45) < 0.1,
                  std::string(name) + ": " + number(degrees) + " degrees");
    }
    CHECK(std::fabs(lidDegreesAfterTwoSeconds(Moves::Light, 55) - 55) < 0.1);
}

void testOpenByThemselvesWhenLeaning() {
    test("open: a door and a drawer open by themselves once the cabinet leans forward: a light one first, a stiff one "
         "never does");
    const struct {
        OpenableKind kind;
        double leanDegreesWhereSoManyOpen[3];
        double unit;
    } kinds[]{{OpenableKind::CabinetWithDoor, {5, 11, 20}, kRadiansPerDegree},
              {OpenableKind::CabinetWithDrawer, {8, 15, 25}, 0.001}};
    for (const auto& [kind, leanDegreesWhereSoManyOpen, unit] : kinds) {
        for (int howManyOpen = 0; howManyOpen < 3; ++howManyOpen) {
            const double leanDegrees = leanDegreesWhereSoManyOpen[howManyOpen];
            const Quat lean = rotationAbout({0, 1, 0}, -leanDegrees);
            for (int i = 0; i < 3; ++i) {
                const auto& [moves, name] = kResistances[i];
                const double opened = openedAfterTwoSeconds(kind, moves, lean, 0) / unit;
                const bool opens = i < howManyOpen;
                CHECK_MSG(opens ? opened > 10 : opened < 0.1,
                          std::string(name) + " at " + number(leanDegrees) + ": " + number(opened));
            }
        }
    }
    const Quat frontDown = rotationAbout({0, 1, 0}, -90);
    for (double degreesAtFirst : {0.0, 30.0, 90.0}) {
        const double opened = openedAfterTwoSeconds(OpenableKind::CabinetWithDoor, Moves::Stiff, frontDown,
                                                    degreesAtFirst * kRadiansPerDegree);
        const double degrees = opened / kRadiansPerDegree;
        CHECK_MSG(std::fabs(degrees - degreesAtFirst) < 0.1,
                  "stiff, with the front down: " + number(degrees) + " of " + number(degreesAtFirst));
    }
}

void testArmOpensLightAndStiffOnes() {
    test("open: the SO-101 opens light ones too, and stiff ones while they are anchored");
    const struct {
        const char* name;
        Moves moves;
        Motion frames;
        bool opens;
    } runs[]{{"light", Moves::Light, Motion::Free, true},
             {"stiff and anchored", Moves::Stiff, Motion::Still, true},
             {"stiff and loose", Moves::Stiff, Motion::Free, false}};
    for (const auto& run : runs) {
        ArmOpens arm(physicsOf(kPlastic), run.moves, run.frames);
        World& world = arm.scene.world;
        while (world.seconds() < arm.secondsInAll() + 0.5) {
            arm.aim(world);
            world.step();
        }
        std::printf("      %-18s:", run.name);
        for (const ArmOpens::Thing& thing : arm.things) {
            const HingePlan& hinge = thing.plan.hinge;
            const double units = shownUnits(hinge), opened = world.angle(thing.inWorld.hinge);
            const double movedMm = length(world.pose(thing.inWorld.frame).position - thing.stands.position) * 1000;
            std::printf(" %s %.0f of %.0f %s, frame moved %.0f mm;", thing.name, opened * units, thing.opens * units,
                        unitOf(hinge), movedMm);
            if (run.opens) {
                CHECK_MSG(opened > 0.9 * thing.opens && movedMm < 10, std::string(run.name) + " " + thing.name);
            }
        }
        std::printf("\n");
    }
}

enum class LedBy { Path, Motors };

struct LedArmScene {
    ArmScene scene;
    std::vector<double> ledTo;

    LedArmScene(const std::vector<double>& start, LedBy leader) : scene(start, kArmMotors, false), ledTo(start) {
        if (leader == LedBy::Path) {
            setOnPath(true);
        } else {
            letMotorsTakeOver();
        }
    }
    World& world() { return scene.world; }
    const World& world() const { return scene.world; }

    void letMotorsTakeOver() {
        setOnPath(false);
        passThroughUntilApart();
    }
    void passThroughUntilApart() { scene.world.letPassUntilApart(scene.arm.base); }

    void leadTo(const std::vector<double>& to, double seconds, const std::function<void()>& afterStep = {}) {
        const long steps = std::max(1L, stepsIn(seconds));
        const std::vector<double> from = ledTo;
        for (long i = 1; i <= steps; ++i) {
            const double share = static_cast<double>(i) / steps;
            const std::vector<double> before = ledTo;
            for (size_t j = 0; j < ledTo.size(); ++j) ledTo[j] = from[j] + (to[j] - from[j]) * share;
            for (int k = 0; k < kJointCount; ++k) {
                const int joint = modelJointOf(k);
                scene.world.setGoal(scene.hinge(k), {ledTo[joint], (ledTo[joint] - before[joint]) / kStep});
            }
            scene.world.step();
            if (afterStep) afterStep();
        }
    }
    void stay(double seconds, const std::function<void()>& afterStep = {}) { leadTo(ledTo, seconds, afterStep); }

    Vec3 fingertips() const {
        return (scene.world.pose(scene.body("gripper_link")) * Pose{ArmOpens::kBetweenFingertips, {}}).position;
    }

private:
    void setOnPath(bool isOnPath) {
        for (int k = 0; k < kJointCount; ++k) scene.world.setOnPath(scene.hinge(k), isOnPath);
    }
};

const double kSlowDegreesPerSecond = 10, kUsualDegreesPerSecond = 42, kFastestDegreesPerSecond = 46;

std::vector<double> jointsReachingAt(double panDegrees) { return modelAngles({panDegrees, -50, 80, 20, 0, 0}); }
std::vector<double> jointsLiftedTo(double shoulderDegrees) { return modelAngles({0, shoulderDegrees, 80, 20, 0, 0}); }

Vec3 fingertipsFor(const std::vector<double>& joints) {
    return (gripperPoseFor(joints) * Pose{ArmOpens::kBetweenFingertips, {}}).position;
}

Vec3 panAxis() { return (fingertipsFor(jointsReachingAt(0)) + fingertipsFor(jointsReachingAt(180))) * 0.5; }

Pose poseInTheWay(double panDegrees, Vec3 size, double overlap, double height, const Quat& extraTurn = {}) {
    const Vec3 fingertips = fingertipsFor(jointsReachingAt(panDegrees)), axis = panAxis();
    const Vec3 outwards = normalize(Vec3{fingertips.x - axis.x, fingertips.y - axis.y, 0});
    const Vec3 middle = Vec3{fingertips.x, fingertips.y, 0} + outwards * (size.x / 2 - overlap);
    return {{middle.x, middle.y, height}, rotationAbout({0, 0, 1}, panDegrees) * extraTurn};
}

double heightOfMovingPiece(const Kind& kind) { return kind.isLid() ? kind.size.z / 2 - kWall / 2 : 0; }

Pose poseWithMovingPieceInTheWay(double panDegrees, const Kind& kind, double overlap) {
    const double fingertipHeight = fingertipsFor(jointsReachingAt(panDegrees)).z;
    return poseInTheWay(panDegrees, kind.size, overlap, fingertipHeight - heightOfMovingPiece(kind));
}

Pose poseWithHandleAt(const Openable& plan, double opened, const Quat& turn, Vec3 place) {
    return {place - mat3Of(turn) * (movingPoseInFrame(plan, opened) * plan.handle).position, turn};
}

double depthInside(const Pose& stands, Vec3 size, Vec3 place) {
    const Vec3 at = (inverseOf(stands) * Pose{place, {}}).position;
    return std::min({size.x / 2 - std::fabs(at.x), size.y / 2 - std::fabs(at.y), size.z / 2 - std::fabs(at.z)});
}

double allowedPastEndStop(const HingePlan& hinge) { return hinge.slides ? 0.002 : 2 * kRadiansPerDegree; }

struct ArmEffect {
    double leastGap = 0, mostForce = 0, topSpeed = 0;
    double pastEndStop = 0, fingersDepth = 0;
    long steps = 0, goneThroughSteps = 0;

    void noteTouches(const ArmScene& scene, const std::vector<int>& bodies) {
        const auto isIts = [&](int body) { return std::find(bodies.begin(), bodies.end(), body) != bodies.end(); };
        isTouched_ = false;
        for (const Touch& touch : scene.world.touches()) {
            if (!(isIts(touch.bodyA) || isIts(touch.bodyB))) continue;
            if (!(scene.isOfArm(touch.bodyA) || scene.isOfArm(touch.bodyB))) continue;
            leastGap = std::min(leastGap, touch.gapMetres);
            mostForce = std::max(mostForce, touch.forceNewtons);
            isTouched_ = true;
        }
        for (int body : bodies) topSpeed = std::max(topSpeed, fastestPointSpeed(scene.world, body));
        ++steps;
    }
    void noteTouchesAndFingers(const LedArmScene& arm, const std::vector<int>& bodies, Vec3 size) {
        noteTouches(arm.scene, bodies);
        const double depth = depthInside(arm.world().pose(bodies.front()), size, arm.fingertips());
        fingersDepth = std::max(fingersDepth, depth);
        if (depth > 0 && !isTouched_) ++goneThroughSteps;
    }
    void noteOpenable(const LedArmScene& arm, const HingePlan& hinge, const OpenableInWorld& thing, Vec3 size) {
        noteTouchesAndFingers(arm, {thing.frame, thing.moving}, size);
        const double angle = arm.world().angle(thing.hinge);
        pastEndStop = std::max({pastEndStop, hinge.lowest - angle, angle - hinge.highest});
    }

private:
    bool isTouched_ = false;
};

struct PushedAlong {
    double metres = 0;
    ArmEffect effect;
};

PushedAlong pushAlong(bool isCabinet, double overlap, double degreesPerSecond) {
    const double kStartPan = -40, kThingPan = 15, kEndPan = 45;
    LedArmScene arm(jointsReachingAt(kStartPan), LedBy::Path);
    const Openable plan = planOf(kDoor);
    const Pose stands = poseInTheWay(kThingPan, kCabinetSize, overlap, kCabinetSize.z / 2);
    std::vector<int> bodies;
    if (isCabinet) {
        const OpenableInWorld thing = addOpenable(arm.world(), plan, stands);
        bodies = {thing.frame, thing.moving};
    } else {
        std::vector<Piece> cabinetPieces = plan.frame.pieces;
        cabinetPieces.insert(cabinetPieces.end(), plan.moving.pieces.begin(), plan.moving.pieces.end());
        BodyPlan equallyHeavyBox = bodyOf(box(kCabinetSize), stands, physicsOf(kPlastic));
        equallyHeavyBox.mass = massOfBox(massOf(cabinetPieces).kg, kCabinetSize);
        bodies = {arm.world().add(equallyHeavyBox)};
    }
    PushedAlong pushed;
    const auto watch = [&] { pushed.effect.noteTouchesAndFingers(arm, bodies, kCabinetSize); };
    arm.leadTo(jointsReachingAt(kEndPan), (kEndPan - kStartPan) / degreesPerSecond, watch);
    arm.stay(0.5, watch);
    const Vec3 moved = arm.world().pose(bodies.front()).position - stands.position;
    pushed.metres = std::hypot(moved.x, moved.y);
    return pushed;
}

void testPushesALooseCabinet() {
    test("open: an arm on its path pushes a loose cabinet as far as a loose box of the same size and weight, at every "
         "speed the real arm can manage");
    const double kGrazing = 0.02, kThroughMiddle = kCabinetSize.x / 2;
    for (const double overlap : {kGrazing, kThroughMiddle}) {
        for (double degreesPerSecond : {kSlowDegreesPerSecond, kUsualDegreesPerSecond, kFastestDegreesPerSecond}) {
            const PushedAlong box = pushAlong(false, overlap, degreesPerSecond);
            const PushedAlong cabinet = pushAlong(true, overlap, degreesPerSecond);
            std::printf("      %-7s at %3.0f degrees a second: the box went %6.1f mm and the cabinet %6.1f mm; they "
                        "were %.2f and %.2f mm inside the arm, and ghosts in %ld and %ld of %ld steps\n",
                        overlap == kGrazing ? "grazed" : "driven", degreesPerSecond, box.metres * 1000,
                        cabinet.metres * 1000, box.effect.leastGap * -1000, cabinet.effect.leastGap * -1000,
                        box.effect.goneThroughSteps, cabinet.effect.goneThroughSteps, cabinet.effect.steps);
            const std::string where = number(overlap) + " m in at " + number(degreesPerSecond) + " degrees a second: ";
            CHECK_MSG(cabinet.effect.leastGap > -0.002,
                      where + "they were " + number(cabinet.effect.leastGap) + " m deep, so they did not begin apart");
            CHECK_MSG(box.metres > 0.02, where + "the box went only " + number(box.metres) + " m");
            CHECK_MSG(cabinet.metres > 0.6 * box.metres,
                      where + "the cabinet went " + number(cabinet.metres) + " m and the box " + number(box.metres));
            CHECK_MSG(cabinet.effect.goneThroughSteps == 0,
                      where + "the cabinet was a ghost in " + number(cabinet.effect.goneThroughSteps) + " steps");
        }
    }
}

struct Sweep {
    std::vector<double> from, to;
    double seconds;
    Pose thingStands;
};

Sweep sweepUpThroughHandle(const Openable& plan, double opened) {
    const Vec3 handle = fingertipsFor(jointsLiftedTo(-78));
    return {jointsLiftedTo(-70), jointsLiftedTo(-90), 1.0, poseWithHandleAt(plan, opened, {}, handle)};
}

Sweep sweepAcross(const Kind& kind) {
    const double kStartPan = -10, kThingPan = 15, kEndPan = 45, kOverlap = 0.015;
    const Quat turnedToGiveWay = kind.isDrawer() ? rotationAbout({0, 0, 1}, 90) : Quat{};
    const double height = fingertipsFor(jointsReachingAt(kThingPan)).z;
    return {jointsReachingAt(kStartPan), jointsReachingAt(kEndPan), (kEndPan - kStartPan) / kUsualDegreesPerSecond,
            poseInTheWay(kThingPan, kind.size, kOverlap, height, turnedToGiveWay)};
}

void testTurnsWhatCanStillMove() {
    test("open: an arm on its path turns a door, a lid and a drawer that are in its way and can still move");
    for (const Kind& kind : kKinds) {
        const Openable plan = planOf(kind);
        const HingePlan& hinge = plan.hinge;
        const double openedAtFirst = 0.15 * hinge.highest;
        const Sweep sweep = kind.isLid() ? sweepUpThroughHandle(plan, openedAtFirst) : sweepAcross(kind);
        LedArmScene arm(sweep.from, LedBy::Path);
        const OpenableInWorld thing = addOpenable(arm.world(), plan, sweep.thingStands, Motion::Still, openedAtFirst);
        const double angleBefore = arm.world().angle(thing.hinge);
        ArmEffect effect;
        const auto watch = [&] { effect.noteOpenable(arm, hinge, thing, kind.size); };
        arm.leadTo(sweep.to, sweep.seconds, watch);
        arm.stay(0.5, watch);
        const double moved = arm.world().angle(thing.hinge) - angleBefore, units = shownUnits(hinge);
        std::printf("      %-6s: the arm moved it by %6.1f %s of %5.1f, pressing with up to %6.1f N, a ghost in %ld "
                    "of %ld steps\n", kind.name, moved * units, unitOf(hinge), hinge.highest * units, effect.mostForce,
                    effect.goneThroughSteps, effect.steps);
        CHECK_MSG(std::fabs(moved) > 0.08 * hinge.highest, std::string(kind.name) + " moved by " + number(moved));
        CHECK_MSG(effect.pastEndStop < allowedPastEndStop(hinge),
                  std::string(kind.name) + " was pressed past its end stop by " + number(effect.pastEndStop));
    }
}

void checkGoesThroughAnchored(const Kind& kind, double share, bool motorsTakeOver) {
    const double kStartPan = -10, kThingPan = 15;
    const double seconds = (kThingPan - kStartPan) / kUsualDegreesPerSecond;
    LedArmScene arm(jointsReachingAt(kStartPan), LedBy::Path);
    const Openable plan = planOf(kind);
    const Pose stands = poseWithMovingPieceInTheWay(kThingPan, kind, kind.size.x / 2);
    const OpenableInWorld thing = addOpenable(arm.world(), plan, stands, Motion::Still, share * plan.hinge.highest);
    ArmEffect goingIn, after;
    const auto watchGoingIn = [&] { goingIn.noteOpenable(arm, plan.hinge, thing, kind.size); };
    const auto watchAfter = [&] { after.noteOpenable(arm, plan.hinge, thing, kind.size); };
    arm.leadTo(jointsReachingAt(kThingPan), seconds, watchGoingIn);
    if (motorsTakeOver) {
        arm.letMotorsTakeOver();
        arm.stay(1.0, watchAfter);
    } else {
        arm.leadTo(jointsReachingAt(kStartPan), seconds, watchAfter);
        arm.stay(0.5, watchAfter);
    }
    const std::string ending = motorsTakeOver ? "its motors took over inside it" : "it left again";
    std::printf("      %-6s open by %.1f: the fingers got %4.1f mm inside it, pressed with up to %9.1f N, a ghost in "
                "%3ld of %3ld steps, past an end stop by %.1e; then %s and nothing went faster than %.3f m/s\n",
                kind.name, share, goingIn.fingersDepth * 1000, goingIn.mostForce, goingIn.goneThroughSteps,
                goingIn.steps, goingIn.pastEndStop, ending.c_str(), after.topSpeed);
    const std::string where = std::string(kind.name) + " open by " + number(share) + ": ";
    CHECK_MSG(goingIn.goneThroughSteps > 0, where + "the arm never went through it");
    CHECK_MSG(goingIn.pastEndStop < allowedPastEndStop(plan.hinge),
              where + "it was pressed past its end stop by " + number(goingIn.pastEndStop));
    CHECK_MSG(after.topSpeed < 0.1, where + ending + " and it went at " + number(after.topSpeed) + " m/s");
}

void testGoesThroughWhatCannotGiveWay() {
    test("open: an arm on its path goes through an anchored thing that opens, presses no hinge past its end stop, and "
         "throws nothing when it leaves or its motors take over inside it");
    for (const Kind& kind : kKinds) {
        checkGoesThroughAnchored(kind, 0, false);
        for (const double share : {0.0, 0.5, 1.0}) checkGoesThroughAnchored(kind, share, true);
    }
}

void checkGoesThroughOnFloor(const Kind& kind, double degreesPerSecond) {
    const double kShoulderAbove = -85, kShoulderDown = -40;
    LedArmScene arm(jointsLiftedTo(kShoulderAbove), LedBy::Path);
    const Openable plan = planOf(kind);
    const Vec3 under = fingertipsFor(jointsLiftedTo(-55));
    const Pose stands{{under.x, under.y, kind.size.z / 2}, {}};
    const OpenableInWorld thing = addOpenable(arm.world(), plan, stands);
    arm.passThroughUntilApart();
    ArmEffect effect;
    const auto watch = [&] { effect.noteOpenable(arm, plan.hinge, thing, kind.size); };
    const double seconds = (kShoulderDown - kShoulderAbove) / degreesPerSecond;
    arm.leadTo(jointsLiftedTo(kShoulderDown), seconds, watch);
    arm.stay(0.5, watch);
    arm.leadTo(jointsLiftedTo(kShoulderAbove), seconds, watch);
    arm.stay(1, watch);
    const double went = length(arm.world().pose(thing.frame).position - stands.position);
    std::printf("      %-6s at %2.0f degrees a second: they were at most %.2f mm in each other, it was a ghost in %ld "
                "of %ld steps, went at up to %.2f m/s and ended %.1f mm away\n", kind.name, degreesPerSecond,
                effect.leastGap * -1000, effect.goneThroughSteps, effect.steps, effect.topSpeed, went * 1000);
    const std::string where = std::string(kind.name) + " at " + number(degreesPerSecond) + " degrees a second: ";
    CHECK_MSG(effect.goneThroughSteps > 0, where + "the arm never went through it");
    CHECK_MSG(effect.leastGap > -0.005, where + "they were pressed " + number(effect.leastGap) + " m into each other");
    CHECK_MSG(effect.topSpeed < 0.5, where + "it was shot away at " + number(effect.topSpeed) + " m/s");
    CHECK_MSG(went < 0.02, where + "it ended " + number(went) + " m away");
    CHECK_MSG(effect.pastEndStop < allowedPastEndStop(plan.hinge),
              where + "it was pressed past its end stop by " + number(effect.pastEndStop));
}

void testGoesThroughWhatIsPressedOntoTheFloor() {
    test("open: an arm on its path that comes down on a loose thing that opens goes through it, and does not shoot it "
         "away");
    for (const Kind& kind : kKinds) {
        for (const double speed : {kSlowDegreesPerSecond, kUsualDegreesPerSecond}) checkGoesThroughOnFloor(kind, speed);
    }
}

void testBeginsInsideOne() {
    test("open: an arm that begins inside a thing that opens comes out of it calmly, and touches it again once it is "
         "out");
    const double kInsidePan = 0, kOutsidePan = -50;
    const double seconds = (kInsidePan - kOutsidePan) / kUsualDegreesPerSecond;
    for (const Kind& kind : kKinds) {
        LedArmScene arm(jointsReachingAt(kInsidePan), LedBy::Motors);
        const Openable plan = planOf(kind);
        const Pose stands = poseInTheWay(kInsidePan, kind.size, kind.size.x / 2, kind.size.z / 2);
        const OpenableInWorld thing = addOpenable(arm.world(), plan, stands);
        arm.passThroughUntilApart();
        ArmEffect leaving, again;
        const auto watchLeaving = [&] { leaving.noteOpenable(arm, plan.hinge, thing, kind.size); };
        const auto watchAgain = [&] { again.noteTouches(arm.scene, {thing.frame, thing.moving}); };
        arm.stay(0.5, watchLeaving);
        arm.leadTo(jointsReachingAt(kOutsidePan), seconds, watchLeaving);
        arm.stay(0.5, watchLeaving);
        const double flung = length(arm.world().pose(thing.frame).position - stands.position);
        arm.leadTo(jointsReachingAt(kInsidePan), seconds, watchAgain);
        arm.stay(0.5, watchAgain);
        std::printf("      %-6s: while the arm came out it went %5.1f mm at up to %.3f m/s and was pressed with %.2f "
                    "N; pressing it again took %5.1f N\n", kind.name, flung * 1000, leaving.topSpeed,
                    leaving.mostForce, again.mostForce);
        const std::string name = kind.name;
        CHECK_MSG(flung < 0.03, name + " was flung " + number(flung) + " m while the arm came out");
        CHECK_MSG(leaving.topSpeed < 0.25,
                  name + " went at " + number(leaving.topSpeed) + " m/s while the arm came out");
        CHECK_MSG(again.mostForce > 0.1, name + " was not touched again, only " + number(again.mostForce) + " N");
    }
}

void testMotorsNeverGoThrough() {
    test("open: an arm driven by its motors alone never goes through a thing that opens, however hard it presses");
    const double kStartPan = -10, kThingPan = 15, kGoalPan = 60;
    for (const Kind& kind : kKinds) {
        LedArmScene arm(jointsReachingAt(kStartPan), LedBy::Motors);
        const Openable plan = planOf(kind);
        const Pose stands = poseWithMovingPieceInTheWay(kThingPan, kind, kind.size.x / 2);
        const OpenableInWorld thing = addOpenable(arm.world(), plan, stands, Motion::Still);
        ArmEffect effect;
        const auto watch = [&] { effect.noteOpenable(arm, plan.hinge, thing, kind.size); };
        arm.leadTo(jointsReachingAt(kGoalPan), (kGoalPan - kStartPan) / kUsualDegreesPerSecond, watch);
        arm.stay(2.0, watch);
        const double depthAtEnd = depthInside(arm.world().pose(thing.frame), kind.size, arm.fingertips());
        std::printf("      %-6s: the fingers got %5.2f mm inside it and ended %5.2f mm inside, pressing with up to "
                    "%5.1f N\n", kind.name, effect.fingersDepth * 1000, depthAtEnd * 1000, effect.mostForce);
        CHECK_MSG(effect.fingersDepth < 0.005,
                  std::string(kind.name) + ": the fingers got " + number(effect.fingersDepth) + " m into it");
        CHECK_MSG(effect.pastEndStop < allowedPastEndStop(plan.hinge),
                  std::string(kind.name) + " was pressed past its end stop by " + number(effect.pastEndStop));
    }
}

void testGripperShutsThroughHandle() {
    test("open: what becomes of a handle when the arm that follows the real one shuts its gripper right through it");
    ArmOpens arm;
    World& world = arm.scene.world;
    for (int k = 0; k < kJointCount; ++k) world.setOnPath(arm.scene.hinge(k), true);
    const double shutOnAir = armFiles().arm.robot.joints[modelJointOf(kGripper)].lower;
    std::vector<ArmEffect> effects(arm.things.size());
    std::vector<double> opened(arm.things.size(), 0);
    while (world.seconds() < arm.secondsInAll() + 2) {
        arm.aim(world);
        for (const ArmOpens::Thing& thing : arm.things) {
            const bool isHeld = world.seconds() >= thing.began && world.seconds() < thing.ended - ArmOpens::kLetGo;
            if (isHeld) world.setGoal(arm.scene.hinge(kGripper), {shutOnAir, 0});
        }
        world.step();
        for (size_t i = 0; i < arm.things.size(); ++i) {
            const ArmOpens::Thing& thing = arm.things[i];
            effects[i].noteTouches(arm.scene, {thing.inWorld.frame, thing.inWorld.moving});
            if (world.seconds() < thing.ended) opened[i] = world.angle(thing.inWorld.hinge);
        }
    }
    for (size_t i = 0; i < arm.things.size(); ++i) {
        const ArmOpens::Thing& thing = arm.things[i];
        const HingePlan& hinge = thing.plan.hinge;
        const double units = shownUnits(hinge);
        const double frameMoved = length(world.pose(thing.inWorld.frame).position - thing.stands.position);
        std::printf("      %-6s: the fingers pressed the bar with up to %9.1f N and were %5.2f mm into it; the thing "
                    "ended %6.1f %s open of %5.1f, its frame went %6.1f mm, and nothing of it ever went faster than "
                    "%.2f m/s\n", thing.name, effects[i].mostForce, effects[i].leastGap * -1000, opened[i] * units,
                    unitOf(hinge), thing.opens * units, frameMoved * 1000, effects[i].topSpeed);
        CHECK_MSG(std::isfinite(frameMoved) && frameMoved < 2.0,
                  std::string(thing.name) + " left the room: " + number(frameMoved) + " m");
        CHECK_MSG(std::isfinite(world.angle(thing.inWorld.hinge)), std::string(thing.name) + " has no angle any more");
    }
}

const double kPicturesPerSecond = 60;
const int kTimedPictures = 60 * 8;

struct TimedScene {
    const char* name;
    double armsFromMiddle;
    std::vector<double> degrees, sweepDegrees;
    bool opensAndShuts;
};

struct ThingsAmongArms {
    World world{kAlwaysAwake};
    std::vector<OpenableInWorld> things;
    std::vector<double> highest;
    std::vector<ArmInWorld> arms;

    explicit ThingsAmongArms(const TimedScene& scene) {
        addFloor(world);
        for (int i = 0; i < 3; ++i) {
            const Kind& kind = kKinds[i];
            const Quat armTurn = rotationAbout({0, 0, 1}, 120 * i), thingTurn = rotationAbout({0, 0, 1}, 120 * i + 60);
            Openable plan = planOf(kind);
            highest.push_back(plan.hinge.highest);
            if (scene.opensAndShuts) plan.hinge.motor = handAtHinge(plan.hinge.slides ? 3 : 0.3, plan.hinge.highest);
            const Vec3 outwards = mat3Of(thingTurn).x * -0.13;
            things.push_back(addOpenable(world, plan, {{outwards.x, outwards.y, kind.size.z / 2}, thingTurn}));
            const Vec3 armStands = mat3Of(armTurn).x * -scene.armsFromMiddle + armFiles().onFloor.position;
            arms.push_back(addArm(world, armFiles().arm.robot, armFiles().pieces, {armStands, armTurn},
                                  modelAngles(scene.degrees), kArmMotors, Motion::Free));
        }
        for (int i = 0; i < 10; ++i) addBoxInto(i % 3, i / 3 % 2 ? 0.025 : -0.015, i / 6 ? 0.025 : -0.025);
    }

    void addBoxInto(int thing, double x, double y) {
        const Kind& kind = kKinds[thing];
        const double kSide = 0.03, floorThickness = kind.isDrawer() ? 0.009 : 0.004;
        const Pose at{{x, y, -kind.size.z / 2 + floorThickness + 0.0152}, {}};
        const int container = kind.isDrawer() ? things[thing].moving : things[thing].frame;
        world.add(bodyOf(box({kSide, kSide, kSide}), world.pose(container) * at, physicsOf(kWood)));
    }

    void stepOnePicture(const TimedScene& scene, double seconds) {
        std::vector<double> degrees = scene.degrees;
        for (int k = 0; k < kJointCount; ++k) degrees[k] += scene.sweepDegrees[k] * std::sin(seconds * M_PI / 2);
        const std::vector<double> goals = modelAngles(degrees);
        for (const ArmInWorld& arm : arms) {
            for (size_t joint = 0; joint < goals.size(); ++joint) {
                if (arm.hingeOfJoint[joint] >= 0) world.setGoal(arm.hingeOfJoint[joint], {goals[joint], 0});
            }
        }
        for (size_t i = 0; scene.opensAndShuts && i < things.size(); ++i) {
            world.setGoal(things[i].hinge, {highest[i] * 0.5 * (1 - std::cos(seconds * M_PI)), 0});
        }
        run(world, 1 / kPicturesPerSecond);
    }
};

struct PictureTimes {
    std::vector<double> leastMilliseconds = std::vector<double>(kTimedPictures, 1e300);
    double slowestInFirstRun = 0, gapAtStart = 0;
    size_t mostTouches = 0;
};

PictureTimes timePictures(const TimedScene& scene) {
    const int kRuns = 5;
    PictureTimes times;
    for (int runNumber = 0; runNumber < kRuns; ++runNumber) {
        ThingsAmongArms among(scene);
        for (int picture = 0; picture < kTimedPictures; ++picture) {
            const auto start = std::chrono::steady_clock::now();
            among.stepOnePicture(scene, picture / kPicturesPerSecond);
            const std::chrono::duration<double, std::milli> took = std::chrono::steady_clock::now() - start;
            times.leastMilliseconds[picture] = std::min(times.leastMilliseconds[picture], took.count());
            if (runNumber > 0) continue;
            const std::vector<Touch> touches = among.world.touches();
            times.slowestInFirstRun = std::max(times.slowestInFirstRun, took.count());
            times.mostTouches = std::max(times.mostTouches, touches.size());
            if (picture > 0) continue;
            for (const Touch& touch : touches) times.gapAtStart = std::min(times.gapAtStart, touch.gapMetres);
        }
    }
    return times;
}

}

void testSlides() {
    testDrawerSlidesDownSlope();
    testBeadOnDrivenRod();
    testBeadSlowsFreeRod();
    testPendulumOnCart();
    testMotorOnSlide();
    testFrictionByLoad();
    testUprightRailRubsNothing();
    testBeadRubsOnDrivenRod();
    testDrawerStopsAtEnd();
    testComesBackFromPastEnd();
    testTumblingKeepsMomentum();
    testMotorMovesLooseCabinetBack();
    testSameMotionToTheLastBit();
}

void testThingsThatOpen() {
    testWeightsOfOpenables();
    testPartsStayApart();
    testSizesOfOpenables();
    testLidSwings();
    testDrawerCarries();
    testShakenBox();
    testCabinetTips();
    testOpenableInAir();
    testDrawerOnSlope();
    testFullDrawer();
    testPlateOnLid();
    testOpenablesRest();
    testArmOpens();
    testLidsLetGoHalfOpen();
    testOpenByThemselvesWhenLeaning();
    testArmOpensLightAndStiffOnes();
    testPushesALooseCabinet();
    testTurnsWhatCanStillMove();
    testGoesThroughWhatCannotGiveWay();
    testGoesThroughWhatIsPressedOntoTheFloor();
    testBeginsInsideOne();
    testMotorsNeverGoThrough();
    testGripperShutsThroughHandle();
}

int timeThingsThatOpen() {
    const double kFastMilliseconds = 2;
    std::printf("\nA box, a door and a drawer with ten boxes in them, among three loose arms. All awake, as above.\n");
    const TimedScene scenes[]{
        {"the arms turn beside them", 0.42, {0, -60, 0, 30, 0, 0}, {60, 0, 0, 0, 0, 0}, false},
        {"the same, while they open and shut", 0.42, {0, -60, 0, 30, 0, 0}, {60, 0, 0, 0, 0, 0}, true},
        {"the arms fall over onto them", 0.42, {0, 10, -30, 20, 0, 30}, {30, 40, 0, 30, 0, 30}, true},
        {"the arms sweep them about", 0.38, {0, 10, 20, 20, 0, 30}, {60, 30, 20, 20, 0, 30}, true}};
    bool areFast = true;
    for (const TimedScene& scene : scenes) {
        const PictureTimes times = timePictures(scene);
        std::vector<double> sorted = times.leastMilliseconds;
        const auto slowest = std::max_element(sorted.begin(), sorted.end());
        const double slowestAtSeconds = (slowest - sorted.begin()) / kPicturesPerSecond;
        std::sort(sorted.begin(), sorted.end());
        std::printf("%38s %6.3f %10.3f %10.3f %10.2f %14.3f   (%zu touches)\n", scene.name, sorted[sorted.size() / 2],
                    sorted[sorted.size() * 99 / 100], sorted.back(), slowestAtSeconds, times.slowestInFirstRun,
                    times.mostTouches);
        if (sorted.back() >= kFastMilliseconds) areFast = false;
        if (times.gapAtStart < -0.002) {
            std::printf("%38s begins with things %.0f mm inside each other\n", "", times.gapAtStart * -1000);
            areFast = false;
        }
    }
    return areFast ? 0 : 1;
}
