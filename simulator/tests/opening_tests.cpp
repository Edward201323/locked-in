// Slides, against formulas, from the poses and speeds of the bodies alone.

#include "opening_tests.h"

#include <algorithm>
#include <cstring>

#include "arm_scene.h"

namespace {

using namespace physics;
using physics::Material;
using physics::Pose;

Quat about(Vec3 axis, double degrees) { return turnAlong(normalize(axis) * (degrees * kRadiansPerDegree)); }

const Quat kAlongX = about({0, 1, 0}, 90), kAlongY = about({1, 0, 0}, -90);  // Of a hinge: its z points along the room's x or y.

Mass massOfBox(double kg, Vec3 size, Vec3 centre = {}) {
    const double x = size.x * size.x, y = size.y * size.y, z = size.z * size.z;
    return {kg, centre, {{kg * (y + z) / 12, 0, 0}, {0, kg * (x + z) / 12, 0}, {0, 0, kg * (x + y) / 12}}};
}

// Something that weighs but never touches anything.
BodyPlan ghost(const Mass& mass, const Pose& pose = {}) {
    static int number = 0;
    BodyPlan plan;
    plan.pieces = {{box({0.001, 0.001, 0.001}), {{0, 0, 50.0 + ++number}, {}}, {}}};
    plan.mass = mass, plan.pose = pose;
    return plan;
}

// A world of bodies that hang on each other, which adds up what they do from their poses, speeds and masses.
struct Machine {
    World world;
    std::vector<std::pair<int, Mass>> weighed;
    std::vector<HingePlan> plans;

    explicit Machine(Vec3 gravity, bool letsThingsSleep = false) : world(Settings{gravity, letsThingsSleep}) {}
    int addStill(const Pose& pose = {}) {
        BodyPlan plan = ghost({}, pose);
        plan.motion = Motion::Still, plan.mass.reset();
        return world.add(plan);
    }
    int add(const BodyPlan& plan) {
        const int body = world.add(plan);
        weighed.push_back({body, *plan.mass});
        return body;
    }
    int hang(const HingePlan& plan) {
        plans.push_back(plan);
        return world.addHinge(plan);
    }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
    // By how much the frames of a hinge are apart in a way that it does not allow, in metres and radians.
    double opening() const {
        double widest = 0;
        for (const HingePlan& plan : plans) {
            const Pose a = world.pose(plan.bodyA) * plan.inA, b = world.pose(plan.bodyB) * plan.inB;
            const Vec3 z = mat3Of(a.turn).z, apart = b.position - a.position;
            const Vec3 turned = wayBetween(a.turn, b.turn);
            widest = std::max({widest, length(plan.slides ? apart - z * dot(z, apart) : apart),
                               length(plan.slides ? turned : turned - z * dot(z, turned))});
        }
        return widest;
    }

    struct Sums {
        double kg = 0, energy = 0;
        Vec3 centre, momentum, turning;  // The last about the centre.
    };
    Sums sums() const {
        Sums sums;
        for (const auto& [body, mass] : weighed) {
            const Pose pose = world.pose(body);
            sums.kg += mass.kg;
            sums.centre = sums.centre + (pose.position + mat3Of(pose.turn) * mass.centre) * mass.kg;
            sums.momentum = sums.momentum + world.velocity(body) * mass.kg;
        }
        sums.centre = sums.centre * (1 / sums.kg);
        for (const auto& [body, mass] : weighed) {
            const Pose pose = world.pose(body);
            const Mat3 turn = mat3Of(pose.turn);
            const Vec3 arm = pose.position + turn * mass.centre - sums.centre, speed = world.velocity(body);
            const Vec3 spin = intoAxesOf(turn, world.spin(body)), own = mass.inertia * spin;
            sums.turning = sums.turning + cross(arm, speed * mass.kg) + turn * own;
            sums.energy += (mass.kg * dot(speed, speed) + dot(spin, own)) / 2 -
                           mass.kg * dot(world.settings().gravity, pose.position + turn * mass.centre);
        }
        return sums;
    }
};

HingePlan slideOf(int bodyA, int bodyB, const Pose& inA, const Pose& inB = {}) {
    HingePlan plan;
    plan.bodyA = bodyA, plan.bodyB = bodyB, plan.inA = inA, plan.inB = inB;
    plan.slides = true;
    return plan;
}

const Vec3 kDrawer{0.1, 0.1, 0.05};

void testSlideFormulas() {
    test("slide: without friction a drawer goes down a slope as fast as the formula says, and does not turn");
    for (double degrees : {0.0, 5.0, 30.0, 90.0}) {
        for (double kg : {0.02, 1.0}) {
            Machine machine({0, 0, -kGravity});
            const Quat slope = about({0, 1, 0}, degrees);  // Its x goes down.
            const int post = machine.addStill({{0.1, 0.2, 1}, slope});
            const int drawer = machine.add(ghost(massOfBox(kg, kDrawer, {0.03, 0.01, -0.02})));
            HingePlan plan = slideOf(post, drawer, {{0.02, 0, 0}, kAlongX}, {{0.01, 0, 0}, kAlongX});
            plan.angle = 0.05, plan.speed = 0.3;
            const int slide = machine.hang(plan);
            const Vec3 start = machine.world.pose(drawer).position;
            CHECK_VEC(start, (Vec3{0.1, 0.2, 1} + mat3Of(slope).x * 0.06), 1e-12);
            machine.run(1);
            const double way = 0.3 + kGravity * std::sin(degrees * kRadiansPerDegree) / 2;
            CHECK_VEC(machine.world.pose(drawer).position - start, mat3Of(slope).x * way, 1e-6 * way);
            CHECK_NEAR(machine.world.angle(slide), 0.05 + way, 1e-6 * way);
            CHECK_VEC(wayBetween(slope, machine.world.pose(drawer).turn), Vec3{}, 1e-12);
            CHECK(machine.opening() < 1e-12);
        }
    }

    test("slide: on a rod that turns evenly a bead goes outwards as the formula says");
    for (double turnsPerSecond : {0.5, 2.0}) {
        Machine machine({});
        const int post = machine.addStill(), rod = machine.add(ghost(massOfBox(0.1, {0.2, 0.02, 0.02})));
        const int bead = machine.add(ghost(massOfBox(0.05, {0.01, 0.01, 0.01})));
        HingePlan axle;
        axle.bodyA = post, axle.bodyB = rod;
        const int turning = machine.hang(axle);
        HingePlan plan = slideOf(rod, bead, {{}, kAlongX}, {{}, kAlongX});
        plan.angle = 0.02;
        const int slide = machine.hang(plan);
        const double spin = 2 * M_PI * turnsPerSecond;
        machine.world.setOnPath(turning, true);
        machine.world.setGoal(turning, {0, spin});
        machine.world.step();  // Now it turns at that speed.
        const double from = machine.world.angle(slide), speed = machine.world.turningSpeed(slide), seconds = 2 / spin;
        machine.run(seconds);
        const double turned = spin * (stepsIn(seconds) * kStep);
        CHECK_NEAR(machine.world.angle(slide) / (from * std::cosh(turned) + speed / spin * std::sinh(turned)), 1, 0.01);
        CHECK(machine.opening() < 1e-9);
    }

    test("slide: a bead that goes outwards on a rod that turns freely slows it, by what the formula says");
    Machine machine({});
    const Mass rodMass = massOfBox(0.1, {0.3, 0.02, 0.02}), beadMass = massOfBox(0.05, {0.02, 0.02, 0.02});
    const int post = machine.addStill(), rod = machine.add(ghost(rodMass)), bead = machine.add(ghost(beadMass));
    HingePlan axle;
    axle.bodyA = post, axle.bodyB = rod, axle.speed = 10;
    const int turning = machine.hang(axle);
    HingePlan plan = slideOf(rod, bead, {{}, kAlongX}, {{}, kAlongX});
    plan.angle = 0.03;
    const int slide = machine.hang(plan);
    const auto inertia = [&](double at) { return rodMass.inertia.z.z + beadMass.inertia.z.z + beadMass.kg * at * at; };
    const double energy = machine.sums().energy;
    machine.run(0.3);
    const double at = machine.world.angle(slide), spin = 10 * inertia(0.03) / inertia(at);
    CHECK_MSG(at > 0.1, number(at));
    CHECK_NEAR(machine.world.turningSpeed(turning) / spin, 1, 0.002);
    CHECK_NEAR(machine.sums().energy / energy, 1, 0.002);

    test("slide: a pendulum on a cart that slides swings with the period of the formula");
    for (double cartKg : {0.1, 0.5, 5.0}) {
        Machine swing({0, 0, -kGravity});
        const int rail = swing.addStill(), cart = swing.add(ghost(massOfBox(cartKg, {0.1, 0.1, 0.1})));
        const Mass rodMass = massOfBox(0.2, {0.02, 0.02, 0.2}, {0, 0, -0.1});
        const int hanging = swing.add(ghost(rodMass));
        const int along = swing.hang(slideOf(rail, cart, {{}, kAlongX}, {{}, kAlongX}));
        HingePlan pin;
        pin.bodyA = cart, pin.bodyB = hanging, pin.inA.turn = pin.inB.turn = kAlongY, pin.angle = 0.05;
        const int hinge = swing.hang(pin);
        const double lever = 0.1, own = rodMass.inertia.y.y + 0.2 * lever * lever;
        const double period = 2 * M_PI * std::sqrt((own - 0.2 * lever * 0.2 * lever / (cartKg + 0.2)) / (0.2 * kGravity * lever));
        double before = swing.world.angle(hinge), first = -1, last = -1, farthest = 0;
        int rises = 0;
        for (long i = stepsIn(10.5 * period); i > 0; --i) {
            swing.world.step();
            const double now = swing.world.angle(hinge);
            farthest = std::max(farthest, std::fabs(swing.world.angle(along)));
            if (before < 0 && now >= 0) {
                last = swing.world.seconds() - kStep * now / (now - before);
                if (first < 0) first = last;
                ++rises;
            }
            before = now;
        }
        CHECK(rises >= 9);
        CHECK_NEAR((last - first) / (rises - 1) / period, 1, 0.001);
        CHECK_NEAR(farthest / (2 * 0.05 * 0.2 * lever / (cartKg + 0.2)), 1, 0.01);  // To both sides of where its middle stays.
    }

    test("slide: a motor on it holds what the formula says, and pushes with all it can");
    Motor motor;
    motor.volts = 6, motor.torquePerVolt = 0.5, motor.speedPerVolt = 0.05;  // 3 N, 0.3 m/s.
    motor.drivePerRadian = 100, motor.drivePerRadianPerSecond = 5;
    for (double kg : {0.1, 0.25, 0.5}) {
        Machine lift({0, 0, -kGravity});
        HingePlan plan = slideOf(lift.addStill(), lift.add(ghost(massOfBox(kg, kDrawer))), {});
        plan.motor = motor;
        const int slide = lift.hang(plan);
        lift.run(3);
        const double weight = kg * kGravity;
        if (weight < 3) {
            CHECK_NEAR(lift.world.angle(slide) / (-weight / (3 * 100)), 1, 0.001);
            CHECK_NEAR(lift.world.motorTorque(slide) / weight, 1, 0.001);
        } else {  // It sinks as fast as the straight line of its torque says.
            CHECK_NEAR(lift.world.turningSpeed(slide) / (-0.3 * (weight / 3 - 1)), 1, 0.001);
        }
    }
}

void testSlideEnds() {
    test("slide: at its end stop a drawer stops, comes no farther and gains no energy");
    for (double kg : {0.02, 1.0}) {
        for (double speed : {0.05, 0.5, 5.0}) {
            for (int way : {1, -1}) {
                for (bool isLoose : {false, true}) {
                    Machine machine({});
                    const int frame = isLoose ? machine.add(ghost(massOfBox(0.2, {0.12, 0.12, 0.1}))) : machine.addStill();
                    const int drawer = machine.add(ghost(massOfBox(kg, kDrawer)));
                    HingePlan plan = slideOf(frame, drawer, {{0.01, 0, 0}, kAlongX}, {{}, kAlongX});
                    plan.lowest = 0, plan.highest = 0.08;
                    plan.angle = way > 0 ? 0.01 : 0.07, plan.speed = way * speed;
                    machine.hang(plan);
                    const auto comesOut = [&] { return dot(machine.world.pose(drawer).position - machine.world.pose(frame).position, {1, 0, 0}) - 0.01; };
                    const Vec3 momentum = machine.sums().momentum;
                    double energy = machine.sums().energy, gained = 0, farthest = 0;
                    for (long i = stepsIn(0.2 / speed + 0.5); i > 0; --i) {
                        machine.world.step();
                        const double at = comesOut(), now = machine.sums().energy;
                        farthest = std::max({farthest, at - 0.08, -at});
                        gained = std::max(gained, now - energy), energy = now;
                    }
                    const std::string which = number(kg) + " kg at " + number(way * speed) + (isLoose ? ", loose: " : ": ");
                    CHECK_MSG(farthest < 1e-9, which + "it went " + number(farthest) + " m too far");
                    CHECK_MSG(gained < 1e-12, which + "it gained " + number(gained) + " J");
                    CHECK_NEAR(comesOut(), way > 0 ? 0.08 : 0, 1e-9);
                    CHECK_VEC(machine.world.velocity(drawer) - machine.world.velocity(frame), Vec3{}, 1e-9);
                    if (isLoose) CHECK_VEC(machine.sums().momentum, momentum, 1e-12);
                }
            }
        }
    }

    test("slide: one that is past its end stop comes back slowly");
    Machine machine({});
    const int drawer = machine.add(ghost(massOfBox(0.1, kDrawer)));
    HingePlan plan = slideOf(machine.addStill(), drawer, {});
    plan.lowest = 0, plan.highest = 0.08, plan.angle = 0.09;
    machine.hang(plan);
    double fastest = 0;
    for (long i = stepsIn(1); i > 0; --i) {
        machine.world.step();
        fastest = std::max(fastest, length(machine.world.velocity(drawer)));
    }
    CHECK_VEC(machine.world.pose(drawer).position, (Vec3{0, 0, 0.08}), 1e-6);
    CHECK_MSG(fastest < 0.25, number(fastest));
}

// A loose cabinet with a drawer that slides, on which a rod swings.
Machine tumblingCabinet(Vec3 gravity, double speed) {
    Machine machine(gravity);
    BodyPlan cabinet = ghost(massOfBox(0.15, {0.12, 0.12, 0.1}, {0.01, 0, 0.005}), {{0.3, 0.1, 2}, turnAlong({0.3, -0.5, 0.2})});
    cabinet.velocity = {1, -2, 3}, cabinet.spin = {2, 5, -3};
    const int frame = machine.add(cabinet);
    const int drawer = machine.add(ghost(massOfBox(0.1, kDrawer, {0.01, 0.005, -0.01})));
    const int rod = machine.add(ghost(massOfBox(0.05, {0.1, 0.02, 0.02}, {0.05, 0, 0})));
    HingePlan plan = slideOf(frame, drawer, {{0.01, 0.01, 0}, about({0, 1, 0.1}, 90)}, {{0.02, 0, 0}, kAlongX});
    plan.lowest = 0, plan.highest = 0.08, plan.angle = 0.03, plan.speed = speed;
    machine.hang(plan);
    HingePlan pin;
    pin.bodyA = drawer, pin.bodyB = rod, pin.inA = {{-0.05, 0, 0}, kAlongY}, pin.inB = {{}, kAlongY};
    pin.speed = 4 * speed;
    machine.hang(pin);
    return machine;
}

void testSlidesInAir() {
    test("slide: a loose cabinet with a drawer that slides to and fro keeps its momentum and turning momentum");
    for (double gravity : {0.0, kGravity}) {
        for (double speed : {0.0, 1.0}) {
            Machine machine = tumblingCabinet({0, 0, -gravity}, speed);
            const Machine::Sums first = machine.sums();
            double openest = 0, farthest = 0, faster = 0, turned = 0, gained = 0, least = 1, most = 0, energy = first.energy;
            for (long i = stepsIn(5); i > 0; --i) {
                machine.world.step();
                const double t = machine.world.seconds(), at = machine.world.angle(0);
                const Machine::Sums now = machine.sums();
                const Vec3 falls{0, 0, -gravity * t};
                openest = std::max(openest, machine.opening());
                farthest = std::max(farthest, length(now.centre - first.centre - first.momentum * (t / first.kg) - falls * (t / 2)));
                faster = std::max(faster, length(now.momentum - first.momentum - falls * first.kg) / length(first.momentum));
                turned = std::max(turned, length(now.turning - first.turning) / length(first.turning));
                const double moving = first.energy - first.kg * gravity * first.centre.z;
                gained = std::max(gained, (now.energy - energy) / moving), energy = std::min(energy, now.energy);
                least = std::min(least, at), most = std::max(most, at);
            }
            std::printf("      off by %.1e m, %.1e and %.1e of the momenta, gained %.1e of the energy; it slid between %.0f and %.0f mm\n",
                        farthest, faster, turned, gained, least * 1000, most * 1000);
            CHECK_MSG(openest < 1e-9, "it left its rails by " + number(openest));
            CHECK_MSG(farthest < 1e-9, "its middle is " + number(farthest) + " m off");
            CHECK_MSG(faster < 1e-10, "its momentum is off by a share of " + number(faster));
            CHECK_MSG(turned < 1e-10, "its turning momentum is off by a share of " + number(turned));
            CHECK_MSG(gained < 0.01, "it gained a share of " + number(gained) + " of its energy");
            CHECK_MSG(least > -1e-9 && most < 0.08 + 1e-9 && most - least > 0.04, number(least) + " to " + number(most));
        }
    }

    test("slide: a motor that pulls a drawer out moves a loose cabinet back, by the share of their masses");
    for (double kg : {0.05, 0.2, 1.0}) {
        Machine machine({});
        const int frame = machine.add(ghost(massOfBox(0.2, {0.1, 0.1, 0.1})));
        HingePlan plan = slideOf(frame, machine.add(ghost(massOfBox(kg, kDrawer))), {{}, kAlongX}, {{}, kAlongX});
        plan.motor = Motor{6, 0.5, 0.05, 0, 100, 5, 1};
        const int slide = machine.hang(plan);
        machine.world.setGoal(slide, {0.1, 0});
        machine.run(3);
        CHECK_NEAR(machine.world.angle(slide), 0.1, 1e-4);
        CHECK_VEC(machine.world.pose(frame).position, (Vec3{-machine.world.angle(slide) * kg / (kg + 0.2), 0, 0}), 1e-9);
        CHECK_VEC(wayBetween({}, machine.world.pose(frame).turn), Vec3{}, 1e-12);
    }

    test("slide: the same start gives the same motion to the last bit, also from a saved state");
    Machine one = tumblingCabinet({0, 0, -kGravity}, 1), two = tumblingCabinet({0, 0, -kGravity}, 1);
    one.run(0.7), two.run(0.7);
    World again = one.world;
    one.run(1.5), two.run(1.5);
    for (long i = stepsIn(1.5); i > 0; --i) again.step();
    for (int body = 0; body < one.world.bodyCount(); ++body) {
        const Pose expected = one.world.pose(body), poseTwo = two.world.pose(body), poseAgain = again.pose(body);
        CHECK(std::memcmp(&expected, &poseTwo, sizeof expected) == 0 && std::memcmp(&expected, &poseAgain, sizeof expected) == 0);
    }
}

}

void testSlides() {
    testSlideFormulas();
    testSlideEnds();
    testSlidesInAir();
}
