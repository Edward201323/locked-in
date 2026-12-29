// Slides, and things that open: a lid, a door and a drawer. Against formulas, from the poses and speeds of the bodies alone.

#include "opening_tests.h"

#include <algorithm>
#include <chrono>
#include <cstring>

#include "arm_opens.h"
#include "physics/nearest.h"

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

double inertiaAbout(const Mass& mass, Vec3 axis) {
    const Vec3 lever = cross(axis, mass.centre);
    return dot(axis, mass.inertia * axis) + mass.kg * dot(lever, lever);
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

// 3 N, and 0.3 m/s without load.
Motor pusher() {
    Motor motor;
    motor.volts = 6, motor.torquePerVolt = 0.5, motor.speedPerVolt = 0.05;
    motor.drivePerRadian = 100, motor.drivePerRadianPerSecond = 5;
    return motor;
}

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
    for (double kg : {0.1, 0.25, 0.5}) {
        Machine lift({0, 0, -kGravity});
        HingePlan plan = slideOf(lift.addStill(), lift.add(ghost(massOfBox(kg, kDrawer))), {});
        plan.motor = pusher();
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

// The rails hold what hangs on a slide. What they rub is a share of that force, whatever it comes from.
void testRailsRub() {
    test("slide: friction by the load holds up to the angle whose tangent it is, and what runs out stops where the formula says");
    for (double share : {0.1, 0.36}) {
        for (double kg : {0.05, 2.0}) {
            for (bool carries : {false, true}) {  // Another body, on a hinge of its own.
                const auto start = [&](double degrees, double speed) {
                    Machine machine({0, 0, -kGravity});
                    const int post = machine.addStill({{}, about({0, 1, 0}, degrees)});
                    const int drawer = machine.add(ghost(massOfBox(kg, kDrawer)));
                    HingePlan plan = slideOf(post, drawer, {{}, kAlongX}, {{}, kAlongX});
                    plan.friction.perLoad = share, plan.speed = speed;
                    machine.hang(plan);
                    HingePlan flap;
                    flap.bodyA = drawer, flap.friction.dry = 1000;
                    if (carries) {
                        flap.bodyB = machine.add(ghost(massOfBox(3 * kg, kDrawer)));
                        machine.hang(flap);
                    }
                    return machine;
                };
                const double steepest = std::atan(share) / kRadiansPerDegree, weight = kg * (carries ? 4 : 1) * kGravity;
                Machine held = start(0.999 * steepest, 0), slides = start(1.5 * steepest, 0), level = start(0, 0.5);
                held.run(2), slides.run(0.5), level.run(0.1);
                CHECK_NEAR(held.world.angle(0), 0, 1e-12);
                const double angle = 1.5 * steepest * kRadiansPerDegree;
                CHECK_NEAR(slides.world.angle(0) / (kGravity * (std::sin(angle) - share * std::cos(angle)) * 0.25 / 2), 1, 0.01);
                CHECK_NEAR(level.world.frictionTorque(0) / (-share * weight), 1, 1e-6);
                level.run(2);
                CHECK_NEAR(level.world.angle(0) / (0.25 / (2 * share * kGravity)), 1, 0.01);
                CHECK_NEAR(level.world.turningSpeed(0), 0, 1e-12);
            }
        }
    }

    test("slide: along an upright rail, and where nothing weighs, friction by the load holds nothing");
    for (double gravity : {kGravity, 0.0}) {
        Machine machine({0, 0, -gravity});
        HingePlan plan = slideOf(machine.addStill(), machine.add(ghost(massOfBox(0.3, kDrawer))), {{}, about({1, 0, 0}, 180)});
        plan.friction.perLoad = 0.5, plan.speed = 0.2;
        const int slide = machine.hang(plan);
        machine.run(0.5);
        CHECK_NEAR(machine.world.angle(slide), 0.1 + gravity * 0.125, 1e-6);
    }

    test("slide: a bead that rubs on a rod that turns evenly goes outwards as the formula says, since only its way loads the rod");
    for (double share : {0.2, 0.6}) {
        Machine machine({});
        const int post = machine.addStill(), rod = machine.add(ghost(massOfBox(0.1, {0.2, 0.02, 0.02})));
        const int bead = machine.add(ghost(massOfBox(0.05, {0.01, 0.01, 0.01})));
        HingePlan axle;
        axle.bodyA = post, axle.bodyB = rod;
        const int turning = machine.hang(axle);
        HingePlan plan = slideOf(rod, bead, {{}, kAlongX}, {{}, kAlongX});
        plan.angle = 0.02, plan.friction.perLoad = share;
        const int slide = machine.hang(plan);
        const double spin = 2 * M_PI;
        machine.world.setOnPath(turning, true);
        machine.world.setGoal(turning, {0, spin});
        machine.run(4 * kStep);  // Now it turns at that speed.
        const double from = machine.world.angle(slide), speed = machine.world.turningSpeed(slide), seconds = 2 / spin;
        machine.run(seconds);
        // It is pressed on the rod with 2 m spin r', so r'' = spin^2 r - 2 share spin r'.
        const double root = std::sqrt(1 + share * share), fast = spin * (root - share), slow = -spin * (root + share);
        const double first = (speed - slow * from) / (fast - slow), second = from - first, t = stepsIn(seconds) * kStep;
        CHECK_NEAR(machine.world.angle(slide) / (first * std::exp(fast * t) + second * std::exp(slow * t)), 1, 0.01);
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
        plan.motor = pusher();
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

// -------------------------------------------------------------------------------------------- a box, a door and a drawer

const Vec3 kBox{0.12, 0.12, 0.08}, kCabinet{0.12, 0.12, 0.10};
const double kWall = 0.004;
const Vec3 kHandle{0.035, 0.050, 0.010};  // How far it stands out, how long it is, and how thick.

struct Kind {
    const char* name;
    Openable (*make)(Vec3 size, double wall, const Material& material);
    Vec3 size;
};
const Kind kKinds[] = {{"box", boxWithLid, kBox}, {"door", cabinetWithDoor, kCabinet}, {"drawer", cabinetWithDrawer, kCabinet}};

Openable made(const Kind& kind, const Material& material = physicsOf(kPlastic)) { return kind.make(kind.size, kWall, material); }

double boxVolume(Vec3 size) { return size.x * size.y * size.z; }

// How far two pieces are apart, or less than 0 if they are inside each other.
double gapBetween(const Piece& a, const Pose& atA, const Piece& b, const Pose& atB) {
    const Pose poseA = atA * a.pose, poseB = atB * b.pose;
    return nearest({a.shape.get(), poseA.position, mat3Of(poseA.turn)}, {b.shape.get(), poseB.position, mat3Of(poseB.turn)}, {}).gap;
}

// Where the moving body is in the frame's axes.
Pose openedBy(const Openable& plan, double opened) {
    const Pose way = plan.hinge.slides ? Pose{{0, 0, opened}, {}} : Pose{{}, turnAlong({0, 0, opened})};
    return plan.hinge.inA * way * opposite(plan.hinge.inB);
}

void testOpenableShapes() {
    test("open: a box, a cabinet with a door and one with a drawer weigh what their walls and handles add up to");
    // Two ends of 8 mm, and a round bar between them.
    const double handle = 2 * 0.008 * kHandle.z * kHandle.x + M_PI / 4 * kHandle.z * kHandle.z * (kHandle.y - 0.016);
    const auto hollow = [](Vec3 size, double walls, double floors) {  // Walls on both sides of x and y, and so many floors.
        return boxVolume(size) - boxVolume({size.x - 2 * walls, size.y - 2 * walls, size.z - floors});
    };
    const Vec3 b = kBox, c = kCabinet;
    const double cabinet = hollow({c.z, c.y, c.x - kWall}, kWall, kWall);
    const double drawer = hollow({c.x - 2 * kWall - 0.001, c.y - 2 * kWall - 0.002, c.z - 2 * kWall - 0.002}, kWall, kWall);
    const double frames[]{hollow({b.x, b.y, b.z - kWall}, kWall, kWall), cabinet, cabinet};
    const double moving[]{b.x * b.y * kWall + handle, kWall * c.y * (c.z - kWall / 2) + handle,
                          kWall * c.y * (c.z - kWall / 2) + drawer + handle};
    for (const PartMaterial& material : {kPlastic, kWood, kMetal}) {
        for (int i = 0; i < 3; ++i) {
            World world;
            const OpenableInWorld thing = addOpenable(world, made(kKinds[i], physicsOf(material)), {{0, 0, 1}, {}});
            CHECK_NEAR(world.massKg(thing.frame) / (frames[i] * material.densityKgPerM3), 1, 1e-9);
            CHECK_NEAR(world.massKg(thing.moving) / (moving[i] * material.densityKgPerM3), 1, 1e-9);
            if (material.densityKgPerM3 == kPlastic.densityKgPerM3) {
                std::printf("      %-6s of plastic: the frame weighs %.0f g, what opens %.0f g\n", kKinds[i].name,
                            world.massKg(thing.frame) * 1000, world.massKg(thing.moving) * 1000);
            }
        }
    }

    test("open: none of their parts is inside another, however far they are open, and shut they leave no way out");
    for (const Kind& kind : kKinds) {
        const Openable plan = made(kind);
        double least = 1, widest = 0;
        for (const BodyPlan* body : {&plan.frame, &plan.moving}) {
            for (size_t i = 0; i < body->pieces.size(); ++i) {
                for (size_t k = 0; k < i; ++k) least = std::min(least, gapBetween(body->pieces[i], {}, body->pieces[k], {}));
            }
        }
        for (int step = 0; step <= 20; ++step) {
            const Pose at = openedBy(plan, plan.hinge.highest * step / 20);
            for (const Piece& a : plan.frame.pieces) {
                for (const Piece& b : plan.moving.pieces) least = std::min(least, gapBetween(a, {}, b, at));
            }
        }
        CHECK_MSG(least > -1e-6, std::string(kind.name) + ": " + number(least * 1000) + " mm");
        for (const BodyPlan* body : {&plan.frame, &plan.moving}) {
            for (const Piece& piece : body->pieces) {  // Shut it is as large as it was asked for, but for its handle.
                const Mat3 turn = mat3Of(piece.pose.turn);
                for (Vec3 way : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0, 0, -1}}) {
                    const double reach = dot(piece.pose.position + turn * piece.shape->farthest(intoAxesOf(turn, way)), way);
                    widest = std::max(widest, reach - std::fabs(dot(kind.size, way)) / 2);
                }
            }
        }
        CHECK_NEAR(widest, 0, 1e-9);
        const Vec3 bar = plan.handle.position, away = mat3Of(plan.handle.turn).z;
        const double face = std::fabs(dot(kind.size, away)) / 2;
        CHECK_NEAR(dot(bar, away) - face, kHandle.x - kHandle.z / 2, 1e-9);
    }
}

void testSizesOfOpenables() {
    test("open: also the smallest, the largest and a door with its hinge on the left have no part inside another, however far open");
    for (OpenableKind kind : {OpenableKind::BoxWithLid, OpenableKind::CabinetWithDoor, OpenableKind::CabinetWithDrawer}) {
        const Vec3 smallest = smallestSizeOf(kind, kWall);
        for (Vec3 size : {smallest, Vec3{1, 1, 1}, Vec3{smallest.x, 1, smallest.z}, Vec3{0.3, smallest.y, 0.2}}) {
            for (HingeSide side : {HingeSide::Right, HingeSide::Left}) {
                const OpenableForm form = formOf(kind, size, kWall, side);
                const Openable plan = openable(form, physicsOf(kPlastic));
                double least = 1;
                for (size_t i = 0; i < plan.moving.pieces.size(); ++i) {
                    for (size_t k = 0; k < i; ++k) least = std::min(least, gapBetween(plan.moving.pieces[i], {}, plan.moving.pieces[k], {}));
                }
                for (int step = 0; step <= 20; ++step) {
                    const Pose at = openedBy(form, form.highest * step / 20), byHinge = openedBy(plan, form.highest * step / 20);
                    CHECK(length(at.position - byHinge.position) < 1e-12 && length(wayBetween(at.turn, byHinge.turn)) < 1e-9);
                    for (const Piece& a : plan.frame.pieces) {
                        for (const Piece& b : plan.moving.pieces) least = std::min(least, gapBetween(a, {}, b, at));
                    }
                }
                CHECK_MSG(least > -1e-6, words(size) + ": " + number(least * 1000) + " mm");
                CHECK_NEAR(massOf(plan.frame.pieces).kg + massOf(plan.moving.pieces).kg, volumeOf(form) * kPlastic.densityKgPerM3, 1e-9);
            }
        }
    }
}

// The time of a whole swing with the ends at this angle from where it hangs, from the arithmetic-geometric mean.
double swingSeconds(double inertia, double weightTimesLever, double endAngle) {
    double a = 1, b = std::cos(endAngle / 2);
    for (int i = 0; i < 20; ++i) {
        const double mean = (a + b) / 2;
        b = std::sqrt(a * b), a = mean;
    }
    return 2 * M_PI * std::sqrt(inertia / weightTimesLever) / a;
}

void testLidSwings() {
    test("open: without friction a lid and a door swing with the period of a pendulum of their shape");
    const struct {
        Kind kind;
        Vec3 axis, out, off;  // Of the hinge, from it along the shut board, and to the side of that on which the handle is.
        double high;          // Of the board, along the hinge.
    } swinging[] = {{kKinds[0], {0, 1, 0}, {-1, 0, 0}, {0, 0, 1}, kBox.y}, {kKinds[1], {0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, kCabinet.z - kWall / 2}};
    double farthestOff = 0;
    for (const auto& [kind, axis, out, off, high] : swinging) {
        for (const PartMaterial& material : {kPlastic, kMetal}) {
            // Boards and a bar, from the measures alone: x is `out`, y is `off` and z is along the hinge.
            const double density = material.densityKgPerM3, wide = std::fabs(dot(kind.size, out)), toHandle = wide - 0.010;
            const double side = 0.008, bar = kHandle.y - 2 * side, radius = kHandle.z / 2;
            Mass mass = massOfBox(density * wide * high * kWall, {wide, kWall, high}, {wide / 2, kWall / 2, 0});
            for (double way : {-1.0, 1.0}) {
                mass = together(mass, massOfBox(density * kHandle.z * kHandle.x * side, {kHandle.z, kHandle.x, side},
                                                {toHandle, kWall + kHandle.x / 2, way * (kHandle.y - side) / 2}));
            }
            const double barKg = density * M_PI * radius * radius * bar, across = barKg * (3 * radius * radius + bar * bar) / 12;
            mass = together(mass, {barKg, {toHandle, kWall + kHandle.x - radius, 0},
                                   {{across, 0, 0}, {0, across, 0}, {0, 0, barKg * radius * radius / 2}}});
            const double lever = std::hypot(mass.centre.x, mass.centre.y);
            for (double swing : {5.0, 40.0}) {
                // Its weight pulls to where it is half open.
                const double half = 55 * kRadiansPerDegree, end = swing * kRadiansPerDegree;
                const Vec3 pull = mat3Of(turnAlong(axis * half)) * (out * mass.centre.x + off * mass.centre.y) * (kGravity / lever);
                World world(Settings{pull, false});
                Openable plan = made(kind, physicsOf(material));
                plan.hinge.friction = {};
                const OpenableInWorld thing = addOpenable(world, plan, {}, Motion::Still, half - end);
                const double expected = swingSeconds(inertiaAbout(mass, {0, 0, 1}), mass.kg * kGravity * lever, end);
                double before = -end, first = -1, last = -1;
                int rises = 0;
                for (long i = stepsIn(10.5 * expected); i > 0; --i) {
                    world.step();
                    const double now = dot(wayBetween({}, world.pose(thing.moving).turn), axis) - half;
                    if (before < 0 && now >= 0) {
                        last = world.seconds() - kStep * now / (now - before);
                        if (first < 0) first = last;
                        ++rises;
                    }
                    before = now;
                }
                CHECK(rises >= 9);
                const double period = (last - first) / (rises - 1);
                farthestOff = std::max(farthestOff, std::fabs(period / expected - 1));
                CHECK_NEAR(period / expected, 1, 0.001);
            }
        }
    }
    std::printf("      the period was off by at most %.4f %%\n", farthestOff * 100);
}

// ------------------------------------------------------------------------------------------------------- the drawer's load

// Pulls it open or shut like a hand that holds it at its hinge.
Motor hand(double strength, double range) {
    Motor motor;
    motor.volts = 1, motor.torquePerVolt = strength, motor.speedPerVolt = 20 * range;
    motor.drivePerRadian = 50 / range, motor.drivePerRadianPerSecond = 2 / range;
    return motor;
}

// Whether the middle of a body is in the room inside a drawer or a box, whose outer sides are these in the axes of `of`.
bool isWithin(const World& world, int body, int of, Vec3 middle, Vec3 size) {
    const Vec3 at = (opposite(world.pose(of)) * world.pose(body)).position - middle;
    return std::fabs(at.x) < size.x / 2 && std::fabs(at.y) < size.y / 2 && std::fabs(at.z) < size.z / 2;
}

double fastestOf(const World& world, int body) { return length(world.velocity(body)) + 0.05 * length(world.spin(body)); }

void testDrawerCarries() {
    test("open: what lies in a drawer comes along when it is pulled out and pushed in, stays in it, and comes to rest");
    for (Motion standing : {Motion::Still, Motion::Free}) {
        World world;
        world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
        Openable plan = made(kKinds[2]);
        plan.hinge.motor = hand(3, plan.hinge.highest);
        const OpenableInWorld thing = addOpenable(world, plan, {{0, 0, kCabinet.z / 2}, {}}, standing);
        std::vector<int> loads;
        for (int i = 0; i < 6; ++i) {
            const Vec3 at{-0.03 + 0.03 * (i % 3), i < 3 ? -0.025 : 0.025, -kCabinet.z / 2 + 2 * kWall + 0.002 + 0.0101};
            const ShapePtr shape = i % 2 ? box({0.02, 0.02, 0.02}) : ball({0.02, 0.02, 0.02});
            loads.push_back(world.add(bodyOf(shape, Pose{{0, 0, kCabinet.z / 2}, {}} * Pose{at, {}}, physicsOf(i < 3 ? kWood : kPlastic))));
        }
        const double out = plan.hinge.highest;
        const auto went = [&](double seconds, double from, double to) {
            const double began = world.seconds();
            double farthest = 0;
            for (long i = stepsIn(seconds + 1); i > 0; --i) {
                const double share = std::min((world.seconds() - began) / seconds, 1.0);
                const double way = share * share * (3 - 2 * share), faster = share < 1 ? 6 * share * (1 - share) / seconds : 0;
                world.setGoal(thing.hinge, {from + (to - from) * way, (to - from) * faster});
                world.step();
                for (int body : loads) CHECK(isWithin(world, body, thing.moving, {}, kCabinet));
                farthest = std::max(farthest, length(world.pose(thing.frame).position - Vec3{0, 0, kCabinet.z / 2}));
            }
            return farthest;
        };
        went(0.2, 0, 0);
        for (double seconds : {1.0, 0.3}) {
            std::vector<Vec3> before;
            for (int body : loads) before.push_back(world.pose(body).position);
            const double shoved = went(seconds, 0, out);
            CHECK_NEAR(world.angle(thing.hinge), out, 0.002);
            for (size_t i = 0; i < loads.size(); ++i) {
                const Vec3 way = world.pose(loads[i]).position - before[i];
                // A ball may roll to the wall behind it first.
                CHECK_MSG(-way.x > (i % 2 ? 0.9 : 0) * out, number(i) + " only went " + number(way.x * 1000) + " mm");
            }
            const double back = went(seconds, out, 0);
            CHECK_NEAR(world.angle(thing.hinge), 0, 0.002);
            std::printf("      in %.1f s, %s: the cabinet moved %.1f mm while it opened and %.1f mm in all\n", seconds,
                        standing == Motion::Free ? "loose" : "held", shoved * 1000, back * 1000);
        }
        for (long i = stepsIn(5); i > 0; --i) world.step();
        for (int body : loads) CHECK_MSG(world.isAsleep(body), number(body) + " is awake at " + number(fastestOf(world, body)) + " m/s");
        CHECK(world.isAsleep(thing.moving));
    }
}

void testShakenBox() {
    test("open: with the lid shut nothing gets out of a box that is shaken");
    // Held on three slides that go to and fro, each its own way. The lid of the first is held shut, the second's only by its weight,
    // so that one is only shaken along the floor.
    for (bool isHeldShut : {true, false}) {
        World world;
        BodyPlan post = ghost({}, {{0, 0, 1}, {}});
        post.motion = Motion::Still, post.mass.reset();
        Openable plan = made(kKinds[0]);
        if (isHeldShut) plan.hinge.highest = 0;
        int above = world.add(post);
        std::vector<int> rails;
        const Quat ways[]{kAlongX, kAlongY, {}};
        for (int i = 0; i < 3; ++i) {
            const int body = world.add(i < 2 ? ghost(massOfBox(0.1, {0.1, 0.1, 0.1})) : plan.frame);
            rails.push_back(world.addHinge(slideOf(above, body, {{}, ways[i]}, {{}, ways[i]})));
            world.setOnPath(rails.back(), true);
            above = body;
        }
        HingePlan hinge = plan.hinge;
        hinge.bodyA = above, hinge.bodyB = world.add(plan.moving);
        const int lid = world.addHinge(hinge);
        std::vector<int> loads;
        for (int i = 0; i < 12; ++i) {
            const Vec3 at{-0.04 + 0.025 * (i % 4), -0.03 + 0.03 * (i / 4), 0.985};
            loads.push_back(world.add(bodyOf(i % 2 ? box({0.012, 0.012, 0.012}) : ball({0.01, 0.01, 0.01}), {at, {}}, physicsOf(i % 3 ? kWood : kRubber))));
        }
        double widest = 0, fastest = 0;
        int outside = 0;
        for (long i = stepsIn(10); i > 0; --i) {
            const double t = world.seconds(), grown = std::min(t, 1.0);
            const double turns[]{2 * M_PI * 3.1, 2 * M_PI * 3.7, 2 * M_PI * 4.3};
            const double far = 0.03 * grown;
            for (int k = 0; k < (isHeldShut ? 3 : 2); ++k) {
                world.setGoal(rails[k], {far * std::sin(turns[k] * t), far * turns[k] * std::cos(turns[k] * t)});
            }
            world.step();
            widest = std::max(widest, world.angle(lid));
            for (int body : loads) {
                outside += !isWithin(world, body, above, {}, kBox);
                fastest = std::max(fastest, length(world.velocity(body)));
            }
        }
        std::printf("      %s: shaken with up to %.0f m/s2, what is in it went up to %.1f m/s, and the lid opened by %.2f degrees\n",
                    isHeldShut ? "held shut, every way" : "shut by its weight, along the floor",
                    0.03 * std::pow(2 * M_PI * (isHeldShut ? 4.3 : 3.7), 2), fastest, widest / kRadiansPerDegree);
        CHECK_MSG(outside == 0, number(outside) + " times something was outside");
        CHECK_MSG(fastest > 0.5, number(fastest));
    }
}

void testCabinetTips() {
    test("open: a loose cabinet tips over within 2 % of where the script says, when its drawer is pulled out with a weight in it");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kWood}) {
        for (double load : {0.0, 0.2, 0.3, 0.6}) {
            World world(Settings{{0, 0, -kGravity}, false});
            world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
            Openable plan = made(kKinds[2], physicsOf(material));
            plan.hinge.motor = hand(20, plan.hinge.highest);
            const OpenableInWorld thing = addOpenable(world, plan, {{0, 0, kCabinet.z / 2}, {}});
            const double side = 0.03, behind = 0.055;  // The middle of the weight, behind the shut front.
            if (load > 0) {
                BodyPlan weight = bodyOf(box({side, side, side}), {{behind - kCabinet.x / 2, 0, 2 * kWall + 0.001 + side / 2}, {}}, physicsOf(kRubber));
                weight.mass = massOfBox(load, {side, side, side});
                world.add(weight);
            }
            char command[400];
            std::snprintf(command, sizeof command, "\"%s\" \"%s\" %g %g %g %g %g %g %g", TEST_PYTHON, TEST_DRAWER_TIPPING, kCabinet.x, kCabinet.y,
                          kCabinet.z, kWall, material.densityKgPerM3, load, behind);
            double said = 0;
            FILE* const script = popen(command, "r");
            CHECK(script && std::fscanf(script, "%lf", &said) == 1);
            if (script) CHECK(pclose(script) == 0);

            const double kSpeed = 0.004, kTipped = 0.2;  // m/s, degrees.
            const auto lean = [&] { return std::acos(std::min(mat3Of(world.pose(thing.frame).turn).z.z, 1.0)) / kRadiansPerDegree; };
            for (long i = stepsIn(1); i > 0; --i) world.step();
            const double began = world.seconds();
            while (lean() < kTipped && world.seconds() - began < 1 + plan.hinge.highest / kSpeed) {
                const double goal = std::min(kSpeed * (world.seconds() - began), plan.hinge.highest);
                world.setGoal(thing.hinge, {goal, goal < plan.hinge.highest ? kSpeed : 0});
                world.step();
            }
            const double at = world.angle(thing.hinge);
            const std::string where = std::string(material.name) + ", " + number(load * 1000) + " g: ";
            if (std::isnan(said)) {
                CHECK_MSG(lean() < kTipped && at > plan.hinge.highest - 0.001, where + "it tipped at " + number(at * 1000) + " mm");
                std::printf("      %sstands with the drawer out by %.1f mm, as the script says\n", where.c_str(), at * 1000);
                continue;
            }
            std::printf("      %stips at %.2f mm, the script says %.2f\n", where.c_str(), at * 1000, said * 1000);
            CHECK_MSG(lean() >= kTipped, where + "it did not tip");
            CHECK_NEAR(at / said, 1, 0.02);
            farthestOff = std::max(farthestOff, std::fabs(at / said - 1));
            for (long i = stepsIn(3); i > 0; --i) world.step();
            // It falls until the front of its drawer stands on the floor, that far in front of its edge.
            CHECK_NEAR(lean(), std::atan(kWall / 2 / (world.angle(thing.hinge) + kWall)) / kRadiansPerDegree, 0.05);
        }
    }
    std::printf("      off by at most %.2f %%\n", farthestOff * 100);
}

void testOpenableInAir() {
    test("open: a loose cabinet keeps its momentum and turning momentum in space while its drawer or door goes to and fro");
    for (bool rubs : {false, true}) {
        for (const Kind& kind : kKinds) {
            Machine machine({});
            Openable plan = made(kind);
            if (!rubs) plan.hinge.friction = {};
            plan.frame.velocity = {0.1, -0.2, 0.3}, plan.frame.spin = {1, 2, -1.5};
            plan.hinge.speed = plan.hinge.slides ? 0.5 : 5;
            const double from = plan.hinge.highest / 2;
            const OpenableInWorld thing = addOpenable(machine.world, plan, {{0.1, 0.2, 0.3}, turnAlong({0.4, 0.2, -0.3})}, Motion::Free, from);
            machine.weighed = {{thing.frame, massOf(plan.frame.pieces)}, {thing.moving, massOf(plan.moving.pieces)}};
            const Machine::Sums first = machine.sums();
            double faster = 0, turned = 0, farthest = 0, least = from, most = from;
            for (long i = stepsIn(5); i > 0; --i) {
                machine.world.step();
                const Machine::Sums now = machine.sums();
                farthest = std::max(farthest, length(now.centre - first.centre - first.momentum * (machine.world.seconds() / first.kg)));
                faster = std::max(faster, length(now.momentum - first.momentum) / length(first.momentum));
                turned = std::max(turned, length(now.turning - first.turning) / length(first.turning));
                least = std::min(least, machine.world.angle(thing.hinge)), most = std::max(most, machine.world.angle(thing.hinge));
            }
            std::printf("      %-6s %s friction went between %.3f and %.3f; its middle is %.1e m off, its momenta %.1e and %.1e of themselves\n",
                        kind.name, rubs ? "with" : "without", least, most, farthest, faster, turned);
            CHECK_MSG(farthest < 1e-9, number(farthest));
            CHECK_MSG(faster < 1e-10 && turned < 1e-10, number(faster) + " and " + number(turned));
            CHECK_MSG(most - least > (rubs ? 0.01 : 0.3) * plan.hinge.highest, number(least) + " to " + number(most));
        }
    }
}

void testDrawerOnSlope() {
    test("open: a drawer in a cabinet that leans begins to slide at the angle of its friction, and goes as fast as the formula says");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (double perSpeed : {0.0, 2.0}) {
            Openable plan = made(kKinds[2], physicsOf(material));
            plan.hinge.friction.perSpeed = perSpeed;
            const double kg = massOf(plan.moving.pieces).kg, share = plan.hinge.friction.perLoad, weight = kg * kGravity;
            const double begins = std::atan(share);
            CHECK(share == 0.36 && plan.hinge.friction.dry == 0);
            const auto lean = [&](double angle, double seconds, World& world) {
                const OpenableInWorld thing = addOpenable(world, plan, {{}, turnAlong({0, -angle, 0})}, Motion::Still);
                for (long i = stepsIn(seconds); i > 0; --i) world.step();
                return thing;
            };
            World below(Settings{{0, 0, -kGravity}, false});
            const OpenableInWorld held = lean(0.999 * begins, 5, below);
            CHECK_MSG(std::fabs(below.angle(held.hinge)) < 1e-9, number(below.angle(held.hinge)));
            CHECK_NEAR(below.frictionTorque(held.hinge), -weight * std::sin(0.999 * begins), 1e-6 * weight);
            for (double angle : {1.02 * begins, 1.5 * begins}) {
                const double pull = weight * (std::sin(angle) - share * std::cos(angle)), settles = kg / std::max(perSpeed, 1e-12);
                const auto wayAfter = [&](double t) {
                    if (perSpeed == 0) return pull / kg * t * t / 2;
                    return pull / perSpeed * (t - settles * (1 - std::exp(-t / settles)));
                };
                double seconds = 0;
                while (wayAfter(seconds + kStep) < 0.9 * plan.hinge.highest && seconds < 3) seconds += kStep;
                World world(Settings{{0, 0, -kGravity}, false});
                const OpenableInWorld thing = lean(angle, seconds, world);
                const double expected = wayAfter(world.seconds());
                const Vec3 went = (opposite(world.pose(thing.frame)) * world.pose(thing.moving)).position;
                farthestOff = std::max(farthestOff, std::fabs(-went.x / expected - 1));
                CHECK_NEAR(-went.x / expected, 1, 0.01);
                CHECK_MSG(std::hypot(went.y, went.z) < 1e-9, number(went.y) + " and " + number(went.z));
            }
        }
    }
    std::printf("      the way it went was off by at most %.3f %%\n", farthestOff * 100);
}

// It is pulled with an even force, let go, and runs out.
void testFullDrawer() {
    test("open: a full drawer takes more force than an empty one, by its weight times the friction, and runs out just as far");
    const double kFrom = 0.01;  // Away from its end stop, against which the friction could hold it too.
    for (double kg : {0.0, 0.1, 0.5}) {
        const Openable plan = made(kKinds[2]);
        const double all = kg + massOf(plan.moving.pieces).kg, share = plan.hinge.friction.perLoad, needed = share * all * kGravity;
        const auto pulledBy = [&](double newtons) {
            World world(Settings{{0, 0, -kGravity}, false});
            const OpenableInWorld thing = addOpenable(world, plan, {}, Motion::Still, kFrom);
            BodyPlan load = bodyOf(box({0.04, 0.04, 0.04}), {{-kFrom, 0, -kCabinet.z / 2 + 2 * kWall + 0.001 + 0.02}, {}}, physicsOf(kRubber));
            load.mass = massOfBox(kg, {0.04, 0.04, 0.04});
            if (kg > 0) world.add(load);
            for (long i = stepsIn(0.5); i > 0; --i) world.step();
            Motor motor;  // As strong at any speed, and it always wants to go farther.
            motor.volts = 1, motor.torquePerVolt = newtons, motor.speedPerVolt = 1e9, motor.drivePerRadian = 1e3;
            world.setMotor(thing.hinge, motor);
            world.setGoal(thing.hinge, {10, 0});
            return std::pair(world, thing.hinge);
        };
        auto [held, hinge] = pulledBy(0.98 * needed);
        const double before = held.angle(hinge);
        for (long i = stepsIn(2); i > 0; --i) held.step();
        CHECK_MSG(std::fabs(held.angle(hinge) - before) < 1e-6, number(kg) + " kg: it went " + number(held.angle(hinge) - before));
        CHECK_NEAR(held.frictionTorque(hinge) / (-0.98 * needed), 1, 1e-6);

        World world = pulledBy(1.5 * needed).first;
        const double from = world.angle(hinge);
        for (long i = stepsIn(0.2); i > 0; --i) world.step();
        CHECK_NEAR((world.angle(hinge) - from) / (0.5 * share * kGravity * 0.04 / 2), 1, 0.02);
        CHECK_NEAR(world.frictionTorque(hinge) / -needed, 1, 0.02);
        const double at = world.angle(hinge), speed = world.turningSpeed(hinge);
        world.setMotor(hinge, {});
        for (long i = stepsIn(1); i > 0; --i) world.step();
        const double ranOut = world.angle(hinge) - at;
        CHECK_NEAR(ranOut / (speed * speed / (2 * share * kGravity)), 1, 0.02);
        CHECK_NEAR(world.turningSpeed(hinge), 0, 1e-9);
        std::printf("      with %.1f kg in it: %.2f N to pull it, and from %.2f m/s it ran out %.1f mm\n", kg, needed, speed, ranOut * 1000);
    }
}

// What lies in the frame or in the drawer, on its floor.
std::vector<int> fill(World& world, const Kind& kind, const OpenableInWorld& thing) {
    std::vector<int> loads;
    const double floor = -kind.size.z / 2 + (kind.make == cabinetWithDrawer ? 2 * kWall + 0.001 : kWall);
    for (int i = 0; i < 4; ++i) {
        const Vec3 at{i % 2 ? 0.025 : -0.02, i < 2 ? -0.025 : 0.025, floor + 0.0101};
        const ShapePtr shape = i % 3 ? box({0.02, 0.02, 0.02}) : ball({0.02, 0.02, 0.02});
        loads.push_back(world.add(bodyOf(shape, world.pose(kind.make == cabinetWithDrawer ? thing.moving : thing.frame) * Pose{at, {}}, physicsOf(i % 2 ? kWood : kPlastic))));
    }
    return loads;
}

void testPlateOnLid() {
    test("open: a metal plate laid on a shut lid lies still on it and falls asleep");
    const Vec3 size{0.24, 0.24, 0.192}, plate{0.07, 0.07, 0.01};
    double mostSlid = 0, slowest = 0;
    for (const double aside : {-0.006, -0.005, -0.004}) {
        for (int i = 0; i < 9; ++i) {
            World world(Settings{{0, 0, -kGravity}, true});
            const Openable plan = openable(formOf(OpenableKind::BoxWithLid, size, 0.006), Material{}, Moves::Light);
            const OpenableInWorld thing = addOpenable(world, plan, {}, Motion::Still);
            const double above = 0.000355 + i * 0.0000025;
            const int laid = world.add(bodyOf(box(plate), {{aside, 0, size.z / 2 + above + plate.z / 2}, {}}, physicsOf(kMetal)));
            double asleepAt = -1;
            for (long left = stepsIn(5); left > 0 && asleepAt < 0; --left) {
                world.step();
                if (world.isAsleep(laid) && world.isAsleep(thing.moving)) asleepAt = world.seconds();
            }
            const Vec3 lies = world.pose(laid).position;
            const double slid = std::hypot(lies.x - aside, lies.y);
            const std::string where = number(aside * 1000) + " mm aside, from " + number(above * 1000) + " mm above: ";
            CHECK_MSG(asleepAt > 0, where + "still awake");
            CHECK_MSG(slid < 0.0001, where + "slid " + number(slid * 1000) + " mm");
            const double off = lies.z - size.z / 2 - plate.z / 2;
            CHECK_MSG(std::fabs(off) < 0.0002, where + "ends " + number(off * 1000) + " mm above the lid");
            mostSlid = std::max(mostSlid, slid), slowest = std::max(slowest, asleepAt);
        }
    }
    std::printf("      slid by at most %.3f mm, asleep after at most %.2f s\n", mostSlid * 1000, slowest);
}

void testOpenablesRest() {
    test("open: shut, half open and wide open, with things in them, they stand a minute without a shiver and fall asleep");
    for (const Kind& kind : kKinds) {
        for (double share : {0.0, 0.5, 1.0}) {
            for (bool sleeps : {false, true}) {
                World world(Settings{{0, 0, -kGravity}, sleeps});
                world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
                const Openable plan = made(kind);
                const OpenableInWorld thing = addOpenable(world, plan, {{0, 0, kind.size.z / 2}, {}}, Motion::Free, share * plan.hinge.highest);
                std::vector<int> all = fill(world, kind, thing);
                all.push_back(thing.frame), all.push_back(thing.moving);
                const auto allAreAsleep = [&] { return std::all_of(all.begin(), all.end(), [&](int body) { return world.isAsleep(body); }); };
                double asleepAt = -1;
                for (long i = stepsIn(2); i > 0; --i) {
                    world.step();
                    if (asleepAt < 0 && allAreAsleep()) asleepAt = world.seconds();
                }
                std::vector<Pose> settled;
                for (int body : all) settled.push_back(world.pose(body));
                const double from = world.angle(thing.hinge);
                double fastest = 0, crept = 0;
                for (long i = stepsIn(58); i > 0; --i) {
                    world.step();
                    for (int body : all) fastest = std::max(fastest, fastestOf(world, body));
                    if (asleepAt < 0 && allAreAsleep()) asleepAt = world.seconds();
                }
                for (size_t i = 0; i < all.size(); ++i) crept = std::max(crept, length(world.pose(all[i]).position - settled[i].position));
                const std::string where = std::string(kind.name) + " open by " + number(share) + ": ";
                std::printf("      %scrept %.6f mm, opened by %.1e, at most %.1e m/s%s\n", where.c_str(), crept * 1000,
                            world.angle(thing.hinge) - from, fastest, sleeps ? (", asleep after " + number(asleepAt) + " s").c_str() : "");
                CHECK_MSG(crept < 0.00001, where + "it crept " + number(crept * 1000) + " mm");
                CHECK_MSG(std::fabs(world.angle(thing.hinge) - from) < 1e-4, where + "opened by " + number(world.angle(thing.hinge) - from));
                CHECK_MSG(fastest < 0.001, where + number(fastest) + " m/s");
                CHECK_NEAR(from, share * plan.hinge.highest, 0.001);
                CHECK_MSG(!sleeps || (asleepAt > 0 && asleepAt < 5), where + "asleep at " + number(asleepAt));
            }
        }
    }
}

void testArmOpens() {
    test("open: the SO-101 opens a drawer, a door and a lid by their handles with its motors alone, and they stay open");
    ArmOpens arm;
    World& world = arm.scene.world;
    struct Result {
        double pressed = 0, lean = 0, opened = 0, left = 0;
    };
    std::vector<Result> results(arm.things.size());
    while (world.seconds() < arm.secondsInAll() + 2) {
        arm.aim(world);
        world.step();
        for (size_t i = 0; i < arm.things.size(); ++i) {
            const ArmOpens::Thing& thing = arm.things[i];
            Result& result = results[i];
            result.lean = std::max(result.lean, std::acos(std::min(mat3Of(world.pose(thing.inWorld.frame).turn).z.z, 1.0)));
            if (world.seconds() < thing.ended) result.opened = world.angle(thing.inWorld.hinge);
            if (world.seconds() < thing.ended + ArmOpens::kBack) result.left = world.angle(thing.inWorld.hinge);
            for (const Touch& touch : world.touches()) {
                const bool isIts = touch.bodyA == thing.inWorld.moving || touch.bodyB == thing.inWorld.moving;
                const bool isArms = arm.scene.isOfArm(touch.bodyA) || arm.scene.isOfArm(touch.bodyB);
                if (isIts && isArms) result.pressed = std::max(result.pressed, touch.forceNewtons);
            }
        }
    }
    for (size_t i = 0; i < arm.things.size(); ++i) {
        const ArmOpens::Thing& thing = arm.things[i];
        const double end = world.angle(thing.inWorld.hinge), unit = thing.plan.hinge.slides ? 1000 : 1 / kRadiansPerDegree;
        const double moved = length(world.pose(thing.inWorld.frame).position - thing.stands.position);
        std::printf("      %-6s: open by %.1f %s when it let go, %.1f at the end, of %.1f; its frame moved %.1f mm and leaned %.2f degrees;"
                    " the fingers pressed with up to %.1f N\n", thing.name, results[i].opened * unit, thing.plan.hinge.slides ? "mm" : "degrees",
                    end * unit, thing.opens * unit, moved * 1000, results[i].lean / kRadiansPerDegree, results[i].pressed);
        CHECK_MSG(results[i].opened > 0.9 * thing.opens, thing.name);
        CHECK_MSG(results[i].left > 0.9 * thing.opens, std::string(thing.name) + " was drawn along when the arm went back");
        CHECK_MSG(std::fabs(end - results[i].left) < 1e-6, std::string(thing.name) + " did not stay as it was left");
        CHECK_MSG(moved < 0.01, std::string(thing.name) + " moved by " + number(moved));
    }
}

void testMoves() {
    const Vec3 size{0.12, 0.12, 0.10};
    const Moves all[]{Moves::Light, Moves::Normal, Moves::Stiff};
    const char* const names[]{"light", "normal", "stiff"};
    // How far it is open after two seconds in which it stands turned by so much about the room's y, or hangs still.
    const auto left = [&](OpenableKind kind, Moves moves, const Quat& turn, double opened) {
        World world(Settings{{0, 0, -kGravity}, false});
        const Openable plan = openable(formOf(kind, size, kWall), physicsOf(kPlastic), moves);
        const OpenableInWorld thing = addOpenable(world, plan, {{0, 0, 1}, turn}, Motion::Still, opened);
        for (long i = stepsIn(2); i > 0; --i) world.step();
        return world.angle(thing.hinge);
    };
    const double kDegree = kRadiansPerDegree;

    test("open: let go half open, a light lid falls shut, and a normal and a stiff one stay");
    for (int i = 0; i < 3; ++i) {
        const double now = left(OpenableKind::BoxWithLid, all[i], {}, 45 * kDegree) / kDegree;
        CHECK_MSG(i == 0 ? now < 1 : std::fabs(now - 45) < 0.1, std::string(names[i]) + ": " + number(now) + " degrees");
    }
    CHECK(std::fabs(left(OpenableKind::BoxWithLid, Moves::Light, {}, 55 * kDegree) / kDegree - 55) < 0.1);

    test("open: a door and a drawer open by themselves once the cabinet leans forward: a light one first, a stiff one never does");
    const struct {
        OpenableKind kind;
        double leans[3];  // Where none, the light one and both the light and the normal one open.
        double unit;
    } kinds[]{{OpenableKind::CabinetWithDoor, {5, 11, 20}, kDegree}, {OpenableKind::CabinetWithDrawer, {8, 15, 25}, 0.001}};
    for (const auto& kind : kinds) {
        for (int lean = 0; lean < 3; ++lean) {
            for (int i = 0; i < 3; ++i) {
                const double opened = left(kind.kind, all[i], about({0, 1, 0}, -kind.leans[lean]), 0) / kind.unit;
                const bool opens = lean > i;
                CHECK_MSG(opens ? opened > 10 : opened < 0.1, std::string(names[i]) + " at " + number(kind.leans[lean]) + ": " + number(opened));
            }
        }
    }
    for (double opened : {0.0, 30.0, 90.0}) {
        const double now = left(OpenableKind::CabinetWithDoor, Moves::Stiff, about({0, 1, 0}, -90), opened * kDegree) / kDegree;
        CHECK_MSG(std::fabs(now - opened) < 0.1, "stiff, with the front down: " + number(now) + " of " + number(opened));
    }

    test("open: the SO-101 opens light ones too, and stiff ones while they are anchored");
    const struct {
        const char* name;
        Moves moves;
        Motion frames;
        bool opens;
    } runs[]{{"light", Moves::Light, Motion::Free, true}, {"stiff and anchored", Moves::Stiff, Motion::Still, true}, {"stiff and loose", Moves::Stiff, Motion::Free, false}};
    for (const auto& run : runs) {
        ArmOpens arm(physicsOf(kPlastic), run.moves, run.frames);
        World& world = arm.scene.world;
        while (world.seconds() < arm.secondsInAll() + 0.5) {
            arm.aim(world);
            world.step();
        }
        std::printf("      %-18s:", run.name);
        for (const ArmOpens::Thing& thing : arm.things) {
            const double unit = thing.plan.hinge.slides ? 1000 : 1 / kDegree, opened = world.angle(thing.inWorld.hinge);
            const double moved = length(world.pose(thing.inWorld.frame).position - thing.stands.position) * 1000;
            std::printf(" %s %.0f of %.0f %s, frame moved %.0f mm;", thing.name, opened * unit, thing.opens * unit,
                        thing.plan.hinge.slides ? "mm" : "degrees", moved);
            if (run.opens) CHECK_MSG(opened > 0.9 * thing.opens && moved < 10, std::string(run.name) + " " + thing.name);
        }
        std::printf("\n");
    }
}

// ------------------------------------------------------------------- the arm pressed into a thing that opens
//
// A cabinet with its door is a tree of hinges, as two SO-101s are, so both rules of physics/world.cpp that let tangled trees
// pass hold for it too: `letPassUntilApart` when physics begins or the lead jumps, and `letPassWhatIsCrushed` in every step.
// On its path the arm goes just where the real one was measured, whatever is in the way; by its motors it pushes only as hard
// as they can. These settle what each of those two arms does to a thing that opens.

// An SO-101 that is led joint by joint, on its path or by its motors.
struct LedArmScene {
    ArmScene scene;
    std::vector<double> at;  // Where its joints are led, one for each of the model.

    LedArmScene(const std::vector<double>& start, bool isOnPath) : scene(start, kArmMotors, false), at(start) {
        leadOnPath(isOnPath);
    }
    World& world() { return scene.world; }
    const World& world() const { return scene.world; }
    // As LedArm does: what it was inside of while it went where it liked, it leaves calmly once its motors take over.
    void leadOnPath(bool isOnPath) {
        for (int k = 0; k < kJointCount; ++k) scene.world.setOnPath(scene.hinge(k), isOnPath);
        if (!isOnPath) scene.world.letPassUntilApart(scene.arm.base);
    }
    // Leads every joint evenly to `to`, and calls `watch` after each step.
    void leadTo(const std::vector<double>& to, double seconds, const std::function<void()>& watch = {}) {
        const long steps = std::max(1L, stepsIn(seconds));
        const std::vector<double> from = at;
        for (long i = 1; i <= steps; ++i) {
            const std::vector<double> before = at;
            for (size_t j = 0; j < at.size(); ++j) at[j] = from[j] + (to[j] - from[j]) * (static_cast<double>(i) / steps);
            for (int k = 0; k < kJointCount; ++k) {
                const int joint = armFiles().arm.jointMaps[k].modelJoint;
                scene.world.setGoal(scene.hinge(k), {at[joint], (at[joint] - before[joint]) / kStep});
            }
            scene.world.step();
            if (watch) watch();
        }
    }
    void stay(double seconds, const std::function<void()>& watch = {}) { leadTo(at, seconds, watch); }
    // The middle between its fingers, in the room.
    Vec3 fingers() const { return (scene.world.pose(scene.body("gripper_link")) * Pose{{-0.003, 0, -0.092}, {}}).position; }
};

// Reaching forward and down, so that the fingers sweep round at the height of a thing that stands on the floor.
std::vector<double> reachingAt(double panDegrees) { return modelAngles({panDegrees, -50, 80, 20, 0, 0}); }

// Where the fingers would be for a pose of the model, before physics has moved anything. As arm_opens.h holds a bar.
Vec3 fingersAt(const std::vector<double>& model) {
    const Pose gripper = armFiles().onFloor * poseOf(forwardKinematics(armFiles().arm.robot, model)[armFiles().arm.gripperLink]);
    return (gripper * Pose{{-0.003, 0, -0.092}, {}}).position;
}

// The upright axis that the pan turns the arm about: the fingers at two pans half a turn apart are on either side of it.
Vec3 panAxis() { return (fingersAt(reachingAt(0)) + fingersAt(reachingAt(180))) * 0.5; }

// A thing that stands in the way of that sweep, with its front towards the arm. The fingers sweep `overlap` metres past its
// near side, so `overlap` of half its depth is a graze and all of it drives them through its middle. Its middle is at `height`.
Pose inTheWayAt(double panDegrees, Vec3 size, double overlap, double height, const Quat& extra = {}) {
    const Vec3 fingers = fingersAt(reachingAt(panDegrees)), axis = panAxis();
    const Vec3 out = normalize(Vec3{fingers.x - axis.x, fingers.y - axis.y, 0});
    const Vec3 middle = Vec3{fingers.x, fingers.y, 0} + out * (size.x / 2 - overlap);
    return {{middle.x, middle.y, height}, about({0, 0, 1}, panDegrees) * extra};
}

// Turned so that the sweep across it presses the piece on its hinge the way that hinge lets it go. A door already swings about
// an upright axis; a drawer's front has to face across the sweep to slide along it.
Quat turnedSoItGivesWay(const Kind& kind) { return kind.make == cabinetWithDrawer ? about({0, 0, 1}, 90) : Quat{}; }

// Reaching forward and rising: the fingers go up by nearly 100 mm at the same reach, which is the way a lid opens.
std::vector<double> liftingAt(double liftDegrees) { return modelAngles({0, liftDegrees, 80, 20, 0, 0}); }

// A thing turned `turn` and so placed that its handle, where it stands while the thing is open by so much, is at `place`.
Pose withHandleAt(const Openable& plan, double opened, const Quat& turn, Vec3 place) {
    return {place - mat3Of(turn) * (openedBy(plan, opened) * plan.handle).position, turn};
}

// How high the piece that hangs on the hinge is in the thing: a lid lies on top, a door and a drawer front stand up its height.
double heightOfMoving(const Kind& kind) { return kind.make == boxWithLid ? kind.size.z / 2 - kWall / 2 : 0; }

// The same, anchored at the height at which the fingers meet the piece that hangs on its hinge.
Pose inTheArmsWayAt(double panDegrees, const Kind& kind, double overlap) {
    return inTheWayAt(panDegrees, kind.size, overlap, fingersAt(reachingAt(panDegrees)).z - heightOfMoving(kind));
}

// How far a place of the room is inside the outer sides of a thing that stands at `stands`. Less than 0 outside it.
double insideBy(const Pose& stands, Vec3 size, Vec3 place) {
    const Vec3 at = (opposite(stands) * Pose{place, {}}).position;
    return std::min({size.x / 2 - std::fabs(at.x), size.y / 2 - std::fabs(at.y), size.z / 2 - std::fabs(at.z)});
}

// What the arm did to the bodies of a thing while it was watched.
struct Pressed {
    double deepest = 0;  // The most they were inside each other, in metres, as a number below 0.
    double force = 0, fastest = 0;
    double past = 0;    // How far its hinge was pressed beyond an end stop.
    double inside = 0;  // The deepest the fingers got inside its outer sides.
    long steps = 0, touchedSteps = 0;
    long ghostSteps = 0;  // Steps in which the fingers were inside its outer sides and yet nothing touched: it was a ghost.
};
void note(Pressed& pressed, const ArmScene& scene, const std::vector<int>& bodies) {
    const auto isIts = [&](int body) { return std::find(bodies.begin(), bodies.end(), body) != bodies.end(); };
    bool touched = false;
    for (const Touch& touch : scene.world.touches()) {
        if (!(isIts(touch.bodyA) || isIts(touch.bodyB))) continue;
        if (!(scene.isOfArm(touch.bodyA) || scene.isOfArm(touch.bodyB))) continue;
        pressed.deepest = std::min(pressed.deepest, touch.gapMetres);
        pressed.force = std::max(pressed.force, touch.forceNewtons);
        touched = true;
    }
    for (int body : bodies) pressed.fastest = std::max(pressed.fastest, fastestOf(scene.world, body));
    ++pressed.steps;
    pressed.touchedSteps += touched ? 1 : 0;
}
// The same, with how far its hinge went past an end stop, how deep the fingers are in it, and whether it was a ghost just then.
void noteThing(Pressed& pressed, const LedArmScene& arm, const Kind& kind, const Openable& plan, const OpenableInWorld& thing) {
    const long touchedBefore = pressed.touchedSteps;
    note(pressed, arm.scene, {thing.frame, thing.moving});
    const double angle = arm.world().angle(thing.hinge);
    pressed.past = std::max({pressed.past, plan.hinge.lowest - angle, angle - plan.hinge.highest});
    const double inside = insideBy(arm.world().pose(thing.frame), kind.size, arm.fingers());
    pressed.inside = std::max(pressed.inside, inside);
    if (inside > 0 && pressed.touchedSteps == touchedBefore) ++pressed.ghostSteps;
}

// 1: an arm on its path pushes a loose cabinet along, as it pushes a loose box of the same size and weight. One deep moment
// must not make a ghost of it.
void testPushesALooseCabinet() {
    test("open: an arm on its path pushes a loose cabinet as far as a loose box of the same size and weight, at every speed the "
         "real arm can manage");
    // Degrees of pan: where the sweep begins, where the thing is, and the end. It begins well beside the thing. An arm that begins
    // inside one goes through it, which is another test.
    const double kFrom = -40, kStands = 15, kTo = 45;
    // Grazing its near side, and swept through where its middle is.
    for (const double overlap : {0.02, kCabinet.x / 2}) {
        // Degrees a second: slow, the pace of nearly all of the real arm's log, and the fastest any joint of it was measured at
        // (tests/real_runs.txt; streamer/ drives it once a second, so these are means over a second).
        for (const double degreesPerSecond : {10.0, 42.0, 46.0}) {
            double went[2] = {0, 0};
            Pressed pressed[2];
            for (const int isCabinet : {0, 1}) {
                LedArmScene arm(reachingAt(kFrom), true);
                const Openable plan = made(kKinds[1]);  // The cabinet with its door.
                const Pose stands = inTheWayAt(kStands, kCabinet, overlap, kCabinet.z / 2);  // Standing on the floor.
                std::vector<Piece> all = plan.frame.pieces;
                all.insert(all.end(), plan.moving.pieces.begin(), plan.moving.pieces.end());
                std::vector<int> bodies;
                if (isCabinet) {
                    const OpenableInWorld thing = addOpenable(arm.world(), plan, stands);
                    bodies = {thing.frame, thing.moving};
                } else {
                    BodyPlan only = bodyOf(box(kCabinet), stands, physicsOf(kPlastic));
                    only.mass = massOfBox(massOf(all).kg, kCabinet);  // The same size and the same weight.
                    bodies = {arm.world().add(only)};
                }
                const auto watch = [&] {
                    Pressed& own = pressed[isCabinet];
                    const long touchedBefore = own.touchedSteps;
                    note(own, arm.scene, bodies);
                    const double inside = insideBy(arm.world().pose(bodies[0]), kCabinet, arm.fingers());
                    own.inside = std::max(own.inside, inside);
                    if (inside > 0 && own.touchedSteps == touchedBefore) ++own.ghostSteps;
                };
                arm.leadTo(reachingAt(kTo), (kTo - kFrom) / degreesPerSecond, watch);
                arm.stay(0.5, watch);
                const Vec3 moved = arm.world().pose(bodies[0]).position - stands.position;
                went[isCabinet] = std::hypot(moved.x, moved.y);
            }
            std::printf("      %-7s at %3.0f degrees a second: the box went %6.1f mm and the cabinet %6.1f mm; they were %.2f and "
                        "%.2f mm inside the arm, and ghosts in %ld and %ld of %ld steps\n", overlap < 0.05 ? "grazed" : "driven",
                        degreesPerSecond, went[0] * 1000, went[1] * 1000, pressed[0].deepest * -1000, pressed[1].deepest * -1000,
                        pressed[0].ghostSteps, pressed[1].ghostSteps, pressed[1].steps);
            const std::string where = number(overlap) + " m in at " + number(degreesPerSecond) + " degrees a second: ";
            CHECK_MSG(pressed[1].deepest > -0.002, where + "they were " + number(pressed[1].deepest) + " m deep, so they did not begin apart");
            CHECK_MSG(went[0] > 0.02, where + "the box went only " + number(went[0]) + " m");
            CHECK_MSG(went[1] > 0.6 * went[0], where + "the cabinet went " + number(went[1]) + " m and the box " + number(went[0]));
            CHECK_MSG(pressed[1].ghostSteps == 0, where + "the cabinet was a ghost in " + number(pressed[1].ghostSteps) + " steps");
        }
    }
}

// 2: a door, a lid or a drawer that is in the way and can still move gives way along its hinge instead of being gone through.
void testTurnsWhatCanStillMove() {
    test("open: an arm on its path turns a door, a lid and a drawer that are in its way and can still move");
    for (const Kind& kind : kKinds) {
        const Openable plan = made(kind);
        // Only a little open, so that the piece on its hinge still stands where the arm goes, with room along the hinge both ways.
        const double opened = 0.15 * plan.hinge.highest;
        // A door and a drawer give way to a sweep across them. A lid opens upwards, so there the arm rises through its handle.
        const bool isLid = kind.make == boxWithLid;
        const std::vector<double> from = isLid ? liftingAt(-70) : reachingAt(-10);
        const std::vector<double> to = isLid ? liftingAt(-90) : reachingAt(45);
        // Its frame is anchored, so that only what hangs on the hinge can give way.
        const Pose stands = isLid ? withHandleAt(plan, opened, {}, fingersAt(liftingAt(-78)))
                                  : inTheWayAt(15, kind.size, 0.015, fingersAt(reachingAt(15)).z, turnedSoItGivesWay(kind));
        LedArmScene arm(from, true);
        const OpenableInWorld thing = addOpenable(arm.world(), plan, stands, Motion::Still, opened);
        const double was = arm.world().angle(thing.hinge);
        Pressed pressed;
        const auto watch = [&] { noteThing(pressed, arm, kind, plan, thing); };
        arm.leadTo(to, isLid ? 1.0 : 55 / 42.0, watch);
        arm.stay(0.5, watch);
        const double moved = arm.world().angle(thing.hinge) - was, unit = plan.hinge.slides ? 1000 : 1 / kRadiansPerDegree;
        std::printf("      %-6s: the arm moved it by %6.1f %s of %5.1f, pressing with up to %6.1f N, a ghost in %ld of %ld steps\n",
                    kind.name, moved * unit, plan.hinge.slides ? "mm" : "degrees", plan.hinge.highest * unit, pressed.force,
                    pressed.ghostSteps, pressed.steps);
        // Its anchored frame is gone through, as rule 3 says, so the ghost steps below only count the arm inside that. What says
        // that the piece on the hinge was not gone through is that the arm moved it.
        CHECK_MSG(std::fabs(moved) > 0.08 * plan.hinge.highest, std::string(kind.name) + " moved by " + number(moved));
        CHECK_MSG(pressed.past < (plan.hinge.slides ? 0.002 : 2 * kRadiansPerDegree),
                  std::string(kind.name) + " was pressed past its end stop by " + number(pressed.past));
    }
}

// 3: what cannot give way is gone through, as everything else that stands still is. No hinge is pressed past its end stop, and
// nothing is thrown when the arm leaves or its motors take over in the middle of it.
void testGoesThroughWhatCannotGiveWay() {
    test("open: an arm on its path goes through an anchored thing that opens, presses no hinge past its end stop, and throws "
         "nothing when it leaves or its motors take over inside it");
    for (const Kind& kind : kKinds) {
        for (const double share : {0.0, 0.5, 1.0}) {  // Shut against one end stop, half open, and wide open against the other.
            for (const bool motorsTakeOver : {false, true}) {
                if (share != 0.0 && !motorsTakeOver) continue;  // The way out is the same for all three.
                LedArmScene arm(reachingAt(-10), true);
                const Openable plan = made(kind);
                // The fingers are driven right through its middle, where nothing can get out of their way.
                const OpenableInWorld thing = addOpenable(arm.world(), plan, inTheArmsWayAt(15, kind, kind.size.x / 2),
                                                          Motion::Still, share * plan.hinge.highest);
                Pressed pressed;
                const auto watch = [&] { noteThing(pressed, arm, kind, plan, thing); };
                arm.leadTo(reachingAt(15), 25 / 42.0, watch);  // Into it, until its fingers are at its middle.
                Pressed after;
                const auto watchAfter = [&] { noteThing(after, arm, kind, plan, thing); };
                if (motorsTakeOver) {
                    arm.leadOnPath(false);
                    arm.stay(1.0, watchAfter);
                } else {
                    arm.leadTo(reachingAt(-10), 25 / 42.0, watchAfter);  // It leaves again.
                    arm.stay(0.5, watchAfter);
                }
                const char* ending = motorsTakeOver ? "its motors took over inside it" : "it left again";
                std::printf("      %-6s open by %.1f: the fingers got %4.1f mm inside it, pressed with up to %9.1f N, a ghost in "
                            "%3ld of %3ld steps, past an end stop by %.1e; then %s and nothing went faster than %.3f m/s\n",
                            kind.name, share, pressed.inside * 1000, pressed.force, pressed.ghostSteps, pressed.steps,
                            pressed.past, ending, after.fastest);
                const std::string where = std::string(kind.name) + " open by " + number(share) + ": ";
                CHECK_MSG(pressed.ghostSteps > 0, where + "the arm never went through it");
                CHECK_MSG(pressed.past < (plan.hinge.slides ? 0.002 : 2 * kRadiansPerDegree),
                          where + "it was pressed past its end stop by " + number(pressed.past));
                CHECK_MSG(after.fastest < 0.1, where + std::string(ending) + " and it went at " + number(after.fastest) + " m/s");
            }
        }
    }
}

// 3 again: a loose one that is pressed onto the floor from above has nowhere to go either. Pushed on, it would be shot out from
// under the arm at 2 to 5 m/s.
void testGoesThroughWhatIsPressedOntoTheFloor() {
    test("open: an arm on its path that comes down on a loose thing that opens goes through it, and does not shoot it away");
    for (const Kind& kind : kKinds) {
        for (const double degreesPerSecond : {10.0, 42.0}) {
            const double kAbove = -85, kDown = -40;  // Degrees of the shoulder. The fingers end 6 mm above the floor.
            LedArmScene arm(liftingAt(kAbove), true);
            const Openable plan = made(kind);
            const Vec3 under = fingersAt(liftingAt(-55));
            const Pose stands{{under.x, under.y, kind.size.z / 2}, {}};
            const OpenableInWorld thing = addOpenable(arm.world(), plan, stands);
            arm.world().letPassUntilApart(arm.scene.arm.base);  // As ScenePhysics does when physics begins.
            Pressed pressed;
            const auto watch = [&] { noteThing(pressed, arm, kind, plan, thing); };
            const double seconds = (kDown - kAbove) / degreesPerSecond;
            arm.leadTo(liftingAt(kDown), seconds, watch);
            arm.stay(0.5, watch);
            arm.leadTo(liftingAt(kAbove), seconds, watch);
            arm.stay(1, watch);
            const double went = length(arm.world().pose(thing.frame).position - stands.position);
            std::printf("      %-6s at %2.0f degrees a second: they were at most %.2f mm in each other, it was a ghost in %ld of %ld "
                        "steps, went at up to %.2f m/s and ended %.1f mm away\n", kind.name, degreesPerSecond, pressed.deepest * -1000,
                        pressed.ghostSteps, pressed.steps, pressed.fastest, went * 1000);
            const std::string where = std::string(kind.name) + " at " + number(degreesPerSecond) + " degrees a second: ";
            CHECK_MSG(pressed.ghostSteps > 0, where + "the arm never went through it");
            CHECK_MSG(pressed.deepest > -0.005, where + "they were pressed " + number(pressed.deepest) + " m into each other");
            CHECK_MSG(pressed.fastest < 0.5, where + "it was shot away at " + number(pressed.fastest) + " m/s");
            CHECK_MSG(went < 0.02, where + "it ended " + number(went) + " m away");
            CHECK_MSG(pressed.past < (plan.hinge.slides ? 0.002 : 2 * kRadiansPerDegree),
                      where + "it was pressed past its end stop by " + number(pressed.past));
        }
    }
}

// 4: an arm that begins inside one of the three goes through it calmly until it is out. After that it touches it again.
void testBeginsInsideOne() {
    test("open: an arm that begins inside a thing that opens comes out of it calmly, and touches it again once it is out");
    for (const Kind& kind : kKinds) {
        LedArmScene arm(reachingAt(0), false);  // Its motors hold it, as they do once Play has begun.
        const Openable plan = made(kind);
        const Pose stands = inTheWayAt(0, kind.size, kind.size.x / 2, kind.size.z / 2);  // On the floor, right around its fingers.
        const OpenableInWorld thing = addOpenable(arm.world(), plan, stands);
        arm.world().letPassUntilApart(arm.scene.arm.base);  // As ScenePhysics does when physics begins.
        Pressed leaving;
        const auto watchLeaving = [&] { noteThing(leaving, arm, kind, plan, thing); };
        arm.stay(0.5, watchLeaving);
        arm.leadTo(reachingAt(-50), 50 / 42.0, watchLeaving);  // Out of it.
        arm.stay(0.5, watchLeaving);
        const double flung = length(arm.world().pose(thing.frame).position - stands.position);
        Pressed again;
        const auto watchAgain = [&] { note(again, arm.scene, {thing.frame, thing.moving}); };
        arm.leadTo(reachingAt(0), 50 / 42.0, watchAgain);  // And into it again.
        arm.stay(0.5, watchAgain);
        std::printf("      %-6s: while the arm came out it went %5.1f mm at up to %.3f m/s and was pressed with %.2f N; pressing "
                    "it again took %5.1f N\n", kind.name, flung * 1000, leaving.fastest, leaving.force, again.force);
        CHECK_MSG(flung < 0.03, std::string(kind.name) + " was flung " + number(flung) + " m while the arm came out");
        CHECK_MSG(leaving.fastest < 0.25, std::string(kind.name) + " went at " + number(leaving.fastest) + " m/s while the arm came out");
        CHECK_MSG(again.force > 0.1, std::string(kind.name) + " was not touched again, only " + number(again.force) + " N");
    }
}

// 5: an arm driven by its motors never goes through any of the three, however hard it presses, unless it began inside.
void testMotorsNeverGoThrough() {
    test("open: an arm driven by its motors alone never goes through a thing that opens, however hard it presses");
    for (const Kind& kind : kKinds) {
        LedArmScene arm(reachingAt(-10), false);
        const Openable plan = made(kind);
        // Anchored, so that it cannot give way at all, and the motors have only the arm to move.
        const OpenableInWorld thing = addOpenable(arm.world(), plan, inTheArmsWayAt(15, kind, kind.size.x / 2), Motion::Still);
        Pressed pressed;
        const auto watch = [&] { noteThing(pressed, arm, kind, plan, thing); };
        arm.leadTo(reachingAt(60), 70 / 42.0, watch);  // Its goal is well on the other side of it.
        arm.stay(2.0, watch);  // And it keeps pressing there.
        const double stoppedAt = insideBy(arm.world().pose(thing.frame), kind.size, arm.fingers());
        std::printf("      %-6s: the fingers got %5.2f mm inside it and ended %5.2f mm inside, pressing with up to %5.1f N\n",
                    kind.name, pressed.inside * 1000, stoppedAt * 1000, pressed.force);
        CHECK_MSG(pressed.inside < 0.005, std::string(kind.name) + ": the fingers got " + number(pressed.inside) + " m into it");
        CHECK_MSG(pressed.past < (plan.hinge.slides ? 0.002 : 2 * kRadiansPerDegree),
                  std::string(kind.name) + " was pressed past its end stop by " + number(pressed.past));
    }
}

// Measured, not decided: the real gripper closes all the way on air, where a handle is only on screen. The arm on screen goes
// just as the real one is measured, so its fingers shut through the bar. This says what becomes of the handle.
void measureClosingThroughAHandle() {
    test("open: what becomes of a handle when the arm that follows the real one shuts its gripper right through it");
    ArmOpens arm;
    World& world = arm.scene.world;
    for (int k = 0; k < kJointCount; ++k) world.setOnPath(arm.scene.hinge(k), true);
    const int gripperJoint = armFiles().arm.jointMaps[kGripper].modelJoint;
    const double shutRight = armFiles().arm.robot.joints[gripperJoint].lower;  // As far as the real gripper goes on air.
    std::vector<Pressed> pressed(arm.things.size());
    std::vector<double> opened(arm.things.size(), 0);
    while (world.seconds() < arm.secondsInAll() + 2) {
        arm.aim(world);
        for (const ArmOpens::Thing& thing : arm.things) {  // From taking hold until it lets go, it shuts all the way.
            if (world.seconds() >= thing.began && world.seconds() < thing.ended - ArmOpens::kLetGo) {
                world.setGoal(arm.scene.hinge(kGripper), {shutRight, 0});
            }
        }
        world.step();
        for (size_t i = 0; i < arm.things.size(); ++i) {
            const ArmOpens::Thing& thing = arm.things[i];
            note(pressed[i], arm.scene, {thing.inWorld.frame, thing.inWorld.moving});
            if (world.seconds() < thing.ended) opened[i] = world.angle(thing.inWorld.hinge);
        }
    }
    for (size_t i = 0; i < arm.things.size(); ++i) {
        const ArmOpens::Thing& thing = arm.things[i];
        const double unit = thing.plan.hinge.slides ? 1000 : 1 / kRadiansPerDegree;
        const double moved = length(world.pose(thing.inWorld.frame).position - thing.stands.position);
        std::printf("      %-6s: the fingers pressed the bar with up to %9.1f N and were %5.2f mm into it; the thing ended %6.1f "
                    "%s open of %5.1f, its frame went %6.1f mm, and nothing of it ever went faster than %.2f m/s\n", thing.name,
                    pressed[i].force, pressed[i].deepest * -1000, opened[i] * unit, thing.plan.hinge.slides ? "mm" : "degrees",
                    thing.opens * unit, moved * 1000, pressed[i].fastest);
        // Nothing is decided here. It must only stay a world that can be drawn and gone on with.
        CHECK_MSG(std::isfinite(moved) && moved < 2.0, std::string(thing.name) + " left the room: " + number(moved) + " m");
        CHECK_MSG(std::isfinite(world.angle(thing.inWorld.hinge)), std::string(thing.name) + " has no angle any more");
    }
}

}

void testSlides() {
    testSlideFormulas();
    testRailsRub();
    testSlideEnds();
    testSlidesInAir();
}

void testThingsThatOpen() {
    testOpenableShapes();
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
    testMoves();
    testPushesALooseCabinet();
    testTurnsWhatCanStillMove();
    testGoesThroughWhatCannotGiveWay();
    testGoesThroughWhatIsPressedOntoTheFloor();
    testBeginsInsideOne();
    testMotorsNeverGoThrough();
    measureClosingThroughAHandle();
}

// The slowest picture of each, in ms.
int timeThingsThatOpen() {
    const int kTimes = 5;
    const double kFast = 2;
    std::printf("\nA box, a door and a drawer with ten boxes in them, among three loose arms. All awake, as above.\n");
    const struct {
        const char* name;
        double fromMiddle;                  // Of the arms.
        std::vector<double> angles, sweep;  // Of their joints, in degrees.
        bool isPulled;                      // The things are opened and shut all the time.
    } scenes[] = {{"the arms turn beside them", 0.42, {0, -60, 0, 30, 0, 0}, {60, 0, 0, 0, 0, 0}, false},
                  {"the same, while they open and shut", 0.42, {0, -60, 0, 30, 0, 0}, {60, 0, 0, 0, 0, 0}, true},
                  {"the arms fall over onto them", 0.42, {0, 10, -30, 20, 0, 30}, {30, 40, 0, 30, 0, 30}, true},
                  {"the arms sweep them about", 0.38, {0, 10, 20, 20, 0, 30}, {60, 30, 20, 20, 0, 30}, true}};
    bool areFast = true;
    for (const auto& scene : scenes) {
        std::vector<double> times(60 * 8, 1e300);
        double slowestOfOne = 0, deepest = 0;
        size_t touches = 0;
        for (int time = 0; time < kTimes; ++time) {
            World world(Settings{{0, 0, -kGravity}, false});
            world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
            std::vector<OpenableInWorld> things;
            std::vector<double> widest;
            std::vector<ArmInWorld> arms;
            for (int i = 0; i < 3; ++i) {
                const Quat turn = about({0, 0, 1}, 120 * i), thingTurn = about({0, 0, 1}, 120 * i + 60);
                Openable plan = made(kKinds[i]);
                if (scene.isPulled) plan.hinge.motor = hand(plan.hinge.slides ? 3 : 0.3, plan.hinge.highest);
                widest.push_back(plan.hinge.highest);
                const Vec3 out = mat3Of(thingTurn).x * -0.13;
                things.push_back(addOpenable(world, plan, {{out.x, out.y, kKinds[i].size.z / 2}, thingTurn}));
                const Vec3 stands = mat3Of(turn).x * -scene.fromMiddle + armFiles().onFloor.position;
                arms.push_back(addArm(world, armFiles().arm.robot, armFiles().pieces, {stands, turn}, modelAngles(scene.angles), kArmMotors, Motion::Free));
            }
            for (int i = 0; i < 10; ++i) {
                const bool isDrawer = i % 3 == 2;
                const OpenableInWorld& thing = things[i % 3];
                const double floor = -kKinds[i % 3].size.z / 2 + (isDrawer ? 0.009 : 0.004);
                const physics::Pose at{{i / 3 % 2 ? 0.025 : -0.015, i / 6 ? 0.025 : -0.025, floor + 0.0152}, {}};
                world.add(bodyOf(box({0.03, 0.03, 0.03}), world.pose(isDrawer ? thing.moving : thing.frame) * at, physicsOf(kWood)));
            }
            for (size_t frame = 0; frame < times.size(); ++frame) {
                const auto start = std::chrono::steady_clock::now();
                const double seconds = frame / 60.0;
                std::vector<double> degrees = scene.angles;
                for (int k = 0; k < kJointCount; ++k) degrees[k] += scene.sweep[k] * std::sin(seconds * M_PI / 2);
                const std::vector<double> goals = modelAngles(degrees);
                for (const ArmInWorld& arm : arms) {
                    for (size_t joint = 0; joint < goals.size(); ++joint) {
                        if (arm.hingeOfJoint[joint] >= 0) world.setGoal(arm.hingeOfJoint[joint], {goals[joint], 0});
                    }
                }
                for (size_t i = 0; scene.isPulled && i < things.size(); ++i) {
                    world.setGoal(things[i].hinge, {widest[i] * 0.5 * (1 - std::cos(seconds * M_PI)), 0});
                }
                for (long i = stepsIn(1.0 / 60); i > 0; --i) world.step();
                const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                times[frame] = std::min(times[frame], took);
                if (time > 0) continue;
                slowestOfOne = std::max(slowestOfOne, took), touches = std::max(touches, world.touches().size());
                for (const Touch& touch : world.touches()) deepest = frame == 0 ? std::min(deepest, touch.gapMetres) : deepest;
            }
        }
        const double slowestAt = (std::max_element(times.begin(), times.end()) - times.begin()) / 60.0;
        std::sort(times.begin(), times.end());
        std::printf("%38s %6.3f %10.3f %10.3f %10.2f %14.3f   (%zu touches)\n", scene.name, times[times.size() / 2],
                    times[times.size() * 99 / 100], times.back(), slowestAt, slowestOfOne, touches);
        areFast &= times.back() < kFast;
        if (deepest < -0.002) std::printf("%38s begins with things %.0f mm inside each other\n", "", deepest * -1000), areFast = false;
    }
    return areFast ? 0 : 1;
}
