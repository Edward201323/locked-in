// Bodies that hang on one that nothing holds, and the arm on a base that nobody screwed down.

#include "loose_tests.h"

#include <cstring>

#include "arm_scene.h"

namespace {

using namespace physics;
using physics::Material;
using physics::Pose;

const Quat kAboutY = turnAlong({-M_PI / 2, 0, 0});  // Of a hinge that turns about y.

Mass massOfBox(double kg, Vec3 size, Vec3 centre) {
    const double x = size.x * size.x, y = size.y * size.y, z = size.z * size.z;
    return {kg, centre, {{kg * (y + z) / 12, 0, 0}, {0, kg * (x + z) / 12, 0}, {0, 0, kg * (x + y) / 12}}};
}

// Adds up what the bodies of a world do, from their poses and speeds and the masses that they were given.
struct Sums {
    double kg = 0, energy = 0;
    Vec3 centre, momentum, turning;  // The last about the centre.
};
struct Weighed {
    int body;
    Mass mass;
};
Sums sumsOf(const World& world, const std::vector<Weighed>& all) {
    Sums sums;
    for (const auto& [body, mass] : all) {
        const Pose pose = world.pose(body);
        sums.kg += mass.kg;
        sums.centre = sums.centre + (pose.position + mat3Of(pose.turn) * mass.centre) * mass.kg;
        sums.momentum = sums.momentum + world.velocity(body) * mass.kg;
    }
    sums.centre = sums.centre * (1 / sums.kg);
    for (const auto& [body, mass] : all) {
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

// A box with two arms of two rods each, all about hinges that point another way.
struct Tumbler {
    World world;
    std::vector<Weighed> weighed;
    std::vector<HingePlan> plans;

    Tumbler(Vec3 gravity, Vec3 velocity, Vec3 spin, double speed) : world(Settings{gravity, false}) {
        BodyPlan base;
        base.mass = massOfBox(0.15, {0.1, 0.08, 0.05}, {0.01, 0, 0.005});
        base.pieces = {{box({0.02, 0.02, 0.02}), {}, {}}};
        base.pose = {{0.3, 0.1, 2}, turnAlong({0.3, -0.5, 0.2})};
        base.velocity = velocity, base.spin = spin;
        add(base);
        for (int side : {-1, 1}) {
            int above = 0;
            for (int i = 0; i < 2; ++i) {
                BodyPlan rod;
                rod.mass = massOfBox(0.1 + 0.02 * i, {0.12, 0.03, 0.02}, {0.06, 0, 0});
                rod.pieces = {{box({0.001, 0.001, 0.001}), {{0, 0, 10.0 * side * (i + 1)}, {}}, {}}};  // Out of the way.
                HingePlan hinge;
                hinge.bodyA = above, hinge.bodyB = above = add(rod);
                const Quat along = i ? Quat{} : kAboutY;
                hinge.inA = {i ? Vec3{0.12, 0, 0} : Vec3{0.05 * side, 0.02, 0}, turnAlong({0, 0, side < 0 ? M_PI : 0}) * along};
                hinge.inB = {{}, along};
                hinge.angle = 0.4 + 0.3 * i, hinge.speed = speed * (side + i);
                CHECK(world.addHinge(hinge) == static_cast<int>(plans.size()));
                plans.push_back(hinge);
            }
        }
    }
    int add(const BodyPlan& plan) {
        weighed.push_back({world.add(plan), *plan.mass});
        return weighed.back().body;
    }
    double opening() const {
        double widest = 0;
        for (const HingePlan& plan : plans) {
            const Pose a = world.pose(plan.bodyA) * plan.inA, b = world.pose(plan.bodyB) * plan.inB;
            widest = std::max({widest, length(a.position - b.position), length(cross(mat3Of(a.turn).z, mat3Of(b.turn).z))});
        }
        return widest;
    }
    Sums sums() const { return sumsOf(world, weighed); }
};

void testTumbling() {
    test("loose: what tumbles in the air on hinges keeps its momentum and turning momentum, and falls as a stone does");
    for (double gravity : {0.0, kGravity}) {
        for (double speed : {0.0, 6.0}) {
            Tumbler tumbler({0, 0, -gravity}, {1, -2, 3}, {2, 5, -3}, speed);
            const Sums first = tumbler.sums();
            double openest = 0, farthest = 0, faster = 0, turned = 0, gained = 0;
            for (long i = stepsIn(5); i > 0; --i) {
                tumbler.world.step();
                const double t = tumbler.world.seconds();
                const Sums now = tumbler.sums();
                const Vec3 falls{0, 0, -gravity * t};
                openest = std::max(openest, tumbler.opening());
                farthest = std::max(farthest, length(now.centre - first.centre - first.momentum * (t / first.kg) - falls * (t / 2)));
                faster = std::max(faster, length(now.momentum - first.momentum - falls * first.kg) / length(first.momentum));
                turned = std::max(turned, length(now.turning - first.turning) / length(first.turning));
                const double moving = first.energy - first.kg * gravity * first.centre.z;
                gained = std::max(gained, std::fabs(now.energy - first.energy) / moving);
            }
            CHECK_MSG(openest < 1e-9, "a hinge opened by " + number(openest));
            CHECK_MSG(farthest < 1e-9, "its middle is " + number(farthest) + " m off");
            CHECK_MSG(faster < 1e-10, "its momentum is off by a share of " + number(faster));
            CHECK_MSG(turned < 1e-10, "its turning momentum is off by a share of " + number(turned));
            CHECK_MSG(gained < 0.01, "its energy is off by a share of " + number(gained));
            std::printf("      off by %.1e m, %.1e and %.1e of the momenta, %.1e of the energy\n", farthest, faster, turned, gained);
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
        rod.pieces = {{box({0.001, 0.001, 0.001}), {{0, 5, 5}, {}}, smooth}};  // It swings through the floor.
        rod.mass = massOfBox(0.2, rodSize, {0, 0, -0.1});
        HingePlan pin;
        pin.bodyA = world.add(cart), pin.bodyB = world.add(rod);
        pin.inA.turn = pin.inB.turn = kAboutY;
        const double end = 0.05;
        pin.angle = end;
        const int hinge = world.addHinge(pin);
        const double lever = 0.1, own = rod.mass->inertia.y.y + 0.2 * lever * lever;
        const double period = 2 * M_PI * std::sqrt((own - 0.2 * lever * 0.2 * lever / (cartKg + 0.2)) / (0.2 * kGravity * lever));
        double before = world.angle(hinge), first = -1, last = -1;
        int rises = 0;
        for (long i = stepsIn(10.5 * period); i > 0; --i) {
            world.step();
            const double now = world.angle(hinge);
            if (before < 0 && now >= 0) {
                last = world.seconds() - kStep * now / (now - before);
                if (first < 0) first = last;
                ++rises;
            }
            before = now;
        }
        CHECK(rises >= 9);
        CHECK_NEAR((last - first) / (rises - 1) / period, 1, 0.01);
        CHECK_NEAR(world.pose(pin.bodyA).position.z, 0.02, 0.0001);
        std::printf("      %.1f kg: %.4f s and not %.4f s\n", cartKg, (last - first) / (rises - 1), period);
    }
}

}

void testLooseHinges() {
    testTumbling();
    testLooseFormulas();
}

void testLooseArm() {}
