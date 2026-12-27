// One supply for several motors: the voltage falls by what they draw together.
#include "power_supply_tests.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "physics/world.h"
#include "unit_testing.h"

namespace {

using namespace physics;

const PowerSupply kSupply{5, 0.4};

Motor someMotor() {
    Motor motor;
    motor.volts = 5, motor.torquePerVolt = 0.4, motor.speedPerVolt = 0.8;
    motor.rotorInertia = 0.02, motor.ohms = 3;
    motor.drivePerRadian = 5, motor.drivePerRadianPerSecond = 0.5;
    return motor;
}

HingeFriction frictionOf(double perSpeed) {
    HingeFriction friction;
    friction.perSpeed = perSpeed;
    return friction;
}

// Rods side by side without weight, each with its motor on a post, all on one supply.
struct Rods {
    World world{Settings{{}, false}};
    std::vector<int> hinges;
    int supply;

    explicit Rods(const PowerSupply& plan = kSupply) : supply(world.addSupply(plan)) {}
    int add(const Motor& motor, int fedBy, double highest = 1e9, const HingeFriction& friction = {}) {
        const double x = static_cast<double>(hinges.size());
        HingePlan plan;
        plan.bodyA = world.add(bodyOf(box({0.01, 0.01, 0.01}), {{x, 0, 0}, {}}, {}, Motion::Still));
        plan.bodyB = world.add(bodyOf(box({0.2, 0.02, 0.02}), {{x, 0, 0}, {}}, Material{1000, 0.3, 0, 0}));
        plan.highest = highest, plan.lowest = -1e9;
        plan.motor = motor, plan.supply = fedBy, plan.friction = friction;
        hinges.push_back(world.addHinge(plan));
        return hinges.back();
    }
    int addShut(const Motor& motor) { return add(motor, supply, 0); }  // It is at its end stop.
    int add(const Motor& motor) { return add(motor, supply); }
    void push(int hinge) { world.setGoal(hinge, {1000, 0}); }  // With all it has.
    void run(double seconds) {
        for (long i = std::lround(seconds / World::kStepSeconds); i > 0; --i) world.step();
    }
    double volts() const { return world.volts(supply); }
};

void testStalled() {
    test("supply: with motors that stall, the voltage is divided between its resistance and theirs");
    for (int stalled : {0, 1, 2, 5}) {
        for (double most : {1.0, 0.5}) {
            Rods rods;
            Motor motor = someMotor();
            motor.mostDrive = most;
            for (int i = 0; i < 6; ++i) rods.addShut(motor);
            for (int i = 0; i < stalled; ++i) rods.push(rods.hinges[i]);
            rods.run(1);
            // Each takes most (most V) / 3 ohms.
            const double expected = 5 / (1 + 0.4 * stalled * most * most / 3);
            CHECK_NEAR(rods.volts() / expected, 1, 1e-6);
            for (int i = 0; i < 6; ++i) {
                CHECK_NEAR(rods.world.motorTorque(rods.hinges[i]), i < stalled ? most * expected * 0.4 : 0, 1e-6);
            }
        }
    }

    test("supply: motors of different kinds draw by their own resistance");
    Rods rods;
    Motor weak = someMotor(), strong = someMotor();
    strong.ohms = 1.5, strong.torquePerVolt = 0.8;
    for (const Motor& motor : {weak, strong}) rods.push(rods.addShut(motor));
    rods.run(1);
    const double expected = 5 / (1 + 0.4 * (1 / 3.0 + 1 / 1.5));
    CHECK_NEAR(rods.volts() / expected, 1, 1e-6);
    CHECK_NEAR(rods.world.motorTorque(rods.hinges[1]) / (0.8 * expected), 1, 1e-6);
}

void testTurning() {
    test("supply: a motor that turns freely draws nothing, and one that friction holds back what that costs");
    for (double perSpeed : {0.0, 0.05, 0.5}) {
        Rods rods;
        const Motor motor = someMotor();
        rods.push(rods.add(motor, rods.supply, 1e9, frictionOf(perSpeed)));
        rods.run(3);
        // At full drive: volts = 5 - 0.4 amps, and amps = (volts - speed / 0.8) / 3 = perSpeed * speed / (3 * 0.4).
        const double ampsPerSpeed = perSpeed / 1.2, speed = 5 / (0.4 * ampsPerSpeed + 3 * ampsPerSpeed + 1 / 0.8);
        CHECK_NEAR(rods.world.turningSpeed(rods.hinges[0]) / speed, 1, 1e-4);
        CHECK_NEAR(rods.volts(), 5 - 0.4 * ampsPerSpeed * speed, 1e-4);
    }

    test("supply: while a motor speeds up from rest the voltage comes back as the formula says");
    Rods rods;
    const Motor motor = someMotor();
    const int hinge = rods.add(motor);
    rods.push(hinge);
    double off = 0, lowest = 5;
    for (int i = 0; i < 240; ++i) {
        rods.world.step();
        const double own = rods.world.turningSpeed(hinge) / 0.8;
        off = std::max(off, std::fabs(rods.volts() - (5 + 0.4 * own / 3) / (1 + 0.4 / 3)));
        lowest = std::min(lowest, rods.volts());
    }
    // The voltage of a part is worked out from how the part before ended.
    CHECK_MSG(off < 0.02, "off by " + number(off) + " V");
    CHECK_MSG(lowest < 4.5, number(lowest) + " V");  // It turns a little already when the first step ends.
    CHECK_NEAR(rods.volts(), 5, 0.001);
}

void testApart() {
    test("supply: each feeds only its own motors");
    Rods rods;
    const int other = rods.world.addSupply({5, 0.4});
    rods.push(rods.add(someMotor(), rods.supply, 0));
    rods.add(someMotor(), other);
    rods.run(1);
    CHECK_NEAR(rods.world.volts(rods.supply), 5 / (1 + 0.4 / 3), 1e-6);
    CHECK_NEAR(rods.world.volts(other), 5, 0);

    test("supply: a motor that is turned against its will never lifts the voltage, and none falls below zero");
    Rods braking;
    const int hinge = braking.add(someMotor());
    for (double speed : {-30.0, 30.0}) {
        braking.world.setOnPath(hinge, true);
        braking.world.setGoal(hinge, {braking.world.angle(hinge), speed});
        braking.run(0.1);
        braking.world.setOnPath(hinge, false);
        braking.push(hinge);
        for (int i = 0; i < 100; ++i) {
            braking.world.step();
            CHECK_MSG(braking.volts() >= 0 && braking.volts() <= 5, number(braking.volts()) + " V");
        }
    }
}

// All that a world tells of its hinges.
std::vector<double> stateOf(const Rods& rods) {
    std::vector<double> all;
    for (int hinge : rods.hinges) {
        for (double value : {rods.world.angle(hinge), rods.world.turningSpeed(hinge), rods.world.motorTorque(hinge)}) all.push_back(value);
    }
    return all;
}

void testSameness() {
    test("supply: a motor without a shared one, and one on a supply that loses nothing, move alike to the last bit");
    const auto swing = [](Rods& rods, int supply) {
        for (int i = 0; i < 3; ++i) rods.add(someMotor(), supply, 0.7);
        std::vector<double> all;
        for (int i = 0; i < 480; ++i) {
            for (int k = 0; k < 3; ++k) rods.world.setGoal(rods.hinges[k], {0.8 * std::sin(0.02 * i * (k + 1)), 0});
            rods.world.step();
            for (double value : stateOf(rods)) all.push_back(value);
        }
        return all;
    };
    Rods without, lossless(PowerSupply{5, 0}), real;
    const std::vector<double> expected = swing(without, -1);
    CHECK(swing(lossless, lossless.supply) == expected);
    CHECK(swing(real, real.supply) != expected);
    CHECK_NEAR(without.volts(), 5, 0);

    test("supply: a copied world goes on just alike");
    World saved = real.world;
    Rods again = real;
    again.world = saved;
    real.run(0.5), again.run(0.5);
    CHECK(stateOf(real) == stateOf(again));
}

}

void testPowerSupply() {
    testStalled();
    testTurning();
    testApart();
    testSameness();
}
