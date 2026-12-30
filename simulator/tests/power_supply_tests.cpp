#include "power_supply_tests.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "physics/world.h"
#include "unit_testing.h"

namespace {

using namespace physics;

const double kVolts = 5, kSupplyOhms = 0.4;
const double kMotorOhms = 3, kTorquePerVolt = 0.4, kSpeedPerVolt = 0.8;
const PowerSupply kSupply{kVolts, kSupplyOhms};

Motor someMotor() {
    Motor motor;
    motor.volts = kVolts, motor.torquePerVolt = kTorquePerVolt, motor.speedPerVolt = kSpeedPerVolt;
    motor.rotorInertia = 0.02, motor.ohms = kMotorOhms;
    motor.drivePerRadian = 5, motor.drivePerRadianPerSecond = 0.5;
    return motor;
}

HingeFriction viscousFriction(double perSpeed) {
    HingeFriction friction;
    friction.perSpeed = perSpeed;
    return friction;
}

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
    int addShut(const Motor& motor) { return add(motor, supply, 0); }
    int add(const Motor& motor) { return add(motor, supply); }
    void push(int hinge) { world.setGoal(hinge, {1000, 0}); }
    void run(double seconds) {
        for (long i = std::lround(seconds / World::kStepSeconds); i > 0; --i) world.step();
    }
    double volts() const { return world.volts(supply); }
};

void testStalledMotors() {
    test("supply: with motors that stall, the voltage is divided between its resistance and theirs");
    for (int stalled : {0, 1, 2, 5}) {
        for (double most : {1.0, 0.5}) {
            Rods rods;
            Motor motor = someMotor();
            motor.mostDrive = most;
            for (int i = 0; i < 6; ++i) rods.addShut(motor);
            for (int i = 0; i < stalled; ++i) rods.push(rods.hinges[i]);
            rods.run(1);
            const double expected = kVolts / (1 + kSupplyOhms * stalled * most * most / kMotorOhms);
            CHECK_NEAR(rods.volts() / expected, 1, 1e-6);
            for (int i = 0; i < 6; ++i) {
                const double expectedTorque = i < stalled ? most * expected * kTorquePerVolt : 0;
                CHECK_NEAR(rods.world.motorTorque(rods.hinges[i]), expectedTorque, 1e-6);
            }
        }
    }
}

void testDifferentMotors() {
    test("supply: motors of different kinds draw by their own resistance");
    Rods rods;
    Motor weak = someMotor(), strong = someMotor();
    strong.ohms = 1.5, strong.torquePerVolt = 0.8;
    for (const Motor& motor : {weak, strong}) rods.push(rods.addShut(motor));
    rods.run(1);
    const double expected = kVolts / (1 + kSupplyOhms * (1 / weak.ohms + 1 / strong.ohms));
    CHECK_NEAR(rods.volts() / expected, 1, 1e-6);
    CHECK_NEAR(rods.world.motorTorque(rods.hinges[1]) / (strong.torquePerVolt * expected), 1, 1e-6);
}

void testStalled() {
    testStalledMotors();
    testDifferentMotors();
}

void testFrictionCostsVolts() {
    test("supply: a motor that turns freely draws nothing, and one that friction holds back what that costs");
    for (double perSpeed : {0.0, 0.05, 0.5}) {
        Rods rods;
        const Motor motor = someMotor();
        rods.push(rods.add(motor, rods.supply, 1e9, viscousFriction(perSpeed)));
        rods.run(3);
        const double ampsPerSpeed = perSpeed / (kMotorOhms * kTorquePerVolt);
        const double voltsPerSpeed = (kSupplyOhms + kMotorOhms) * ampsPerSpeed + 1 / kSpeedPerVolt;
        const double speed = kVolts / voltsPerSpeed;
        CHECK_NEAR(rods.world.turningSpeed(rods.hinges[0]) / speed, 1, 1e-4);
        CHECK_NEAR(rods.volts(), kVolts - kSupplyOhms * ampsPerSpeed * speed, 1e-4);
    }
}

void testVoltageComesBack() {
    test("supply: while a motor speeds up from rest the voltage comes back as the formula says");
    Rods rods;
    const Motor motor = someMotor();
    const int hinge = rods.add(motor);
    rods.push(hinge);
    double off = 0, lowest = kVolts;
    for (int i = 0; i < 240; ++i) {
        rods.world.step();
        const double speedVolts = rods.world.turningSpeed(hinge) / kSpeedPerVolt;
        const double expected = (kVolts + kSupplyOhms * speedVolts / kMotorOhms) / (1 + kSupplyOhms / kMotorOhms);
        off = std::max(off, std::fabs(rods.volts() - expected));
        lowest = std::min(lowest, rods.volts());
    }
    CHECK_MSG(off < 0.02, "off by " + number(off) + " V");
    CHECK_MSG(lowest < 4.5, number(lowest) + " V");
    CHECK_NEAR(rods.volts(), kVolts, 0.001);
}

void testTurning() {
    testFrictionCostsVolts();
    testVoltageComesBack();
}

void testEachFeedsItsOwn() {
    test("supply: each feeds only its own motors");
    Rods rods;
    const int other = rods.world.addSupply(kSupply);
    rods.push(rods.add(someMotor(), rods.supply, 0));
    rods.add(someMotor(), other);
    rods.run(1);
    CHECK_NEAR(rods.world.volts(rods.supply), kVolts / (1 + kSupplyOhms / kMotorOhms), 1e-6);
    CHECK_NEAR(rods.world.volts(other), kVolts, 0);
}

void testVoltageStaysWithinSupply() {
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
            CHECK_MSG(braking.volts() >= 0 && braking.volts() <= kVolts, number(braking.volts()) + " V");
        }
    }
}

void testSeparateSupplies() {
    testEachFeedsItsOwn();
    testVoltageStaysWithinSupply();
}

std::vector<double> stateOf(const Rods& rods) {
    std::vector<double> all;
    for (int hinge : rods.hinges) {
        all.push_back(rods.world.angle(hinge));
        all.push_back(rods.world.turningSpeed(hinge));
        all.push_back(rods.world.motorTorque(hinge));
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
    Rods without, lossless(PowerSupply{kVolts, 0}), real;
    const std::vector<double> expected = swing(without, -1);
    CHECK(swing(lossless, lossless.supply) == expected);
    CHECK(swing(real, real.supply) != expected);
    CHECK_NEAR(without.volts(), kVolts, 0);

    test("supply: a copied world goes on just alike");
    World saved = real.world;
    Rods again = real;
    again.world = saved;
    real.run(0.5);
    again.run(0.5);
    CHECK(stateOf(real) == stateOf(again));
}

}

void testPowerSupply() {
    testStalled();
    testTurning();
    testSeparateSupplies();
    testSameness();
}
