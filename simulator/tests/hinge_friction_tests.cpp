
#include "hinge_friction_tests.h"

#include <cstring>

#include "physics/world.h"
#include "unit_testing.h"

namespace {

using namespace physics;
using physics::Material;

const double kGravity = 9.81;
const double kStep = World::kStepSeconds;
const Vec3 kOutOfTheWay{0, 5, 0};
const Quat kHingeAboutY = turnAlong({-M_PI / 2, 0, 0});

long stepsIn(double seconds) { return std::lround(seconds / kStep); }

Mass massOfBox(double kg, Vec3 size, Vec3 centre) {
    const double x = size.x * size.x, y = size.y * size.y, z = size.z * size.z;
    return {kg, centre, {{kg * (y + z) / 12, 0, 0}, {0, kg * (x + z) / 12, 0}, {0, 0, kg * (x + y) / 12}}};
}

struct EnergyWatch {
    double atFirst;
    double least = atFirst;
    double mostGained = 0;

    void take(double now) {
        mostGained = std::max(mostGained, FINITE(now - least));
        least = std::min(least, now);
    }
};

struct Planks {
    static constexpr double kLength = 0.2;
    World world;
    Vec3 size{kLength, 0.06, 0.01};
    std::vector<int> planks, hinges;
    std::vector<Mass> masses;
    Material material;
    int post = 0;

    explicit Planks(bool hasWeight = true, bool letsThingsSleep = false)
        : world(Settings{{0, 0, hasWeight ? -kGravity : 0}, letsThingsSleep}) {
        BodyPlan plan = bodyOf(box({0.01, 0.01, 0.01}), {{0, 0, 1}, {}}, {}, Motion::Still);
        plan.pieces[0].pose.position = kOutOfTheWay;
        post = world.add(plan);
    }
    BodyPlan plankOf(double kg) const {
        const Vec3 centre{size.x / 2, 0, 0};
        BodyPlan plank;
        plank.pieces = {{box({size.x * 0.95, size.y, size.z}), {centre, {}}, material}};
        plank.mass = massOfBox(kg, size, centre);
        return plank;
    }
    void addToEnergy(const BodyPlan& plan) {
        planks.push_back(world.add(plan));
        masses.push_back(*plan.mass);
    }
    int hang(double kg, const HingeFriction& friction, double angle = 0, double speed = 0) {
        const BodyPlan plank = plankOf(kg);
        HingePlan plan;
        plan.bodyA = planks.empty() ? post : planks.back();
        plan.bodyB = world.add(plank);
        plan.hingeInA = {{planks.empty() ? 0 : size.x, 0, 0}, kHingeAboutY}, plan.hingeInB = {{}, kHingeAboutY};
        plan.angle = angle, plan.speed = speed, plan.friction = friction;
        planks.push_back(plan.bodyB), masses.push_back(*plank.mass);
        hinges.push_back(world.addHinge(plan));
        return hinges.back();
    }
    void addFalling(double kg, const Pose& at, Vec3 velocity) {
        BodyPlan plank = plankOf(kg);
        plank.pose = at, plank.velocity = velocity;
        addToEnergy(plank);
    }
    double inertiaOfFirst() const {
        return masses[0].inertia.y.y + masses[0].kg * dot(masses[0].centre, masses[0].centre);
    }
    double weightTorqueWhenLevel(size_t hinge) const {
        double sum = 0;
        for (size_t i = hinge; i < masses.size(); ++i) sum += masses[i].kg * kGravity * kLength * (i - hinge + 0.5);
        return sum;
    }
    double angle(size_t i = 0) const {
        const Vec3 along = mat3Of(world.pose(planks[i]).turn).x;
        return std::atan2(-along.z, along.x);
    }
    double energy() const {
        double sum = 0;
        for (size_t i = 0; i < planks.size(); ++i) {
            const Pose pose = world.pose(planks[i]);
            const Mat3 turn = mat3Of(pose.turn);
            const Vec3 velocity = world.velocity(planks[i]), spin = intoAxesOf(turn, world.spin(planks[i]));
            const double height = (pose.position + turn * masses[i].centre).z;
            sum += masses[i].kg * (-world.settings().gravity.z * height + dot(velocity, velocity) / 2) +
                   dot(spin, masses[i].inertia * spin) / 2;
        }
        return sum;
    }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
};

double weightTorqueOf(double kg) { return kg * kGravity * Planks::kLength / 2; }

EnergyWatch energyDuring(Planks& scene, double seconds) {
    EnergyWatch energy{scene.energy()};
    for (long i = stepsIn(seconds); i > 0; --i) {
        scene.world.step();
        energy.take(scene.energy());
    }
    return energy;
}

void testPlankUntilTooHeavy() {
    test("hinge friction: a plank stays until its weight gives more torque than the friction, and then falls by what is over");
    for (double kg : {0.01, 0.2, 3.0}) {
        for (double share : {1.001, 1.5, 0.999, 0.9, 0.5}) {
            Planks scene;
            const double weight = weightTorqueOf(kg), dry = share * weight;
            scene.hang(kg, {dry, 0});
            const std::string where = number(kg) + " kg, friction " + number(share) + " of the weight: ";
            if (share > 1) {
                scene.run(10);
                CHECK_MSG(std::fabs(scene.angle()) < 1e-12, where + "it crept by " + number(scene.angle()));
                CHECK_NEAR(scene.world.frictionTorque(0) / -weight, 1, 1e-4);
                continue;
            }
            const double acceleration = (weight - dry) / scene.inertiaOfFirst();
            const double kAngleOfNearlyFullLever = 0.014;
            const double secondsToTurn = std::sqrt(2 * kAngleOfNearlyFullLever / acceleration);
            const double seconds = std::min(std::floor(secondsToTurn / kStep) * kStep, 1.0);
            scene.run(seconds);
            CHECK_NEAR(scene.angle() / (acceleration * seconds * seconds / 2), 1, share > 0.99 ? 0.02 : 0.002);
            CHECK_NEAR(scene.world.frictionTorque(0) / -dry, 1, 1e-9);
        }
    }
}

void testRowHeldLevel() {
    test("hinge friction: planks in a row are held out level by it alone, and only the hinge that is too weak gives way");
    for (int weak : {-1, 0, 1, 3}) {
        Planks scene;
        const std::vector<double> kilograms{0.3, 0.1, 0.25, 0.05};
        Planks weighed;
        for (double kg : kilograms) weighed.hang(kg, {});
        for (int i = 0; i < 4; ++i) {
            scene.hang(kilograms[i], {weighed.weightTorqueWhenLevel(i) * (i == weak ? 0.9 : 1.1), 0});
        }
        scene.run(0.05);
        std::vector<double> settled;
        for (int i = 0; i < 4; ++i) {
            settled.push_back(scene.world.angle(scene.hinges[i]));
            CHECK_MSG(i == weak ? settled[i] > 1e-4 : std::fabs(settled[i]) < 1e-8,
                      "hinge " + number(i) + " turned by " + number(settled[i]) + " while " + number(weak) +
                          " was weak");
        }
        if (weak >= 0) continue;
        scene.run(20);
        for (int i = 0; i < 4; ++i) CHECK_NEAR(scene.world.angle(scene.hinges[i]), settled[i], 1e-14);
    }
}

void testHoldingStill() {
    testPlankUntilTooHeavy();
    testRowHeldLevel();
}

void testMotorAgainstLoadedGears() {
    test("hinge friction: with a share for the load, a motor lifts, holds and lowers what the formulas say");
    const double kg = 0.5, weight = weightTorqueOf(kg), dry = 0.02, perLoad = 0.2;
    Motor motor;
    motor.volts = 5, motor.torquePerVolt = 1, motor.speedPerVolt = 0.5, motor.rotorInertia = 0.02;
    motor.drivePerRadian = 4, motor.drivePerRadianPerSecond = 0.4;
    HingeFriction friction;
    friction.dry = dry, friction.perLoad = perLoad;
    const double kUp = -1, kDown = 1;
    for (double direction : {kUp, kDown}) {
        Planks scene;
        const double startAngle = -direction * 0.4;
        const int hinge = scene.hang(kg, friction, startAngle);
        scene.world.setMotor(hinge, motor);
        const double speed = 0.2 * direction;
        int evenSteps = 0;
        double mostOff = 0;
        for (long i = 0; i < stepsIn(4); ++i) {
            const double now = scene.world.seconds();
            scene.world.setGoal(hinge, {startAngle + speed * std::min(now, 3.0), now < 3 ? speed : 0});
            scene.world.step();
            const bool turnsEvenly = now >= 1 && now <= 2.9;
            if (!turnsEvenly) continue;
            const double load = weight * std::cos(scene.angle()), motorTorque = scene.world.motorTorque(hinge);
            const double expectedFriction = dry + perLoad * (load + std::fabs(motorTorque));
            mostOff = std::max(mostOff, std::fabs(motorTorque + load - direction * expectedFriction));
            ++evenSteps;
        }
        CHECK_MSG(evenSteps > 400 && mostOff < 0.002 * weight,
                  "off by " + number(mostOff) + " N m of " + number(weight));

        const double kSecondsToSettle = 8;
        scene.run(kSecondsToSettle);
        const double held = scene.angle(), load = weight * std::cos(held);
        CHECK_NEAR(scene.world.motorTorque(hinge) + scene.world.frictionTorque(hinge), -load, 1e-6);
        const double frictionTorque = std::fabs(scene.world.frictionTorque(hinge));
        const double maxFriction = dry + perLoad * (load + std::fabs(scene.world.motorTorque(hinge)));
        CHECK_MSG(frictionTorque <= maxFriction + 1e-9,
                  number(frictionTorque) + " N m and at most " + number(maxFriction));
        scene.run(20);
        CHECK_NEAR(scene.angle(), held, 1e-12);
    }
}

void testLoadedGearsWithoutPower() {
    test("hinge friction: under a load on its gears a motor without power gives way only if the weight is more than both hold");
    const double kg = 0.5, weight = weightTorqueOf(kg), perLoad = 0.2;
    for (double share : {0.9, 1.1}) {
        Planks scene;
        HingeFriction friction;
        friction.dry = share * (1 - perLoad) * weight, friction.perLoad = perLoad;
        const int hinge = scene.hang(kg, friction);
        scene.run(2);
        if (share > 1) CHECK_NEAR(scene.world.angle(hinge), 0, 1e-3);
        if (share < 1) CHECK_MSG(scene.world.angle(hinge) > 0.05, number(scene.world.angle(hinge)));
    }
}

void testLoadedGears() {
    testMotorAgainstLoadedGears();
    testLoadedGearsWithoutPower();
}

struct SlowingDown {
    double speed, inertia, dry, viscous;

    double turnedAfter(double seconds) const {
        if (viscous == 0) return speed * seconds - dry / inertia * seconds * seconds / 2;
        const double driftSpeed = speed + dry / viscous, timeConstant = inertia / viscous;
        return driftSpeed * timeConstant * (1 - std::exp(-seconds / timeConstant)) - dry / viscous * seconds;
    }
    double secondsUntilStill() const {
        const double kNever = 1e300;
        if (dry == 0) return kNever;
        if (viscous == 0) return speed * inertia / dry;
        return inertia / viscous * std::log(1 + speed * viscous / dry);
    }
};

void testSlowingDown() {
    test("hinge friction: what turns without weight slows down as the formula says, stops, and does not turn back");
    for (const HingeFriction& friction :
         {HingeFriction{0.004, 0}, HingeFriction{0, 0.002}, HingeFriction{0.004, 0.002}}) {
        Planks scene(false);
        const double speed = 4;
        scene.hang(0.2, friction, 0, speed);
        const double dry = friction.dry;
        const SlowingDown formula{speed, scene.inertiaOfFirst(), dry, friction.perSpeed};
        const double untilStill = formula.secondsUntilStill();
        double turned = 0, before = 0, off = 0;
        for (long i = 1; i <= stepsIn(6); ++i) {
            scene.world.step();
            turned += std::remainder(scene.angle() - before, 2 * M_PI);
            before = scene.angle();
            off = std::max(off, std::fabs(turned - formula.turnedAfter(std::min(i * kStep, untilStill))));
        }
        CHECK_MSG(off < 0.002, "off by " + number(off) + " radians of " + number(turned));
        if (dry == 0) continue;
        CHECK_MSG(untilStill < 5, number(untilStill));
        const double rested = scene.world.angle(0);
        scene.run(20);
        CHECK_NEAR(scene.world.angle(0), rested, 1e-12);
    }
}

void testPendulumRunsDown() {
    test("hinge friction: a pendulum loses with each swing what the friction takes on its way, and stops where that can hold it");
    const double dry = 0.006, kg = 0.2;
    Planks swinging;
    swinging.hang(kg, {dry, 0});
    const double weight = weightTorqueOf(kg);
    double angleOfLastTurn = 0;
    int turns = 0;
    for (long i = stepsIn(60); i > 0; --i) {
        const double speed = swinging.world.turningSpeed(0), angle = swinging.world.angle(0);
        swinging.world.step();
        const bool isAtTurn = !(speed == 0 || speed * swinging.world.turningSpeed(0) > 0);
        if (!isAtTurn) continue;
        const double workOfWeight = weight * (std::sin(angle) - std::sin(angleOfLastTurn));
        const double workOfFriction = dry * std::fabs(angle - angleOfLastTurn);
        CHECK_MSG(std::fabs(workOfWeight - workOfFriction) < 0.002 * weight,
                  "turn " + number(turns) + ": " + number(workOfWeight) + " and not " + number(workOfFriction));
        angleOfLastTurn = angle;
        ++turns;
    }
    CHECK_MSG(turns > 5, number(turns) + " turns");
    CHECK(swinging.world.turningSpeed(0) == 0);
    CHECK_MSG(std::fabs(weight * std::cos(swinging.world.angle(0))) < dry, number(swinging.world.angle(0)));
}

void testRunningDown() {
    testSlowingDown();
    testPendulumRunsDown();
}

void testEnergy() {
    test("hinge friction: it never drives a hinge, and planks in a row gain no energy, whether they swing freely or are hit");
    for (const HingeFriction& friction :
         {HingeFriction{0.005, 0}, HingeFriction{0.01, 0.0005}, HingeFriction{0.05, 0}, HingeFriction{0, 0.001}}) {
        for (bool isHit : {false, true}) {
            Planks scene(true);
            for (double kg : {0.1, 0.05, 0.12}) scene.hang(kg, friction, scene.planks.empty() ? -0.8 : 0.5);
            if (isHit) {
                Material hard;
                hard.friction = 0.3, hard.restitution = 0.5;
                BodyPlan plan = bodyOf(ball({0.05, 0.05, 0.05}), {{0.25, 0, 1.6}, {}}, hard);
                plan.mass = massOfBox(0.1, {0.05, 0.05, 0.05}, {});
                scene.addToEnergy(plan);
            }
            EnergyWatch energy{scene.energy()};
            double powerOfFriction = 0;
            for (long i = stepsIn(4); i > 0; --i) {
                scene.world.step();
                for (int hinge : scene.hinges) {
                    const double watts = scene.world.frictionTorque(hinge) * scene.world.turningSpeed(hinge);
                    powerOfFriction = std::max(powerOfFriction, FINITE(watts));
                }
                energy.take(scene.energy());
            }
            CHECK_MSG(powerOfFriction < 1e-12, number(powerOfFriction) + " W");
            CHECK_MSG(energy.mostGained < 0.002, number(friction.dry) + (isHit ? " hit" : "") + ": it rose by " +
                                                     number(energy.mostGained) + " J");
        }
    }
}

EnergyWatch energyOfWhirlingPlanks(Random& random, bool isLoose, bool isHit) {
    Planks scene(true);
    const int count = 2 + static_cast<int>(random.between(0, 4));
    const Vec3 velocity{random.between(-2, 2), 0, -random.between(1, 8)};
    if (isLoose) {
        scene.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
        const Quat lean = turnAlong({random.between(-0.3, 0.3), random.between(-1, 1), 0});
        scene.addFalling(0.1, {{0, 0, count * Planks::kLength + 0.1}, lean}, velocity);
    }
    while (static_cast<int>(scene.planks.size()) < count) {
        const double angle = scene.planks.empty() ? random.between(-3, 0) : random.between(-1.2, 1.2);
        scene.hang(random.between(0.05, 0.3), {}, angle, random.between(-10, 10));
    }
    if (isHit) {
        const Vec3 above{random.between(0.2, 0.9) * count * Planks::kLength, 0, 2};
        BodyPlan plan = bodyOf(ball({0.05, 0.05, 0.05}), {above, {}}, {});
        plan.velocity = {0, 0, velocity.z};
        plan.mass = massOfBox(0.1, {0.05, 0.05, 0.05}, {});
        scene.addToEnergy(plan);
    }
    return energyDuring(scene, 2);
}

void testWhirling() {
    test("hinge friction: planks in a row that whirl and hit each other, a ball or the floor gain no energy without any friction either");
    Random random(91);
    const int kTries = 200;
    int gaining = 0;
    double most = 0;
    for (int i = 0; i < kTries; ++i) {
        const bool isLoose = i % 3 == 0, isHit = i % 3 == 1;
        const EnergyWatch energy = energyOfWhirlingPlanks(random, isLoose, isHit);
        gaining += energy.mostGained > 0.001 * energy.atFirst;
        most = std::max(most, energy.mostGained / energy.atFirst);
    }
    CHECK_MSG(gaining == 0, number(gaining) + " of " + number(kTries) + " gained, at most " + number(most) +
                                " of what they had");
}

double energyShareGainedByFallingRow(int seed, bool isOnBars) {
    Random random(7919ULL * seed);
    Planks scene(true);
    scene.material = {1100, 0.9, 0.75, 0.02};
    scene.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
    const bool areSideBySide = random.next() < 0.5;
    const int count = 2 + static_cast<int>(random.between(0, 4));
    const double length = random.between(0.2, 0.6), width = random.between(0.05, 0.12);
    const double thickness = random.between(0.008, 0.04);
    scene.size = areSideBySide ? Vec3{width, length, thickness} : Vec3{length, width, thickness};
    for (int side : {-1, 1}) {
        if (!isOnBars) break;
        const Vec3 bar = areSideBySide ? Vec3{3, 0.05, 0.05} : Vec3{0.05, 3, 0.05};
        const Vec3 at = areSideBySide ? Vec3{0, side * 0.35 * length, 0.025}
                                      : Vec3{side * 0.25 * count * length, 0, 0.025};
        scene.world.add(bodyOf(box(bar), {at, {}}, {}, Motion::Still));
    }
    const double rowLength = count * scene.size.x, kg = scene.material.density * length * width * thickness;
    const double maxAngle = random.between(0, 1.2), maxSpeed = random.next() < 0.5 ? 0 : 10;
    const Quat lean = turnAlong({random.between(-0.3, 0.3), random.between(-0.5, 0.5), 0});
    scene.addFalling(kg, {{-rowLength / 2, 0, rowLength * 0.7 + 0.15}, lean}, {0, 0, -random.between(2, 12)});
    for (int i = 1; i < count; ++i) {
        const double angle = random.between(-maxAngle, maxAngle);
        scene.hang(kg, {}, angle, random.between(-maxSpeed, maxSpeed));
    }
    const EnergyWatch energy = energyDuring(scene, 2);
    return energy.mostGained / energy.atFirst;
}

void testFallingRows() {
    const int kTries = 200;
    for (bool isOnBars : {true, false}) {
        test(std::string("hinge friction: loose planks in a row that fall hard on ") +
             (isOnBars ? "two bars" : "the floor") + " gain no energy");
        int gaining = 0;
        double most = 0;
        for (int seed = 1; seed <= kTries; ++seed) {
            const double gained = energyShareGainedByFallingRow(seed, isOnBars);
            gaining += gained > 0.001;
            most = std::max(most, gained);
        }
        CHECK_MSG(gaining == 0, number(gaining) + " of " + number(kTries) + " gained, at most " + number(most) +
                                    " of what they had");
    }
    const std::pair<const char*, std::vector<int>> onceGaining[] = {
        {"bursts when it is set back at the end of a step", {2064, 2998, 10919, 19771}},
        {"gains energy bit by bit while it lies folded on itself and spins", {5042, 6493, 13123, 17858}}};
    for (const auto& [fault, seeds] : onceGaining) {
        test(std::string("hinge friction: no row ") + fault);
        for (int seed : seeds) {
            const double gained = energyShareGainedByFallingRow(seed, true);
            CHECK_MSG(gained < 0.001, "row " + number(seed) + " gained " + number(gained) + " of what it had");
        }
    }
}

void testLidCarriesBox() {
    test("hinge friction: a lid carries a box as long as its friction can, does not creep under it, and both fall asleep");
    for (double boxKg : {0.02, 0.2, 1.0}) {
        for (bool isTooHeavy : {false, true}) {
            for (bool letsThingsSleep : {false, true}) {
                Planks scene(true, letsThingsSleep);
                const double lever = 0.12, lidKg = 0.1, side = 0.03;
                const double needed = kGravity * (lidKg * Planks::kLength / 2 + boxKg * lever);
                scene.hang(lidKg, {needed * (isTooHeavy ? 0.9 : 1.1), 0});
                BodyPlan plan = bodyOf(box({side, side, side}), {{lever, 0, 1.005 + side / 2}, {}}, {1000, 0.6, 0, 0});
                plan.mass = massOfBox(boxKg, {side, side, side}, {});
                const int load = scene.world.add(plan);
                scene.run(0.5);
                const double settled = scene.world.angle(0);
                scene.run(isTooHeavy ? 0.5 : 5);
                const std::string where = number(boxKg) + " kg: ";
                if (isTooHeavy) {
                    CHECK_MSG(scene.world.angle(0) > 0.1, where + number(scene.world.angle(0)));
                    continue;
                }
                CHECK_MSG(std::fabs(settled) < 0.002, where + "it gave way by " + number(settled));
                CHECK_MSG(std::fabs(scene.world.angle(0) - settled) < 1e-8,
                          where + "it crept by " + number(scene.world.angle(0) - settled));
                CHECK_NEAR(scene.world.frictionTorque(0) / -needed, 1, 0.002);
                CHECK(scene.world.isAsleep(load) == letsThingsSleep &&
                      scene.world.isAsleep(scene.planks[0]) == letsThingsSleep);
            }
        }
    }
}

void testPushedDoor() {
    test("hinge friction: what pushes a door open needs the force that the friction asks for");
    const HingeFriction friction{0.05, 0.03};
    World world(Settings{{0, 0, 0}, false});
    const int post = world.add(bodyOf(box({0.01, 0.01, 0.01}), {kOutOfTheWay, {}}, {}, Motion::Still));
    const int door = world.add(bodyOf(box({0.3, 0.01, 0.2}), {}, {600, 0, 0, 0}));
    HingePlan plan;
    plan.bodyA = post, plan.bodyB = door;
    plan.hingeInA = {kOutOfTheWay * -1, {}}, plan.hingeInB = {{-0.16, 0, 0}, {}};
    plan.friction = friction;
    const int hinge = world.addHinge(plan);
    BodyPlan finger = bodyOf(ball({0.02, 0.02, 0.02}), {}, {1000, 0, 0, 0}, Motion::OnPath);
    const double lever = 0.25, speed = 0.05;
    const double kStartsAt = 0.2;
    finger.path = [=](double seconds) {
        return Pose{{lever, -0.0155 + speed * std::max(seconds - kStartsAt, 0.0), 0}, {}};
    };
    world.add(finger);
    for (long i = stepsIn(kStartsAt); i > 0; --i) world.step();
    CHECK(world.angle(hinge) == 0);
    for (long i = stepsIn(1); i > 0; --i) world.step();
    double turning = 0;
    for (const Touch& touch : world.touches()) {
        turning += touch.forceNewtons * std::fabs(cross(touch.point, touch.normal).z);
    }
    CHECK_NEAR(turning / (friction.dry + friction.perSpeed * world.turningSpeed(hinge)), 1, 0.01);
    const double opened = world.angle(hinge);
    CHECK_MSG(opened > 0.1, number(opened));
}

void testDoorStaysOpen() {
    test("hinge friction: a door that was opened stays where it was left");
    Planks upright(false);
    upright.hang(0.2, {0.01, 0}, 0.7, 0);
    upright.run(20);
    CHECK_NEAR(upright.world.angle(0), 0.7, 1e-15);
}

void testUnderThings() {
    testLidCarriesBox();
    testPushedDoor();
    testDoorStaysOpen();
}

void testLooseBodies() {
    test("hinge friction: two that nothing else holds come to turn as one, and keep their momentum");
    World world(Settings{{0, 0, 0}, false});
    const Vec3 size{0.1, 0.03, 0.02};
    std::vector<int> bodies;
    std::vector<Mass> masses{massOfBox(0.3, size, {}), massOfBox(0.1, size, {})};
    for (int i = 0; i < 2; ++i) {
        BodyPlan plan = bodyOf(box(size), {{0.11 * i, 0, 0}, {}});
        plan.mass = masses[i];
        bodies.push_back(world.add(plan));
    }
    HingePlan plan;
    plan.bodyA = bodies[0], plan.bodyB = bodies[1];
    plan.hingeInA = {{0.055, 0, 0}, {}}, plan.hingeInB = {{-0.055, 0, 0}, {}};
    plan.speed = 6, plan.friction = {0.001, 0.0001};
    const int hinge = world.addHinge(plan);
    const auto momentum = [&] {
        Vec3 linear, angular;
        for (int i = 0; i < 2; ++i) {
            const Pose pose = world.pose(bodies[i]);
            const Mat3 turn = mat3Of(pose.turn);
            const Vec3 linearOfBody = world.velocity(bodies[i]) * masses[i].kg;
            const Vec3 spinInBody = intoAxesOf(turn, world.spin(bodies[i]));
            linear = linear + linearOfBody;
            angular = angular + cross(pose.position, linearOfBody) + turn * (masses[i].inertia * spinInBody);
        }
        return std::pair(linear, angular);
    };
    const auto [linear, angular] = momentum();
    for (long i = stepsIn(5); i > 0; --i) world.step();
    CHECK_NEAR(world.turningSpeed(hinge), 0, 1e-11);
    CHECK_VEC(momentum().first, linear, 1e-10);
    CHECK_VEC(momentum().second, angular, 1e-10);
    CHECK_MSG(length(world.spin(bodies[0])) > 0.05, "together they still turn");
}

void testSameness() {
    test("hinge friction: the same start gives the same motion to the last bit, also from a saved state");
    const auto lively = [] {
        Planks scene;
        scene.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
        for (double kg : {0.1, 0.05, 0.12}) scene.hang(kg, {0.03, 0.001});
        for (int i = 0; i < 4; ++i) {
            scene.world.add(bodyOf(box({0.04, 0.05, 0.03}), {{0.1 + 0.1 * i, 0, 1.1 + 0.05 * i}, {}}));
        }
        return scene;
    };
    const auto areBitIdentical = [](const World& a, const World& b) {
        for (int body = 0; body < a.bodyCount(); ++body) {
            const Pose poseA = a.pose(body), poseB = b.pose(body);
            if (std::memcmp(&poseA, &poseB, sizeof poseA) != 0) return false;
        }
        return true;
    };
    Planks one = lively(), two = lively();
    one.run(0.4), two.run(0.4);
    World again = one.world;
    one.run(1.5), two.run(1.5);
    CHECK(areBitIdentical(one.world, two.world));
    CHECK(!areBitIdentical(one.world, again));
    for (long i = stepsIn(1.5); i > 0; --i) again.step();
    CHECK(areBitIdentical(one.world, again));
}

}

void testHingeFriction() {
    testHoldingStill();
    testLoadedGears();
    testRunningDown();
    testEnergy();
    testWhirling();
    testFallingRows();
    testUnderThings();
    testLooseBodies();
    testSameness();
}
