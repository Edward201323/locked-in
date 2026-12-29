// Friction in hinges, against formulas. What is measured comes from the poses alone, but for the torque that the world says.

#include "hinge_friction_tests.h"

#include <cstring>

#include "physics/world.h"
#include "unit_testing.h"

namespace {

using namespace physics;
using physics::Material;

const double kGravity = 9.81;
const double kStep = World::kStepSeconds;
const Quat kAboutY = turnAlong({-M_PI / 2, 0, 0});  // Of a hinge that turns about y.

long stepsIn(double seconds) { return std::lround(seconds / kStep); }

Mass massOfBox(double kg, Vec3 size, Vec3 centre) {
    const double x = size.x * size.x, y = size.y * size.y, z = size.z * size.z;
    return {kg, centre, {{kg * (y + z) / 12, 0, 0}, {0, kg * (x + z) / 12, 0}, {0, 0, kg * (x + y) / 12}}};
}

// Planks in a row, each on a hinge at the end of the one before, the first on a post. At an angle of 0 all lie level along x,
// and the weight turns the hinges the positive way.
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
        plan.pieces[0].pose.position = {0, 5, 0};  // Out of the way.
        post = world.add(plan);
    }
    int hang(double kg, const HingeFriction& friction, double angle = 0, double speed = 0) {
        const Vec3 centre{size.x / 2, 0, 0};
        BodyPlan plank;
        plank.pieces = {{box({size.x * 0.95, size.y, size.z}), {centre, {}}, material}};
        plank.mass = massOfBox(kg, size, centre);
        HingePlan plan;
        plan.bodyA = planks.empty() ? post : planks.back();
        plan.bodyB = world.add(plank);
        plan.inA = {{planks.empty() ? 0 : size.x, 0, 0}, kAboutY}, plan.inB = {{}, kAboutY};
        plan.angle = angle, plan.speed = speed, plan.friction = friction;
        planks.push_back(plan.bodyB), masses.push_back(*plank.mass);
        hinges.push_back(world.addHinge(plan));
        return hinges.back();
    }
    void letFall(double kg, const Pose& at, Vec3 velocity) {
        const Vec3 centre{size.x / 2, 0, 0};
        BodyPlan plank;
        plank.pieces = {{box({size.x * 0.95, size.y, size.z}), {centre, {}}, material}};
        plank.mass = massOfBox(kg, size, centre), plank.pose = at, plank.velocity = velocity;
        planks.push_back(world.add(plank)), masses.push_back(*plank.mass);
    }
    double inertia() const {  // Of the first plank alone, about its hinge.
        return masses[0].inertia.y.y + masses[0].kg * dot(masses[0].centre, masses[0].centre);
    }
    // How much of the weight each hinge has to hold while all lie level.
    double weightTorque(size_t hinge) const {
        double sum = 0;
        for (size_t i = hinge; i < masses.size(); ++i) sum += masses[i].kg * kGravity * kLength * (i - hinge + 0.5);
        return sum;
    }
    double angle(size_t i = 0) const {  // Against the post, from how the plank lies.
        const Vec3 along = mat3Of(world.pose(planks[i]).turn).x;
        return std::atan2(-along.z, along.x);
    }
    double energy() const {
        double sum = 0;
        for (size_t i = 0; i < planks.size(); ++i) {
            const Pose pose = world.pose(planks[i]);
            const Mat3 turn = mat3Of(pose.turn);
            const Vec3 speed = world.velocity(planks[i]), spin = intoAxesOf(turn, world.spin(planks[i]));
            sum += masses[i].kg * (-world.settings().gravity.z * (pose.position + turn * masses[i].centre).z + dot(speed, speed) / 2) +
                   dot(spin, masses[i].inertia * spin) / 2;
        }
        return sum;
    }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
};

void testHoldingStill() {
    test("hinge friction: a plank stays until its weight gives more torque than the friction, and then falls by what is over");
    for (double kg : {0.01, 0.2, 3.0}) {
        for (double share : {1.001, 1.5, 0.999, 0.9, 0.5}) {
            Planks scene;
            const double weight = kg * kGravity * Planks::kLength / 2, dry = share * weight;
            scene.hang(kg, {dry, 0});
            const std::string where = number(kg) + " kg, friction " + number(share) + " of the weight: ";
            if (share > 1) {
                scene.run(10);
                CHECK_MSG(std::fabs(scene.angle()) < 1e-12, where + "it crept by " + number(scene.angle()));
                CHECK_NEAR(scene.world.frictionTorque(0) / -weight, 1, 1e-4);
                continue;
            }
            // Until it has turned so far that the weight's lever is shorter by a ten thousandth.
            const double faster = (weight - dry) / scene.inertia();
            const double seconds = std::min(std::floor(std::sqrt(2 * 0.014 / faster) / kStep) * kStep, 1.0);
            scene.run(seconds);
            CHECK_NEAR(scene.angle() / (faster * seconds * seconds / 2), 1, share > 0.99 ? 0.02 : 0.002);
            CHECK_NEAR(scene.world.frictionTorque(0) / -dry, 1, 1e-9);
        }
    }

    test("hinge friction: planks in a row are held out level by it alone, and only the hinge that is too weak gives way");
    for (int weak : {-1, 0, 1, 3}) {
        Planks scene;
        const std::vector<double> kilograms{0.3, 0.1, 0.25, 0.05};
        Planks weighed;
        for (double kg : kilograms) weighed.hang(kg, {});
        for (int i = 0; i < 4; ++i) scene.hang(kilograms[i], {weighed.weightTorque(i) * (i == weak ? 0.9 : 1.1), 0});
        scene.run(0.05);
        std::vector<double> settled;
        for (int i = 0; i < 4; ++i) {
            settled.push_back(scene.world.angle(scene.hinges[i]));
            CHECK_MSG(i == weak ? settled[i] > 1e-4 : std::fabs(settled[i]) < 1e-8,
                      "hinge " + number(i) + " turned by " + number(settled[i]) + " while " + number(weak) + " was weak");
        }
        if (weak >= 0) continue;
        scene.run(20);
        for (int i = 0; i < 4; ++i) CHECK_NEAR(scene.world.angle(scene.hinges[i]), settled[i], 1e-14);
    }
}

void testLoadedGears() {
    test("hinge friction: with a share for the load, a motor lifts, holds and lowers what the formulas say");
    const double kg = 0.5, weight = kg * kGravity * Planks::kLength / 2, dry = 0.02, perLoad = 0.2;
    Motor motor;
    motor.volts = 5, motor.torquePerVolt = 1, motor.speedPerVolt = 0.5, motor.rotorInertia = 0.02;
    motor.drivePerRadian = 4, motor.drivePerRadianPerSecond = 0.4;
    HingeFriction friction;
    friction.dry = dry, friction.perLoad = perLoad;
    for (double way : {-1.0, 1.0}) {  // Up, then down.
        Planks scene;
        const int hinge = scene.hang(kg, friction, -way * 0.4);
        scene.world.setMotor(hinge, motor);
        const double speed = 0.2 * way;
        double steps = 0, torque = 0;
        for (long i = 0; i < stepsIn(4); ++i) {
            const double at = scene.world.seconds();
            scene.world.setGoal(hinge, {-way * 0.4 + speed * std::min(at, 3.0), at < 3 ? speed : 0});
            scene.world.step();
            if (at < 1 || at > 2.9) continue;
            // It turns evenly, so the motor gives what the weight and the friction ask for.
            const double load = weight * std::cos(scene.angle());
            const double motors = scene.world.motorTorque(hinge), rubs = dry + perLoad * (load + std::fabs(motors));
            torque = std::max(torque, std::fabs(motors + load - way * rubs)), ++steps;
        }
        CHECK_MSG(steps > 400 && torque < 0.002 * weight, "off by " + number(torque) + " N m of " + number(weight));

        scene.run(8);  // It nears its place like something in oil, 0.2 s for each factor of e.
        const double held = scene.angle(), load = weight * std::cos(held);
        CHECK_NEAR(scene.world.motorTorque(hinge) + scene.world.frictionTorque(hinge), -load, 1e-6);
        const double rubs = std::fabs(scene.world.frictionTorque(hinge)), most = dry + perLoad * (load + std::fabs(scene.world.motorTorque(hinge)));
        CHECK_MSG(rubs <= most + 1e-9, number(rubs) + " N m and at most " + number(most));
        scene.run(20);
        CHECK_NEAR(scene.angle(), held, 1e-12);
    }

    test("hinge friction: under a load on its gears a motor without power gives way only if the weight is more than both hold");
    for (double share : {0.9, 1.1}) {
        Planks scene;
        HingeFriction own;
        own.dry = share * (1 - perLoad) * weight, own.perLoad = perLoad;
        const int hinge = scene.hang(kg, own);
        scene.run(2);
        if (share > 1) CHECK_NEAR(scene.world.angle(hinge), 0, 1e-3);
        if (share < 1) CHECK_MSG(scene.world.angle(hinge) > 0.05, number(scene.world.angle(hinge)));
    }
}

void testRunningDown() {
    test("hinge friction: what turns without weight slows down as the formula says, stops, and does not turn back");
    for (const HingeFriction& friction : {HingeFriction{0.004, 0}, HingeFriction{0, 0.002}, HingeFriction{0.004, 0.002}}) {
        Planks scene(false);
        const double speed = 4;
        scene.hang(0.2, friction, 0, speed);
        const double inertia = scene.inertia(), dry = friction.dry, wet = friction.perSpeed;
        const auto turnedAfter = [&](double t) {
            if (wet == 0) return speed * t - dry / inertia * t * t / 2;
            const double most = speed + dry / wet, lag = inertia / wet;
            return most * lag * (1 - std::exp(-t / lag)) - dry / wet * t;
        };
        const double untilStill = dry == 0 ? 1e300 : wet == 0 ? speed * inertia / dry : inertia / wet * std::log(1 + speed * wet / dry);
        double turned = 0, before = 0, off = 0;
        for (long i = 1; i <= stepsIn(6); ++i) {
            scene.world.step();
            turned += std::remainder(scene.angle() - before, 2 * M_PI), before = scene.angle();
            off = std::max(off, std::fabs(turned - turnedAfter(std::min(i * kStep, untilStill))));
        }
        CHECK_MSG(off < 0.002, "off by " + number(off) + " radians of " + number(turned));
        if (dry == 0) continue;
        CHECK_MSG(untilStill < 5, number(untilStill));
        const double rested = scene.world.angle(0);
        scene.run(20);
        CHECK_NEAR(scene.world.angle(0), rested, 1e-12);
    }

    test("hinge friction: a pendulum loses with each swing what the friction takes on its way, and stops where that can hold it");
    const double dry = 0.006, kg = 0.2;
    Planks swinging;
    swinging.hang(kg, {dry, 0});
    const double weight = kg * kGravity * Planks::kLength / 2;
    double before = 0;
    int turns = 0;
    for (long i = stepsIn(60); i > 0; --i) {
        const double speed = swinging.world.turningSpeed(0), angle = swinging.world.angle(0);
        swinging.world.step();
        if (speed == 0 || speed * swinging.world.turningSpeed(0) > 0) continue;
        // At a turning point all that the weight has given since the last one went into the friction.
        const double given = weight * (std::sin(angle) - std::sin(before)), taken = dry * std::fabs(angle - before);
        CHECK_MSG(std::fabs(given - taken) < 0.002 * weight, "turn " + number(turns) + ": " + number(given) + " and not " + number(taken));
        before = angle, ++turns;
    }
    CHECK_MSG(turns > 5, number(turns) + " turns");
    CHECK(swinging.world.turningSpeed(0) == 0);
    CHECK_MSG(std::fabs(weight * std::cos(swinging.world.angle(0))) < dry, number(swinging.world.angle(0)));
}

void testEnergy() {
    test("hinge friction: it never drives a hinge, and planks in a row gain no energy, whether they swing freely or are hit");
    for (const HingeFriction& friction : {HingeFriction{0.005, 0}, HingeFriction{0.01, 0.0005}, HingeFriction{0.05, 0}, HingeFriction{0, 0.001}}) {
        for (bool isHit : {false, true}) {
            Planks scene(true);
            for (double kg : {0.1, 0.05, 0.12}) scene.hang(kg, friction, scene.planks.empty() ? -0.8 : 0.5);
            if (isHit) {
                Material hard;
                hard.friction = 0.3, hard.restitution = 0.5;
                BodyPlan plan = bodyOf(ball({0.05, 0.05, 0.05}), {{0.25, 0, 1.6}, {}}, hard);
                scene.masses.push_back(massOfBox(0.1, {0.05, 0.05, 0.05}, {}));
                plan.mass = scene.masses.back();
                scene.planks.push_back(scene.world.add(plan));
            }
            double least = scene.energy(), highest = 0, driven = 0;
            for (long i = stepsIn(4); i > 0; --i) {
                scene.world.step();
                for (int hinge : scene.hinges) driven = std::max(driven, FINITE(scene.world.frictionTorque(hinge) * scene.world.turningSpeed(hinge)));
                const double now = scene.energy();
                highest = std::max(highest, FINITE(now - least)), least = std::min(least, now);
            }
            CHECK_MSG(driven < 1e-12, number(driven) + " W");
            CHECK_MSG(highest < 0.002, number(friction.dry) + (isHit ? " hit" : "") + ": it rose by " + number(highest) + " J");
        }
    }
}

void testWhirling() {
    test("hinge friction: planks in a row that whirl and hit each other, a ball or the floor gain no energy without any friction either");
    Random random(91);
    const int kTries = 200;
    int gaining = 0;
    double most = 0;
    for (int i = 0; i < kTries; ++i) {
        Planks scene(true);
        const bool isLoose = i % 3 == 0, isHit = i % 3 == 1;
        const int count = 2 + static_cast<int>(random.between(0, 4));
        const Vec3 way{random.between(-2, 2), 0, -random.between(1, 8)};
        if (isLoose) {
            scene.world.add(bodyOf(physics::floorBelow(), {}, {}, Motion::Still));
            scene.letFall(0.1, {{0, 0, count * Planks::kLength + 0.1}, turnAlong({random.between(-0.3, 0.3), random.between(-1, 1), 0})}, way);
        }
        while (static_cast<int>(scene.planks.size()) < count) {
            const double angle = scene.planks.empty() ? random.between(-3, 0) : random.between(-1.2, 1.2);
            scene.hang(random.between(0.05, 0.3), {}, angle, random.between(-10, 10));
        }
        if (isHit) {
            BodyPlan plan = bodyOf(ball({0.05, 0.05, 0.05}), {{random.between(0.2, 0.9) * count * Planks::kLength, 0, 2}, {}}, {});
            plan.velocity = {0, 0, way.z}, plan.mass = massOfBox(0.1, {0.05, 0.05, 0.05}, {});
            scene.planks.push_back(scene.world.add(plan)), scene.masses.push_back(*plan.mass);
        }
        const double atFirst = scene.energy();
        double least = atFirst, gained = 0;
        for (long k = stepsIn(2); k > 0; --k) {
            scene.world.step();
            const double now = scene.energy();
            gained = std::max(gained, FINITE(now - least)), least = std::min(least, now);
        }
        gaining += gained > 0.001 * atFirst;
        most = std::max(most, gained / atFirst);
    }
    CHECK_MSG(gaining == 0, number(gaining) + " of " + number(kTries) + " gained, at most " + number(most) + " of what they had");
}

double gainOfFallingRow(int start, bool isOnBars) {
    Random random(7919ULL * start);
    Planks scene(true);
    scene.material = {1100, 0.9, 0.75, 0.02};
    scene.world.add(bodyOf(physics::floorBelow(), {}, {}, Motion::Still));
    const bool isBeside = random.next() < 0.5;
    const int count = 2 + static_cast<int>(random.between(0, 4));
    const double length = random.between(0.2, 0.6), width = random.between(0.05, 0.12), thick = random.between(0.008, 0.04);
    scene.size = isBeside ? Vec3{width, length, thick} : Vec3{length, width, thick};
    for (int side : {-1, 1}) {
        if (!isOnBars) break;
        const Vec3 at = isBeside ? Vec3{0, side * 0.35 * length, 0.025} : Vec3{side * 0.25 * count * length, 0, 0.025};
        scene.world.add(bodyOf(box(isBeside ? Vec3{3, 0.05, 0.05} : Vec3{0.05, 3, 0.05}), {at, {}}, {}, Motion::Still));
    }
    const double along = count * scene.size.x, kg = scene.material.density * length * width * thick;
    const double bent = random.between(0, 1.2), wild = random.next() < 0.5 ? 0 : 10;
    const Quat lean = turnAlong({random.between(-0.3, 0.3), random.between(-0.5, 0.5), 0});
    scene.letFall(kg, {{-along / 2, 0, along * 0.7 + 0.15}, lean}, {0, 0, -random.between(2, 12)});
    for (int i = 1; i < count; ++i) scene.hang(kg, {}, random.between(-bent, bent), random.between(-wild, wild));
    const double atFirst = scene.energy();
    double least = atFirst, gained = 0;
    for (long k = stepsIn(2); k > 0; --k) {
        scene.world.step();
        const double now = scene.energy();
        gained = std::max(gained, FINITE(now - least)), least = std::min(least, now);
    }
    return gained / atFirst;
}

void testFallingRows() {
    const int kTries = 200;
    for (bool isOnBars : {true, false}) {
        test(std::string("hinge friction: loose planks in a row that fall hard on ") + (isOnBars ? "two bars" : "the floor") + " gain no energy");
        int gaining = 0;
        double most = 0;
        for (int start = 1; start <= kTries; ++start) {
            const double gained = gainOfFallingRow(start, isOnBars);
            gaining += gained > 0.001, most = std::max(most, gained);
        }
        CHECK_MSG(gaining == 0, number(gaining) + " of " + number(kTries) + " gained, at most " + number(most) + " of what they had");
    }
    for (bool isSetBack : {true, false}) {
        test(std::string("hinge friction: no row ") + (isSetBack ? "bursts when it is set back at the end of a step" : "gains energy bit by bit while it lies folded on itself and spins"));
        for (int start : isSetBack ? std::vector<int>{2064, 2998, 10919, 19771} : std::vector<int>{5042, 6493, 13123, 17858}) {
            const double gained = gainOfFallingRow(start, true);
            CHECK_MSG(gained < 0.001, "row " + number(start) + " gained " + number(gained) + " of what it had");
        }
    }
}

void testUnderThings() {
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
                CHECK_MSG(std::fabs(scene.world.angle(0) - settled) < 1e-8, where + "it crept by " + number(scene.world.angle(0) - settled));
                CHECK_NEAR(scene.world.frictionTorque(0) / -needed, 1, 0.002);
                CHECK(scene.world.isAsleep(load) == letsThingsSleep && scene.world.isAsleep(scene.planks[0]) == letsThingsSleep);
            }
        }
    }

    test("hinge friction: what pushes a door open needs the force that the friction asks for");
    const HingeFriction friction{0.05, 0.03};
    World world(Settings{{0, 0, 0}, false});
    const int post = world.add(bodyOf(box({0.01, 0.01, 0.01}), {{0, 5, 0}, {}}, {}, Motion::Still));
    const int door = world.add(bodyOf(box({0.3, 0.01, 0.2}), {}, {600, 0, 0, 0}));
    HingePlan plan;
    plan.bodyA = post, plan.bodyB = door;
    plan.inA = {{0, -5, 0}, {}}, plan.inB = {{-0.16, 0, 0}, {}};
    plan.friction = friction;
    const int hinge = world.addHinge(plan);
    BodyPlan finger = bodyOf(ball({0.02, 0.02, 0.02}), {}, {1000, 0, 0, 0}, Motion::OnPath);
    const double lever = 0.25, speed = 0.05;
    finger.path = [=](double seconds) { return Pose{{lever, -0.0155 + speed * std::max(seconds - 0.2, 0.0), 0}, {}}; };
    world.add(finger);
    for (long i = stepsIn(0.2); i > 0; --i) world.step();
    CHECK(world.angle(hinge) == 0);
    for (long i = stepsIn(1); i > 0; --i) world.step();
    double turning = 0;
    for (const Touch& touch : world.touches()) turning += touch.forceNewtons * std::fabs(cross(touch.point, touch.normal).z);
    CHECK_NEAR(turning / (friction.dry + friction.perSpeed * world.turningSpeed(hinge)), 1, 0.01);
    const double opened = world.angle(hinge);
    CHECK_MSG(opened > 0.1, number(opened));

    test("hinge friction: a door that was opened stays where it was left");
    Planks upright(false);
    upright.hang(0.2, {0.01, 0}, 0.7, 0);
    upright.run(20);
    CHECK_NEAR(upright.world.angle(0), 0.7, 1e-15);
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
    plan.inA = {{0.055, 0, 0}, {}}, plan.inB = {{-0.055, 0, 0}, {}};
    plan.speed = 6, plan.friction = {0.001, 0.0001};
    const int hinge = world.addHinge(plan);
    const auto momentum = [&] {
        Vec3 along, turning;
        for (int i = 0; i < 2; ++i) {
            const Pose pose = world.pose(bodies[i]);
            const Mat3 turn = mat3Of(pose.turn);
            const Vec3 own = world.velocity(bodies[i]) * masses[i].kg;
            along = along + own;
            turning = turning + cross(pose.position, own) + turn * (masses[i].inertia * intoAxesOf(turn, world.spin(bodies[i])));
        }
        return std::pair(along, turning);
    };
    const auto [along, turning] = momentum();
    for (long i = stepsIn(5); i > 0; --i) world.step();
    CHECK_NEAR(world.turningSpeed(hinge), 0, 1e-11);
    CHECK_VEC(momentum().first, along, 1e-10);
    CHECK_VEC(momentum().second, turning, 1e-10);
    CHECK_MSG(length(world.spin(bodies[0])) > 0.05, "together they still turn");
}

void testSameness() {
    test("hinge friction: the same start gives the same motion to the last bit, also from a saved state");
    const auto lively = [] {
        Planks scene;
        scene.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
        for (double kg : {0.1, 0.05, 0.12}) scene.hang(kg, {0.03, 0.001});
        for (int i = 0; i < 4; ++i) scene.world.add(bodyOf(box({0.04, 0.05, 0.03}), {{0.1 + 0.1 * i, 0, 1.1 + 0.05 * i}, {}}));
        return scene;
    };
    const auto isSame = [](const World& a, const World& b) {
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
    CHECK(isSame(one.world, two.world));
    CHECK(!isSame(one.world, again));
    for (long i = stepsIn(1.5); i > 0; --i) again.step();
    CHECK(isSame(one.world, again));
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
