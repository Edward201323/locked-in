// Hinges and the motors on them, against formulas. As in physics_tests.cpp, what is measured comes from the poses alone.

#include "hinge_tests.h"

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

double inertiaAbout(const Mass& mass, Vec3 axis) {
    const Vec3 lever = cross(axis, mass.centre);
    return dot(axis, mass.inertia * axis) + mass.kg * dot(lever, lever);
}

bool doTouch(const World& world, int bodyA, int bodyB) {
    for (const Touch& touch : world.touches()) {
        if (std::minmax(touch.bodyA, touch.bodyB) == std::minmax(bodyA, bodyB)) return true;
    }
    return false;
}

// Rods in a row, from one that stands still. Each goes from its hinge along its x.
struct Chain {
    World world;
    std::vector<int> links, hinges;
    std::vector<BodyPlan> plans;
    std::vector<HingePlan> hingePlans;
    int post = 0;

    explicit Chain(const Pose& at = {}) : world(Settings{{0, 0, -kGravity}, false}) {
        BodyPlan plan = bodyOf(box({0.01, 0.01, 0.01}), at, {}, Motion::Still);
        plan.pieces[0].pose.position = {0, 5, 0};  // Out of the way.
        post = world.add(plan);
    }
    // `aside` moves what can touch away along y, for rods that must swing past each other.
    void hang(const Mass& mass, Vec3 size, const Pose& inA, const Pose& inB, double angle = 0, double aside = 0) {
        BodyPlan rod;
        rod.pieces = {{box(size), {mass.centre + Vec3{0, aside, 0}, {}}, {}}};
        rod.mass = mass;
        HingePlan hinge;
        hinge.bodyA = links.empty() ? post : links.back();
        hinge.bodyB = world.add(rod);
        hinge.inA = inA, hinge.inB = inB, hinge.angle = angle;
        links.push_back(hinge.bodyB), plans.push_back(rod);
        hinges.push_back(world.addHinge(hinge)), hingePlans.push_back(hinge);
    }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
    double energy() const {
        double sum = 0;
        for (size_t i = 0; i < links.size(); ++i) {
            const Pose pose = world.pose(links[i]);
            const Mass& mass = *plans[i].mass;
            const Mat3 turn = mat3Of(pose.turn);
            const Vec3 speed = world.velocity(links[i]), spin = intoAxesOf(turn, world.spin(links[i]));
            sum += mass.kg * (kGravity * (pose.position + turn * mass.centre).z + dot(speed, speed) / 2) +
                   dot(spin, mass.inertia * spin) / 2;
        }
        return sum;
    }
    // By how much a hinge is open, and how far its two axes are apart in radians.
    double opening(int i) const {
        const HingePlan& plan = hingePlans[i];
        return length((world.pose(plan.bodyB) * plan.inB).position - (world.pose(plan.bodyA) * plan.inA).position);
    }
    double tilt(int i) const {
        const HingePlan& plan = hingePlans[i];
        return length(cross(mat3Of((world.pose(plan.bodyB) * plan.inB).turn).z,
                            mat3Of((world.pose(plan.bodyA) * plan.inA).turn).z));
    }
};

Chain rodsInARow(const std::vector<double>& kilograms, double length, bool isCrooked, double angle, double aside = 0) {
    Chain chain({{0, 0, 1}, {}});
    for (size_t i = 0; i < kilograms.size(); ++i) {
        const Quat axis = isCrooked && i % 2 ? Quat{} : kAboutY;
        const Mass mass = massOfBox(kilograms[i], {length, 0.03, 0.03}, {length / 2, 0, 0});
        chain.hang(mass, {length * 0.9, 0.03, 0.03}, {{i ? length : 0, 0, 0}, axis}, {{}, axis}, i ? 0 : angle, aside * i);
    }
    return chain;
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

// How long it takes from one time that a quantity goes up through 0 to the next, over many of them.
template <class Quantity>
double secondsBetweenRises(World& world, double seconds, Quantity&& quantity) {
    double before = quantity(), first = -1, last = -1;
    int rises = 0;
    for (long i = stepsIn(seconds); i > 0; --i) {
        world.step();
        const double now = quantity();
        if (before < 0 && now >= 0) {
            last = world.seconds() - kStep * now / (now - before);
            if (first < 0) first = last;
            ++rises;
        }
        before = now;
    }
    return rises > 1 ? (last - first) / (rises - 1) : 0;
}

void testPendulums() {
    test("hinge: a pendulum swings with the period of the formula");
    double farthestOff = 0;
    for (double length : {0.05, 0.1, 0.3, 1.0}) {
        for (double endDegrees : {5.0, 60.0, 150.0}) {
            for (double leaning : {0.0, 40.0}) {  // Of the hinge's axis, so that only a part of the weight pulls.
                const Mass mass = massOfBox(0.2, {length, length / 5, length / 8}, {length * 0.4, 0, 0});
                Chain chain({{0.1, 0.2, 1}, turnAlong({leaning * kRadiansPerDegree, 0, 0})});
                const double end = endDegrees * kRadiansPerDegree;
                chain.hang(mass, {0.01, 0.01, 0.01}, {{}, kAboutY}, {{}, kAboutY}, M_PI / 2 - end);
                const double pull = mass.kg * kGravity * std::cos(leaning * kRadiansPerDegree) * mass.centre.x;
                const double expected = swingSeconds(inertiaAbout(mass, {0, 1, 0}), pull, end);
                const int rod = chain.links[0];
                const double period = secondsBetweenRises(chain.world, 10.5 * expected, [&] {
                    return mat3Of(chain.world.pose(rod).turn).x.x;
                });
                farthestOff = std::max(farthestOff, std::fabs(period / expected - 1));
                CHECK_NEAR(period / expected, 1, 0.01);
            }
        }
    }
    std::printf("      the period was off by at most %.4f %%\n", farthestOff * 100);

    test("hinge: a body that is not even, on a skew hinge, swings with the period of the formula");
    const Mass uneven = together(massOfBox(0.1, {0.1, 0.02, 0.03}, {0.05, 0.01, 0}),
                                 movedBy(massOfBox(0.2, {0.03, 0.06, 0.02}, {}), {{0.09, 0.02, 0.03}, turnAlong({0.4, 0.7, 0.1})}));
    const Vec3 axis = normalize(Vec3{0.2, 0.9, -0.3});
    const Vec3 x = normalize(cross(axis, {0, 0, 1}));
    const Quat along = quatOf({x, cross(axis, x), axis});
    Chain skew;
    const double pulledAt = length(uneven.centre - axis * dot(axis, uneven.centre));
    const double leaned = std::sqrt(1 - axis.z * axis.z);
    // It hangs where its centre is lowest, and y of the hinge points down.
    const Vec3 centre = intoAxesOf(mat3Of(along), uneven.centre);
    const double hanging = M_PI / 2 - std::atan2(centre.y, centre.x);
    skew.hang(uneven, {0.01, 0.01, 0.01}, {{}, along}, {{}, along}, hanging - 0.5);
    const double expected = swingSeconds(inertiaAbout(uneven, axis), uneven.kg * kGravity * leaned * pulledAt, 0.5);
    const double period = secondsBetweenRises(skew.world, 10.5 * expected, [&] {
        return intoAxesOf(mat3Of(along), mat3Of(skew.world.pose(skew.links[0]).turn) * uneven.centre).x;
    });
    CHECK_NEAR(period / expected, 1, 0.01);
}

void testChains() {
    test("hinge: two in a row keep their energy within 1 % for 10 s");
    double farthestOff = 0;
    for (double length : {0.1, 0.3}) {
        for (bool isCrooked : {false, true}) {
            for (double angle : {0.0, -1.2}) {
                Chain chain = rodsInARow({0.1, 0.1}, length, isCrooked, angle, 0.5);
                const double first = chain.energy();
                // Against what the swinging sets free, not against a height that anyone may choose.
                const double range = first - 0.1 * kGravity * (2 - 2 * length);
                double off = 0;
                for (long i = stepsIn(10); i > 0; --i) {
                    chain.world.step();
                    off = std::max(off, std::fabs(chain.energy() - first) / range);
                }
                farthestOff = std::max(farthestOff, off);
                CHECK_MSG(off < 0.01, number(off * 100) + " % for " + number(length) + " m from " + number(angle));
            }
        }
    }
    std::printf("      the energy was off by at most %.3f %%\n", farthestOff * 100);

    test("hinge: two in a row move as the equations of the double pendulum say");
    const double length = 0.2, kg = 0.1, inertia = kg * (length * length + 0.03 * 0.03) / 12;
    Chain chain = rodsInARow({kg, kg}, length, false, 0.3, 0.5);
    // Angles below the horizontal, and how fast they change. Solved in tiny steps.
    struct State {
        double a, b, speedA, speedB;
    } state{0.3, 0.3, 0, 0};
    const auto change = [&](const State& s) {
        const double c = std::cos(s.a - s.b), n = std::sin(s.a - s.b), half = length / 2;
        const double aa = inertia + kg * half * half + kg * length * length, bb = inertia + kg * half * half;
        const double ab = kg * length * half * c;
        const double pullA = kg * kGravity * (half + length) * std::cos(s.a) - kg * length * half * n * s.speedB * s.speedB;
        const double pullB = kg * kGravity * half * std::cos(s.b) + kg * length * half * n * s.speedA * s.speedA;
        const double determinant = aa * bb - ab * ab;
        return State{s.speedA, s.speedB, (bb * pullA - ab * pullB) / determinant, (aa * pullB - ab * pullA) / determinant};
    };
    const auto moved = [](const State& s, const State& by, double time) {
        return State{s.a + by.a * time, s.b + by.b * time, s.speedA + by.speedA * time, s.speedB + by.speedB * time};
    };
    double farthest = 0;
    for (long i = stepsIn(1.5); i > 0; --i) {
        chain.world.step();
        const int kTiny = 20;
        const double time = kStep / kTiny;
        for (int k = 0; k < kTiny; ++k) {
            const State k1 = change(state), k2 = change(moved(state, k1, time / 2)), k3 = change(moved(state, k2, time / 2));
            const State k4 = change(moved(state, k3, time));
            state = moved(moved(moved(moved(state, k1, time / 6), k2, time / 3), k3, time / 3), k4, time / 6);
        }
        const Vec3 end = Vec3{std::cos(state.a) + std::cos(state.b), 0, -std::sin(state.a) - std::sin(state.b)} * length;
        const Pose pose = chain.world.pose(chain.links[1]);
        farthest = std::max(farthest, ::length(pose.position + mat3Of(pose.turn).x * length - Vec3{0, 0, 1} - end));
    }
    CHECK_MSG(farthest < 0.01 * length, "its end was off by " + number(farthest * 1000) + " mm");
}

void testHitChains() {
    test("hinge: none opens, whatever hits six links in a row");
    const std::vector<double> arm{0.1, 0.103, 0.104, 0.079, 0.087, 0.012};
    double widest = 0, mostTilt = 0;
    for (bool isCrooked : {false, true}) {
        for (bool falls : {true, false}) {
            Chain chain = rodsInARow(arm, 0.06, isCrooked, 0);
            int other;
            if (falls) {
                other = chain.world.add(bodyOf(box({0.04, 0.3, 0.04}), {{0.15, 0, 0.85}, {}}, {}, Motion::Still));
            } else {
                BodyPlan thrown = bodyOf(box({0.05, 0.05, 0.05}), {{0.2, 0, 0.93}, {}});
                thrown.mass = massOfBox(0.5, {0.05, 0.05, 0.05}, {});
                thrown.velocity = {0, 0, 2};
                other = chain.world.add(thrown);
            }
            bool isHit = false;
            for (long i = stepsIn(2); i > 0; --i) {
                chain.world.step();
                for (size_t k = 0; k < arm.size(); ++k) {
                    isHit |= doTouch(chain.world, chain.links[k], other);
                    widest = std::max(widest, chain.opening(k)), mostTilt = std::max(mostTilt, chain.tilt(k));
                }
            }
            CHECK_MSG(isHit, std::string(isCrooked ? "crooked" : "straight") + (falls ? ", falls" : ", hit by a box"));
        }
    }
    CHECK_MSG(widest < 0.0001, "open by " + number(widest * 1000) + " mm");
    CHECK_MSG(mostTilt < 0.001, "tilted by " + number(mostTilt) + " radians");
    std::printf("      open by at most %.6f mm\n", widest * 1000);

    test("hinge: a ball that hits a hanging rod gives it the spin of the formula, and bounces back as fast as it should");
    for (double lever : {0.1, 0.25}) {
        for (double restitution : {0.0, 0.5}) {
            for (double kg : {0.02, 0.2, 2.0}) {
                Chain chain({{0, 0, 1}, {}});
                const Mass rod = massOfBox(0.2, {0.3, 0.02, 0.02}, {0.15, 0, 0});
                chain.hang(rod, {0.3, 0.02, 0.02}, {{}, kAboutY}, {{}, kAboutY}, M_PI / 2);
                BodyPlan thrown = bodyOf(ball({0.02, 0.02, 0.02}), {{-0.0225, 0, 1 - lever}, {}});
                thrown.pieces[0].material.restitution = restitution, thrown.pieces[0].material.friction = 0;
                thrown.mass = Mass{kg, {}, {{1e-4, 0, 0}, {0, 1e-4, 0}, {0, 0, 1e-4}}};
                thrown.velocity = {1, 0, 0};
                const int other = chain.world.add(thrown);
                bool isHit = false;
                for (int i = 0; i < 3; ++i) chain.world.step(), isHit |= doTouch(chain.world, chain.links[0], other);
                CHECK(isHit);
                // The rod has the usual restitution, and the larger one counts.
                const double kept = std::max(restitution, Material{}.restitution);
                const double expected = (1 + kept) * kg * lever / (inertiaAbout(rod, {0, 1, 0}) + kg * lever * lever);
                CHECK_NEAR(-chain.world.spin(chain.links[0]).y / expected, 1, 0.02);
                CHECK_NEAR(expected * lever - chain.world.velocity(other).x, kept, 0.02);
            }
        }
    }
}

void testEndStops() {
    test("hinge: a rod that falls onto its end stop stays there and does not go past it");
    for (bool isUpper : {true, false}) {
        World world(Settings{{0, 0, -kGravity}, false});
        HingePlan hinge;
        hinge.bodyA = world.add(bodyOf(box({0.01, 0.01, 0.01}), {}, {}, Motion::Still));
        hinge.bodyB = world.add(bodyOf(box({0.3, 0.02, 0.02}), {}));
        hinge.inA.turn = isUpper ? kAboutY : opposite(kAboutY);  // Seen from the other side it is the other stop.
        hinge.inB = {{-0.15, 0, 0}, hinge.inA.turn};
        hinge.lowest = -0.7, hinge.highest = 0.7;
        const int rod = world.addHinge(hinge);
        double farthest = 0;
        for (long i = stepsIn(2); i > 0; --i) {
            world.step();
            farthest = std::max(farthest, std::fabs(world.angle(rod)));
        }
        CHECK_MSG(farthest < 0.7 + 0.001, "it went to " + number(farthest));
        CHECK_NEAR(world.angle(rod), isUpper ? 0.7 : -0.7, 0.001);
        CHECK_NEAR(world.turningSpeed(rod), 0, 0.001);
        CHECK_VEC(mat3Of(world.pose(hinge.bodyB).turn).x, (Vec3{std::cos(0.7), 0, -std::sin(0.7)}), 0.001);
    }
}

void testHingesInTheWorld() {
    test("hinge: a box that falls onto a plank held by its end stop is not thrown, presses with its weight and falls asleep");
    for (double kg : {0.01, 0.1, 1.0}) {
        World world;
        HingePlan hinge;
        hinge.bodyA = world.add(bodyOf(box({0.02, 0.02, 0.02}), {{0, 0, 0.3}, {}}, {}, Motion::Still));
        hinge.bodyB = world.add(bodyOf(box({0.3, 0.1, 0.02}), {}));
        hinge.inA.turn = kAboutY, hinge.inB = {{-0.16, 0, 0}, kAboutY};
        hinge.highest = 0;
        world.addHinge(hinge);
        BodyPlan lying = bodyOf(box({0.04, 0.04, 0.04}), {{0.2, 0, 0.3305}, {}});
        lying.mass = massOfBox(kg, {0.04, 0.04, 0.04}, {});
        const int load = world.add(lying);
        double highest = 0;
        for (long i = stepsIn(0.3); i > 0; --i) {
            world.step();
            highest = std::max(highest, world.pose(load).position.z);
        }
        CHECK_MSG(highest < 0.3305, number(kg) + " kg went up to " + number(highest));
        CHECK(doTouch(world, load, hinge.bodyB));
        double force = 0;
        const int kSteps = 24;
        for (int i = 0; i < kSteps; ++i) {
            world.step();
            for (const Touch& touch : world.touches()) force += touch.forceNewtons / kSteps;
        }
        CHECK_NEAR(force / (kg * kGravity), 1, 0.01);
        CHECK_NEAR(world.pose(load).position.z, 0.33, 0.0005);
        for (long i = stepsIn(2); i > 0; --i) world.step();
        CHECK(world.isAsleep(load) && world.isAsleep(hinge.bodyB));
        CHECK_NEAR(world.pose(load).position.x, 0.2, 0.0005);
    }

    test("hinge: one that it cannot hold is refused, and the bodies fall as before");
    World loose;
    const ShapePtr shape = box({0.1, 0.1, 0.1});
    const int lid = loose.add(bodyOf(shape, {{0, 0, 2}, {}})), still = loose.add(bodyOf(shape, {{1, 0, 1}, {}}, {}, Motion::Still));
    BodyPlan led = bodyOf(shape, {}, {}, Motion::OnPath);
    led.path = [](double) { return Pose{{3, 0, 1}, {}}; };
    const int onPath = loose.add(led), free = loose.add(bodyOf(shape, {{0, 0, 1}, {}}));
    const auto hang = [&](int bodyA, int bodyB) {
        HingePlan plan;
        plan.bodyA = bodyA, plan.bodyB = bodyB;
        return loose.addHinge(plan);
    };
    CHECK(hang(onPath, lid) == -1 && hang(lid, onPath) == -1 && hang(lid, still) == -1 && hang(lid, lid) == -1);
    CHECK(hang(still, lid) == 0);
    CHECK(hang(still, lid) == -1 && hang(free, lid) == -1);  // It hangs already.
    const int below = loose.add(bodyOf(shape, {}));
    CHECK(hang(free, below) == 1);
    CHECK(hang(below, free) == -1 && hang(lid, free) == -1);  // A ring, and one that already carries another.
    CHECK(loose.hingeCount() == 2);
    for (int i = 0; i < 24; ++i) loose.step();
    CHECK_VEC(loose.pose(lid).position, (Vec3{1, 0, 1}), 1e-9);
    CHECK_NEAR(loose.pose(free).position.z, 1 - kGravity * 0.1 * 0.1 / 2, 1e-9);

    test("hinge: what hangs on hinges moves the same to the last bit, also from a saved state");
    const auto lively = [] {
        Chain chain = rodsInARow({0.1, 0.103, 0.104, 0.079}, 0.06, true, 0);
        chain.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
        for (int i = 0; i < 6; ++i) chain.world.add(bodyOf(box({0.04, 0.05, 0.03}), {{0.02 * i, 0, 0.7 + 0.06 * i}, {}}));
        return chain;
    };
    const auto isSame = [](const World& a, const World& b) {
        for (int body = 0; body < a.bodyCount(); ++body) {
            const Pose poseA = a.pose(body), poseB = b.pose(body);
            if (std::memcmp(&poseA, &poseB, sizeof poseA) != 0) return false;
        }
        return true;
    };
    Chain one = lively(), two = lively();
    one.run(0.5), two.run(0.5);
    const World saved = one.world;
    one.run(1.5), two.run(1.5);
    CHECK(isSame(one.world, two.world));
    CHECK(!isSame(one.world, saved));
    World again = saved;
    for (long i = stepsIn(1.5); i > 0; --i) again.step();
    CHECK(isSame(one.world, again));
}

// ------------------------------------------------------------------------------------------------------------------ motors

Motor someMotor() {
    Motor motor;
    motor.volts = 6, motor.torquePerVolt = 0.25, motor.speedPerVolt = 0.7;
    motor.rotorInertia = 0.03;
    motor.drivePerRadian = 25, motor.drivePerRadianPerSecond = 1.5;
    return motor;
}

// A rod on one hinge with a motor, that lies level at an angle of 0. Its weight then turns the hinge the positive way.
struct Lever {
    World world;
    Mass mass;
    int rod = 0, hinge = 0;

    Lever(const Motor& motor, double kg, double angle = 0, bool hasWeight = true, bool letsThingsSleep = false)
        : world(Settings{{0, 0, hasWeight ? -kGravity : 0}, letsThingsSleep}), mass(massOfBox(kg, {0.2, 0.02, 0.02}, {0.1, 0, 0})) {
        BodyPlan post = bodyOf(box({0.01, 0.01, 0.01}), {}, {}, Motion::Still), plan;
        plan.pieces = {{box({0.2, 0.02, 0.02}), {mass.centre, {}}, {}}};
        plan.mass = mass;
        HingePlan own;
        own.bodyA = world.add(post);
        own.bodyB = rod = world.add(plan);
        own.inA.turn = own.inB.turn = kAboutY;
        own.angle = angle, own.motor = motor;
        hinge = world.addHinge(own);
    }
    double inertia(const Motor& motor) const { return inertiaAbout(mass, {0, 1, 0}) + motor.rotorInertia; }
    double angle() const {  // From how the rod lies.
        const Vec3 along = mat3Of(world.pose(rod).turn).x;
        return std::atan2(-along.z, along.x);
    }
    double weightTorque() const { return mass.kg * -world.settings().gravity.z * mass.centre.x * std::cos(angle()); }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
};

void testMotorPower() {
    test("motor: without load it speeds up as the formula says, to the speed of its voltage");
    for (double volts : {3.0, 6.0, 12.0}) {
        Motor motor = someMotor();
        motor.volts = volts;
        Lever lever(motor, 0.2, 0, false);
        lever.world.setGoal(lever.hinge, {1000, 0});
        const double lag = lever.inertia(motor) / motor.torqueLostPerSpeed(), full = volts * motor.speedPerVolt;
        double before = 0, turned = 0, off = 0;
        for (long i = 1; i <= stepsIn(8 * lag); ++i) {
            lever.world.step();
            const double now = lever.angle(), step = std::remainder(now - before, 2 * M_PI);
            before = now, turned += step;
            const double middle = (i - 0.5) * kStep;
            off = std::max(off, std::fabs(step / kStep - full * (1 - std::exp(-middle / lag))) / full);
        }
        CHECK_MSG(off < 0.01, number(volts) + " V: off by " + number(off * 100) + " %");
        CHECK_NEAR(lever.world.turningSpeed(lever.hinge) / full, 1, 0.001);
    }

    test("motor: while it lifts all it can, its torque falls with its speed in a straight line");
    for (double most : {1.0, 0.5}) {
        for (double kg : {0.05, 0.5}) {
            Motor motor = someMotor();
            motor.mostDrive = most;
            Lever lever(motor, kg, M_PI / 2);
            lever.world.setGoal(lever.hinge, {-1000, 0});
            const double stall = 6 * 0.25, full = 6 * 0.7;
            double angles[3]{M_PI / 2, M_PI / 2, M_PI / 2}, off = 0, fastest = 0;
            for (long i = 1; i <= stepsIn(3); ++i) {
                const double weight = lever.weightTorque();
                lever.world.step();
                angles[0] = angles[1], angles[1] = angles[2];
                angles[2] = angles[1] + std::remainder(lever.angle() - angles[1], 2 * M_PI);
                if (i < 3) continue;
                const double speed = (angles[2] - angles[0]) / (2 * kStep);
                const double faster = (angles[2] - 2 * angles[1] + angles[0]) / (kStep * kStep);
                const double torque = -(lever.inertia(motor) * faster - weight);  // The way it lifts.
                off = std::max(off, std::fabs(torque - stall * (most + speed / full)) / stall);
                fastest = std::max(fastest, -speed);
            }
            CHECK_MSG(off < 0.01, "off by " + number(off * 100) + " % of the stall torque");
            CHECK_MSG(fastest > 0.3 * most * full, "it only turned with " + number(fastest));
        }
    }
}

void testMotorLoads() {
    test("motor: under a load it sags by the load through its stiffness, and says what it bears");
    for (double kg : {0.1, 0.4, 0.7}) {
        const Motor motor = someMotor();
        Lever lever(motor, kg);
        lever.run(3);
        const double load = lever.weightTorque();
        CHECK_NEAR(lever.angle() / (load / (motor.stallTorque() * motor.drivePerRadian)), 1, 0.001);
        CHECK_NEAR(-lever.world.motorTorque(lever.hinge) / load, 1, 0.001);
        CHECK_NEAR(-lever.world.drive(lever.hinge) / (load / 1.5), 1, 0.001);
        CHECK_NEAR(lever.world.turningSpeed(lever.hinge), 0, 1e-6);
    }

    test("motor: a load above its stall torque makes it give way slowly, until it can hold it again");
    for (double most : {1.0, 0.5}) {
        for (double times : {1.1, 1.5, 3.0}) {
            Motor motor = someMotor();
            motor.mostDrive = most;
            const double stall = 1.5 * most, full = 4.2;
            Lever lever(motor, times * stall / (kGravity * 0.1));
            lever.world.setGoal(lever.hinge, {-1, 0});  // So that it does all it can from the start.
            double fastest = 0, before = 0;
            for (long i = stepsIn(20); i > 0; --i) {
                lever.world.step();
                fastest = std::max(fastest, (lever.angle() - before) / kStep), before = lever.angle();
            }
            // Where nothing speeds it up any more. It can only be slower.
            const double limit = full * most * (times - 1);
            CHECK_MSG(fastest < limit && fastest > 0.2 * limit, number(fastest) + " of " + number(limit));
            CHECK_NEAR(lever.angle(), std::acos(1 / times), 0.02);
            CHECK_NEAR(std::fabs(lever.world.drive(lever.hinge)), most, 0.02);
        }
    }

    test("motor: without power the rod sinks until it hangs, no faster than the motor lets it");
    Motor dead = someMotor();
    dead.volts = 0;
    Lever sinking(dead, 0.4);
    double fastest = 0, before = 0;
    for (long i = stepsIn(6); i > 0; --i) {
        sinking.world.step();
        fastest = std::max(fastest, (sinking.angle() - before) / kStep), before = sinking.angle();
    }
    const double limit = 0.4 * kGravity * 0.1 / dead.torqueLostPerSpeed();
    CHECK_MSG(fastest < limit && fastest > 0.4 * limit, number(fastest) + " of " + number(limit));
    CHECK_NEAR(sinking.angle(), M_PI / 2, 0.01);
    CHECK_NEAR(sinking.world.motorTorque(sinking.hinge), 0, 0.01);

    test("motor: it presses with its torque on what it cannot move, and stands still there");
    for (double most : {1.0, 0.5}) {
        Motor motor = someMotor();
        motor.mostDrive = most;
        Lever lever(motor, 0.2, 0, false);
        Material smooth;
        smooth.friction = 0;  // It would bear a part.
        const int wall = lever.world.add(bodyOf(box({0.04, 0.1, 0.04}), {{0.15, 0, -0.05}, {}}, smooth, Motion::Still));
        lever.world.setGoal(lever.hinge, {1, 0});
        lever.run(2);
        CHECK(doTouch(lever.world, lever.rod, wall));
        double turning = 0;
        for (const Touch& touch : lever.world.touches()) {
            turning += touch.forceNewtons * std::fabs(cross(touch.point, touch.normal).y);
        }
        CHECK_NEAR(turning / (1.5 * most), 1, 0.01);
        CHECK_NEAR(lever.world.turningSpeed(lever.hinge), 0, 1e-4);
        // The rod's lower side lies on the wall's upper one.
        CHECK_NEAR(lever.world.pose(lever.rod).position.z, 0, 1e-9);
        CHECK_MSG(lever.angle() > 0 && lever.angle() < 0.2, number(lever.angle()));
    }
}

void testMotorGoals() {
    test("motor: it goes to a new goal without swinging, and stays there");
    for (double kg : {0.01, 0.2, 0.5}) {
        const Motor motor = someMotor();
        Lever lever(motor, kg, 0, false);
        lever.world.setGoal(lever.hinge, {0.8, 0});
        double farthest = 0;
        for (long i = stepsIn(3); i > 0; --i) lever.world.step(), farthest = std::max(farthest, lever.angle());
        CHECK_MSG(farthest < 0.8 + 0.02, "it went to " + number(farthest));
        CHECK_NEAR(lever.angle(), 0.8, 0.001);
    }

    test("motor: a goal that moves evenly is behind by no more than the speed needs");
    const Motor motor = someMotor();
    Lever lever(motor, 0.2, 0, false);
    const double speed = 1.5;
    lever.world.setGoal(lever.hinge, {0, speed});
    lever.run(1.5);
    CHECK_NEAR((speed * 1.5 - lever.angle()) / (speed / 4.2 / motor.drivePerRadian), 1, 0.02);

    test("motor: an arm that has come to rest sleeps, and a new goal or motor wakes it");
    Lever sleepy(motor, 0.2, 0, true, true);
    sleepy.run(3);
    CHECK(sleepy.world.isAsleep(sleepy.rod));
    const double rested = sleepy.angle();
    sleepy.world.setGoal(sleepy.hinge, {0, 0});  // As before.
    CHECK(sleepy.world.isAsleep(sleepy.rod));
    sleepy.run(1);
    CHECK_NEAR(sleepy.angle(), rested, 1e-12);
    sleepy.world.setGoal(sleepy.hinge, {0.5, 0});
    sleepy.run(2);
    CHECK_NEAR(sleepy.angle(), 0.5 + rested, 0.01);
    CHECK(sleepy.world.isAsleep(sleepy.rod));
    Motor dead = motor;
    dead.volts = 0;
    sleepy.world.setMotor(sleepy.hinge, dead);
    sleepy.run(6);
    CHECK_NEAR(sleepy.angle(), M_PI / 2, 0.05);  // It falls asleep while it sinks the last bit.
}

// Two rods in a row that sweep over a floor, about hinges that stand upright.
struct Sweeper {
    Chain chain{{{0, 0, 0.0155}, {}}};
    int floor = 0;

    explicit Sweeper(bool isOnPath) {
        for (int i = 0; i < 2; ++i) {
            chain.hang(massOfBox(0.1, {0.2, 0.02, 0.03}, {0.1, 0, 0}), {0.19, 0.02, 0.03}, {{i ? 0.2 : 0, 0, 0}, {}}, {});
            chain.world.setMotor(chain.hinges[i], someMotor());
            chain.world.setOnPath(chain.hinges[i], isOnPath);
        }
        floor = chain.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
    }
    int add(double kg, Vec3 at, Motion motion = Motion::Free) {
        return chain.world.add(bodyOf(box({0.04, 0.04, 0.04}), {at, {}}, {kg / 6.4e-5, 0.3, 0, 0}, motion));
    }
    // Both turn by up to 0.6 radians and back, a whole time in 4 s.
    static double goal(double seconds) { return 0.3 * (1 - std::cos(seconds * M_PI / 2)); }
    double farthestOff(double seconds) {
        double farthest = 0;
        for (long i = stepsIn(seconds); i > 0; --i) {
            const double now = chain.world.seconds();
            for (int hinge : chain.hinges) chain.world.setGoal(hinge, {goal(now), (goal(now + kStep) - goal(now)) / kStep});
            chain.world.step();
            for (int hinge : chain.hinges) farthest = std::max(farthest, std::fabs(chain.world.angle(hinge) - goal(now + kStep)));
        }
        return farthest;
    }
};

void testHingePaths() {
    test("hinge: one on a path turns just as its goal, whatever it pushes, and no motor does anything");
    Sweeper led(true);
    World& world = led.chain.world;
    const int light = led.add(0.02, {0.3, 0.06, 0.02}), heavy = led.add(5, {0.2, 0.08, 0.02});
    const int anchored = led.add(1, {0.1, 0.08, 0.02}, Motion::Still);
    const double off = led.farthestOff(2);
    CHECK_MSG(off < 1e-5, number(off));
    CHECK(world.pose(light).position.y > 0.1 && world.pose(heavy).position.y > 0.12);
    CHECK(world.pose(anchored).position.y == 0.08);  // It went through that.
    CHECK(world.drive(led.chain.hinges[0]) == 0 && world.motorTorque(led.chain.hinges[0]) == 0);
    for (int i = 0; i < 2; ++i) CHECK_NEAR(led.chain.opening(i), 0, 1e-9);

    test("hinge: with a motor instead, the anchored box stops it");
    Sweeper driven(false);
    driven.add(1, {0.1, 0.08, 0.02}, Motion::Still);
    CHECK(driven.farthestOff(2) > 0.1);
    CHECK_MSG(driven.chain.world.angle(driven.chain.hinges[0]) < 0.5, number(driven.chain.world.angle(driven.chain.hinges[0])));

    test("hinge: what one on a path presses against a wall is not thrown");
    Sweeper pressing(true);
    const int pressed = pressing.add(0.05, {0.3, 0.05, 0.02});
    pressing.chain.world.add(bodyOf(box({0.6, 0.04, 0.2}), {{0.2, 0.12, 0.1}, {}}, {}, Motion::Still));
    double fastest = 0, farthest = 0;
    while (pressing.chain.world.seconds() < 4) {
        farthest = std::max(farthest, pressing.farthestOff(kStep));
        fastest = std::max(fastest, length(pressing.chain.world.velocity(pressed)));
    }
    CHECK_MSG(farthest < 1e-5, number(farthest));
    CHECK_MSG(fastest < 2, number(fastest));

    test("hinge: off its path its motor has it again, from where it is");
    Sweeper freed(true);
    freed.add(5, {0.2, 0.08, 0.02});
    freed.farthestOff(1.5);
    const int shoulder = freed.chain.hinges[0];
    const double before = freed.chain.world.angle(shoulder), speed = freed.chain.world.turningSpeed(shoulder);
    for (int hinge : freed.chain.hinges) freed.chain.world.setOnPath(hinge, false);
    freed.chain.world.step();
    CHECK_NEAR(freed.chain.world.angle(shoulder), before + speed * kStep, 5e-4);
    CHECK(freed.farthestOff(2) > 1e-3 && freed.chain.world.drive(shoulder) != 0);

    test("hinge: put somewhere else it is there at once and at rest, and has touched nothing on the way");
    Sweeper put(false);
    const int between = put.add(0.02, {0.3, 0.1, 0.02});
    put.chain.world.putAt(put.chain.hinges[0], 1.2);
    const World& after = put.chain.world;
    CHECK(after.angle(put.chain.hinges[0]) == 1.2 && after.angleBefore(put.chain.hinges[0]) == 1.2);
    CHECK_VEC(after.pose(put.chain.links[1]).position, (Vec3{0.2 * std::cos(1.2), 0.2 * std::sin(1.2), 0.0155}), 1e-12);
    put.chain.run(1);
    CHECK_NEAR(after.angle(put.chain.hinges[0]), 1.2, 1e-6);
    CHECK_VEC(after.pose(between).position, (Vec3{0.3, 0.1, 0.02}), 1e-4);
}

}

void testHinges() {
    testPendulums();
    testChains();
    testHitChains();
    testEndStops();
    testHingesInTheWorld();
}

void testMotors() {
    testMotorPower();
    testMotorLoads();
    testMotorGoals();
    testHingePaths();
}
