
#include "hinge_tests.h"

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

double inertiaAbout(const Mass& mass, Vec3 axis) {
    const Vec3 lever = cross(axis, mass.centre);
    return dot(axis, mass.inertia * axis) + mass.kg * dot(lever, lever);
}

bool areTouching(const World& world, int bodyA, int bodyB) {
    for (const Touch& touch : world.touches()) {
        if (std::minmax(touch.bodyA, touch.bodyB) == std::minmax(bodyA, bodyB)) return true;
    }
    return false;
}

struct Chain {
    World world;
    std::vector<int> links, hinges;
    std::vector<BodyPlan> plans;
    std::vector<HingePlan> hingePlans;
    int post = 0;

    explicit Chain(const Pose& at = {}) : world(Settings{{0, 0, -kGravity}, false}) {
        BodyPlan plan = bodyOf(box({0.01, 0.01, 0.01}), at, {}, Motion::Still);
        plan.pieces[0].pose.position = kOutOfTheWay;
        post = world.add(plan);
    }
    void hang(const Mass& mass, Vec3 size, const Pose& hingeInA, const Pose& hingeInB, double angle = 0,
              double colliderOffsetY = 0) {
        BodyPlan rod;
        rod.pieces = {{box(size), {mass.centre + Vec3{0, colliderOffsetY, 0}, {}}, {}}};
        rod.mass = mass;
        HingePlan hinge;
        hinge.bodyA = links.empty() ? post : links.back();
        hinge.bodyB = world.add(rod);
        hinge.hingeInA = hingeInA, hinge.hingeInB = hingeInB, hinge.angle = angle;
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
            const Vec3 velocity = world.velocity(links[i]), spin = intoAxesOf(turn, world.spin(links[i]));
            const double height = (pose.position + turn * mass.centre).z;
            sum += mass.kg * (kGravity * height + dot(velocity, velocity) / 2) +
                   dot(spin, mass.inertia * spin) / 2;
        }
        return sum;
    }
    Pose hingeInWorldFromA(int i) const { return world.pose(hingePlans[i].bodyA) * hingePlans[i].hingeInA; }
    Pose hingeInWorldFromB(int i) const { return world.pose(hingePlans[i].bodyB) * hingePlans[i].hingeInB; }
    double openingMetres(int i) const { return length(hingeInWorldFromB(i).position - hingeInWorldFromA(i).position); }
    double tiltRadians(int i) const { return length(cross(mat3Of(hingeInWorldFromB(i).turn).z, mat3Of(hingeInWorldFromA(i).turn).z)); }
};

Chain rodsInARow(const std::vector<double>& kilograms, double length, bool alternatesAxes, double angle,
                 double colliderOffsetY = 0) {
    Chain chain({{0, 0, 1}, {}});
    for (size_t i = 0; i < kilograms.size(); ++i) {
        const Quat axis = alternatesAxes && i % 2 ? Quat{} : kHingeAboutY;
        const Mass mass = massOfBox(kilograms[i], {length, 0.03, 0.03}, {length / 2, 0, 0});
        const Pose atEndOfLast{{i ? length : 0, 0, 0}, axis};
        chain.hang(mass, {length * 0.9, 0.03, 0.03}, atEndOfLast, {{}, axis}, i ? 0 : angle, colliderOffsetY * i);
    }
    return chain;
}

double pendulumPeriod(double inertia, double weightTimesLever, double endAngle) {
    double arithmeticMean = 1, geometricMean = std::cos(endAngle / 2);
    for (int i = 0; i < 20; ++i) {
        const double nextArithmeticMean = (arithmeticMean + geometricMean) / 2;
        geometricMean = std::sqrt(arithmeticMean * geometricMean);
        arithmeticMean = nextArithmeticMean;
    }
    return 2 * M_PI * std::sqrt(inertia / weightTimesLever) / arithmeticMean;
}

template <class Quantity>
double measuredPeriod(World& world, double seconds, Quantity&& quantity) {
    double before = quantity(), firstRise = -1, lastRise = -1;
    int rises = 0;
    for (long i = stepsIn(seconds); i > 0; --i) {
        world.step();
        const double now = quantity();
        if (before < 0 && now >= 0) {
            lastRise = world.seconds() - kStep * now / (now - before);
            if (firstRise < 0) firstRise = lastRise;
            ++rises;
        }
        before = now;
    }
    return rises > 1 ? (lastRise - firstRise) / (rises - 1) : 0;
}

void testEvenPendulums() {
    test("hinge: a pendulum swings with the period of the formula");
    double farthestOff = 0;
    for (double length : {0.05, 0.1, 0.3, 1.0}) {
        for (double endDegrees : {5.0, 60.0, 150.0}) {
            for (double axisTiltDegrees : {0.0, 40.0}) {
                const Mass mass = massOfBox(0.2, {length, length / 5, length / 8}, {length * 0.4, 0, 0});
                Chain chain({{0.1, 0.2, 1}, turnAlong({axisTiltDegrees * kRadiansPerDegree, 0, 0})});
                const double endAngle = endDegrees * kRadiansPerDegree;
                chain.hang(mass, {0.01, 0.01, 0.01}, {{}, kHingeAboutY}, {{}, kHingeAboutY}, M_PI / 2 - endAngle);
                const double pullingWeight = mass.kg * kGravity * std::cos(axisTiltDegrees * kRadiansPerDegree);
                const double weightTimesLever = pullingWeight * mass.centre.x;
                const double expected = pendulumPeriod(inertiaAbout(mass, {0, 1, 0}), weightTimesLever, endAngle);
                const int rod = chain.links[0];
                const double period = measuredPeriod(chain.world, 10.5 * expected, [&] {
                    return mat3Of(chain.world.pose(rod).turn).x.x;
                });
                farthestOff = std::max(farthestOff, std::fabs(period / expected - 1));
                CHECK_NEAR(period / expected, 1, 0.01);
            }
        }
    }
    std::printf("      the period was off by at most %.4f %%\n", farthestOff * 100);
}

void testUnevenPendulum() {
    test("hinge: a body that is not even, on a skew hinge, swings with the period of the formula");
    const Mass straight = massOfBox(0.1, {0.1, 0.02, 0.03}, {0.05, 0.01, 0});
    const Pose askewPose{{0.09, 0.02, 0.03}, turnAlong({0.4, 0.7, 0.1})};
    const Mass askew = movedBy(massOfBox(0.2, {0.03, 0.06, 0.02}, {}), askewPose);
    const Mass uneven = combined(straight, askew);
    const Vec3 axis = normalize(Vec3{0.2, 0.9, -0.3});
    const Vec3 levelX = normalize(cross(axis, {0, 0, 1}));
    const Quat hingeAxes = quatOf({levelX, cross(axis, levelX), axis});

    const Vec3 centreInHinge = intoAxesOf(mat3Of(hingeAxes), uneven.centre);
    const double hangingAngle = M_PI / 2 - std::atan2(centreInHinge.y, centreInHinge.x);
    const double endAngle = 0.5;
    Chain skewed;
    skewed.hang(uneven, {0.01, 0.01, 0.01}, {{}, hingeAxes}, {{}, hingeAxes}, hangingAngle - endAngle);

    const double leverLength = length(uneven.centre - axis * dot(axis, uneven.centre));
    const double pullingShare = std::sqrt(1 - axis.z * axis.z);
    const double weightTimesLever = uneven.kg * kGravity * pullingShare * leverLength;
    const double expected = pendulumPeriod(inertiaAbout(uneven, axis), weightTimesLever, endAngle);
    const double period = measuredPeriod(skewed.world, 10.5 * expected, [&] {
        const Vec3 centreInRoom = mat3Of(skewed.world.pose(skewed.links[0]).turn) * uneven.centre;
        return intoAxesOf(mat3Of(hingeAxes), centreInRoom).x;
    });
    CHECK_NEAR(period / expected, 1, 0.01);
}

void testPendulums() {
    testEvenPendulums();
    testUnevenPendulum();
}

void testChainsKeepEnergy() {
    test("hinge: two in a row keep their energy within 1 % for 10 s");
    double farthestOff = 0;
    for (double length : {0.1, 0.3}) {
        for (bool alternatesAxes : {false, true}) {
            for (double angle : {0.0, -1.2}) {
                Chain chain = rodsInARow({0.1, 0.1}, length, alternatesAxes, angle, 0.5);
                const double first = chain.energy();
                const double energyWhenHanging = 0.1 * kGravity * (2 - 2 * length);
                const double energySetFree = first - energyWhenHanging;
                double mostOff = 0;
                for (long i = stepsIn(10); i > 0; --i) {
                    chain.world.step();
                    mostOff = std::max(mostOff, std::fabs(chain.energy() - first) / energySetFree);
                }
                farthestOff = std::max(farthestOff, mostOff);
                CHECK_MSG(mostOff < 0.01,
                          number(mostOff * 100) + " % for " + number(length) + " m from " + number(angle));
            }
        }
    }
    std::printf("      the energy was off by at most %.3f %%\n", farthestOff * 100);
}

struct DoublePendulum {
    double length, kg, inertia;

    struct State {
        double angleA, angleB, speedA, speedB;
    };

    State changeOf(const State& s) const {
        const double cosine = std::cos(s.angleA - s.angleB), sine = std::sin(s.angleA - s.angleB), half = length / 2;
        const double inertiaB = inertia + kg * half * half, inertiaA = inertiaB + kg * length * length;
        const double coupling = kg * length * half * cosine;
        const double weightOnA = kg * kGravity * (half + length) * std::cos(s.angleA);
        const double weightOnB = kg * kGravity * half * std::cos(s.angleB);
        const double torqueA = weightOnA - kg * length * half * sine * s.speedB * s.speedB;
        const double torqueB = weightOnB + kg * length * half * sine * s.speedA * s.speedA;
        const double determinant = inertiaA * inertiaB - coupling * coupling;
        return {s.speedA, s.speedB, (inertiaB * torqueA - coupling * torqueB) / determinant,
                (inertiaA * torqueB - coupling * torqueA) / determinant};
    }
    static State advanced(const State& s, const State& change, double seconds) {
        return {s.angleA + change.angleA * seconds, s.angleB + change.angleB * seconds,
                s.speedA + change.speedA * seconds, s.speedB + change.speedB * seconds};
    }
    State afterRungeKuttaStep(const State& s, double seconds) const {
        const State k1 = changeOf(s), k2 = changeOf(advanced(s, k1, seconds / 2));
        const State k3 = changeOf(advanced(s, k2, seconds / 2)), k4 = changeOf(advanced(s, k3, seconds));
        return advanced(advanced(advanced(advanced(s, k1, seconds / 6), k2, seconds / 3), k3, seconds / 3), k4,
                        seconds / 6);
    }
    Vec3 end(const State& s) const {
        return Vec3{std::cos(s.angleA) + std::cos(s.angleB), 0, -std::sin(s.angleA) - std::sin(s.angleB)} * length;
    }
};

void testDoublePendulum() {
    test("hinge: two in a row move as the equations of the double pendulum say");
    const double kLength = 0.2, kKilograms = 0.1, kStartAngle = 0.3;
    const DoublePendulum formula{kLength, kKilograms, kKilograms * (kLength * kLength + 0.03 * 0.03) / 12};
    DoublePendulum::State state{kStartAngle, kStartAngle, 0, 0};
    Chain chain = rodsInARow({kKilograms, kKilograms}, kLength, false, kStartAngle, 0.5);
    const Vec3 hungAt{0, 0, 1};
    double farthest = 0;
    for (long i = stepsIn(1.5); i > 0; --i) {
        chain.world.step();
        const int kSubsteps = 20;
        for (int k = 0; k < kSubsteps; ++k) state = formula.afterRungeKuttaStep(state, kStep / kSubsteps);
        const Pose pose = chain.world.pose(chain.links[1]);
        const Vec3 end = pose.position + mat3Of(pose.turn).x * kLength - hungAt;
        farthest = std::max(farthest, length(end - formula.end(state)));
    }
    CHECK_MSG(farthest < 0.01 * kLength, "its end was off by " + number(farthest * 1000) + " mm");
}

void testChains() {
    testChainsKeepEnergy();
    testDoublePendulum();
}

struct HingeErrors {
    double openingMetres = 0, tiltRadians = 0;
};

int addBarBelow(World& world) {
    return world.add(bodyOf(box({0.04, 0.3, 0.04}), {{0.15, 0, 0.85}, {}}, {}, Motion::Still));
}

int throwBoxUp(World& world) {
    const Vec3 size{0.05, 0.05, 0.05};
    BodyPlan thrown = bodyOf(box(size), {{0.2, 0, 0.93}, {}});
    thrown.mass = massOfBox(0.5, size, {});
    thrown.velocity = {0, 0, 2};
    return world.add(thrown);
}

void testNoHingeOpens() {
    test("hinge: none opens, whatever hits six links in a row");
    HingeErrors most;
    for (bool alternatesAxes : {false, true}) {
        for (bool falls : {true, false}) {
            Chain chain = rodsInARow({0.1, 0.103, 0.104, 0.079, 0.087, 0.012}, 0.06, alternatesAxes, 0);
            const int other = falls ? addBarBelow(chain.world) : throwBoxUp(chain.world);
            bool isHit = false;
            for (long i = stepsIn(2); i > 0; --i) {
                chain.world.step();
                for (size_t k = 0; k < chain.links.size(); ++k) {
                    isHit |= areTouching(chain.world, chain.links[k], other);
                    most.openingMetres = std::max(most.openingMetres, chain.openingMetres(k));
                    most.tiltRadians = std::max(most.tiltRadians, chain.tiltRadians(k));
                }
            }
            CHECK_MSG(isHit, std::string(alternatesAxes ? "crooked" : "straight") +
                                 (falls ? ", falls" : ", hit by a box"));
        }
    }
    CHECK_MSG(most.openingMetres < 0.0001, "open by " + number(most.openingMetres * 1000) + " mm");
    CHECK_MSG(most.tiltRadians < 0.001, "tilted by " + number(most.tiltRadians) + " radians");
    std::printf("      open by at most %.6f mm\n", most.openingMetres * 1000);
}

void testBallHitsRod() {
    test("hinge: a ball that hits a hanging rod gives it the spin of the formula, and bounces back as fast as it should");
    for (double lever : {0.1, 0.25}) {
        for (double restitution : {0.0, 0.5}) {
            for (double kg : {0.02, 0.2, 2.0}) {
                Chain chain({{0, 0, 1}, {}});
                const Mass rod = massOfBox(0.2, {0.3, 0.02, 0.02}, {0.15, 0, 0});
                chain.hang(rod, {0.3, 0.02, 0.02}, {{}, kHingeAboutY}, {{}, kHingeAboutY}, M_PI / 2);
                BodyPlan thrown = bodyOf(ball({0.02, 0.02, 0.02}), {{-0.0225, 0, 1 - lever}, {}});
                thrown.pieces[0].material.restitution = restitution, thrown.pieces[0].material.friction = 0;
                thrown.mass = Mass{kg, {}, {{1e-4, 0, 0}, {0, 1e-4, 0}, {0, 0, 1e-4}}};
                thrown.velocity = {1, 0, 0};
                const int other = chain.world.add(thrown);
                bool isHit = false;
                for (int i = 0; i < 3; ++i) {
                    chain.world.step();
                    isHit |= areTouching(chain.world, chain.links[0], other);
                }
                CHECK(isHit);
                const double largerRestitution = std::max(restitution, Material{}.restitution);
                const double inertiaWithBall = inertiaAbout(rod, {0, 1, 0}) + kg * lever * lever;
                const double expectedSpin = (1 + largerRestitution) * kg * lever / inertiaWithBall;
                CHECK_NEAR(-chain.world.spin(chain.links[0]).y / expectedSpin, 1, 0.02);
                CHECK_NEAR(expectedSpin * lever - chain.world.velocity(other).x, largerRestitution, 0.02);
            }
        }
    }
}

void testHitChains() {
    testNoHingeOpens();
    testBallHitsRod();
}

void testEndStops() {
    test("hinge: a rod that falls onto its end stop stays there and does not go past it");
    for (bool isUpper : {true, false}) {
        World world(Settings{{0, 0, -kGravity}, false});
        HingePlan hinge;
        hinge.bodyA = world.add(bodyOf(box({0.01, 0.01, 0.01}), {}, {}, Motion::Still));
        hinge.bodyB = world.add(bodyOf(box({0.3, 0.02, 0.02}), {}));
        const double kStop = 0.7;
        hinge.hingeInA.turn = isUpper ? kHingeAboutY : inverseOf(kHingeAboutY);
        hinge.hingeInB = {{-0.15, 0, 0}, hinge.hingeInA.turn};
        hinge.lowest = -kStop, hinge.highest = kStop;
        const int rod = world.addHinge(hinge);
        double farthest = 0;
        for (long i = stepsIn(2); i > 0; --i) {
            world.step();
            farthest = std::max(farthest, std::fabs(world.angle(rod)));
        }
        CHECK_MSG(farthest < kStop + 0.001, "it went to " + number(farthest));
        CHECK_NEAR(world.angle(rod), isUpper ? kStop : -kStop, 0.001);
        CHECK_NEAR(world.turningSpeed(rod), 0, 0.001);
        CHECK_VEC(mat3Of(world.pose(hinge.bodyB).turn).x, (Vec3{std::cos(kStop), 0, -std::sin(kStop)}), 0.001);
    }
}

void testBoxOnHeldPlank() {
    test("hinge: a box that falls onto a plank held by its end stop is not thrown, presses with its weight and falls asleep");
    for (double kg : {0.01, 0.1, 1.0}) {
        World world;
        HingePlan hinge;
        hinge.bodyA = world.add(bodyOf(box({0.02, 0.02, 0.02}), {{0, 0, 0.3}, {}}, {}, Motion::Still));
        hinge.bodyB = world.add(bodyOf(box({0.3, 0.1, 0.02}), {}));
        hinge.hingeInA.turn = kHingeAboutY, hinge.hingeInB = {{-0.16, 0, 0}, kHingeAboutY};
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
        CHECK(areTouching(world, load, hinge.bodyB));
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
}

void testRefusedHinges() {
    test("hinge: one that it cannot hold is refused, and the bodies fall as before");
    World loose;
    const ShapePtr shape = box({0.1, 0.1, 0.1});
    const int lid = loose.add(bodyOf(shape, {{0, 0, 2}, {}}));
    const int still = loose.add(bodyOf(shape, {{1, 0, 1}, {}}, {}, Motion::Still));
    BodyPlan ledPlan = bodyOf(shape, {}, {}, Motion::OnPath);
    ledPlan.path = [](double) { return Pose{{3, 0, 1}, {}}; };
    const int onPath = loose.add(ledPlan), free = loose.add(bodyOf(shape, {{0, 0, 1}, {}}));
    const auto hang = [&](int bodyA, int bodyB) {
        HingePlan plan;
        plan.bodyA = bodyA, plan.bodyB = bodyB;
        return loose.addHinge(plan);
    };
    const int kRefused = -1;
    CHECK(hang(onPath, lid) == kRefused && hang(lid, onPath) == kRefused && hang(lid, still) == kRefused &&
          hang(lid, lid) == kRefused);
    CHECK(hang(still, lid) == 0);
    const bool refusesSecondHinge = hang(still, lid) == kRefused && hang(free, lid) == kRefused;
    CHECK(refusesSecondHinge);
    const int below = loose.add(bodyOf(shape, {}));
    CHECK(hang(free, below) == 1);
    const bool refusesRing = hang(below, free) == kRefused;
    const bool refusesToHangWhatCarries = hang(lid, free) == kRefused;
    CHECK(refusesRing && refusesToHangWhatCarries);
    CHECK(loose.hingeCount() == 2);
    for (int i = 0; i < 24; ++i) loose.step();
    CHECK_VEC(loose.pose(lid).position, (Vec3{1, 0, 1}), 1e-9);
    CHECK_NEAR(loose.pose(free).position.z, 1 - kGravity * 0.1 * 0.1 / 2, 1e-9);
}

void testHingesMoveTheSame() {
    test("hinge: what hangs on hinges moves the same to the last bit, also from a saved state");
    const auto lively = [] {
        Chain chain = rodsInARow({0.1, 0.103, 0.104, 0.079}, 0.06, true, 0);
        chain.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
        for (int i = 0; i < 6; ++i) {
            chain.world.add(bodyOf(box({0.04, 0.05, 0.03}), {{0.02 * i, 0, 0.7 + 0.06 * i}, {}}));
        }
        return chain;
    };
    const auto areBitIdentical = [](const World& a, const World& b) {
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
    CHECK(areBitIdentical(one.world, two.world));
    CHECK(!areBitIdentical(one.world, saved));
    World again = saved;
    for (long i = stepsIn(1.5); i > 0; --i) again.step();
    CHECK(areBitIdentical(one.world, again));
}

void testHingesInTheWorld() {
    testBoxOnHeldPlank();
    testRefusedHinges();
    testHingesMoveTheSame();
}

Motor someMotor() {
    Motor motor;
    motor.volts = 6, motor.torquePerVolt = 0.25, motor.speedPerVolt = 0.7;
    motor.rotorInertia = 0.03;
    motor.drivePerRadian = 25, motor.drivePerRadianPerSecond = 1.5;
    return motor;
}

const double kStallTorque = 1.5, kFreeSpeed = 4.2;

struct Lever {
    static constexpr double kMiddle = 0.1;
    World world;
    Mass mass;
    int rod = 0, hinge = 0;

    Lever(const Motor& motor, double kg, double angle = 0, bool hasWeight = true, bool letsThingsSleep = false)
        : world(Settings{{0, 0, hasWeight ? -kGravity : 0}, letsThingsSleep}),
          mass(massOfBox(kg, {0.2, 0.02, 0.02}, {kMiddle, 0, 0})) {
        const BodyPlan post = bodyOf(box({0.01, 0.01, 0.01}), {}, {}, Motion::Still);
        BodyPlan plan;
        plan.pieces = {{box({0.2, 0.02, 0.02}), {mass.centre, {}}, {}}};
        plan.mass = mass;
        HingePlan hingePlan;
        hingePlan.bodyA = world.add(post);
        hingePlan.bodyB = rod = world.add(plan);
        hingePlan.hingeInA.turn = hingePlan.hingeInB.turn = kHingeAboutY;
        hingePlan.angle = angle, hingePlan.motor = motor;
        hinge = world.addHinge(hingePlan);
    }
    double inertia(const Motor& motor) const { return inertiaAbout(mass, {0, 1, 0}) + motor.rotorInertia; }
    double angle() const {
        const Vec3 along = mat3Of(world.pose(rod).turn).x;
        return std::atan2(-along.z, along.x);
    }
    double weightTorque() const { return mass.kg * -world.settings().gravity.z * mass.centre.x * std::cos(angle()); }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }
};

void testMotorSpeedsUp() {
    test("motor: without load it speeds up as the formula says, to the speed of its voltage");
    for (double volts : {3.0, 6.0, 12.0}) {
        Motor motor = someMotor();
        motor.volts = volts;
        Lever lever(motor, 0.2, 0, false);
        lever.world.setGoal(lever.hinge, {1000, 0});
        const double timeConstant = lever.inertia(motor) / motor.torqueLostPerSpeed();
        const double freeSpeed = volts * motor.speedPerVolt;
        double before = 0, off = 0;
        for (long i = 1; i <= stepsIn(8 * timeConstant); ++i) {
            lever.world.step();
            const double now = lever.angle(), step = std::remainder(now - before, 2 * M_PI);
            before = now;
            const double middleOfStep = (i - 0.5) * kStep;
            const double expected = freeSpeed * (1 - std::exp(-middleOfStep / timeConstant));
            off = std::max(off, std::fabs(step / kStep - expected) / freeSpeed);
        }
        CHECK_MSG(off < 0.01, number(volts) + " V: off by " + number(off * 100) + " %");
        CHECK_NEAR(lever.world.turningSpeed(lever.hinge) / freeSpeed, 1, 0.001);
    }
}

void testMotorTorqueFallsWithSpeed() {
    test("motor: while it lifts all it can, its torque falls with its speed in a straight line");
    for (double maxDrive : {1.0, 0.5}) {
        for (double kg : {0.05, 0.5}) {
            Motor motor = someMotor();
            motor.maxDrive = maxDrive;
            Lever lever(motor, kg, M_PI / 2);
            lever.world.setGoal(lever.hinge, {-1000, 0});
            double lastAngles[3]{M_PI / 2, M_PI / 2, M_PI / 2}, off = 0, fastest = 0;
            const auto& [oldest, middle, newest] = lastAngles;
            for (long i = 1; i <= stepsIn(3); ++i) {
                const double weight = lever.weightTorque();
                lever.world.step();
                lastAngles[0] = lastAngles[1];
                lastAngles[1] = lastAngles[2];
                lastAngles[2] += std::remainder(lever.angle() - lastAngles[2], 2 * M_PI);
                if (i < 3) continue;
                const double speed = (newest - oldest) / (2 * kStep);
                const double acceleration = (newest - 2 * middle + oldest) / (kStep * kStep);
                const double liftingTorque = -(lever.inertia(motor) * acceleration - weight);
                const double expected = kStallTorque * (maxDrive + speed / kFreeSpeed);
                off = std::max(off, std::fabs(liftingTorque - expected) / kStallTorque);
                fastest = std::max(fastest, -speed);
            }
            CHECK_MSG(off < 0.01, "off by " + number(off * 100) + " % of the stall torque");
            CHECK_MSG(fastest > 0.3 * maxDrive * kFreeSpeed, "it only turned with " + number(fastest));
        }
    }
}

void testMotorPower() {
    testMotorSpeedsUp();
    testMotorTorqueFallsWithSpeed();
}

void testMotorSagsUnderLoad() {
    test("motor: under a load it sags by the load through its stiffness, and says what it bears");
    for (double kg : {0.1, 0.4, 0.7}) {
        const Motor motor = someMotor();
        Lever lever(motor, kg);
        lever.run(3);
        const double load = lever.weightTorque();
        CHECK_NEAR(lever.angle() / (load / (motor.stallTorque() * motor.drivePerRadian)), 1, 0.001);
        CHECK_NEAR(-lever.world.motorTorque(lever.hinge) / load, 1, 0.001);
        CHECK_NEAR(-lever.world.drive(lever.hinge) / (load / kStallTorque), 1, 0.001);
        CHECK_NEAR(lever.world.turningSpeed(lever.hinge), 0, 1e-6);
    }
}

void testMotorGivesWay() {
    test("motor: a load above its stall torque makes it give way slowly, until it can hold it again");
    for (double maxDrive : {1.0, 0.5}) {
        for (double loadPerStallTorque : {1.1, 1.5, 3.0}) {
            Motor motor = someMotor();
            motor.maxDrive = maxDrive;
            const double stallTorque = kStallTorque * maxDrive;
            Lever lever(motor, loadPerStallTorque * stallTorque / (kGravity * Lever::kMiddle));
            const Goal outOfReach{-1, 0};
            lever.world.setGoal(lever.hinge, outOfReach);
            double fastest = 0, before = 0;
            for (long i = stepsIn(20); i > 0; --i) {
                lever.world.step();
                fastest = std::max(fastest, (lever.angle() - before) / kStep);
                before = lever.angle();
            }
            const double limit = kFreeSpeed * maxDrive * (loadPerStallTorque - 1);
            CHECK_MSG(fastest < limit && fastest > 0.2 * limit, number(fastest) + " of " + number(limit));
            CHECK_NEAR(lever.angle(), std::acos(1 / loadPerStallTorque), 0.02);
            CHECK_NEAR(std::fabs(lever.world.drive(lever.hinge)), maxDrive, 0.02);
        }
    }
}

void testMotorWithoutPower() {
    test("motor: without power the rod sinks until it hangs, no faster than the motor lets it");
    Motor dead = someMotor();
    dead.volts = 0;
    Lever sinking(dead, 0.4);
    double fastest = 0, before = 0;
    for (long i = stepsIn(6); i > 0; --i) {
        sinking.world.step();
        fastest = std::max(fastest, (sinking.angle() - before) / kStep);
        before = sinking.angle();
    }
    const double limit = sinking.mass.kg * kGravity * Lever::kMiddle / dead.torqueLostPerSpeed();
    CHECK_MSG(fastest < limit && fastest > 0.4 * limit, number(fastest) + " of " + number(limit));
    CHECK_NEAR(sinking.angle(), M_PI / 2, 0.01);
    CHECK_NEAR(sinking.world.motorTorque(sinking.hinge), 0, 0.01);
}

void testMotorPressesOnWall() {
    test("motor: it presses with its torque on what it cannot move, and stands still there");
    for (double maxDrive : {1.0, 0.5}) {
        Motor motor = someMotor();
        motor.maxDrive = maxDrive;
        Lever lever(motor, 0.2, 0, false);
        Material smooth;
        smooth.friction = 0;
        const int wall = lever.world.add(bodyOf(box({0.04, 0.1, 0.04}), {{0.15, 0, -0.05}, {}}, smooth, Motion::Still));
        lever.world.setGoal(lever.hinge, {1, 0});
        lever.run(2);
        CHECK(areTouching(lever.world, lever.rod, wall));
        double turning = 0;
        for (const Touch& touch : lever.world.touches()) {
            turning += touch.forceNewtons * std::fabs(cross(touch.point, touch.normal).y);
        }
        CHECK_NEAR(turning / (kStallTorque * maxDrive), 1, 0.01);
        CHECK_NEAR(lever.world.turningSpeed(lever.hinge), 0, 1e-4);
        CHECK_NEAR(lever.world.pose(lever.rod).position.z, 0, 1e-9);
        CHECK_MSG(lever.angle() > 0 && lever.angle() < 0.2, number(lever.angle()));
    }
}

void testMotorLoads() {
    testMotorSagsUnderLoad();
    testMotorGivesWay();
    testMotorWithoutPower();
    testMotorPressesOnWall();
}

void testMotorReachesGoal() {
    test("motor: it goes to a new goal without swinging, and stays there");
    for (double kg : {0.01, 0.2, 0.5}) {
        const Motor motor = someMotor();
        Lever lever(motor, kg, 0, false);
        lever.world.setGoal(lever.hinge, {0.8, 0});
        double farthest = 0;
        for (long i = stepsIn(3); i > 0; --i) {
            lever.world.step();
            farthest = std::max(farthest, lever.angle());
        }
        CHECK_MSG(farthest < 0.8 + 0.02, "it went to " + number(farthest));
        CHECK_NEAR(lever.angle(), 0.8, 0.001);
    }
}

void testMotorFollowsGoal() {
    test("motor: a goal that moves evenly is behind by no more than the speed needs");
    const Motor motor = someMotor();
    Lever lever(motor, 0.2, 0, false);
    const double speed = 1.5;
    lever.world.setGoal(lever.hinge, {0, speed});
    lever.run(1.5);
    const double expectedLag = speed / kFreeSpeed / motor.drivePerRadian;
    CHECK_NEAR((speed * 1.5 - lever.angle()) / expectedLag, 1, 0.02);
}

void testMotorSleepsAndWakes() {
    test("motor: an arm that has come to rest sleeps, and a new goal or motor wakes it");
    const Motor motor = someMotor();
    Lever sleepy(motor, 0.2, 0, true, true);
    sleepy.run(3);
    CHECK(sleepy.world.isAsleep(sleepy.rod));
    const double rested = sleepy.angle();
    const Goal sameAsBefore{0, 0};
    sleepy.world.setGoal(sleepy.hinge, sameAsBefore);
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
    CHECK_NEAR(sleepy.angle(), M_PI / 2, 0.05);
}

void testMotorGoals() {
    testMotorReachesGoal();
    testMotorFollowsGoal();
    testMotorSleepsAndWakes();
}

struct PressingLever {
    static constexpr double kGoal = 1;
    Lever lever;
    int wall = 0;
    long overloadedSteps = 0;

    PressingLever(const Motor& motor, bool letsThingsSleep) : lever(motor, 0.2, 0, false, letsThingsSleep) {
        wall = lever.world.add(bodyOf(box({0.04, 0.1, 0.04}), {{0.15, 0, -0.031}, {}}, {}, Motion::Still));
        lever.world.setGoal(lever.hinge, {kGoal, 0});
    }
    double drive() const { return lever.world.drive(lever.hinge); }
    bool isProtected() const { return lever.world.isProtected(lever.hinge); }
    double wallNewtons() const {
        double newtons = 0;
        for (const Touch& touch : lever.world.touches()) newtons += touch.forceNewtons;
        return newtons;
    }
    void moveGoal(double degrees) { lever.world.setGoal(lever.hinge, {kGoal + degrees * kRadiansPerDegree, 0}); }
    void run(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) step();
    }
    void step() {
        lever.world.step();
        if (std::fabs(drive()) > 0.8) ++overloadedSteps;
    }
    double secondsUntilProtected(double mostSeconds) {
        for (long i = 1; i <= stepsIn(mostSeconds); ++i) {
            step();
            if (isProtected()) return i * kStep;
        }
        return mostSeconds;
    }
};

Motor protectedMotor(double driveLeft, double fallSeconds = 0) {
    Motor motor = someMotor();
    motor.protection = OverloadProtection{};
    motor.protection->driveLeft = driveLeft;
    motor.protection->fallSeconds = fallSeconds;
    return motor;
}

void testOverloadedMotorLetsGo() {
    test("motor: overloaded for 2 s it protects itself and presses with the share that is left, also when it was asleep");
    for (bool letsThingsSleep : {false, true}) {
        for (double driveLeft : {0.25, 0.2, 0.0}) {
            PressingLever pressing(protectedMotor(driveLeft), letsThingsSleep);
            const World& world = pressing.lever.world;
            pressing.run(1.9);
            const double before = pressing.wallNewtons();
            CHECK_NEAR(pressing.drive(), 1, 1e-9);
            CHECK(!pressing.isProtected() && world.isAsleep(pressing.lever.rod) == letsThingsSleep);
            CHECK_NEAR(1.9 + pressing.secondsUntilProtected(1), 2, 0.05);
            CHECK_MSG(pressing.overloadedSteps == stepsIn(2), number(pressing.overloadedSteps) + " steps");
            CHECK(!world.isAsleep(pressing.lever.rod));
            CHECK_MSG(pressing.drive() <= driveLeft + 1e-9, number(pressing.drive()));
            pressing.lever.run(3);
            CHECK(world.isAsleep(pressing.lever.rod) == letsThingsSleep);
            CHECK_NEAR(pressing.wallNewtons() / before, driveLeft, 0.02);
        }
    }
}

void testProtectedMotorWaitsForNewGoal() {
    test("motor: once it has protected itself, only a goal that moved by more than 1.25 degrees gives it its full force back");
    for (bool letsThingsSleep : {false, true}) {
        PressingLever pressing(protectedMotor(0.2), letsThingsSleep);
        pressing.lever.run(4);
        for (double degrees : {1.2, -1.2, 1.24, -1.24}) {
            pressing.moveGoal(degrees);
            pressing.lever.world.step();
            CHECK(pressing.isProtected());
            pressing.lever.run(3);
            CHECK(pressing.isProtected());
            CHECK_NEAR(pressing.drive(), 0.2, 1e-9);
        }
        pressing.moveGoal(1.26);
        pressing.lever.run(1);
        CHECK(!pressing.isProtected());
        CHECK_NEAR(pressing.drive(), 1, 1e-9);
        CHECK_NEAR(1 + pressing.secondsUntilProtected(2), 2, 0.05);
    }
}

void testProtectionFallsSlowly() {
    test("motor: its force falls in the time that is set, evenly and in full");
    for (double fallSeconds : {0.1, 1.0}) {
        PressingLever pressing(protectedMotor(0.2, fallSeconds), true);
        pressing.lever.run(1.9);
        double newtons = pressing.wallNewtons();
        pressing.secondsUntilProtected(1);
        double off = 0, mostRise = pressing.wallNewtons() - newtons;
        newtons = pressing.wallNewtons();
        for (double seconds = kStep; seconds < 1.5 * fallSeconds; seconds += kStep) {
            const double expected = 1 - 0.8 * std::min(1.0, seconds / fallSeconds);
            off = std::max(off, std::fabs(pressing.drive() - expected));
            pressing.lever.run(kStep);
            mostRise = std::max(mostRise, pressing.wallNewtons() - newtons);
            newtons = pressing.wallNewtons();
        }
        CHECK_MSG(mostRise < 1e-3, number(mostRise) + " N more in one step");
        CHECK_MSG(off < 0.8 * 1.01 * kStep / fallSeconds, number(off));
        CHECK_NEAR(pressing.drive(), 0.2, 1e-9);
    }
}

void testProtectionNeedsLongOverload() {
    test("motor: it does not protect itself under a load that it can bear, nor when it is overloaded only for a while");
    for (double share : {0.75, 0.85}) {
        Lever loaded(protectedMotor(0.2), share * kStallTorque / (kGravity * Lever::kMiddle));
        loaded.run(1.9);
        CHECK(!loaded.world.isProtected(loaded.hinge));
        loaded.run(3);
        CHECK(loaded.world.isProtected(loaded.hinge) == (share > 0.8));
    }
    for (double maxDrive : {0.8, 0.801}) {
        Motor motor = protectedMotor(0.2);
        motor.maxDrive = maxDrive;
        PressingLever pressing(motor, false);
        pressing.lever.run(3);
        CHECK_MSG(pressing.isProtected() == (maxDrive > 0.8), number(maxDrive));
    }
    Motor weaker = protectedMotor(0.2);
    weaker.maxDrive = 0.7;
    PressingLever pressing(protectedMotor(0.2), false);
    for (int i = 0; i < 5; ++i) {
        pressing.lever.run(1.7);
        CHECK(!pressing.isProtected());
        pressing.lever.world.setMotor(pressing.lever.hinge, weaker);
        pressing.lever.run(0.2);
        pressing.lever.world.setMotor(pressing.lever.hinge, protectedMotor(0.2));
    }
}

void testNewGoalStartsClockAgain() {
    test("motor: a goal that comes while it is overloaded gives it another 2 s, so it goes there with all its force");
    for (long stepsBefore = stepsIn(2) - 24; stepsBefore <= stepsIn(2) + 2; ++stepsBefore) {
        for (double driveLeft : {0.2, 0.0}) {
            PressingLever pressing(protectedMotor(driveLeft), true);
            for (long i = 0; i < stepsBefore; ++i) pressing.lever.world.step();
            pressing.lever.world.setGoal(pressing.lever.hinge, {-1, 0});
            bool wasProtected = false;
            for (long i = 0; i < stepsIn(1.9); ++i) {
                pressing.lever.world.step();
                wasProtected = wasProtected || pressing.isProtected();
            }
            CHECK_MSG(!wasProtected, number(stepsBefore) + " steps before the new goal");
            CHECK_NEAR(pressing.lever.angle(), -1, 0.05);
        }
    }
}

void testSmoothNewGoalStartsClockAgain() {
    test("motor: a new goal that comes smoothly, fast or slowly, gives it another 2 s as well, whenever it comes");
    for (double moveSeconds : {0.25, 0.5, 1.0}) {
        for (double degrees : {1.5, 2.0, -2.0, 6.0}) {
            for (long stepsBefore = 240; stepsBefore <= 520; stepsBefore += 7) {
                PressingLever pressing(protectedMotor(0.2), true);
                for (long i = 0; i < stepsBefore; ++i) pressing.lever.world.step();
                const double secondsUntilNew = moveSeconds * 1.25 / std::fabs(degrees);
                const bool isNewInTime = stepsBefore * kStep + secondsUntilNew < 1.98;
                double least = 1;
                for (long i = 1; i <= stepsIn(moveSeconds + 1.9); ++i) {
                    pressing.moveGoal(degrees * std::min(1.0, i * kStep / moveSeconds));
                    pressing.lever.world.step();
                    if (isNewInTime || i > stepsIn(moveSeconds)) least = std::min(least, pressing.drive());
                }
                const std::string what = number(degrees) + " degrees in " + number(moveSeconds) + " s after " + number(stepsBefore) + " steps";
                CHECK_MSG(least > 1 - 1e-9, what + ": " + number(least));
                CHECK_MSG(std::fabs(1.9 + pressing.secondsUntilProtected(1) - 2) < 0.02, what);
            }
        }
    }
}

void testProtectionWhileGoalCreeps() {
    test("motor: while its goal creeps on it does not switch on and off, and once the goal stands still it lets go after 2 s");
    for (double degreesPerSecond : {0.1, 0.3, 0.7, 5.0}) {
        PressingLever pressing(protectedMotor(0.2), true);
        int changes = 0;
        for (long i = 0; i < stepsIn(20); ++i) {
            const bool before = pressing.isProtected();
            pressing.moveGoal(degreesPerSecond * i * kStep);
            pressing.lever.world.step();
            changes += pressing.isProtected() != before;
        }
        CHECK_MSG(changes <= 2, number(degreesPerSecond) + " degrees per second: " + number(changes) + " changes");
        CHECK(!pressing.isProtected());
        CHECK_NEAR(pressing.secondsUntilProtected(3), 2, 0.02);
    }
}

void testProtectionDoesNotFlutter() {
    test("motor: it does not switch on and off while its goal stands still or shakes by 1.2 degrees, once it has come there");
    const int kPhases = 8;
    const double kComesFromDegrees = 6, kComesInSeconds = 0.25;
    for (double shakesPerSecond : {0.0, 0.1, 1.0, 5.0}) {
        for (int phase = 0; phase < kPhases; ++phase) {
            PressingLever pressing(protectedMotor(0.2), true);
            int changes = 0;
            for (long i = 0; i < stepsIn(20); ++i) {
                const bool before = pressing.isProtected();
                const double turns = shakesPerSecond * i * kStep + static_cast<double>(phase) / kPhases;
                const double stillToGo = std::max(0.0, 1 - i * kStep / kComesInSeconds);
                pressing.moveGoal(0.6 * std::sin(2 * M_PI * turns) - kComesFromDegrees * stillToGo);
                pressing.lever.world.step();
                changes += pressing.isProtected() != before;
            }
            CHECK_MSG(changes == 1, number(shakesPerSecond) + " shakes per second: " + number(changes) + " changes");
        }
    }
}

void testProtectionSwitchedOff() {
    test("motor: without protection it presses with all it has for as long as it likes, and taking the protection away frees it");
    PressingLever unprotected(someMotor(), true);
    unprotected.lever.run(10);
    CHECK(!unprotected.isProtected());
    CHECK_NEAR(unprotected.drive(), 1, 1e-9);

    PressingLever pressing(protectedMotor(0.2), true);
    pressing.lever.run(4);
    CHECK(pressing.isProtected());
    pressing.lever.world.setMotor(pressing.lever.hinge, someMotor());
    pressing.lever.run(4);
    CHECK(!pressing.isProtected());
    CHECK_NEAR(pressing.drive(), 1, 1e-9);

    test("motor: protection that never acts changes no motion, to the last bit");
    const auto swing = [](const Motor& motor) {
        Lever lever(motor, 0.4);
        std::vector<double> all;
        for (long i = 0; i < stepsIn(6); ++i) {
            lever.world.setGoal(lever.hinge, {std::sin(i * kStep * 3), 0});
            lever.world.step();
            CHECK(!lever.world.isProtected(lever.hinge));
            all.insert(all.end(), {lever.angle(), lever.world.turningSpeed(lever.hinge), lever.world.drive(lever.hinge)});
        }
        return all;
    };
    CHECK(swing(someMotor()) == swing(protectedMotor(0.2)));
}

void testProtectedMotorPutElsewhere() {
    test("motor: put somewhere else it has its full force again");
    PressingLever pressing(protectedMotor(0.2), false);
    pressing.lever.run(3);
    CHECK(pressing.isProtected());
    pressing.lever.world.putAt(pressing.lever.hinge, 0);
    CHECK(!pressing.isProtected());
    pressing.moveGoal(0);
    pressing.lever.world.step();
    CHECK_NEAR(pressing.drive(), 1, 1e-9);
}

void testProtectionChangedWhileItActs() {
    test("motor: once it has let go, a slower fall set afterwards does not give it any force back");
    for (long stepsAfter : {1, 6, 24, 480}) {
        PressingLever pressing(protectedMotor(0.2), true);
        pressing.secondsUntilProtected(3);
        for (long i = 0; i < stepsAfter; ++i) pressing.lever.world.step();
        pressing.lever.world.setMotor(pressing.lever.hinge, protectedMotor(0.2, 1));
        double most = 0;
        for (long i = 0; i < stepsIn(1.5); ++i) {
            pressing.lever.world.step();
            most = std::max(most, std::fabs(pressing.drive()));
        }
        CHECK_MSG(most <= 0.2 + 1e-9, number(most));
    }
}

void testProtectionAsItComes() {
    test("motor: with nothing else set, protection lets go to 20 % at once, as the makers' sheets say");
    Motor motor = someMotor();
    motor.protection = OverloadProtection{};
    PressingLever pressing(motor, true);
    CHECK_NEAR(pressing.secondsUntilProtected(3), 2, 0.1);
    CHECK_NEAR(pressing.drive(), 0.2, 1e-9);
}

void testMotorProtection() {
    testOverloadedMotorLetsGo();
    testProtectedMotorWaitsForNewGoal();
    testProtectionFallsSlowly();
    testProtectionNeedsLongOverload();
    testNewGoalStartsClockAgain();
    testSmoothNewGoalStartsClockAgain();
    testProtectionWhileGoalCreeps();
    testProtectionDoesNotFlutter();
    testProtectionSwitchedOff();
    testProtectedMotorPutElsewhere();
    testProtectionChangedWhileItActs();
    testProtectionAsItComes();
}

struct Sweeper {
    Chain chain{{{0, 0, 0.0155}, {}}};

    explicit Sweeper(bool isOnPath) {
        for (int i = 0; i < 2; ++i) {
            const Mass mass = massOfBox(0.1, {0.2, 0.02, 0.03}, {0.1, 0, 0});
            chain.hang(mass, {0.19, 0.02, 0.03}, {{i ? 0.2 : 0, 0, 0}, {}}, {});
            chain.world.setMotor(chain.hinges[i], someMotor());
            chain.world.setOnPath(chain.hinges[i], isOnPath);
        }
        chain.world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
    }
    int add(double kg, Vec3 at, Motion motion = Motion::Free) {
        const double kSide = 0.04, kVolume = 6.4e-5;
        return chain.world.add(bodyOf(box({kSide, kSide, kSide}), {at, {}}, {kg / kVolume, 0.3, 0, 0}, motion));
    }
    static double goalAngle(double seconds) { return 0.3 * (1 - std::cos(seconds * M_PI / 2)); }
    double farthestFromGoalDuring(double seconds) {
        double farthest = 0;
        for (long i = stepsIn(seconds); i > 0; --i) {
            const double now = chain.world.seconds();
            const double goalNow = goalAngle(now), goalNext = goalAngle(now + kStep);
            for (int hinge : chain.hinges) chain.world.setGoal(hinge, {goalNow, (goalNext - goalNow) / kStep});
            chain.world.step();
            for (int hinge : chain.hinges) {
                farthest = std::max(farthest, std::fabs(chain.world.angle(hinge) - goalNext));
            }
        }
        return farthest;
    }
};

void testHingeOnPath() {
    test("hinge: one on a path turns just as its goal, whatever it pushes, and no motor does anything");
    Sweeper onPath(true);
    World& world = onPath.chain.world;
    const int light = onPath.add(0.02, {0.3, 0.06, 0.02}), heavy = onPath.add(5, {0.2, 0.08, 0.02});
    const int anchored = onPath.add(1, {0.1, 0.08, 0.02}, Motion::Still);
    const double off = onPath.farthestFromGoalDuring(2);
    CHECK_MSG(off < 1e-5, number(off));
    CHECK(world.pose(light).position.y > 0.1 && world.pose(heavy).position.y > 0.12);
    const bool anchoredStayedPut = world.pose(anchored).position.y == 0.08;
    CHECK(anchoredStayedPut);
    CHECK(world.drive(onPath.chain.hinges[0]) == 0 && world.motorTorque(onPath.chain.hinges[0]) == 0);
    for (int i = 0; i < 2; ++i) CHECK_NEAR(onPath.chain.openingMetres(i), 0, 1e-9);
}

void testMotorIsStoppedByAnchored() {
    test("hinge: with a motor instead, the anchored box stops it");
    Sweeper driven(false);
    driven.add(1, {0.1, 0.08, 0.02}, Motion::Still);
    CHECK(driven.farthestFromGoalDuring(2) > 0.1);
    const double shoulderAngle = driven.chain.world.angle(driven.chain.hinges[0]);
    CHECK_MSG(shoulderAngle < 0.5, number(shoulderAngle));
}

void testPressedAgainstWallByPath() {
    test("hinge: what one on a path presses against a wall is not thrown");
    Sweeper pressing(true);
    const int pressed = pressing.add(0.05, {0.3, 0.05, 0.02});
    pressing.chain.world.add(bodyOf(box({0.6, 0.04, 0.2}), {{0.2, 0.12, 0.1}, {}}, {}, Motion::Still));
    double fastest = 0, farthest = 0;
    while (pressing.chain.world.seconds() < 4) {
        farthest = std::max(farthest, pressing.farthestFromGoalDuring(kStep));
        fastest = std::max(fastest, length(pressing.chain.world.velocity(pressed)));
    }
    CHECK_MSG(farthest < 1e-5, number(farthest));
    CHECK_MSG(fastest < 2, number(fastest));
}

void testMotorAfterPath() {
    test("hinge: off its path its motor has it again, from where it is");
    Sweeper freed(true);
    freed.add(5, {0.2, 0.08, 0.02});
    freed.farthestFromGoalDuring(1.5);
    const int shoulder = freed.chain.hinges[0];
    World& world = freed.chain.world;
    const double before = world.angle(shoulder), speed = world.turningSpeed(shoulder);
    for (int hinge : freed.chain.hinges) world.setOnPath(hinge, false);
    world.step();
    CHECK_NEAR(world.angle(shoulder), before + speed * kStep, 5e-4);
    CHECK(freed.farthestFromGoalDuring(2) > 1e-3 && world.drive(shoulder) != 0);
}

void testPutHinge() {
    test("hinge: put somewhere else it is there at once and at rest, and has touched nothing on the way");
    Sweeper put(false);
    const int between = put.add(0.02, {0.3, 0.1, 0.02});
    const double kPutAt = 1.2;
    const int shoulder = put.chain.hinges[0];
    World& world = put.chain.world;
    world.putAt(shoulder, kPutAt);
    CHECK(world.angle(shoulder) == kPutAt && world.angleBefore(shoulder) == kPutAt);
    const Vec3 elbow{0.2 * std::cos(kPutAt), 0.2 * std::sin(kPutAt), 0.0155};
    CHECK_VEC(world.pose(put.chain.links[1]).position, elbow, 1e-12);
    put.chain.run(1);
    CHECK_NEAR(world.angle(shoulder), kPutAt, 1e-6);
    CHECK_VEC(world.pose(between).position, (Vec3{0.3, 0.1, 0.02}), 1e-4);
}

void testHingePaths() {
    testHingeOnPath();
    testMotorIsStoppedByAnchored();
    testPressedAgainstWallByPath();
    testMotorAfterPath();
    testPutHinge();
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
    testMotorProtection();
    testHingePaths();
}
