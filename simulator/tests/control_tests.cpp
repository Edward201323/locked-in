#include "control_tests.h"

#include <algorithm>
#include <complex>
#include <string>
#include <utility>
#include <vector>

#include "arm_uses.h"
#include "physics/control.h"

namespace {
using namespace physics;
using physics::Material;
using physics::Pose;

const double kDegree = kRadiansPerDegree;
const double kRelativeTolerance = 0.05;
const Settings kAlwaysAwake{{0, 0, -kGravity}, false}, kMayFallAsleep{{0, 0, -kGravity}, true};
const Settings kWeightless{{}, false};

struct ControlCase {
    const char* name;
    ControlKind kind;
    double size, resistance;
    ControlForm form;
    Control plan;

    std::string where() const {
        return std::string(name) + " " + number(size * 1000) + " mm, " + number(resistance) + ": ";
    }
};

const std::pair<const char*, ControlKind> kControlKinds[]{
    {"button", ControlKind::Button}, {"switch", ControlKind::Switch}, {"knob", ControlKind::Knob}};

ControlCase controlCase(ControlKind kind, double size, double resistance, const PartMaterial& material = kPlastic) {
    const char* const name = kControlKinds[static_cast<int>(kind)].first;
    const ControlForm form = formOf(kind, size);
    return {name, kind, size, resistance, form, control(form, physicsOf(material), resistance)};
}

std::vector<ControlCase> everySizeAndResistance(ControlKind kind, const PartMaterial& material = kPlastic) {
    const ControlRange sizes = sizesOf(kind), resistances = resistancesOf(kind);
    std::vector<ControlCase> all;
    for (double size : {sizes.least, sizes.common, sizes.most}) {
        for (double resistance : {resistances.least, resistances.common, resistances.most}) {
            all.push_back(controlCase(kind, size, resistance, material));
        }
    }
    return all;
}

void run(World& world, double seconds) {
    for (long i = stepsIn(seconds); i > 0; --i) world.step();
}

double degreesFromUpright(const Pose& pose) { return std::acos(std::min(mat3Of(pose.turn).z.z, 1.0)) / kDegree; }

double angleFromPoses(const World& world, const ControlInWorld& thing, const ControlForm& form) {
    const Pose base = world.pose(thing.base) * form.hinge, moving = world.pose(thing.moving) * form.hinge;
    if (form.slides) return dot(moving.position - base.position, mat3Of(base.turn).z);
    const Quat turn = (inverseOf(base) * moving).turn;
    const double angle = 2 * std::atan2(turn.z, turn.w);
    if (angle < form.lowest - 1) return angle + 2 * M_PI;
    if (angle > form.highest + 1) return angle - 2 * M_PI;
    return angle;
}

double positionOnSpring(double mass, double damping, double stiffness, double force, double start, double seconds) {
    const std::complex<double> root = std::sqrt(std::complex<double>(damping * damping - 4 * mass * stiffness));
    const std::complex<double> rateA = (-damping + root) / (2 * mass), rateB = (-damping - root) / (2 * mass);
    const std::complex<double> decayA = std::exp(rateA * seconds), decayB = std::exp(rateB * seconds);
    const double rest = force / stiffness;
    return rest + ((start - rest) * (rateA * decayB - rateB * decayA) / (rateA - rateB)).real();
}

Mass massWithEvenInertia(double kg, double inertia, Vec3 centre = {}) {
    return {kg, centre, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
}

Motor constantForceMotor(double force) {
    Motor motor;
    motor.volts = std::fabs(force);
    motor.torquePerVolt = 1;
    motor.speedPerVolt = 1e9;
    motor.drivePerRadian = 1e6;
    return motor;
}

const double kFingerKg = 0.4;

void addPushingFinger(World& world, Vec3 from, Vec3 direction, double side, double force, double friction = 0.4) {
    const Vec3 z = normalize(direction), notAlongZ = std::fabs(z.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    const Vec3 x = normalize(cross(notAlongZ, z));
    const Pose rail{from, quatOf({x, cross(z, x), z})};
    BodyPlan post = bodyOf(box({0.001, 0.001, 0.001}), {{0, 0, 5}, {}});
    post.motion = Motion::Still;
    Material material = physicsOf(kPlastic);
    material.friction = friction;
    BodyPlan finger = bodyOf(box({side, side, side}), rail, material);
    finger.mass = massWithEvenInertia(kFingerKg, kFingerKg * side * side / 6);
    HingePlan slide;
    slide.bodyA = world.add(post);
    slide.bodyB = world.add(finger);
    slide.hingeInA = inverseOf(post.pose) * rail;
    slide.slides = true;
    slide.motor = constantForceMotor(force);
    const int hinge = world.addHinge(slide);
    world.setGoal(hinge, {force < 0 ? -1.0 : 1.0, 0});
}

struct SpringCase {
    const char* name;
    double hertz, dampingRatio, seconds;
    bool isPushedAway;
};

void checkSpring(bool slides, const SpringCase& spring) {
    const double kMass = 0.05, kSide = 0.02, kStart = 0.01;
    BodyPlan post = bodyOf(box({0.01, 0.01, 0.01}), {{0, 0, 1}, {}});
    post.motion = Motion::Still;
    BodyPlan weight = bodyOf(box({kSide, kSide, kSide}), {});
    const double inertia = slides ? kMass : kMass * kSide * kSide / 6;
    weight.mass = massWithEvenInertia(kMass, inertia);
    const double angularFrequency = 2 * M_PI * spring.hertz;
    const double stiffness = inertia * angularFrequency * angularFrequency * (spring.isPushedAway ? -1 : 1);
    const double damping = 2 * spring.dampingRatio * inertia * angularFrequency;
    const double rest = spring.isPushedAway ? 0 : 0.002;

    World world(kWeightless);
    HingePlan plan;
    plan.bodyA = world.add(post);
    plan.bodyB = world.add(weight);
    plan.slides = slides;
    plan.angle = kStart;
    plan.spring.push = stiffness * rest;
    plan.spring.perAngle = -stiffness;
    plan.friction.perSpeed = damping;
    const int hinge = world.addHinge(plan);
    double farthestOff = 0, farthest = 0;
    for (long i = stepsIn(spring.seconds); i > 0; --i) {
        world.step();
        const double seconds = world.seconds();
        const double expected = positionOnSpring(inertia, damping, stiffness, stiffness * rest, kStart, seconds);
        farthestOff = std::max(farthestOff, std::fabs(world.angle(hinge) - expected));
        farthest = std::max(farthest, std::fabs(expected - rest));
    }
    farthest = std::max(farthest, kStart - rest);
    std::printf("      %-5s %-21s off by at most %.2f %% of its way\n", slides ? "slide" : "hinge", spring.name,
                farthestOff / farthest * 100);
    CHECK_MSG(farthestOff < 0.02 * farthest, std::string(spring.name) + ": " + number(farthestOff / farthest));
}

void testSprings() {
    test("control: a weight on a spring swings, creeps back and runs away as the formulas say");
    const SpringCase springs[]{{"swings", 3, 0, 5, false},
                               {"swings fast", 15, 0, 0.3, false},
                               {"swings less and less", 10, 0.1, 1, false},
                               {"creeps back", 10, 5, 0.5, false},
                               {"runs away", 5, 0, 0.1, true},
                               {"creeps away", 20, 5, 0.05, true}};
    for (const bool slides : {true, false}) {
        for (const SpringCase& spring : springs) checkSpring(slides, spring);
    }
}

void checkShapeOpenBy(const ControlCase& each, double share) {
    const ControlForm& form = each.form;
    const double angle = angleAt(form, share), topOfBase = form.base.at.position.z + form.base.size.z / 2;
    World world(kWeightless);
    const Pose stands{{0.1, 0.2, 0.3}, turnAlong({0, 0, 0.4})};
    const ControlInWorld thing = addControl(world, each.plan, stands, Motion::Still, share);
    CHECK_NEAR(world.angle(thing.hinge), angle, 1e-12);
    CHECK_NEAR(angleFromPoses(world, thing, form), angle, 1e-9);
    CHECK_NEAR(shareOf(form, world.angle(thing.hinge)), share, 1e-9);
    const Pose expected = world.pose(thing.base) * movingAt(form, angle);
    CHECK(length(expected.position - world.pose(thing.moving).position) < 1e-9);
    const Pose touch = movingAt(form, angle) * form.touch;
    CHECK_MSG(touch.position.z > topOfBase + 0.0029, each.where() + number(touch.position.z - topOfBase));
}

void testShapesOfControls() {
    test("control: each is as large as asked, its two pieces stay apart from what it stands on, and it says how far "
         "it is");
    for (const auto& [name, kind] : kControlKinds) {
        for (const ControlCase& each : everySizeAndResistance(kind)) {
            const ControlForm& form = each.form;
            CHECK(form.moving.size.x >= 0.005 - 1e-12 && form.moving.size.z >= 0.005 - 0.0001);
            for (double share : {0.0, 0.5, 1.0}) checkShapeOpenBy(each, share);
            CHECK(!isOn(form, form.lowest) && isOn(form, form.highest));
        }
    }
}

void testButtonForce() {
    test("control: a finger that presses with a known force pushes a button as deep as its spring says, within 5 %");
    const double kFingerSide = 0.01, fingerWeight = kFingerKg * kGravity;
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const ControlCase& each : everySizeAndResistance(ControlKind::Button, material)) {
            const double preload = each.resistance / 2, stiffness = preload / each.form.turnsOnAbove;
            for (double share : {0.45, 0.6, 0.8, 0.97, 1.03, 1.2, 2.0}) {
                World world(kAlwaysAwake);
                const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still);
                const double force = share * each.resistance;
                const Vec3 above = each.form.touch.position + Vec3{0, 0, kFingerSide / 2 + 0.0005};
                addPushingFinger(world, above, {0, 0, -1}, kFingerSide, force - fingerWeight);
                run(world, 1.5);
                const double expected = std::clamp((force - preload) / stiffness, 0.0, each.form.highest);
                const double depth = angleFromPoses(world, thing, each.form);
                farthestOff = std::max(farthestOff, std::fabs(depth - expected) / each.form.highest);
                CHECK_MSG(std::fabs(depth - expected) < kRelativeTolerance * each.form.highest,
                          each.where() + number(share) + ": " + number(depth * 1000) + " mm, not " +
                              number(expected * 1000));
                CHECK_MSG(isOn(each.form, world.angle(thing.hinge)) == (share > 1),
                          each.where() + "on at " + number(share));
            }
        }
    }
    std::printf("      off by at most %.2f %% of the way down\n", farthestOff * 100);
}

void testButtonSpringsBack() {
    test("control: let go, a button springs back as the formula says, within 5 % of its way at every step");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const ControlCase& each : everySizeAndResistance(ControlKind::Button, material)) {
            World world(kAlwaysAwake);
            const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still, 1);
            const HingePlan& hinge = each.plan.hinge;
            const double mass = world.massKg(thing.moving), pushesUp = -hinge.spring.push - mass * kGravity;
            const double damping = hinge.friction.perSpeed, stiffness = -hinge.spring.perAngle;
            double off = 0, backAt = -1;
            for (long i = stepsIn(0.5); i > 0; --i) {
                world.step();
                double expected = 0;
                if (backAt < 0) {
                    expected = std::max(0.0, positionOnSpring(mass, damping, stiffness, -pushesUp, each.form.highest,
                                                              world.seconds()));
                    if (expected == 0) backAt = world.seconds();
                }
                off = std::max(off, std::fabs(angleFromPoses(world, thing, each.form) - expected) / each.form.highest);
            }
            if (each.size == sizesOf(each.kind).common) {
                std::printf("      %s, %s %.0f ms until it is back, off by %.2f %%\n", material.name,
                            each.where().c_str(), backAt * 1000, off * 100);
            }
            farthestOff = std::max(farthestOff, off);
            CHECK_MSG(off < kRelativeTolerance, each.where() + number(off));
            CHECK_MSG(std::fabs(angleFromPoses(world, thing, each.form)) < 1e-6, each.where() + "it did not come back");
        }
    }
    std::printf("      off by at most %.2f %% of the way\n", farthestOff * 100);
}

struct Threshold {
    double holdsAt = 0, givesWayAt = 0;

    double farthestFromOne() const { return std::max(std::fabs(givesWayAt - 1), std::fabs(holdsAt - 1)); }
};

Threshold pushThatFlips(const ControlCase& each, int side) {
    const double kFingerSide = 0.006, height = each.form.touch.position.z - kFingerSide / 2;
    const double lean = each.form.highest, radius = each.form.moving.size.x / 2, lever = each.form.lever;
    const double pushedLever = lever * std::cos(lean) - radius * std::sin(lean);
    const double weightTorque = massOf(each.plan.moving.pieces).kg * kGravity * lever / 2 * std::sin(lean);
    const double expectedForce = (each.resistance * lever + weightTorque) / pushedLever;
    const double away = std::sin(lean) * lever + std::cos(lean) * radius + kFingerSide / 2;
    const Vec3 from{side < 0 ? away : -away, 0, height}, direction{side < 0 ? -1.0 : 1.0, 0, 0};
    Threshold threshold;
    for (double share = 0.80; share < 1.3 && threshold.givesWayAt == 0; share += 0.01) {
        World world(kAlwaysAwake);
        const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still, side < 0 ? 1 : 0);
        addPushingFinger(world, from, direction, kFingerSide, share * expectedForce, 0);
        run(world, 1.5);
        const bool hasFlipped = isOn(each.form, angleFromPoses(world, thing, each.form)) == (side > 0);
        (hasFlipped ? threshold.givesWayAt : threshold.holdsAt) = share;
    }
    return threshold;
}

void testSwitchForce() {
    test("control: a switch flips when a finger pushes its lever as hard as it says, within 5 %, and not before");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const ControlCase& each : everySizeAndResistance(ControlKind::Switch, material)) {
            for (int side : {-1, 1}) {
                const Threshold push = pushThatFlips(each, side);
                farthestOff = std::max(farthestOff, push.farthestFromOne());
                const std::string found =
                    "holds at " + number(push.holdsAt) + " and flips at " + number(push.givesWayAt);
                CHECK_MSG(push.farthestFromOne() < kRelativeTolerance, each.where() + found);
            }
        }
    }
    std::printf("      off by at most %.0f %%\n", farthestOff * 100);
}

struct SnapResult {
    double off = 0, overAt = -1, endsAt = 0;
};

SnapResult snapFromJustPastMiddle(const ControlCase& each, int side) {
    const double start = side * kDegree, highest = each.form.highest;
    World world(kAlwaysAwake);
    const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still, shareOf(each.form, start));
    const HingePlan& hinge = each.plan.hinge;
    const double mass = world.massKg(thing.moving), radius = each.form.moving.size.x / 2, lever = each.form.lever;
    const double inertia = mass * (radius * radius / 4 + lever * lever / 3);
    const double damping = hinge.friction.perSpeed, stiffness = -hinge.spring.perAngle - mass * kGravity * lever / 2;
    SnapResult snap;
    for (long i = stepsIn(0.5); i > 0; --i) {
        world.step();
        double expected = highest;
        if (snap.overAt < 0) {
            const double angle = positionOnSpring(inertia, damping, stiffness, 0, start, world.seconds());
            expected = std::min(highest, side * angle);
            if (expected == highest) snap.overAt = world.seconds();
        }
        const double angle = side * angleFromPoses(world, thing, each.form);
        snap.off = std::max(snap.off, std::fabs(angle - expected) / highest);
    }
    snap.endsAt = angleFromPoses(world, thing, each.form);
    return snap;
}

void testSwitchSnaps() {
    test("control: past its middle a switch snaps over as the formula says, within 5 % of its way at every step, "
         "and stays");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const ControlCase& each : everySizeAndResistance(ControlKind::Switch, material)) {
            for (int side : {-1, 1}) {
                const SnapResult snap = snapFromJustPastMiddle(each, side);
                if (each.size == sizesOf(each.kind).common && side > 0) {
                    std::printf("      %s, %s %.0f ms from 1 degree past the middle, off by %.2f %%\n", material.name,
                                each.where().c_str(), snap.overAt * 1000, snap.off * 100);
                }
                farthestOff = std::max(farthestOff, snap.off);
                CHECK_MSG(snap.off < kRelativeTolerance, each.where() + number(snap.off));
                CHECK_NEAR(snap.endsAt, side * each.form.highest, 1e-6);
            }
        }
    }
    std::printf("      off by at most %.2f %% of the way\n", farthestOff * 100);
}

Threshold torqueThatTurns(const ControlCase& each) {
    Threshold threshold;
    for (double share = 0.9; share < 1.1 && threshold.givesWayAt == 0; share += 0.01) {
        World world(kAlwaysAwake);
        Control plan = each.plan;
        plan.hinge.motor = constantForceMotor(share * each.resistance);
        const ControlInWorld thing = addControl(world, plan, {}, Motion::Still, 0.5);
        world.setGoal(thing.hinge, {1e3, 0});
        run(world, 1);
        const double turned = angleFromPoses(world, thing, each.form) - angleAt(each.form, 0.5);
        (std::fabs(turned) > kDegree ? threshold.givesWayAt : threshold.holdsAt) = share;
    }
    return threshold;
}

void testKnobFriction() {
    test("control: a knob turns once it is turned harder than it says, within 5 %, and not before");
    double farthestOff = 0;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Knob)) {
        const Threshold torque = torqueThatTurns(each);
        farthestOff = std::max(farthestOff, torque.farthestFromOne());
        CHECK_MSG(torque.farthestFromOne() < kRelativeTolerance,
                  each.where() + "holds at " + number(torque.holdsAt) + " and turns at " + number(torque.givesWayAt));
    }
    std::printf("      off by at most %.0f %%\n", farthestOff * 100);
}

void testSpunKnobStops() {
    test("control: a knob that is spun with a flywheel on it stops after the angle that its friction allows, "
         "within 5 %");
    const double kFlywheelKg = 0.1, kInertia = 1e-4, kStartShare = 0.1;
    double farthestOff = 0;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Knob)) {
        for (double degrees : {20.0, 90.0, 200.0}) {
            World world(kAlwaysAwake);
            Control plan = each.plan;
            const double spin = std::sqrt(2 * each.resistance * degrees * kDegree / kInertia);
            plan.moving.mass = massWithEvenInertia(kFlywheelKg, kInertia, each.form.moving.at.position);
            plan.hinge.speed = spin;
            const ControlInWorld thing = addControl(world, plan, {}, Motion::Still, kStartShare);
            const double start = angleAt(each.form, kStartShare);
            const double dampingRate = plan.hinge.friction.perSpeed / kInertia;
            const double drySpeed = each.resistance / kInertia / dampingRate;
            const double stopsAfter = std::log(1 + spin / drySpeed) / dampingRate;
            double off = 0;
            for (long i = stepsIn(stopsAfter + 2); i > 0; --i) {
                world.step();
                const double t = std::min(world.seconds(), stopsAfter);
                const double decayed = 1 - std::exp(-dampingRate * t);
                const double expected = (spin + drySpeed) / dampingRate * decayed - drySpeed * t;
                const double turned = angleFromPoses(world, thing, each.form) - start;
                off = std::max(off, std::fabs(turned - expected) / (degrees * kDegree));
            }
            farthestOff = std::max(farthestOff, off);
            CHECK_MSG(off < kRelativeTolerance, each.where() + number(degrees) + " degrees: " + number(off));
        }
    }
    std::printf("      off by at most %.2f %% of the angle\n", farthestOff * 100);
}

std::vector<double> sharesWhereItRests(ControlKind kind) {
    if (kind == ControlKind::Button) return {0};
    if (kind == ControlKind::Switch) return {0, 1};
    return {0, 0.3, 1};
}

struct UntouchedResult {
    double movedShare = 0, asleepAt = -1;
};

UntouchedResult checkStaysAsLeft(const ControlCase& each, double share, bool sleeps) {
    World world(sleeps ? kMayFallAsleep : kAlwaysAwake);
    world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
    const Vec3 stands{0, 0, each.form.base.size.z / 2};
    const ControlInWorld thing = addControl(world, each.plan, {stands, {}}, Motion::Free, share);
    const double start = angleAt(each.form, share);
    double moved = 0, asleepAt = -1;
    for (long i = stepsIn(60); i > 0; --i) {
        world.step();
        moved = std::max(moved, std::fabs(world.angle(thing.hinge) - start));
        const bool isAsleep = world.isAsleep(thing.moving) && world.isAsleep(thing.base);
        if (asleepAt < 0 && isAsleep) asleepAt = world.seconds();
    }
    CHECK_MSG(moved < 1e-6, each.where() + "moved by " + number(moved));
    CHECK_MSG(length(world.pose(thing.base).position - stands) < 1e-4, each.where() + "its base moved");
    if (sleeps) CHECK_MSG(asleepAt > 0 && asleepAt < 2, each.where() + "asleep at " + number(asleepAt));
    return {moved / (each.form.highest - each.form.lowest), asleepAt};
}

void testControlsStay() {
    test("control: untouched, each stays where it was left for a minute, on a table and loose, and falls asleep");
    double farthest = 0, slowest = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const auto& [name, kind] : kControlKinds) {
            for (const ControlCase& each : everySizeAndResistance(kind, material)) {
                for (double share : sharesWhereItRests(kind)) {
                    for (const bool sleeps : {false, true}) {
                        const UntouchedResult result = checkStaysAsLeft(each, share, sleeps);
                        farthest = std::max(farthest, result.movedShare);
                        slowest = std::max(slowest, result.asleepAt);
                    }
                }
            }
        }
    }
    std::printf("      moved by at most %.1e of its way, asleep after %.2f s\n", farthest, slowest);
}

struct Dropped {
    std::string kind;
    double newtons, side, aside;
};

struct RestingWeight {
    double turnedDegrees, asleepAt, depthOff;
};

RestingWeight checkLiesOnButton(const ControlCase& button, const Dropped& dropped) {
    const double top = button.form.touch.position.z, side = dropped.side;
    const double height = dropped.kind == "flat block" ? side / 4 : side;
    const ShapePtr shape = dropped.kind == "cylinder" ? cylinder({side, side, height}) : box({side, side, height});
    Material material = physicsOf(kPlastic);
    material.density = 1;
    const double volume = massOf({{shape, {}, material}}).kg;
    material.density = dropped.newtons / kGravity / volume;

    World world(kMayFallAsleep);
    const ControlInWorld thing = addControl(world, button.plan, {}, Motion::Still);
    const int weight = world.add(bodyOf(shape, {{dropped.aside, 0, top + height / 2 + 0.01}, {}}, material));
    double asleepAt = -1;
    for (long i = stepsIn(5); i > 0 && asleepAt < 0; --i) {
        world.step();
        if (world.isAsleep(weight) && world.isAsleep(thing.moving)) asleepAt = world.seconds();
    }

    const HingeSpring& spring = button.plan.hinge.spring;
    const double depth = world.angle(thing.hinge);
    const double forceOnSpring = dropped.newtons + massOf(button.plan.moving.pieces).kg * kGravity + spring.push;
    const double expectedDepth = std::clamp(forceOnSpring / -spring.perAngle, 0.0, button.form.highest);
    const double depthOff = std::fabs(depth - expectedDepth) / button.form.highest;
    const Pose lies = world.pose(weight);
    const double turned = std::fabs(2 * std::atan2(lies.turn.z, lies.turn.w)) / kDegree;
    const double slid = std::hypot(lies.position.x - dropped.aside, lies.position.y);
    const double sunk = top - depth + height / 2 - lies.position.z;
    const double leans = degreesFromUpright(lies);
    const std::string where = button.where() + dropped.kind + " of " + number(side * 1000) + " mm, " +
                              number(dropped.newtons) + " N, " + number(dropped.aside * 1000) + " mm aside: ";
    CHECK_MSG(asleepAt > 0, where + "still awake");
    CHECK_MSG(turned < 1, where + "turned by " + number(turned));
    CHECK_MSG(slid < 0.0005, where + "slid " + number(slid * 1000) + " mm");
    CHECK_MSG(std::fabs(sunk) < 0.0001, where + "sunk into the cap by " + number(sunk * 1000) + " mm");
    CHECK_MSG(leans < 0.5, where + "leans by " + number(leans));
    CHECK_MSG(depthOff < 0.01,
              where + "as deep as " + number(depth * 1000) + " mm, not " + number(expectedDepth * 1000));
    return {turned, asleepAt, depthOff};
}

void testWeightsOnButtons() {
    test("control: a weight dropped onto a button lies still on it, does not turn, falls asleep and presses it as deep "
         "as its spring says");
    double mostTurned = 0, slowest = 0, farthestOff = 0;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Button)) {
        const double size = each.size, resistance = each.resistance;
        for (const double newtons : {0.3 * resistance, 0.8 * resistance, 0.5 * kGravity, 3 * resistance}) {
            for (const double side : {1.8 * size, 3 * size}) {
                for (const std::string kind : {"box", "cylinder", "flat block"}) {
                    for (const double aside : {0.0, 0.15 * size}) {
                        const RestingWeight lying = checkLiesOnButton(each, {kind, newtons, side, aside});
                        mostTurned = std::max(mostTurned, lying.turnedDegrees);
                        slowest = std::max(slowest, lying.asleepAt);
                        farthestOff = std::max(farthestOff, lying.depthOff);
                    }
                }
            }
        }
    }
    std::printf("      turned by at most %.3f degrees, asleep after at most %.2f s, its depth off by at most %.2f %% "
                "of the way\n", mostTurned, slowest, farthestOff * 100);
}

std::string droppedFrom(double aside, double above) {
    return number(aside * 1000) + " mm aside, from " + number(above * 1000) + " mm above: ";
}

void testBouncyCubeOnButton() {
    test("control: a rubber cube dropped beside the middle of a metal button stays on it and holds it down");
    const double kSide = 0.06;
    const ControlForm form = formOf(ControlKind::Button, 0.022);
    double mostLeans = 0, leastDeep = 1;
    for (const double aside : {0.0070, 0.0071, 0.0072}) {
        for (int i = 0; i < 6; ++i) {
            const double above = 0.00995 + i * 0.00002;
            World world(kMayFallAsleep);
            const ControlInWorld thing = addControl(world, control(form, physicsOf(kMetal), 1), {}, Motion::Still);
            const Pose start{{aside, 0, form.touch.position.z + kSide / 2 + above}, {}};
            const int cube = world.add(bodyOf(box({kSide, kSide, kSide}), start, physicsOf(kRubber)));
            run(world, 4);
            const double leans = degreesFromUpright(world.pose(cube));
            const double deep = world.angle(thing.hinge) / form.highest;
            const std::string where = droppedFrom(aside, above);
            CHECK_MSG(leans < 1, where + "leans by " + number(leans));
            CHECK_MSG(deep > 0.99, where + "holds it down by " + number(deep));
            mostLeans = std::max(mostLeans, leans);
            leastDeep = std::min(leastDeep, deep);
        }
    }
    std::printf("      leans by at most %.2f degrees, holds it down by at least %.3f of the way\n", mostLeans,
                leastDeep);
}

void testHeavyOnButtonEnd() {
    test("control: a heavy cylinder that rides a button down to its end is not thrown up, stays on it and holds "
         "it down");
    const double kHeight = 0.065, kDiameter = 0.066;
    const ControlForm form = formOf(ControlKind::Button, 0.044);
    double highest = 0;
    for (const double aside : {-0.0165, -0.016, -0.0155}) {
        for (int i = 0; i < 6; ++i) {
            const double above = 0.00995 + i * 0.00002, start = form.touch.position.z + kHeight / 2 + above;
            World world(kMayFallAsleep);
            const ControlInWorld thing = addControl(world, control(form, physicsOf(kRubber), 1), {}, Motion::Still);
            const ShapePtr shape = cylinder({kDiameter, kDiameter, kHeight});
            const int weight = world.add(bodyOf(shape, {{aside, -0.007, start}, {}}, physicsOf(kMetal)));
            double rises = 0;
            for (long left = stepsIn(4); left > 0; --left) {
                world.step();
                rises = std::max(rises, world.pose(weight).position.z - start);
            }
            const double leans = degreesFromUpright(world.pose(weight)), depth = world.angle(thing.hinge);
            const std::string where = droppedFrom(aside, above);
            CHECK_MSG(rises < 1e-6, where + "thrown " + number(rises * 1000) + " mm above where it began");
            CHECK_MSG(leans < 1, where + "leans by " + number(leans));
            CHECK_MSG(depth > 0.99 * form.highest, where + "holds it down by " + number(depth / form.highest));
            highest = std::max(highest, rises);
        }
    }
    std::printf("      rises by at most %.3f mm above where it began\n", highest * 1000);
}

struct PlateResult {
    double rises = 0, leans = 0;
};

PlateResult checkCubeOnPlate(double plateSide, double aside, double above) {
    const double kThickness = 0.02, kCubeSide = 0.05;
    const ControlForm form = formOf(ControlKind::Button, 0.022);
    const double cap = form.touch.position.z - form.highest, start = cap + kThickness + above + kCubeSide / 2;
    World world(kMayFallAsleep);
    const ControlInWorld thing = addControl(world, control(form, physicsOf(kPlastic), 1), {}, Motion::Still, 1);
    const ShapePtr plateShape = box({plateSide, plateSide, kThickness});
    const ShapePtr cubeShape = box({kCubeSide, kCubeSide, kCubeSide});
    const int plate = world.add(bodyOf(plateShape, {{0, 0, cap + kThickness / 2}, {}}, physicsOf(kMetal)));
    const int cube = world.add(bodyOf(cubeShape, {{aside, 0, start}, {}}, physicsOf(kMetal)));
    const auto plateAboveCap = [&] { return world.pose(plate).position.z - cap - kThickness / 2; };
    PlateResult thrown;
    for (long left = stepsIn(4); left > 0; --left) {
        world.step();
        thrown.rises = std::max({thrown.rises, world.pose(cube).position.z - start, plateAboveCap()});
    }
    const double depth = world.angle(thing.hinge), plateOff = plateAboveCap();
    const double cubeOff = world.pose(cube).position.z - cap - kThickness - kCubeSide / 2;
    const std::string where = "a plate of " + number(plateSide * 1000) + " mm, " + droppedFrom(aside, above);
    CHECK_MSG(thrown.rises < 0.001, where + "thrown up by " + number(thrown.rises * 1000) + " mm");
    CHECK_MSG(depth > 0.99 * form.highest, where + "holds it down by " + number(depth / form.highest));
    CHECK_MSG(std::fabs(plateOff) < 0.001, where + "the plate ends " + number(plateOff * 1000) + " mm above the cap");
    CHECK_MSG(std::fabs(cubeOff) < 0.001, where + "the cube ends " + number(cubeOff * 1000) + " mm above the plate");
    for (const int body : {plate, cube}) {
        const double leans = degreesFromUpright(world.pose(body));
        CHECK_MSG(leans < 1, where + "leans by " + number(leans));
        thrown.leans = std::max(thrown.leans, leans);
    }
    return thrown;
}

void testCubeOnPlateOnButton() {
    test("control: a metal cube dropped onto a plate that lies on a button throws nothing up, and both stay and "
         "hold it down");
    double highest = 0, mostLeans = 0;
    for (const double plateSide : {0.05, 0.06}) {
        for (const double aside : {0.0, 0.002}) {
            for (int i = 0; i < 6; ++i) {
                const PlateResult thrown = checkCubeOnPlate(plateSide, aside, 0.03995 + i * 0.00002);
                highest = std::max(highest, thrown.rises);
                mostLeans = std::max(mostLeans, thrown.leans);
            }
        }
    }
    std::printf("      thrown up by at most %.3f mm, leans by at most %.2f degrees\n", highest * 1000, mostLeans);
}

const double kJoltAcceleration = 1, kJoltRampSeconds = 0.1;

double joltedTo(double seconds) {
    const double oneWay = 2 * kJoltRampSeconds, farthest = kJoltRampSeconds * kJoltRampSeconds;
    const double inRound = std::fmod(seconds, 2 * oneWay), t = std::fmod(inRound, oneWay), left = oneWay - t;
    const double gone = t < kJoltRampSeconds ? t * t / 2 : farthest - left * left / 2;
    const bool comesBack = inRound >= oneWay;
    return kJoltAcceleration * (comesBack ? farthest - gone : gone);
}

struct JoltResult {
    double tableAcceleration = 0, movedShare = 0, baseSlid = 0;
};

JoltResult checkStaysOnJoltedTable(const ControlCase& each, Vec3 way, double share) {
    const Vec3 kTableSize{0.4, 0.4, 0.04}, topOfTable{0, 0, kTableSize.z / 2};
    const double kSettlingSeconds = 0.1;
    World world(kAlwaysAwake);
    BodyPlan tablePlan = bodyOf(box(kTableSize), {}, physicsOf(kTableTop), Motion::OnPath);
    tablePlan.path = [=](double seconds) { return Pose{way * joltedTo(seconds) - topOfTable, {}}; };
    const int table = world.add(tablePlan);
    const Vec3 stands{0, 0, each.form.base.size.z / 2};
    const ControlInWorld thing = addControl(world, each.plan, {stands, {}}, Motion::Free, share);
    const double start = angleAt(each.form, share);
    JoltResult jolted;
    Vec3 velocityBefore = world.velocity(table);
    for (long i = stepsIn(4); i > 0; --i) {
        world.step();
        const Vec3 velocity = world.velocity(table);
        if (world.seconds() > kSettlingSeconds) {
            jolted.tableAcceleration = std::max(jolted.tableAcceleration, length(velocity - velocityBefore) / kStep);
        }
        velocityBefore = velocity;
        const double angle = world.angle(thing.hinge), moved = std::fabs(angle - start);
        jolted.movedShare = std::max(jolted.movedShare, moved / (each.form.highest - each.form.lowest));
        CHECK_MSG(moved < 1e-6 && isOn(each.form, angle) == isOn(each.form, start),
                  each.where() + "moved by " + number(moved));
    }
    const Vec3 standsNow = world.pose(thing.base).position - world.pose(table).position - topOfTable;
    jolted.baseSlid = length(standsNow - stands);
    return jolted;
}

const ArmUses::Spot kSpots[]{{0.20, 0, 0}, {0.15, 35, 30}, {0.17, -50, -60}};

}

void testControlFormulas() {
    testSprings();
    testShapesOfControls();
    testButtonForce();
    testButtonSpringsBack();
    testSwitchForce();
    testSwitchSnaps();
    testKnobFriction();
    testSpunKnobStops();
}

void testControlsAtRest() {
    testControlsStay();
    testWeightsOnButtons();
    testBouncyCubeOnButton();
    testHeavyOnButtonEnd();
    testCubeOnPlateOnButton();
}

void testControlsJolted() {
    test("control: none moves on a table that is jolted to and fro with 1 m/s2, along it, up and down, and askew");
    const Vec3 ways[]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, normalize(Vec3{1, 1, 1})};
    JoltResult most;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const auto& [name, kind] : kControlKinds) {
            std::vector<double> shares{0};
            if (kind != ControlKind::Button) shares.push_back(1);
            for (const ControlCase& each : everySizeAndResistance(kind, material)) {
                for (const Vec3& way : ways) {
                    for (double share : shares) {
                        const JoltResult jolted = checkStaysOnJoltedTable(each, way, share);
                        most.tableAcceleration = std::max(most.tableAcceleration, jolted.tableAcceleration);
                        most.movedShare = std::max(most.movedShare, jolted.movedShare);
                        most.baseSlid = std::max(most.baseSlid, jolted.baseSlid);
                    }
                }
            }
        }
    }
    std::printf("      jolted with up to %.2f m/s2: moved by at most %.1e of its way, its base slid %.2f mm\n",
                most.tableAcceleration, most.movedShare, most.baseSlid * 1000);
    CHECK_MSG(most.tableAcceleration > 0.99 * kJoltAcceleration, number(most.tableAcceleration));
}

void testArmPressesButtons() {
    test("control: the anchored SO-101 presses each button with its motors alone, at three spots, and lets go of it");
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Button)) {
        std::printf("      %s", each.where().c_str());
        for (const ArmUses::Spot& spot : kSpots) {
            ArmUses arm(each.form, each.plan, spot, 0);
            arm.wait(0.5);
            CHECK(!isOn(each.form, arm.angle()));
            arm.press(each.form.highest);
            const double down = arm.angle();
            CHECK_MSG(isOn(each.form, down) && down > 0.9 * each.form.highest,
                      each.where() + number(down * 1000) + " mm");
            arm.release();
            arm.wait(0.5);
            CHECK_MSG(std::fabs(arm.angle()) < 1e-6, each.where() + "it did not spring back");
            CHECK(arm.worstPoseError() < 1e-5);
            std::printf(" down by %.2f of %.2f mm with up to %.1f N;", down * 1000, each.form.highest * 1000,
                        arm.hardestPressNewtons);
        }
        std::printf("\n");
    }
}

void testArmFlipsSwitches() {
    test("control: the anchored SO-101 flips each switch on and off with its motors alone, at three spots, and "
         "it stays");
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Switch)) {
        std::printf("      %s", each.where().c_str());
        for (const ArmUses::Spot& spot : kSpots) {
            ArmUses arm(each.form, each.plan, spot, 0);
            for (const bool on : {true, false}) {
                arm.flip(on);
                arm.wait(0.5);
                const double now = arm.angle();
                CHECK_MSG(isOn(each.form, now) == on && std::fabs(now - angleAt(each.form, on)) < 1e-6,
                          each.where() + number(now / kDegree) + " degrees");
            }
            CHECK(arm.worstPoseError() < 1e-5);
            std::printf(" on and off with up to %.1f N;", arm.hardestPressNewtons);
        }
        std::printf("\n");
    }
}

void testArmTurnsKnobs() {
    test("control: the anchored SO-101 turns each knob by 90 degrees and back with its motors alone, at three spots, "
         "and it stays");
    const double kTurn = 90, kStartShare = 0.3, kWholeRangeDegrees = 300;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Knob)) {
        std::printf("      %s", each.where().c_str());
        for (const ArmUses::Spot& spot : kSpots) {
            ArmUses arm(each.form, each.plan, spot, kStartShare);
            for (const double degrees : {kTurn, -kTurn}) {
                const double before = arm.angle();
                arm.turn(degrees);
                const double left = arm.angle(), turned = (left - before) / kDegree;
                CHECK_MSG(std::fabs(turned - degrees) < 0.1 * kTurn, each.where() + "turned by " + number(turned));
                CHECK_NEAR(shareOf(each.form, left) - shareOf(each.form, before), turned / kWholeRangeDegrees, 1e-9);
                arm.wait(0.5);
                CHECK_MSG(arm.angle() == left, each.where() + "it did not stay");
                std::printf(" %.1f", turned);
            }
            CHECK(arm.worstPoseError() < 1e-5);
            std::printf(" degrees with up to %.1f N;", arm.hardestPressNewtons);
        }
        std::printf("\n");
    }
}
