#include "control_tests.h"

#include <algorithm>
#include <complex>

#include "arm_uses.h"
#include "physics/control.h"

namespace {
using namespace physics;
using physics::Material;
using physics::Pose;

const double kDegree = kRadiansPerDegree;
const double kRelativeTolerance = 0.05;

struct ControlCase {
    const char* name;
    ControlKind kind;
    double size, resistance;
    ControlForm form;
    Control plan;

    double unit() const { return form.slides ? 1000 : 1 / kDegree; }
    std::string where() const { return std::string(name) + " " + number(size * 1000) + " mm, " + number(resistance) + ": "; }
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

double angleFromPoses(const World& world, const ControlInWorld& thing, const ControlForm& form) {
    const Pose base = world.pose(thing.base) * form.hinge, moving = world.pose(thing.moving) * form.hinge;
    if (form.slides) return dot(moving.position - base.position, mat3Of(base.turn).z);
    const Pose turned = opposite(base) * moving;
    const double angle = 2 * std::atan2(turned.turn.z, turned.turn.w);
    return angle < form.lowest - 1 ? angle + 2 * M_PI : angle > form.highest + 1 ? angle - 2 * M_PI : angle;
}

double positionOnSpring(double mass, double perSpeed, double perWay, double force, double from, double seconds) {
    const std::complex<double> root = std::sqrt(std::complex<double>(perSpeed * perSpeed - 4 * mass * perWay));
    const std::complex<double> a = (-perSpeed + root) / (2 * mass), b = (-perSpeed - root) / (2 * mass);
    const double rest = force / perWay;
    return rest + ((from - rest) * (a * std::exp(b * seconds) - b * std::exp(a * seconds)) / (a - b)).real();
}

const double kFingerKg = 0.4;

Motor constantForceMotor(double force) {
    Motor motor;
    motor.volts = std::fabs(force), motor.torquePerVolt = 1, motor.speedPerVolt = 1e9;
    motor.drivePerRadian = 1e6;
    return motor;
}

int addFinger(World& world, const Vec3& from, const Vec3& way, double side, double force, double friction = 0.4) {
    const Vec3 z = normalize(way), across = std::fabs(z.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    const Vec3 x = normalize(cross(across, z));
    const Pose rail{from, quatOf({x, cross(z, x), z})};
    BodyPlan post = bodyOf(box({0.001, 0.001, 0.001}), {{0, 0, 5}, {}});
    post.motion = Motion::Still;
    HingePlan slide;
    slide.bodyA = world.add(post);
    Material material = physicsOf(kPlastic);
    material.friction = friction;
    BodyPlan finger = bodyOf(box({side, side, side}), rail, material);
    const double inertia = kFingerKg * side * side / 6;
    finger.mass = Mass{kFingerKg, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
    slide.bodyB = world.add(finger);
    slide.inA = opposite(post.pose) * rail;
    slide.slides = true;
    slide.motor = constantForceMotor(force);
    const int hinge = world.addHinge(slide);
    world.setGoal(hinge, {force < 0 ? -1.0 : 1.0, 0});
    return hinge;
}

void testSprings() {
    test("control: a weight on a spring swings, creeps back and runs away as the formulas say");
    const double mass = 0.05;
    const struct {
        const char* name;
        double hertz, damping, seconds;
        bool isPushedAway;
    } runs[]{{"swings", 3, 0, 5, false},   {"swings fast", 15, 0, 0.3, false}, {"swings less and less", 10, 0.1, 1, false},
             {"creeps back", 10, 5, 0.5, false}, {"runs away", 5, 0, 0.1, true}, {"creeps away", 20, 5, 0.05, true}};
    for (const bool slides : {true, false}) {
        for (const auto& run : runs) {
            World world(Settings{{}, false});
            BodyPlan post = bodyOf(box({0.01, 0.01, 0.01}), {{0, 0, 1}, {}});
            post.motion = Motion::Still;
            BodyPlan weight = bodyOf(box({0.02, 0.02, 0.02}), {});
            const double inertia = slides ? mass : mass * 0.02 * 0.02 / 6;
            weight.mass = Mass{mass, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
            const double turning = 2 * M_PI * run.hertz, perWay = inertia * turning * turning * (run.isPushedAway ? -1 : 1);
            const double perSpeed = 2 * run.damping * inertia * turning, from = 0.01, rest = run.isPushedAway ? 0 : 0.002;
            HingePlan plan;
            plan.bodyA = world.add(post), plan.bodyB = world.add(weight);
            plan.slides = slides, plan.angle = from;
            plan.spring.push = perWay * rest, plan.spring.perAngle = -perWay;
            plan.friction.perSpeed = perSpeed;
            const int hinge = world.addHinge(plan);
            double farthestOff = 0, farthest = 0;
            for (long i = stepsIn(run.seconds); i > 0; --i) {
                world.step();
                const double said = positionOnSpring(inertia, perSpeed, perWay, perWay * rest, from, world.seconds());
                farthestOff = std::max(farthestOff, std::fabs(world.angle(hinge) - said));
                farthest = std::max(farthest, std::fabs(said - rest));
            }
            farthest = std::max(farthest, from - rest);
            std::printf("      %-5s %-21s off by at most %.2f %% of its way\n", slides ? "slide" : "hinge", run.name, farthestOff / farthest * 100);
            CHECK_MSG(farthestOff < 0.02 * farthest, std::string(run.name) + ": " + number(farthestOff / farthest));
        }
    }
}

void testShapesOfControls() {
    test("control: each is as large as asked, its two pieces stay apart from what it stands on, and it says how far it is");
    for (const auto& [name, kind] : kControlKinds) {
        for (const ControlCase& each : everySizeAndResistance(kind)) {
            const ControlForm& form = each.form;
            const double top = form.base.at.position.z + form.base.size.z / 2;
            CHECK(form.moving.size.x >= 0.005 - 1e-12 && form.moving.size.z >= 0.005 - 0.0001);
            for (double share : {0.0, 0.5, 1.0}) {
                World world(Settings{{}, false});
                const ControlInWorld thing = addControl(world, each.plan, {{0.1, 0.2, 0.3}, turnAlong({0, 0, 0.4})}, Motion::Still, share);
                CHECK_NEAR(world.angle(thing.hinge), angleAt(form, share), 1e-12);
                CHECK_NEAR(angleFromPoses(world, thing, form), angleAt(form, share), 1e-9);
                CHECK_NEAR(shareOf(form, world.angle(thing.hinge)), share, 1e-9);
                const Pose said = world.pose(thing.base) * movingAt(form, angleAt(form, share));
                CHECK(length(said.position - world.pose(thing.moving).position) < 1e-9);
                const Pose touch = movingAt(form, angleAt(form, share)) * form.touch;
                CHECK_MSG(touch.position.z > top + 0.0029, each.where() + number(touch.position.z - top));
            }
            CHECK(!isOn(form, form.lowest) && isOn(form, form.highest));
        }
    }
}

void testButtonForce() {
    test("control: a finger that presses with a known force pushes a button as deep as its spring says, within 5 %");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const ControlCase& each : everySizeAndResistance(ControlKind::Button, material)) {
            const double preload = each.resistance / 2, stiffness = preload / each.form.onAbove;
            for (double share : {0.45, 0.6, 0.8, 0.97, 1.03, 1.2, 2.0}) {
                World world(Settings{{0, 0, -kGravity}, false});
                const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still);
                const double side = 0.01, own = kFingerKg * kGravity, force = share * each.resistance;
                addFinger(world, each.form.touch.position + Vec3{0, 0, side / 2 + 0.0005}, {0, 0, -1}, side, force - own);
                for (long i = stepsIn(1.5); i > 0; --i) world.step();
                const double said = std::clamp((force - preload) / stiffness, 0.0, each.form.highest);
                const double found = angleFromPoses(world, thing, each.form);
                farthestOff = std::max(farthestOff, std::fabs(found - said) / each.form.highest);
                CHECK_MSG(std::fabs(found - said) < kRelativeTolerance * each.form.highest, each.where() + number(share) + ": " + number(found * 1000) + " mm, not " + number(said * 1000));
                CHECK_MSG(isOn(each.form, world.angle(thing.hinge)) == (share > 1), each.where() + "on at " + number(share));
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
            World world(Settings{{0, 0, -kGravity}, false});
            const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still, 1);
            const HingePlan& hinge = each.plan.hinge;
            const double mass = world.massKg(thing.moving), up = -hinge.spring.push - mass * kGravity;
            double off = 0, backAt = -1;
            for (long i = stepsIn(0.5); i > 0; --i) {
                world.step();
                const double found = angleFromPoses(world, thing, each.form);
                const double said = backAt >= 0 ? 0 : std::max(0.0, positionOnSpring(mass, hinge.friction.perSpeed, -hinge.spring.perAngle, -up, each.form.highest, world.seconds()));
                if (said == 0 && backAt < 0) backAt = world.seconds();
                off = std::max(off, std::fabs(found - said) / each.form.highest);
            }
            if (each.size == sizesOf(each.kind).common) {
                std::printf("      %s, %s %.0f ms until it is back, off by %.2f %%\n", material.name, each.where().c_str(), backAt * 1000, off * 100);
            }
            farthestOff = std::max(farthestOff, off);
            CHECK_MSG(off < kRelativeTolerance, each.where() + number(off));
            CHECK_MSG(std::fabs(angleFromPoses(world, thing, each.form)) < 1e-6, each.where() + "it did not come back");
        }
    }
    std::printf("      off by at most %.2f %% of the way\n", farthestOff * 100);
}

void testSwitchForce() {
    test("control: a switch flips when a finger pushes its lever as hard as it says, within 5 %, and not before");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const ControlCase& each : everySizeAndResistance(ControlKind::Switch, material)) {
            for (int side : {-1, 1}) {
                const double kFinger = 0.006, height = each.form.touch.position.z - kFinger / 2;
                const double angle = each.form.highest, radius = each.form.moving.size.x / 2;
                const double lever = each.form.lever * std::cos(angle) - radius * std::sin(angle);
                World quiet(Settings{{0, 0, -kGravity}, false});
                const double weight = massOf(each.plan.moving.pieces).kg * kGravity * each.form.lever / 2 * std::sin(angle);
                const double said = (each.resistance * each.form.lever + weight) / lever;
                double holds = 0, flips = 0;
                for (double share = 0.80; share < 1.3 && flips == 0; share += 0.01) {
                    World world = quiet;
                    const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still, side < 0 ? 1 : 0);
                    const double away = std::sin(angle) * each.form.lever + std::cos(angle) * radius + kFinger / 2;
                    addFinger(world, {side < 0 ? away : -away, 0, height}, {side < 0 ? -1.0 : 1.0, 0, 0}, kFinger, share * said, 0);
                    for (long i = stepsIn(1.5); i > 0; --i) world.step();
                    const bool hasFlipped = isOn(each.form, angleFromPoses(world, thing, each.form)) == (side > 0);
                    (hasFlipped ? flips : holds) = share;
                }
                farthestOff = std::max({farthestOff, std::fabs(flips - 1), std::fabs(holds - 1)});
                CHECK_MSG(std::fabs(flips - 1) < kRelativeTolerance && std::fabs(holds - 1) < kRelativeTolerance,
                          each.where() + "holds at " + number(holds) + " and flips at " + number(flips));
            }
        }
    }
    std::printf("      off by at most %.0f %%\n", farthestOff * 100);
}

void testSwitchSnaps() {
    test("control: past its middle a switch snaps over as the formula says, within 5 % of its way at every step, and stays");
    double farthestOff = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const ControlCase& each : everySizeAndResistance(ControlKind::Switch, material)) {
            for (int side : {-1, 1}) {
                World world(Settings{{0, 0, -kGravity}, false});
                const double from = side * 1.0 * kDegree;
                const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still, shareOf(each.form, from));
                const HingePlan& hinge = each.plan.hinge;
                const double mass = world.massKg(thing.moving), radius = each.form.moving.size.x / 2, lever = each.form.lever;
                const double inertia = mass * (radius * radius / 4 + lever * lever / 3);
                const double perAngle = -hinge.spring.perAngle - mass * kGravity * lever / 2;
                double off = 0, overAt = -1;
                for (long i = stepsIn(0.5); i > 0; --i) {
                    world.step();
                    const double said = overAt >= 0 ? each.form.highest : std::min(each.form.highest, side * positionOnSpring(inertia, hinge.friction.perSpeed, perAngle, 0, from, world.seconds()));
                    if (said == each.form.highest && overAt < 0) overAt = world.seconds();
                    off = std::max(off, std::fabs(side * angleFromPoses(world, thing, each.form) - said) / each.form.highest);
                }
                if (each.size == sizesOf(each.kind).common && side > 0) {
                    std::printf("      %s, %s %.0f ms from 1 degree past the middle, off by %.2f %%\n", material.name, each.where().c_str(), overAt * 1000, off * 100);
                }
                farthestOff = std::max(farthestOff, off);
                CHECK_MSG(off < kRelativeTolerance, each.where() + number(off));
                CHECK_NEAR(angleFromPoses(world, thing, each.form), side * each.form.highest, 1e-6);
            }
        }
    }
    std::printf("      off by at most %.2f %% of the way\n", farthestOff * 100);
}

void testKnobFriction() {
    test("control: a knob turns once it is turned harder than it says, within 5 %, and not before");
    double farthestOff = 0;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Knob)) {
        double holds = 0, turns = 0;
        for (double share = 0.9; share < 1.1 && turns == 0; share += 0.01) {
            World world(Settings{{0, 0, -kGravity}, false});
            Control plan = each.plan;
            plan.hinge.motor = constantForceMotor(share * each.resistance);
            const ControlInWorld thing = addControl(world, plan, {}, Motion::Still, 0.5);
            world.setGoal(thing.hinge, {1e3, 0});
            for (long i = stepsIn(1); i > 0; --i) world.step();
            (std::fabs(angleFromPoses(world, thing, each.form) - angleAt(each.form, 0.5)) > kDegree ? turns : holds) = share;
        }
        farthestOff = std::max({farthestOff, std::fabs(turns - 1), std::fabs(holds - 1)});
        CHECK_MSG(std::fabs(turns - 1) < kRelativeTolerance && std::fabs(holds - 1) < kRelativeTolerance, each.where() + "holds at " + number(holds) + " and turns at " + number(turns));
    }
    std::printf("      off by at most %.0f %%\n", farthestOff * 100);

    test("control: a knob that is spun with a flywheel on it stops after the angle that its friction allows, within 5 %");
    farthestOff = 0;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Knob)) {
        for (double degrees : {20.0, 90.0, 200.0}) {
            World world(Settings{{0, 0, -kGravity}, false});
            Control plan = each.plan;
            const double inertia = 1e-4, spin = std::sqrt(2 * each.resistance * degrees * kDegree / inertia);
            plan.moving.mass = Mass{0.1, each.form.moving.at.position, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
            plan.hinge.speed = spin;
            const ControlInWorld thing = addControl(world, plan, {}, Motion::Still, 0.1);
            const double from = angleAt(each.form, 0.1), slows = plan.hinge.friction.perSpeed / inertia;
            const double dry = each.resistance / inertia / slows, stopsAfter = std::log(1 + spin / dry) / slows;
            double off = 0;
            for (long i = stepsIn(stopsAfter + 2); i > 0; --i) {
                world.step();
                const double t = std::min(world.seconds(), stopsAfter);
                const double said = (spin + dry) / slows * (1 - std::exp(-slows * t)) - dry * t;
                off = std::max(off, std::fabs(angleFromPoses(world, thing, each.form) - from - said) / (degrees * kDegree));
            }
            farthestOff = std::max(farthestOff, off);
            CHECK_MSG(off < kRelativeTolerance, each.where() + number(degrees) + " degrees: " + number(off));
        }
    }
    std::printf("      off by at most %.2f %% of the angle\n", farthestOff * 100);
}

void testControlsStay() {
    test("control: untouched, each stays where it was left for a minute, on a table and loose, and falls asleep");
    double farthest = 0, slowest = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const auto& [name, kind] : kControlKinds) {
            for (const ControlCase& each : everySizeAndResistance(kind, material)) {
                const std::vector<double> shares = kind == ControlKind::Button ? std::vector<double>{0} : kind == ControlKind::Switch ? std::vector<double>{0, 1} : std::vector<double>{0, 0.3, 1};
                for (double share : shares) {
                    for (const bool sleeps : {false, true}) {
                        World world(Settings{{0, 0, -kGravity}, sleeps});
                        world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
                        const ControlInWorld thing = addControl(world, each.plan, {{0, 0, each.form.base.size.z / 2}, {}}, Motion::Free, share);
                        const double from = angleAt(each.form, share);
                        double off = 0, asleepAt = -1;
                        for (long i = stepsIn(60); i > 0; --i) {
                            world.step();
                            off = std::max(off, std::fabs(world.angle(thing.hinge) - from));
                            if (asleepAt < 0 && world.isAsleep(thing.moving) && world.isAsleep(thing.base)) asleepAt = world.seconds();
                        }
                        farthest = std::max(farthest, off / (each.form.highest - each.form.lowest));
                        CHECK_MSG(off < 1e-6, each.where() + "moved by " + number(off));
                        CHECK_MSG(length(world.pose(thing.base).position - Vec3{0, 0, each.form.base.size.z / 2}) < 1e-4, each.where() + "its base moved");
                        if (sleeps) CHECK_MSG(asleepAt > 0 && asleepAt < 2, each.where() + "asleep at " + number(asleepAt));
                        slowest = std::max(slowest, asleepAt);
                    }
                }
            }
        }
    }
    std::printf("      moved by at most %.1e of its way, asleep after %.2f s\n", farthest, slowest);
}

void testWeightsOnButtons() {
    test("control: a weight dropped onto a button lies still on it, does not turn, falls asleep and presses it as deep as its spring says");
    double mostTurned = 0, slowest = 0, farthestOff = 0;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Button)) {
        const double top = each.form.touch.position.z, size = each.size;
        const HingeSpring& spring = each.plan.hinge.spring;
        for (const double newtons : {0.3 * each.resistance, 0.8 * each.resistance, 0.5 * kGravity, 3 * each.resistance}) {
            for (const double side : {1.8 * size, 3 * size}) {
                for (const std::string kind : {"box", "cylinder", "flat block"}) {
                    for (const double aside : {0.0, 0.15 * size}) {
                        World world(Settings{{0, 0, -kGravity}, true});
                        const ControlInWorld thing = addControl(world, each.plan, {}, Motion::Still);
                        Material material = physicsOf(kPlastic);
                        const double high = kind == "flat block" ? side / 4 : side;
                        const ShapePtr shape = kind == "cylinder" ? cylinder({side, side, high}) : box({side, side, high});
                        material.density = 1;
                        material.density = newtons / kGravity / massOf({{shape, {}, material}}).kg;
                        const int weight = world.add(bodyOf(shape, {{aside, 0, top + high / 2 + 0.01}, {}}, material));
                        double asleepAt = -1;
                        for (long i = stepsIn(5); i > 0 && asleepAt < 0; --i) {
                            world.step();
                            if (world.isAsleep(weight) && world.isAsleep(thing.moving)) asleepAt = world.seconds();
                        }
                        const Pose lies = world.pose(weight);
                        const double turned = std::fabs(2 * std::atan2(lies.turn.z, lies.turn.w)) / kDegree;
                        const double onSpring = newtons + massOf(each.plan.moving.pieces).kg * kGravity + spring.push;
                        const double deep = std::clamp(onSpring / -spring.perAngle, 0.0, each.form.highest);
                        const double off = std::fabs(world.angle(thing.hinge) - deep) / each.form.highest;
                        const double slid = std::hypot(lies.position.x - aside, lies.position.y);
                        const std::string where = each.where() + kind + " of " + number(side * 1000) + " mm, " + number(newtons) + " N, " + number(aside * 1000) + " mm aside: ";
                        CHECK_MSG(asleepAt > 0, where + "still awake");
                        CHECK_MSG(turned < 1, where + "turned by " + number(turned));
                        CHECK_MSG(slid < 0.0005, where + "slid " + number(slid * 1000) + " mm");
                        const double sunk = top - world.angle(thing.hinge) + high / 2 - lies.position.z;
                        const double leans = std::acos(std::min(mat3Of(lies.turn).z.z, 1.0)) / kDegree;
                        CHECK_MSG(std::fabs(sunk) < 0.0001, where + "sunk into the cap by " + number(sunk * 1000) + " mm");
                        CHECK_MSG(leans < 0.5, where + "leans by " + number(leans));
                        CHECK_MSG(off < 0.01, where + "as deep as " + number(world.angle(thing.hinge) * 1000) + " mm, not " + number(deep * 1000));
                        mostTurned = std::max(mostTurned, turned), slowest = std::max(slowest, asleepAt), farthestOff = std::max(farthestOff, off);
                    }
                }
            }
        }
    }
    std::printf("      turned by at most %.3f degrees, asleep after at most %.2f s, its depth off by at most %.2f %% of the way\n", mostTurned, slowest, farthestOff * 100);
}

void testBouncyCubeOnButton() {
    test("control: a rubber cube dropped beside the middle of a metal button stays on it and holds it down");
    double mostLeans = 0, leastDeep = 1;
    for (const double aside : {0.0070, 0.0071, 0.0072}) {
        for (int i = 0; i < 6; ++i) {
            const double side = 0.06, above = 0.00995 + i * 0.00002;
            World world(Settings{{0, 0, -kGravity}, true});
            const ControlForm form = formOf(ControlKind::Button, 0.022);
            const ControlInWorld thing = addControl(world, control(form, physicsOf(kMetal), 1), {}, Motion::Still);
            const int cube = world.add(bodyOf(box({side, side, side}), {{aside, 0, form.touch.position.z + side / 2 + above}, {}}, physicsOf(kRubber)));
            for (long left = stepsIn(4); left > 0; --left) world.step();
            const double leans = std::acos(std::min(mat3Of(world.pose(cube).turn).z.z, 1.0)) / kDegree;
            const double deep = world.angle(thing.hinge) / form.highest;
            const std::string where = number(aside * 1000) + " mm aside, from " + number(above * 1000) + " mm above: ";
            CHECK_MSG(leans < 1, where + "leans by " + number(leans));
            CHECK_MSG(deep > 0.99, where + "holds it down by " + number(deep));
            mostLeans = std::max(mostLeans, leans), leastDeep = std::min(leastDeep, deep);
        }
    }
    std::printf("      leans by at most %.2f degrees, holds it down by at least %.3f of the way\n", mostLeans, leastDeep);
}

void testHeavyOnButtonEnd() {
    test("control: a heavy cylinder that rides a button down to its end is not thrown up, stays on it and holds it down");
    double highest = 0;
    for (const double aside : {-0.0165, -0.016, -0.0155}) {
        for (int i = 0; i < 6; ++i) {
            const double high = 0.065, above = 0.00995 + i * 0.00002;
            World world(Settings{{0, 0, -kGravity}, true});
            const ControlForm form = formOf(ControlKind::Button, 0.044);
            const ControlInWorld thing = addControl(world, control(form, physicsOf(kRubber), 1), {}, Motion::Still);
            const double from = form.touch.position.z + high / 2 + above;
            const int weight = world.add(bodyOf(cylinder({0.066, 0.066, high}), {{aside, -0.007, from}, {}}, physicsOf(kMetal)));
            double rises = 0;
            for (long left = stepsIn(4); left > 0; --left) {
                world.step();
                rises = std::max(rises, world.pose(weight).position.z - from);
            }
            const double leans = std::acos(std::min(mat3Of(world.pose(weight).turn).z.z, 1.0)) / kDegree;
            const std::string where = number(aside * 1000) + " mm aside, from " + number(above * 1000) + " mm above: ";
            CHECK_MSG(rises < 1e-6, where + "thrown " + number(rises * 1000) + " mm above where it began");
            CHECK_MSG(leans < 1, where + "leans by " + number(leans));
            CHECK_MSG(world.angle(thing.hinge) > 0.99 * form.highest, where + "holds it down by " + number(world.angle(thing.hinge) / form.highest));
            highest = std::max(highest, rises);
        }
    }
    std::printf("      rises by at most %.3f mm above where it began\n", highest * 1000);
}

void testCubeOnPlateOnButton() {
    test("control: a metal cube dropped onto a plate that lies on a button throws nothing up, and both stay and hold it down");
    double highest = 0, mostLeans = 0;
    for (const double wide : {0.05, 0.06}) {
        for (const double aside : {0.0, 0.002}) {
            for (int i = 0; i < 6; ++i) {
                const double thick = 0.02, side = 0.05, above = 0.03995 + i * 0.00002;
                World world(Settings{{0, 0, -kGravity}, true});
                const ControlForm form = formOf(ControlKind::Button, 0.022);
                const ControlInWorld thing = addControl(world, control(form, physicsOf(kPlastic), 1), {}, Motion::Still, 1);
                const double face = form.touch.position.z - form.highest, from = face + thick + above + side / 2;
                const int plate = world.add(bodyOf(box({wide, wide, thick}), {{0, 0, face + thick / 2}, {}}, physicsOf(kMetal)));
                const int cube = world.add(bodyOf(box({side, side, side}), {{aside, 0, from}, {}}, physicsOf(kMetal)));
                double rises = 0;
                for (long left = stepsIn(4); left > 0; --left) {
                    world.step();
                    rises = std::max({rises, world.pose(cube).position.z - from, world.pose(plate).position.z - face - thick / 2});
                }
                const std::string where = "a plate of " + number(wide * 1000) + " mm, " + number(aside * 1000) + " mm aside, from " + number(above * 1000) + " mm above: ";
                CHECK_MSG(rises < 0.001, where + "thrown up by " + number(rises * 1000) + " mm");
                CHECK_MSG(world.angle(thing.hinge) > 0.99 * form.highest, where + "holds it down by " + number(world.angle(thing.hinge) / form.highest));
                const double plateOff = world.pose(plate).position.z - face - thick / 2, cubeOff = world.pose(cube).position.z - face - thick - side / 2;
                CHECK_MSG(std::fabs(plateOff) < 0.001, where + "the plate ends " + number(plateOff * 1000) + " mm above the cap");
                CHECK_MSG(std::fabs(cubeOff) < 0.001, where + "the cube ends " + number(cubeOff * 1000) + " mm above the plate");
                for (const int body : {plate, cube}) {
                    const double leans = std::acos(std::min(mat3Of(world.pose(body).turn).z.z, 1.0)) / kDegree;
                    CHECK_MSG(leans < 1, where + "leans by " + number(leans));
                    mostLeans = std::max(mostLeans, leans);
                }
                highest = std::max(highest, rises);
            }
        }
    }
    std::printf("      thrown up by at most %.3f mm, leans by at most %.2f degrees\n", highest * 1000, mostLeans);
}

void testJolts() {
    test("control: none moves on a table that is jolted to and fro with 1 m/s2, along it, up and down, and askew");
    const Vec3 ways[]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, normalize(Vec3{1, 1, 1})};
    const double kJolt = 1, kHalf = 0.1;
    double farthest = 0, slid = 0, hardest = 0;
    for (const PartMaterial& material : {kPlastic, kMetal}) {
        for (const auto& [name, kind] : kControlKinds) {
            for (const ControlCase& each : everySizeAndResistance(kind, material)) {
                for (const Vec3& way : ways) {
                    for (double share : kind == ControlKind::Button ? std::vector<double>{0} : std::vector<double>{0, 1}) {
                        World world(Settings{{0, 0, -kGravity}, false});
                        BodyPlan table = bodyOf(box({0.4, 0.4, 0.04}), {}, physicsOf(kTableTop), Motion::OnPath);
                        table.path = [=](double seconds) {
                            const double within = std::fmod(seconds, 4 * kHalf), half = within < 2 * kHalf ? 1 : -1;
                            const double t = std::fmod(within, 2 * kHalf), far = t < kHalf ? t * t / 2 : kHalf * kHalf - (2 * kHalf - t) * (2 * kHalf - t) / 2;
                            return Pose{way * (kJolt * (half > 0 ? far : kHalf * kHalf - far)) + Vec3{0, 0, -0.02}, {}};
                        };
                        const int top = world.add(table);
                        const Pose stands{{0, 0, each.form.base.size.z / 2}, {}};
                        const ControlInWorld thing = addControl(world, each.plan, stands, Motion::Free, share);
                        const double from = angleAt(each.form, share);
                        Vec3 before = world.velocity(top);
                        for (long i = stepsIn(4); i > 0; --i) {
                            world.step();
                            const Vec3 now = world.velocity(top);
                            if (world.seconds() > 0.1) hardest = std::max(hardest, length(now - before) / kStep);
                            before = now;
                            const double off = std::fabs(world.angle(thing.hinge) - from);
                            farthest = std::max(farthest, off / (each.form.highest - each.form.lowest));
                            CHECK_MSG(off < 1e-6 && isOn(each.form, world.angle(thing.hinge)) == isOn(each.form, from), each.where() + "moved by " + number(off));
                        }
                        const Vec3 now = world.pose(thing.base).position - world.pose(top).position - Vec3{0, 0, 0.02};
                        slid = std::max(slid, length(now - stands.position));
                    }
                }
            }
        }
    }
    std::printf("      jolted with up to %.2f m/s2: moved by at most %.1e of its way, its base slid %.2f mm\n", hardest, farthest, slid * 1000);
    CHECK_MSG(hardest > 0.99 * kJolt, number(hardest));
}

const ArmUses::Spot kSpots[]{{0.20, 0, 0}, {0.15, 35, 30}, {0.17, -50, -60}};

void testArmPresses() {
    test("control: the anchored SO-101 presses each button with its motors alone, at three spots, and lets go of it");
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Button)) {
        std::printf("      %s", each.where().c_str());
        for (const ArmUses::Spot& spot : kSpots) {
            ArmUses arm(each.form, each.plan, spot, 0);
            arm.wait(0.5);
            CHECK(!isOn(each.form, arm.angle()));
            arm.press(each.form.highest);
            const double down = arm.angle();
            CHECK_MSG(isOn(each.form, down) && down > 0.9 * each.form.highest, each.where() + number(down * 1000) + " mm");
            arm.release();
            arm.wait(0.5);
            CHECK_MSG(std::fabs(arm.angle()) < 1e-6, each.where() + "it did not spring back");
            CHECK(arm.worstPoseError() < 1e-5);
            std::printf(" down by %.2f of %.2f mm with up to %.1f N;", down * 1000, each.form.highest * 1000, arm.hardest);
        }
        std::printf("\n");
    }
}

void testArmFlips() {
    test("control: the anchored SO-101 flips each switch on and off with its motors alone, at three spots, and it stays");
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Switch)) {
        std::printf("      %s", each.where().c_str());
        for (const ArmUses::Spot& spot : kSpots) {
            ArmUses arm(each.form, each.plan, spot, 0);
            for (const bool on : {true, false}) {
                arm.flip(on);
                arm.wait(0.5);
                const double now = arm.angle();
                CHECK_MSG(isOn(each.form, now) == on && std::fabs(now - angleAt(each.form, on)) < 1e-6, each.where() + number(now / kDegree) + " degrees");
            }
            CHECK(arm.worstPoseError() < 1e-5);
            std::printf(" on and off with up to %.1f N;", arm.hardest);
        }
        std::printf("\n");
    }
}

void testArmTurns() {
    test("control: the anchored SO-101 turns each knob by 90 degrees and back with its motors alone, at three spots, and it stays");
    const double kTurn = 90, kFrom = 0.3;
    for (const ControlCase& each : everySizeAndResistance(ControlKind::Knob)) {
        std::printf("      %s", each.where().c_str());
        for (const ArmUses::Spot& spot : kSpots) {
            ArmUses arm(each.form, each.plan, spot, kFrom);
            for (const double degrees : {kTurn, -kTurn}) {
                const double before = arm.angle();
                arm.turn(degrees);
                const double left = arm.angle(), turned = (left - before) / kDegree;
                CHECK_MSG(std::fabs(turned - degrees) < 0.1 * kTurn, each.where() + "turned by " + number(turned));
                CHECK_NEAR(shareOf(each.form, left) - shareOf(each.form, before), turned / 300, 1e-9);
                arm.wait(0.5);
                CHECK_MSG(arm.angle() == left, each.where() + "it did not stay");
                std::printf(" %.1f", turned);
            }
            CHECK(arm.worstPoseError() < 1e-5);
            std::printf(" degrees with up to %.1f N;", arm.hardest);
        }
        std::printf("\n");
    }
}

}

void testControlFormulas() {
    testSprings();
    testShapesOfControls();
    testButtonForce();
    testButtonSpringsBack();
    testSwitchForce();
    testSwitchSnaps();
    testKnobFriction();
}

void testControlsAtRest() { testControlsStay(), testWeightsOnButtons(), testBouncyCubeOnButton(), testHeavyOnButtonEnd(), testCubeOnPlateOnButton(); }

void testControlsJolted() { testJolts(); }

void testArmPressesButtons() { testArmPresses(); }

void testArmFlipsSwitches() { testArmFlips(); }

void testArmTurnsKnobs() { testArmTurns(); }
