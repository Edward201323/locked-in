// Bodies that hang on one that nothing holds, and the arm on a base that nobody screwed down.

#include "loose_tests.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <functional>

#include "app/part_touches.h"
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

    test("loose: what lay asleep on a base falls when that is held somewhere else, and all goes on when it is let go");
    World world;
    world.add(bodyOf(floorBelow(), {}, {}, Motion::Still));
    HingePlan pin;
    pin.bodyA = world.add(bodyOf(box({0.2, 0.2, 0.1}), {{0, 0, 0.05}, {}})), pin.bodyB = world.add(bodyOf(box({0.02, 0.02, 0.1}), {}));
    pin.inA = {{0.15, 0, 0.1}, kAboutY}, pin.inB = {{0, 0, 0.05}, kAboutY};
    world.addHinge(pin);
    const int lying = world.add(bodyOf(box({0.05, 0.05, 0.05}), {{0, 0, 0.125}, {}}));
    const auto run = [&](double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    };
    run(20);
    CHECK(world.isAsleep(lying) && world.isAsleep(pin.bodyA) && world.isAsleep(pin.bodyB));
    CHECK_NEAR(world.pose(lying).position.z, 0.125, 1e-4);
    world.holdAt(pin.bodyA, {{1, 0, 0.5}, {}});
    run(1);
    CHECK_NEAR(world.pose(lying).position.z, 0.025, 1e-4);
    CHECK_VEC(world.pose(pin.bodyA).position, (Vec3{1, 0, 0.5}), 1e-12);
    CHECK_NEAR(world.pose(pin.bodyB).position.x, 1.15, 0.06);
    world.letGo(pin.bodyA);
    run(1);
    CHECK_MSG(world.pose(pin.bodyA).position.z < 0.2, number(world.pose(pin.bodyA).position.z));
}

// ----------------------------------------------------------------------------------------------------------------- the arm

const std::vector<double> kFolded;  // As the real arm rests.

std::vector<double> anglesOf(const std::vector<double>& degrees) {
    return degrees.empty() ? modelJointsFor(armFiles().arm, kFoldedPose) : modelAngles(degrees);
}

ArmScene looseArm(const std::vector<double>& degrees, bool letsThingsSleep = false, const Robot& robot = armFiles().arm.robot,
                  bool hasFloor = true) {
    return ArmScene(anglesOf(degrees), kArmMotors, letsThingsSleep, robot, hasFloor, Motion::Free);
}

// How far its base went, and by how much it leans.
double wentBy(const ArmScene& scene) {
    const Vec3 way = scene.world.pose(scene.arm.base).position - armFiles().onFloor.position;
    return length(way);
}
double leanDegrees(const ArmScene& scene) {
    return std::acos(std::min(mat3Of(scene.world.pose(scene.arm.base).turn).z.z, 1.0)) / kRadiansPerDegree;
}

std::vector<Weighed> weighedLinks(const ArmInWorld& arm) {
    const Robot& robot = armFiles().arm.robot;
    std::vector<Pose> inBody(robot.links.size());  // Links that are fixed to each other are one body.
    for (const Joint& joint : robot.joints) {
        if (joint.type == JointType::Fixed) inBody[joint.child] = inBody[joint.parent] * poseOf(joint.origin);
    }
    std::map<int, Mass> masses;
    for (size_t link = 0; link < robot.links.size(); ++link) {
        Mass& mass = masses[arm.bodyOfLink[link]];
        if (robot.links[link].mass.kg > 0) mass = together(mass, movedBy(robot.links[link].mass, inBody[link]));
    }
    std::vector<Weighed> all;
    for (const auto& [body, mass] : masses) all.push_back({body, mass});
    return all;
}

// What arm_tipping.py says of the arm as it is now.
struct Tipping {
    double inside = 0, below = 0, above = 0;  // In metres, and the angles of a hinge nearest to where it is.
};
Tipping tippingOf(const ArmScene& scene, double load, int hinge) {
    std::string command = "\"" TEST_PYTHON "\" \"" TEST_ARM_TIPPING "\" \"" TEST_URDF "\" " + number(load) + " " + number(hinge);
    for (int i = 0; i < 6; ++i) command += " " + number(scene.world.angle(i));
    Tipping said;
    FILE* const script = popen(command.c_str(), "r");
    CHECK(script && std::fscanf(script, "%lf %lf %lf", &said.inside, &said.below, &said.above) == 3);
    if (script) CHECK(pclose(script) == 0);
    return said;
}

void testLooseArmInAir() {
    test("loose arm: in the air it falls as a stone does, and its motors push it nowhere, also when its links hit each other");
    const struct {
        double gravity, seconds;
    } falls[] = {{kGravity, 3}, {0, 20}};
    for (const auto& [gravity, seconds] : falls) {
        World world(Settings{{0, 0, -gravity}, false});
        const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, {}, modelAngles({0, -60, 0, 30, 0, 0}), kArmMotors, Motion::Free);
        const std::vector<Weighed> weighed = weighedLinks(arm);
        const Sums first = sumsOf(world, weighed);
        Random random(3);
        double farthest = 0, turned = 0, fastest = 0;
        int touches = 0;
        for (long i = 0; i < stepsIn(seconds); ++i) {
            for (int hinge = 0; i % 120 == 0 && hinge < world.hingeCount(); ++hinge) world.setGoal(hinge, {random.between(-1.8, 1.8), 0});
            world.step();
            const double t = world.seconds();
            const Sums now = sumsOf(world, weighed);
            touches += !world.touches().empty();
            farthest = std::max(farthest, length(now.centre - first.centre - Vec3{0, 0, -gravity * t * t / 2}));
            turned = std::max(turned, length(now.turning));
            for (int hinge = 0; hinge < world.hingeCount(); ++hinge) fastest = std::max(fastest, std::fabs(world.turningSpeed(hinge)));
        }
        CHECK_MSG(farthest < 1e-9, "its middle is " + number(farthest) + " m off");
        CHECK_MSG(turned < 1e-11, "it turns with " + number(turned) + " kg m2/s");
        CHECK_MSG(fastest > 2, "its motors only turned with " + number(fastest));
        CHECK_MSG(touches > 20, "its links hit each other in " + number(touches) + " steps");
        std::printf("      after %.0f s its middle is %.1e m off, its turning momentum %.1e kg m2/s; its links hit each other in %d steps\n",
                    seconds, farthest, turned, touches);
    }
}

const std::vector<std::vector<double>> kPosesThatStand = {
    kFolded, {0, -30, -75, -5, 0, 0}, {-100, -60, 0, 30, 0, 0}, {100, -90, 80, 40, 0, 0}, {-80, -60, 20, 60, 45, 60}};

void testStanding() {
    test("loose arm: folded and in four other poses it stands a minute without creeping, shaking or tipping, and falls asleep");
    for (const std::vector<double>& degrees : kPosesThatStand) {
        for (bool sleeps : {false, true}) {
            ArmScene scene = looseArm(degrees, sleeps);
            scene.run(2);  // Its motors sag first.
            const physics::Pose settled = scene.world.pose(scene.arm.base);
            std::vector<double> angles;
            for (int hinge = 0; hinge < 6; ++hinge) angles.push_back(scene.world.angle(hinge));
            const Tipping said = tippingOf(scene, 0, 1);
            CHECK_MSG(said.inside > 0.005, "the script says that it stands with " + number(said.inside * 1000) + " mm to spare");
            double fastest = 0, turned = 0, asleepAt = -1;
            for (long i = stepsIn(58); i > 0; --i) {
                scene.world.step();
                for (int body : scene.arm.bodyOfLink) {
                    if (body >= 0) fastest = std::max(fastest, length(scene.world.velocity(body)) + 0.1 * length(scene.world.spin(body)));
                }
                if (asleepAt < 0 && scene.world.isAsleep(scene.arm.base)) asleepAt = scene.world.seconds();
            }
            for (int hinge = 0; hinge < 6; ++hinge) turned = std::max(turned, std::fabs(scene.world.angle(hinge) - angles[hinge]));
            const physics::Pose end = scene.world.pose(scene.arm.base);
            const double crept = length(end.position - settled.position), leaned = length(wayBetween(settled.turn, end.turn));
            std::printf("      %.0f mm to spare: went %.4f mm at first, crept %.6f mm, %.1e rad, joints %.1e rad, at most %.1e m/s, asleep at %.1f s\n",
                        said.inside * 1000, length(settled.position - armFiles().onFloor.position) * 1000, crept * 1000, leaned, turned, fastest, asleepAt);
            CHECK_MSG(wentBy(scene) < 0.0005, "it went " + number(wentBy(scene) * 1000) + " mm");
            CHECK_MSG(crept < 0.00001 && leaned < 0.0001, "it crept " + number(crept * 1000) + " mm");
            CHECK_MSG(leanDegrees(scene) < 0.1, number(leanDegrees(scene)));
            CHECK_MSG(fastest < 0.001, "it shook with " + number(fastest) + " m/s");
            CHECK(!sleeps || (asleepAt > 0 && asleepAt < 5));
        }
    }
}

void testTipping() {
    test("loose arm: reaching out slowly it tips within 1 degree of where the script says that its middle leaves its base");
    const double kDegreesPerSecond = 1, kTipped = 0.1;
    double mostOff = 0;
    for (double load : {0.0, 0.05, 0.15}) {
        for (double pan : {0.0, 90.0, -35.0}) {
            for (int way : {1, -1}) {
                Robot robot = armFiles().arm.robot;
                const double inertia = load * 0.02 * 0.02 / 6;  // As a cube of 2 cm.
                if (load > 0) robot.links[armFiles().arm.tipLink].mass = {load, {}, {{inertia, 0, 0}, {0, inertia, 0}, {0, 0, inertia}}};
                const std::vector<double> start{pan, -22, -75, -5, 0, 0};
                ArmScene scene = looseArm(start, false, robot);
                scene.run(2);
                const int lift = scene.hinge(1);
                const std::string where = number(load * 1000) + " g, turned by " + number(pan) + (way > 0 ? ", forward: " : ", back: ");
                CHECK_MSG(leanDegrees(scene) < kTipped / 10, where + "it leans before it reaches out");
                const double from = start[1] * kRadiansPerDegree, speed = way * kDegreesPerSecond * kRadiansPerDegree;
                const double began = scene.world.seconds();
                while (leanDegrees(scene) < kTipped && scene.world.seconds() < began + 80 / kDegreesPerSecond) {
                    scene.world.setGoal(lift, {from + speed * (scene.world.seconds() - began), speed});
                    scene.world.step();
                }
                const Tipping said = tippingOf(scene, load, lift);
                const double now = scene.world.angle(lift), edge = now - said.below < said.above - now ? said.below : said.above;
                const double late = (now - edge) * way / kRadiansPerDegree;
                CHECK_MSG(leanDegrees(scene) >= kTipped, where + "it did not tip");
                CHECK_MSG(std::fabs(late) < 1, where + "it tipped " + number(late) + " degrees late");
                mostOff = std::max(mostOff, std::fabs(late));
                std::printf("      %stips at %.2f degrees, the script says %.2f\n", where.c_str(), now / kRadiansPerDegree, edge / kRadiansPerDegree);
                scene.world.setGoal(lift, {now, 0});
                scene.run(3);
                CHECK_MSG(leanDegrees(scene) > 45, where + "it only leans by " + number(leanDegrees(scene)));
            }
        }
    }
    std::printf("      off by at most %.2f degrees\n", mostOff);
}

void testArmOnSlope() {
    test("loose arm: on a slope it slides within 1 degree of the angle that its friction gives");
    for (const PartMaterial& material : {kTableTop, kWood, kIce}) {
        for (double turned : {180.0, 90.0}) {  // Uphill and across. Folded and facing down it would tip first.
            const double friction = frictionBetween(physicsOf(kPlastic), physicsOf(material));
            const auto slidOn = [&](double degrees, double fromSecond, double toSecond) {
                World world(Settings{{0, 0, -kGravity}, false});
                const Quat slope = turnAlong(Vec3{0, 1, 0} * (degrees * kRadiansPerDegree));
                const Mat3 axes = mat3Of(slope);
                world.add(bodyOf(box({6, 6, 0.1}), {axes.z * -0.05, slope}, physicsOf(material), Motion::Still));
                const Pose start{axes.z * armFiles().onFloor.position.z, slope * turnAlong({0, 0, turned * kRadiansPerDegree})};
                const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, start, anglesOf(kFolded),
                                              kArmMotors, Motion::Free);
                const auto runTo = [&](double seconds) {
                    while (world.seconds() < seconds - kStep / 2) world.step();
                    return world.pose(arm.base);
                };
                const Pose from = runTo(fromSecond), to = runTo(toSecond);
                CHECK_MSG(std::acos(std::min(dot(mat3Of(to.turn).z, axes.z), 1.0)) < 0.02, "it tipped on " + std::string(material.name));
                return dot(to.position - from.position, axes.x);
            };
            const double angle = std::atan(friction) / kRadiansPerDegree, steep = (angle + 1) * kRadiansPerDegree;
            // As its motors sag at first, the jolt moves it by a hair.
            const double jolt = slidOn(angle - 1, 0, 1), below = slidOn(angle - 1, 1, 20), above = slidOn(angle + 1, 0, 1.5);
            const double formula = kGravity * (std::sin(steep) - friction * std::cos(steep)) * 1.5 * 1.5 / 2;
            const std::string where = std::string(material.name) + ", turned by " + number(turned) + ": ";
            std::printf("      %sslides at %.1f degrees: a degree below it %.2f mm at first and then %.4f mm in 19 s, a degree above it"
                        " %.1f mm where the formula says %.1f\n",
                        where.c_str(), angle, jolt * 1000, below * 1000, above * 1000, formula * 1000);
            CHECK_MSG(std::fabs(jolt) < 0.002 && std::fabs(below) < 0.0001, where + "it slid " + number(below * 1000) + " mm where it should stay");
            CHECK_MSG(std::fabs(above / formula - 1) < 0.1, where + "slid " + number(above) + " m, formula " + number(formula));
        }
    }
}

void testQuickMoves() {
    test("loose arm: a quick move makes its base slide or rock, a slow one of the same way does not");
    const struct {
        const char* what;
        std::vector<double> from, to;
    } moves[] = {{"turning", {-80, -60, 0, 30, 0, 0}, {80, -60, 0, 30, 0, 0}},
                 {"unfolding", {0, -90, 60, 30, 0, 0}, {0, -30, -75, -5, 0, 0}}};
    for (const auto& [what, from, to] : moves) {
        const std::vector<double> start = modelAngles(from), end = modelAngles(to);
        const auto movedBase = [&, &from = from](double seconds, double& lean) {
            ArmScene scene = looseArm(from);
            scene.run(2);
            const Pose before = scene.world.pose(scene.arm.base);
            double farthest = 0;
            lean = 0;
            for (long i = stepsIn(seconds + 2); i > 0; --i) {
                const double t = scene.world.seconds() - 2, share = seconds > 0 ? std::clamp(t / seconds, 0.0, 1.0) : 1;
                const double smooth = share * share * (3 - 2 * share), faster = seconds > 0 ? 6 * share * (1 - share) / seconds : 0;
                for (int k = 0; k < kJointCount; ++k) {
                    const int joint = armFiles().arm.jointMaps[k].modelJoint;
                    const double way = end[joint] - start[joint];
                    scene.world.setGoal(scene.hinge(k), {start[joint] + way * smooth, way * faster});
                }
                scene.world.step();
                const Pose now = scene.world.pose(scene.arm.base);
                farthest = std::max(farthest, length(now.position - before.position) + 0.05 * length(wayBetween(before.turn, now.turn)));
                lean = std::max(lean, leanDegrees(scene));
            }
            return farthest;
        };
        double quickLean = 0, slowLean = 0;
        const double quick = movedBase(0, quickLean), slow = movedBase(6, slowLean);
        std::printf("      %s at once moves the base by %.1f mm and leans it by %.1f degrees, in 6 s by %.3f mm and %.3f degrees\n",
                    what, quick * 1000, quickLean, slow * 1000, slowLean);
        CHECK_MSG(quick > 0.002, std::string(what) + ": " + number(quick * 1000) + " mm");
        CHECK_MSG(slow < 0.0001 && slowLean < 0.05, std::string(what) + ": " + number(slow * 1000) + " mm");
    }
}

void testDropping() {
    test("loose arm: thrown down in any way it is not thrown back up, sinks into nothing and comes to rest");
    Random random(11);
    double highest = 0, deepest = 0, latest = 0, fastest = 0;
    for (int i = 0; i < 12; ++i) {
        World world;
        world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
        const Pose start{{0, 0, 0.6}, i ? turnAlong(random.direction() * random.between(0, M_PI)) : Quat{}};
        const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, start,
                                      anglesOf(i % 2 ? std::vector<double>{30, 40, -30, 20, 0, 30} : kFolded), kArmMotors, Motion::Free);
        const std::vector<Weighed> weighed = weighedLinks(arm);
        const double from = sumsOf(world, weighed).centre.z;
        double lowest = from;
        while (!world.isAsleep(arm.base) && world.seconds() < 30) {
            world.step();
            const Sums now = sumsOf(world, weighed);
            lowest = std::min(lowest, now.centre.z);
            highest = std::max(highest, now.centre.z - lowest);  // How far it came up again.
            for (const Touch& touch : world.touches()) deepest = std::max(deepest, -touch.gapMetres);
            for (int hinge = 0; hinge < 6; ++hinge) fastest = std::max(fastest, std::fabs(world.turningSpeed(hinge)));
        }
        CHECK_MSG(world.isAsleep(arm.base), "throw " + number(i) + " is still awake after 30 s");
        latest = std::max(latest, world.seconds());
    }
    std::printf("      its middle came up again by at most %.0f mm, %.2f mm deep, joints at most %.1f rad/s, at rest after %.1f s\n",
                highest * 1000, deepest * 1000, fastest, latest);
    CHECK_MSG(highest < 0.3, number(highest));
    CHECK_MSG(deepest < 0.003, number(deepest));
    CHECK_MSG(fastest < 30, number(fastest));
}

void testArmsTogether() {
    test("loose arm: one falls onto another, they push each other, sink into nothing and come to rest");
    World world;
    world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
    const auto put = [&](Vec3 at, double turned, const std::vector<double>& degrees) {
        const Pose base{at + armFiles().onFloor.position, turnAlong({0, 0, turned * kRadiansPerDegree})};
        return addArm(world, armFiles().arm.robot, armFiles().pieces, base, modelAngles(degrees), kArmMotors, Motion::Free);
    };
    const ArmInWorld standing = put({}, 0, {0, -30, -75, -5, 0, 0}), swinging = put({-0.3, 0.02, 0}, 0, {0, -25, -75, -5, 0, 0});
    for (long i = stepsIn(2); i > 0; --i) world.step();
    const Pose before = world.pose(standing.base);
    const auto leanOf = [&](int body) { return std::acos(std::min(mat3Of(world.pose(body).turn).z.z, 1.0)) / kRadiansPerDegree; };
    CHECK(leanOf(standing.base) < 0.1 && leanOf(swinging.base) < 0.1);
    const Arm& model = armFiles().arm;
    world.setGoal(swinging.hingeOfJoint[model.jointMaps[1].modelJoint], {60 * kRadiansPerDegree, 0});
    bool haveMet = false;
    double deepest = 0;
    while (world.seconds() < 25 && !(world.seconds() > 5 && world.isAsleep(standing.base) && world.isAsleep(swinging.base))) {
        world.step();
        const auto isOf = [](const ArmInWorld& arm, int body) {
            return std::find(arm.bodyOfLink.begin(), arm.bodyOfLink.end(), body) != arm.bodyOfLink.end();
        };
        for (const Touch& touch : world.touches()) {
            haveMet |= (isOf(standing, touch.bodyA) && isOf(swinging, touch.bodyB)) || (isOf(standing, touch.bodyB) && isOf(swinging, touch.bodyA));
            deepest = std::max(deepest, -touch.gapMetres);
        }
    }
    CHECK(haveMet);
    CHECK_MSG(deepest < 0.003, number(deepest));
    CHECK(world.isAsleep(standing.base) && world.isAsleep(swinging.base));
    std::printf("      the one that was hit leans by %.0f degrees and went %.0f mm, the other leans by %.0f; at rest after %.1f s\n",
                leanOf(standing.base), length(world.pose(standing.base).position - before.position) * 1000, leanOf(swinging.base),
                world.seconds());
}

void testHolding() {
    test("loose arm: held it stands still in its place whatever its joints do, and let go it is loose again");
    ArmScene scene = looseArm({0, 0, 0, 0, 0, 0}, true);
    scene.run(1);
    CHECK_MSG(leanDegrees(scene) > 5, "it falls at once");
    scene.world.holdAt(scene.arm.base, armFiles().onFloor);
    const auto isInPlace = [&] {
        const Pose now = scene.world.pose(scene.arm.base);
        return length(now.position - armFiles().onFloor.position) < 1e-12 && length(wayBetween(now.turn, {})) < 1e-12;
    };
    CHECK(isInPlace());
    for (int k = 0; k < kGripper; ++k) scene.world.setOnPath(scene.hinge(k), true);
    for (long i = stepsIn(2); i > 0; --i) {
        const double t = scene.world.seconds();
        scene.world.setGoal(scene.hinge(0), {std::sin(8 * t), 8 * std::cos(8 * t)});
        scene.world.step();
    }
    CHECK(isInPlace());
    CHECK(scene.world.velocity(scene.arm.base).x == 0 && scene.world.massKg(scene.arm.base) == 0);
    const ArmScene anchored(modelAngles({0, 0, 0, 0, 0, 0}));
    const std::vector<Mat4> expected = [&] {
        std::vector<double> angles(armFiles().arm.robot.joints.size());
        for (size_t joint = 0; joint < angles.size(); ++joint) {
            if (anchored.arm.hingeOfJoint[joint] >= 0) angles[joint] = scene.world.angle(anchored.arm.hingeOfJoint[joint]);
        }
        return forwardKinematics(armFiles().arm.robot, angles);
    }();
    const Mat4 tip = matrixOf(armFiles().onFloor) * expected[armFiles().arm.gripperLink];
    const Mat4 found = matrixOf(scene.world.pose(scene.body("gripper_link")));
    for (int n = 0; n < 12; ++n) CHECK_NEAR(found.at(n / 4, n % 4), tip.at(n / 4, n % 4), 1e-9);
    scene.world.letGo(scene.arm.base);
    for (int k = 0; k < kGripper; ++k) scene.world.setOnPath(scene.hinge(k), false);
    scene.run(2);
    CHECK_MSG(leanDegrees(scene) > 5, "let go it falls again");
}

void testSamenessOfLoose() {
    test("loose arm: the same start gives the same motion to the last bit, also from a saved state");
    const auto lively = [] {
        ArmScene scene = looseArm({-40, 45, -30, 30, 0, 45}, true);
        for (int i = 0; i < 4; ++i) scene.world.add(bodyOf(box({0.04, 0.04, 0.04}), {{0.36, -0.1 + 0.045 * i, 0.02}, {}}, physicsOf(kWood)));
        scene.world.setGoal(scene.hinge(0), {40 * kRadiansPerDegree, 0});
        return scene;
    };
    const auto isSame = [](const World& a, const World& b) {
        for (int body = 0; body < a.bodyCount(); ++body) {
            const Pose poseA = a.pose(body), poseB = b.pose(body);
            if (std::memcmp(&poseA, &poseB, sizeof poseA) != 0) return false;
        }
        return true;
    };
    ArmScene one = lively(), two = lively();
    one.run(0.7), two.run(0.7);
    World again = one.world;
    one.run(1.5), two.run(1.5);
    for (long i = stepsIn(1.5); i > 0; --i) again.step();
    CHECK(isSame(one.world, two.world) && isSame(one.world, again));
}

uint64_t markOf(const World& world, uint64_t mark) {
    for (int body = 0; body < world.bodyCount(); ++body) {
        const Pose pose = world.pose(body);
        unsigned char bytes[sizeof pose];
        std::memcpy(bytes, &pose, sizeof pose);
        for (unsigned char byte : bytes) mark = (mark ^ byte) * 1099511628211ull;
    }
    return mark;
}

void testDemoOnLooseArm() {
    test("loose arm: the demo recording played on it throws nothing about");
    const std::vector<Sample> samples = samplesOf(TEST_DEMO);
    CHECK(samples.size() > 5000);
    ArmScene scene(samples[0].angles, kArmMotors, true, armFiles().arm.robot, true, Motion::Free);
    size_t next = 1;
    double tippedAt = -1, fastest = 0, atTip = 0, went = 0, slid = 0;
    while (scene.world.seconds() < samples.back().seconds) {
        const double now = scene.world.seconds();
        while (next + 1 < samples.size() && samples[next].seconds < now) ++next;
        const Sample &a = samples[next - 1], &b = samples[next];
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double speed = (b.angles[joint] - a.angles[joint]) / (b.seconds - a.seconds);
            scene.world.setGoal(scene.hinge(k), {a.angles[joint] + speed * (now - a.seconds), speed});
        }
        scene.world.step();
        if (leanDegrees(scene) < 1 && tippedAt < 0) went = wentBy(scene);
        if (tippedAt < 0 && leanDegrees(scene) > 30) {
            tippedAt = scene.world.seconds(), atTip = scene.world.angle(scene.hinge(1)) / kRadiansPerDegree, slid = went;
        }
        fastest = std::max(fastest, length(scene.world.velocity(scene.arm.base)));
    }
    std::printf("      it tipped at %.1f of %.1f s with the shoulder at %.0f degrees, having slid %.1f mm; at the end it leans by %.0f degrees,"
                " %.0f mm from its place; its base went at most %.1f m/s\n", tippedAt, samples.back().seconds, atTip, slid * 1000,
                leanDegrees(scene), wentBy(scene) * 1000, fastest);
    CHECK_MSG(fastest < 3, number(fastest));
}

}

void lookAtTouches(const World& world) {
    static volatile size_t seen = 0;
    seen = seen + touchesOf(world, std::vector<BodyOwner>(world.bodyCount()), {world, {0.5, -0.8, 0.6}}).size();
}

namespace {

// What hinges, end stops and motors do, without the search for where things touch: --mark hinges has both in it.
void testArmThatTouchesNothing() {
    test("loose arm: one that touches nothing, fixed or loose, falling or not, moves to the last bit as it always did");
    uint64_t mark = 14695981039346656037ull;
    for (Motion base : {Motion::Still, Motion::Free}) {
        for (double gravity : {kGravity, 0.0}) {
            World world(Settings{{0, 0, -gravity}, true});
            addArm(world, armFiles().arm.robot, armFiles().pieces, {armFiles().onFloor.position, turnAlong({0.7, 0.3, 0.2})},
                   modelAngles({-40, 45, -30, 30, 0, 45}), kArmMotors, base);
            Random random(5);
            size_t touches = 0;
            for (long i = 0; i < stepsIn(3.5); ++i) {
                for (int hinge = 0; i % 160 == 0 && hinge < world.hingeCount(); ++hinge) world.setGoal(hinge, {random.between(-1.5, 1.5), 0});
                world.step();
                touches += world.touches().size();
            }
            CHECK(touches == 0);
            mark = markOf(world, mark);
        }
    }
    std::printf("      its mark is %llu\n", static_cast<unsigned long long>(mark));
#ifdef _WIN32  // Another computer rounds the last digit differently, and has a number of its own.
    CHECK(mark == 16177187334009904512ull);
#endif
}

}

// Fixed and loose, pushing boxes, thrown down and in the air: all that hinges, end stops and motors do is in it.
uint64_t markOfHinges(bool isLookedAt) {
    uint64_t mark = 14695981039346656037ull;
    for (Motion base : {Motion::Still, Motion::Free}) {
        for (const auto& [gravity, height] : {std::pair(kGravity, 0.0), std::pair(kGravity, 0.4), std::pair(0.0, 1.0)}) {
            World world(Settings{{0, 0, -gravity}, true});
            world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
            const physics::Pose at{Vec3{0, 0, height} + armFiles().onFloor.position, height > 0 ? turnAlong({0.7, 0.3, 0.2}) : Quat{}};
            addArm(world, armFiles().arm.robot, armFiles().pieces, at, modelAngles({-40, 45, -30, 30, 0, 45}), kArmMotors, base);
            for (int i = 0; i < 6; ++i) {
                world.add(bodyOf(box({0.04, 0.04, 0.04}), {{0.36, -0.1 + 0.045 * i, 0.02 + height}, {}}, physicsOf(kWood)));
            }
            Random random(5);
            for (long i = 0; i < stepsIn(4); ++i) {
                for (int hinge = 0; i % 160 == 0 && hinge < world.hingeCount(); ++hinge) {
                    world.setGoal(hinge, {random.between(-1.5, 1.5), 0});
                }
                world.step();
                if (isLookedAt) lookAtTouches(world);
            }
            mark = markOf(world, mark);
        }
    }
    return mark;
}

void testLooseHinges() {
    testTumbling();
    testLooseFormulas();
}

void testLooseArm() {
    testArmThatTouchesNothing();
    testLooseArmInAir();
    testStanding();
    testTipping();
    testArmOnSlope();
    testQuickMoves();
    testDropping();
    testArmsTogether();
    testHolding();
    testSamenessOfLoose();
    testDemoOnLooseArm();
}

// The slowest picture of each, in ms. Before: what a push does to an arm was worked out for all that is near it. After: only where
// something pushes. Both move the same to the last bit.
//                                            before    after
//   stand and turn around ten boxes            0.66     0.64
//   fall over, inside each other at first     17.35    14.72   This came first. The arms begin up to 40 mm inside each other.
//   fall over onto the boxes                   1.69     1.68   The same poses, moved apart until the editor finds nothing inside.
//   fall onto them and each other              1.74     1.69
//   stand side by side on a table              0.82     0.81
//   the same, one plays the demo               1.00     0.87
//   the demo with two arms in the way          1.34     1.30
//   the demo on top of another arm             2.65     1.50
int timeLooseArms() {
    const int kTimes = 5;
    const double kFast = 2;
    std::printf("\nThree loose arms, all awake, as above.\n");
    struct Standing {
        double x, y, up, turnDegrees;
    };
    struct Scene {
        const char* name;
        double seconds, gravity;
        std::vector<Standing> arms;
        std::function<std::vector<double>(int arm, double seconds)> angles;
        double tableHeight = 0;
        bool hasBoxes = false;
        bool beginsInside = false;  // Then it is only shown, as the editor keeps things out of each other.
    };
    const std::vector<Sample> demo = samplesOf(TEST_DEMO);
    const std::vector<double> folded = modelJointsFor(armFiles().arm, kFoldedPose);
    const auto swinging = [](std::vector<double> degrees, std::vector<double> sweep) {
        return [degrees, sweep](int, double seconds) {
            std::vector<double> now = degrees;
            for (int k = 0; k < kJointCount; ++k) now[k] += sweep[k] * std::sin(seconds * M_PI / 2);
            return modelAngles(now);
        };
    };
    const auto firstPlaysDemo = [&demo](std::vector<double> others) {
        return [&demo, others](int arm, double seconds) { return arm == 0 ? anglesAt(demo, seconds) : others; };
    };
    const auto around = [](double fromMiddle) {
        std::vector<Standing> arms;
        for (int i = 0; i < 3; ++i) {
            const double turn = 2 * M_PI * i / 3;
            arms.push_back({-fromMiddle * std::cos(turn), -fromMiddle * std::sin(turn), 0, 120.0 * i});
        }
        return arms;
    };
    const auto fallingOver = swinging({0, 10, -30, 20, 0, 30}, {30, 40, 0, 30, 0, 30});
    const std::vector<Standing> sideBySide{{-0.1, 0, 0.2, 0}, {-0.1, 0.16, 0.2, 0}, {-0.1, -0.16, 0.2, 0}};
    const std::vector<Standing> oneBehind{{-0.2, 0, 0.2, 0}, {0.08, 0.075, 0.2, 0}, {0.08, -0.075, 0.2, 0}};
    // As in a scene that Edward saved.
    const std::vector<Standing> oneOverAnother{{-0.21756, -0.04949, 0.23534, 0}, {-0.25, -0.37, 0, 0}, {-0.23, -0.07, 0, 0}};
    const std::vector<double> asSaved{0.02762, -1.776303, 1.556909, 1.408927, 1.769299, 0, 0.103199};
    const Scene scenes[] = {
        {"stand and turn around ten boxes", 8, kGravity, around(0.3), swinging({0, -60, 0, 30, 0, 0}, {60, 0, 0, 0, 0, 0}), 0, true},
        {"fall over, inside each other at first", 8, kGravity, around(0.3), fallingOver, 0, true, true},
        {"fall over onto the boxes", 8, kGravity, around(0.41), fallingOver, 0, true},
        {"fall onto them and each other", 8, kGravity, around(0.35), swinging({0, -30, -75, -5, 0, 30}, {30, 90, 30, 30, 40, 30}), 0, true},
        {"stand side by side on a table", 8, kGravity, sideBySide, [&](int, double) { return folded; }, 0.2},
        {"the same, one plays the demo", 45, kGravity, sideBySide, firstPlaysDemo(folded), 0.2},
        {"the demo with two arms in the way", 45, kGravity, oneBehind, firstPlaysDemo(folded), 0.2},
        {"the demo on top of another arm", 45, 24.8, oneOverAnother, firstPlaysDemo(asSaved)},
    };
    bool areFast = true;
    for (const Scene& scene : scenes) {
        std::vector<double> times(std::lround(scene.seconds * 60), 1e300);
        double slowestOfOne = 0;
        size_t touches = 0;
        bool isInside = false, meetsBox = false, meetsArm = false;
        for (int time = 0; time < kTimes; ++time) {
            World world(Settings{{0, 0, -scene.gravity}, false});
            world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still));
            if (scene.tableHeight > 0) {
                world.add(bodyOf(box({0.8, 0.8, scene.tableHeight}), {{0, 0, scene.tableHeight / 2}, {}}, physicsOf(kTableTop), Motion::Still));
            }
            std::vector<int> armOf(world.bodyCount(), -1);  // By body.
            std::vector<ArmInWorld> arms;
            for (const Standing& at : scene.arms) {
                const int arm = static_cast<int>(arms.size());
                const physics::Pose base{Vec3{at.x, at.y, at.up} + armFiles().onFloor.position, turnAlong({0, 0, at.turnDegrees * kRadiansPerDegree})};
                arms.push_back(addArm(world, armFiles().arm.robot, armFiles().pieces, base, scene.angles(arm, 0), kArmMotors, Motion::Free));
                armOf.resize(world.bodyCount(), arm);
            }
            const int firstBox = world.bodyCount();
            for (int i = 0; scene.hasBoxes && i < 10; ++i) {
                const Vec3 at{0.045 * (i % 3) - 0.045, 0.045 * (i / 3 % 3) - 0.045, 0.02 + 0.041 * (i / 9)};
                world.add(bodyOf(box({0.04, 0.04, 0.04}), {at, {}}, physicsOf(kWood)));
            }
            armOf.resize(world.bodyCount(), -1);
            for (size_t frame = 0; frame < times.size(); ++frame) {
                const auto start = std::chrono::steady_clock::now();
                for (size_t arm = 0; arm < arms.size(); ++arm) {
                    const std::vector<double> goals = scene.angles(static_cast<int>(arm), frame / 60.0);
                    for (size_t joint = 0; joint < goals.size(); ++joint) {
                        if (arms[arm].hingeOfJoint[joint] >= 0) world.setGoal(arms[arm].hingeOfJoint[joint], {goals[joint], 0});
                    }
                }
                for (long i = stepsIn(1.0 / 60); i > 0; --i) world.step();
                const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                times[frame] = std::min(times[frame], took);
                if (time > 0) continue;
                slowestOfOne = std::max(slowestOfOne, took), touches = std::max(touches, world.touches().size());
                for (const Touch& touch : world.touches()) {
                    const int armA = armOf[touch.bodyA], armB = armOf[touch.bodyB];
                    const bool areArms = armA >= 0 && armB >= 0 && armA != armB;
                    const bool areArmAndBox = (armA >= 0 && touch.bodyB >= firstBox) || (armB >= 0 && touch.bodyA >= firstBox);
                    meetsArm |= areArms, meetsBox |= areArmAndBox;
                    isInside |= frame == 0 && (areArms || areArmAndBox) && touch.gapMetres < -0.002;
                }
            }
        }
        const double slowestAt = (std::max_element(times.begin(), times.end()) - times.begin()) / 60.0;
        const auto over = std::count_if(times.begin(), times.end(), [&](double took) { return took >= kFast; });
        std::sort(times.begin(), times.end());
        std::printf("%38s %6.3f %10.3f %10.3f %10.2f %14.3f   (%zu touches%s%s; %d of %zu over %.0f ms)\n", scene.name,
                    times[times.size() / 2], times[times.size() * 99 / 100], times.back(), slowestAt, slowestOfOne, touches,
                    meetsArm ? ", arm on arm" : "", meetsBox ? ", arm on box" : "", static_cast<int>(over), times.size(), kFast);
        if (isInside != scene.beginsInside) std::printf("%38s begins inside another thing, or does no longer\n", ""), areFast = false;
        if (!scene.beginsInside) areFast &= times.back() < kFast;
    }
    return areFast ? 0 : 1;
}
