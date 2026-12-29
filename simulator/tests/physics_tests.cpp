// The physics against formulas. What the tests measure they work out themselves, from the poses alone.
//   physics_tests [words of a test's name]
//   physics_tests --timing     how long a heap of 50 shapes takes
//   physics_tests --sizes [mm ...]   from which size down it no longer keeps its promises
//   physics_tests --mark       a number that stands for the motion of a heap, to compare runs of the program
//   physics_tests --mark hinges    the same for what moves on hinges
//   physics_tests --mark [hinges] looked-at    the same while the touches are read after each step, as to show them

#include <algorithm>
#include <cstring>
#include <tuple>

#include "arm_tests.h"
#include "control_tests.h"
#include "hinge_friction_tests.h"
#include "hinge_tests.h"
#include "hollow_tests.h"
#include "loose_tests.h"
#include "odd_start_tests.h"
#include "opening_tests.h"
#include "materials.h"
#include "nearest_tests.h"
#include "physics/hollow.h"
#include "physics/hull.h"
#include "physics/mass.h"
#include "physics/world.h"
#include "power_supply_tests.h"
#include "real_grip_tests.h"
#include "real_run_tests.h"
#include "unit_testing.h"

namespace {

using namespace physics;
using physics::Material;

const double kGravity = 9.81;
const double kStep = World::kStepSeconds;

// With --sizes all tests run for one size after the other, instead of the ones that they usually take.
double g_onlySize = 0;
std::vector<double> sizes(const std::vector<double>& usual = {0.01, 0.02, 0.05, 0.1, 0.3, 1.0}) {
    return g_onlySize > 0 ? std::vector<double>{g_onlySize} : usual;
}

Vec3 cube(double side) { return {side, side, side}; }
Quat turnedBy(Vec3 axis, double degrees) { return turnAlong(normalize(axis) * (degrees * kRadiansPerDegree)); }
Quat randomTurn(Random& random) { return turnAlong(random.direction() * random.between(0, M_PI)); }

Material tableTop() { return physicsOf(kTableTop); }
Material withFriction(double friction) {
    Material material;
    material.friction = friction;
    return material;
}
Material bouncing(double restitution) {
    Material material;
    material.restitution = restitution;
    return material;
}

struct Thing {
    ShapePtr shape;
    int body = 0;
};

// Its floor is at z = 0.
struct Scene {
    World world;
    std::vector<Thing> things;  // The floor and tables too.

    explicit Scene(bool letsThingsSleep = true, Vec3 gravity = {0, 0, -kGravity}, bool hasFloor = true)
        : world(Settings{gravity, letsThingsSleep}) {
        if (hasFloor) add(floorBelow(), {}, tableTop(), Motion::Still);
    }
    int add(ShapePtr shape, const Pose& pose, const Material& material = {}, Motion motion = Motion::Free,
            Vec3 velocity = {}, Vec3 spin = {}) {
        BodyPlan plan = bodyOf(shape, pose, material, motion);
        plan.velocity = velocity, plan.spin = spin;
        const int body = world.add(plan);
        things.push_back({shape, body});
        return body;
    }
    int addOnPath(ShapePtr shape, Path path, const Material& material = {}) {
        BodyPlan plan = bodyOf(shape, {}, material, Motion::OnPath);
        plan.path = std::move(path);
        const int body = world.add(plan);
        things.push_back({shape, body});
        return body;
    }
    void run(double seconds) {
        for (long i = std::lround(seconds / kStep); i > 0; --i) world.step();
    }
};

// How deep a point is inside a shape, or 0. Worked out without the code under test.
double depthOf(const Shape& shape, Vec3 p) {
    switch (shape.kind) {
        case Shape::Kind::Floor:
            return std::max(-p.z, 0.0);
        case Shape::Kind::Ball: {
            const double share = length({p.x / shape.half.x, p.y / shape.half.y, p.z / shape.half.z});
            return std::max((1 - share) * std::min({shape.half.x, shape.half.y, shape.half.z}), 0.0);
        }
        case Shape::Kind::Cylinder: {
            const double share = std::hypot(p.x / shape.half.x, p.y / shape.half.y);
            const double fromSide = (1 - share) * std::min(shape.half.x, shape.half.y);
            return std::max(std::min(fromSide, shape.half.z - std::fabs(p.z)), 0.0);
        }
        default: {
            double least = 1e300;
            for (const Shape::Face& face : shape.faces) least = std::min(least, face.plane.offset - dot(face.plane.normal, p));
            return std::max(least, 0.0);
        }
    }
}

// Points all over a shape: its corners, and dense along its edges, where the deepest points are.
std::vector<Vec3> pointsOn(const Shape& shape) {
    std::vector<Vec3> points;
    const int kAlong = 24;
    if (shape.kind == Shape::Kind::Ball) {
        for (int i = 0; i <= 2 * kAlong; ++i) {
            for (int k = 0; k < 4 * kAlong; ++k) {
                const double polar = M_PI * i / (2 * kAlong), around = 2 * M_PI * k / (4 * kAlong);
                points.push_back({shape.half.x * std::sin(polar) * std::cos(around),
                                  shape.half.y * std::sin(polar) * std::sin(around), shape.half.z * std::cos(polar)});
            }
        }
    } else if (shape.kind == Shape::Kind::Cylinder) {
        for (int i = 0; i <= kAlong; ++i) {
            for (int k = 0; k < 8 * kAlong; ++k) {
                const double around = 2 * M_PI * k / (8 * kAlong);
                points.push_back({shape.half.x * std::cos(around), shape.half.y * std::sin(around),
                                  shape.half.z * (2.0 * i / kAlong - 1)});
            }
        }
    } else {
        for (const Shape::Face& face : shape.faces) {
            for (int k = 0; k < face.count; ++k) {
                const Vec3 from = shape.corners[shape.faceCorners[face.first + k]];
                const Vec3 to = shape.corners[shape.faceCorners[face.first + (k + 1) % face.count]];
                for (int i = 0; i < kAlong; ++i) points.push_back(from + (to - from) * (static_cast<double>(i) / kAlong));
            }
        }
    }
    return points;
}

double depthInside(const Shape& a, const Pose& poseA, const Shape& b, const Pose& poseB) {
    const auto pointsInside = [](const Shape& of, const Pose& poseOf, const Shape& in, const Pose& poseIn) {
        const Pose way = opposite(poseIn) * poseOf;
        const Mat3 turn = mat3Of(way.turn);
        double deepest = 0;
        for (Vec3 p : pointsOn(of)) deepest = std::max(deepest, depthOf(in, way.position + turn * p));
        return deepest;
    };
    double deepest = 0;
    if (a.kind != Shape::Kind::Floor) deepest = pointsInside(a, poseA, b, poseB);
    if (b.kind != Shape::Kind::Floor) deepest = std::max(deepest, pointsInside(b, poseB, a, poseA));
    return deepest;
}

struct Depth {
    double metres = 0;
    double shareOfAllowed = 0;  // Allowed are 1 mm, or a tenth of the smallest side if that is less.
};

Depth deepestIn(const Scene& scene) {
    Depth most;
    for (size_t i = 0; i < scene.things.size(); ++i) {
        for (size_t j = i + 1; j < scene.things.size(); ++j) {
            const Thing &a = scene.things[i], &b = scene.things[j];
            if (scene.world.massKg(a.body) == 0 && scene.world.massKg(b.body) == 0) continue;
            const Pose poseA = scene.world.pose(a.body), poseB = scene.world.pose(b.body);
            const auto reach = [](const Shape& shape) { return length(shape.half); };
            const bool hasFloor = a.shape->kind == Shape::Kind::Floor;
            if (!hasFloor && length(poseA.position - poseB.position) > reach(*a.shape) + reach(*b.shape)) continue;
            const double depth = depthInside(*a.shape, poseA, *b.shape, poseB);
            const double allowed = std::min(0.001, 0.1 * std::min(a.shape->smallestSide, b.shape->smallestSide));
            most.metres = std::max(most.metres, depth);
            most.shareOfAllowed = std::max(most.shareOfAllowed, depth / allowed);
        }
    }
    return most;
}

double turnBetween(Quat a, Quat b) { return length(wayBetween(a, b)); }

// The farthest any corner of the shape's bounds is from where it was.
double movedBetween(const Shape& shape, const Pose& before, const Pose& after) {
    double most = 0;
    for (int corner = 0; corner < 8; ++corner) {
        const Vec3 p = boxCorner(shape.half * -1, shape.half, corner);
        most = std::max(most, length(before.position + mat3Of(before.turn) * p - after.position - mat3Of(after.turn) * p));
    }
    return most;
}

bool isSame(const Pose& a, const Pose& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

std::string sizeName(double size) { return number(size * 100) + " cm: "; }

// ---------------------------------------------------------------------------------------------------------------- falling

struct Landing {
    double seconds = -1;
    double bouncedTo = 0;
    double lowest = 1e300;
    double farthestFromFormula = 0;  // Before it landed.
};

Landing drop(double size, double height, double restitution) {
    Scene scene;
    const double rest = size / 2;
    const int ballBody = scene.add(ball(cube(size)), {{0, 0, rest + height}, {}}, bouncing(restitution));
    Landing landing;
    const double formula = std::sqrt(2 * height / kGravity);
    double before = 1e300;
    bool isRising = false;
    while (scene.world.seconds() < 4 * formula + 0.1) {
        scene.world.step();
        const double above = scene.world.pose(ballBody).position.z - rest, now = scene.world.seconds();
        landing.lowest = std::min(landing.lowest, above);
        if (now < formula) {
            landing.farthestFromFormula =
                std::max(landing.farthestFromFormula, std::fabs(above - height + kGravity * now * now / 2));
        }
        const std::vector<Touch> touches = scene.world.touches();
        if (landing.seconds < 0 && !touches.empty()) landing.seconds = touches[0].sinceSeconds;
        if (landing.seconds >= 0) {
            if (above > before) isRising = true;
            if (isRising && above < before) break;  // Only the first bounce.
            landing.bouncedTo = std::max(landing.bouncedTo, above);
        }
        before = above;
    }
    return landing;
}

void testFalling() {
    test("drop: a ball lands within 2 ms of the formula, from 5 cm, 30 cm and 1 m");
    for (double size : sizes()) {
        for (double height : {0.05, 0.3, 1.0}) {
            const Landing landing = drop(size, height, 0.5);
            const std::string where = sizeName(size) + number(height) + " m: ";
            const double formula = std::sqrt(2 * height / kGravity);
            CHECK_MSG(std::fabs(landing.seconds - formula) < 0.002,
                      where + "landed after " + number(landing.seconds) + " s, formula " + number(formula));
            CHECK_MSG(landing.farthestFromFormula < 1e-6, where + "off the curve by " + number(landing.farthestFromFormula));
            CHECK_MSG(landing.lowest > -std::min(0.001, 0.1 * size), where + "went in " + number(-landing.lowest));
        }
    }
    test("bounce: with restitution 0.5 a ball comes back to a quarter of the height, within 5%");
    for (double size : sizes()) {
        for (double height : {0.05, 0.3, 1.0}) {
            const Landing landing = drop(size, height, 0.5);
            CHECK_MSG(std::fabs(landing.bouncedTo / height - 0.25) < 0.0125,
                      sizeName(size) + "from " + number(height) + " m back to " + number(landing.bouncedTo) + " m");
        }
    }
    test("bounce: a full one gains no height, none at all stays down");
    for (double size : sizes()) {
        const Landing full = drop(size, 0.5, 1), none = drop(size, 0.5, 0);
        CHECK_MSG(full.bouncedTo < 0.5 * 1.02 && full.bouncedTo > 0.5 * 0.97, sizeName(size) + number(full.bouncedTo));
        CHECK_MSG(none.bouncedTo < 0.0005, sizeName(size) + number(none.bouncedTo));
    }
}

// ---------------------------------------------------------------------------------------------------------- slopes, rolling

// A cube put on a slope: how far it slid and turned.
struct OnSlope {
    double slid = 0, turned = 0;  // Along the slope.
};

OnSlope putOnSlope(ShapePtr shape, double lowestToMiddle, double degrees, double friction, double seconds,
                   double shapeTurnDegrees = 0, bool letsThingsSleep = false) {
    Scene scene(letsThingsSleep, {0, 0, -kGravity}, false);
    const double size = 2 * lowestToMiddle;
    const Quat slope = turnedBy({0, 1, 0}, degrees);
    const Vec3 up = mat3Of(slope).z;
    const double slopeSize = std::max(20 * size, 6.0);
    scene.add(box({slopeSize, slopeSize, 0.1}), {up * -0.05, slope}, withFriction(friction), Motion::Still);
    const Pose start{up * lowestToMiddle, slope * turnedBy({0, 0, 1}, shapeTurnDegrees)};
    const int body = scene.add(shape, start, withFriction(friction));
    scene.run(seconds);
    const Pose end = scene.world.pose(body);
    const Vec3 way = end.position - start.position;
    return {length(way - up * dot(way, up)), turnBetween(start.turn, end.turn) / kRadiansPerDegree};
}

void testSlopes() {
    test("slope: a box starts to slide within 1 degree of the angle that its friction gives");
    for (double size : sizes()) {
        for (double friction : {0.2, 0.4, 0.7}) {
            for (double turned : {0.0, 30.0, 45.0}) {
                const double angle = std::atan(friction) / kRadiansPerDegree;
                const std::string where =
                    sizeName(size) + "friction " + number(friction) + ", turned by " + number(turned) + ": ";
                const ShapePtr shape = box({size, size, size * 0.8});
                const double below = putOnSlope(shape, size * 0.4, angle - 1, friction, 1.5, turned).slid;
                const double above = putOnSlope(shape, size * 0.4, angle + 1, friction, 1.5, turned).slid;
                const double steep = (angle + 1) * kRadiansPerDegree;
                const double formula = kGravity * (std::sin(steep) - friction * std::cos(steep)) * 1.5 * 1.5 / 2;
                CHECK_MSG(below < std::max(0.001 * size, 0.00001), where + "slid " + number(below) + " m on the slope it should stay on");
                CHECK_MSG(std::fabs(above / formula - 1) < 0.05,
                          where + "slid " + number(above) + " m, formula " + number(formula));
            }
        }
    }
    test("slope: a thing that holds does not creep in a minute");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        const double angle = std::atan(0.4) / kRadiansPerDegree;
        const double slid = putOnSlope(box(cube(size)), size / 2, angle - 1, 0.4, 60, 20).slid;
        CHECK_MSG(slid < 0.0002, sizeName(size) + "crept " + number(slid) + " m");
    }
    test("tipping: tall boxes and cylinders tip where their middle leaves their foot");
    for (double size : sizes({0.01, 0.05, 0.3})) {
        const struct {
            const char* name;
            ShapePtr shape;
        } shapes[] = {{"box", box({size, size, 3 * size})}, {"cylinder", cylinder({size, size, 3 * size})}};
        const double angle = std::atan(1.0 / 3) / kRadiansPerDegree;
        for (const auto& [name, shape] : shapes) {
            for (double turned : {0.0, 22.5, 90.0}) {
                if (shape->kind == Shape::Kind::Box && turned == 22.5) continue;
                const std::string where = sizeName(size) + name + " turned by " + number(turned) + ": ";
                const OnSlope below = putOnSlope(shape, 1.5 * size, angle - 1, 0.9, 3, turned);
                const OnSlope above = putOnSlope(shape, 1.5 * size, angle + 1, 0.9, 3, turned);
                CHECK_MSG(below.turned < 0.5, where + "leaned by " + number(below.turned) + " degrees too soon");
                CHECK_MSG(above.turned > 45, where + "only leaned by " + number(above.turned) + " degrees");
            }
        }
    }
}

void testRolling() {
    test("rolling: a ball at 20 cm/s on a table stops by itself");
    for (double size : sizes()) {
        Scene scene;
        scene.add(table({2, 1, 0.03}, 0.03), {{0, 0, 0.485}, {}}, tableTop(), Motion::Still);
        const double radius = size / 2;
        const Pose start{{-0.3, 0, 0.5 + radius}, {}};
        const int body = scene.add(ball(cube(size)), start, {}, Motion::Free, {0.2, 0, 0}, {0, 0.2 / radius, 0});
        scene.run(4);
        const double way = scene.world.pose(body).position.x - start.position.x;
        const double formula = 0.2 * 0.2 / (2 * 5.0 / 7 * Material().rollingResistance * kGravity);
        CHECK_MSG(length(scene.world.velocity(body)) == 0 && scene.world.isAsleep(body),
                  sizeName(size) + "still moves at " + number(length(scene.world.velocity(body))));
        CHECK_MSG(std::fabs(way / formula - 1) < 0.05, sizeName(size) + "rolled " + number(way) + " m, formula " + number(formula));
    }
    test("rolling: a ball that is thrown along the table slides, then rolls at 5/7 of its speed");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        Scene scene;
        Material smooth = withFriction(0.4);
        smooth.rollingResistance = 0;
        const int body = scene.add(ball(cube(size)), {{0, 0, size / 2}, {}}, smooth, Motion::Free, {1, 0, 0});
        scene.run(1);
        CHECK_NEAR(scene.world.velocity(body).x, 5.0 / 7, 0.01);
        CHECK_NEAR(scene.world.spin(body).y * size / 2, 5.0 / 7, 0.01);
    }
    test("rolling: a cylinder rolls and stops, and a ball that spins on the spot stops too");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        Scene scene;
        const Quat lying = turnedBy({1, 0, 0}, 90);
        const int rolls = scene.add(cylinder({size, size, 2 * size}), {{0, 0, size / 2}, lying}, {}, Motion::Free,
                                    {0.2, 0, 0}, {0, 0.4 / size, 0});
        const int spins = scene.add(ball(cube(size)), {{0, 5 * size, size / 2}, {}}, {}, Motion::Free, {}, {0, 0, 0.2 / size});
        scene.run(5);
        CHECK_MSG(scene.world.isAsleep(rolls), sizeName(size) + "the cylinder still rolls");
        CHECK_MSG(scene.world.isAsleep(spins), sizeName(size) + "the ball still spins");
        CHECK_MSG(scene.world.pose(rolls).position.x > 0.15, sizeName(size) + "the cylinder stopped at once");
    }
    test("rolling: a rod a metre long slows down as the formula says");
    for (double size : sizes({0.01, 0.05})) {
        Scene scene;
        const double speed = 0.4;
        const int body = scene.add(cylinder({size, size, 1}), {{0, 0, size / 2}, turnedBy({1, 0, 0}, 90)}, {}, Motion::Free,
                                   {speed, 0, 0}, {0, 2 * speed / size, 0});
        const double slowing = Material().rollingResistance * kGravity / 1.5;
        scene.run(3);
        CHECK_NEAR(scene.world.velocity(body).x, speed - slowing * 3, 0.005);
        scene.run(4);
        CHECK_MSG(scene.world.isAsleep(body), sizeName(size) + "it still rolls");
    }
    test("rolling: a ball crosses from table to table without a jump");
    for (double size : sizes({0.01, 0.04})) {
        for (double speed : {0.3, 1.0, 3.0}) {
            Scene scene;
            scene.add(box({1, 1, 0.03}), {{-0.5, 0, 0.485}, {}}, tableTop(), Motion::Still);
            scene.add(box({1, 1, 0.03}), {{0.5, 0, 0.485}, {}}, tableTop(), Motion::Still);
            const int body = scene.add(ball(cube(size)), {{-0.05, 0, 0.5 + size / 2}, {}}, {}, Motion::Free,
                                       {speed, 0, 0}, {0, 2 * speed / size, 0});
            double highest = 0;
            for (int i = 0; i < 0.1 / speed / kStep + 10; ++i) {
                scene.world.step();
                highest = std::max(highest, scene.world.pose(body).position.z - 0.5 - size / 2);
            }
            CHECK_MSG(highest < 0.0002, sizeName(size) + number(speed) + " m/s: jumped by " + number(highest) + " m");
            CHECK(scene.world.velocity(body).x > 0.8 * speed);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------- resting

void testStacks() {
    test("stack: with sleeping off, five boxes move less than 1 mm in a minute");
    for (double size : sizes()) {
        Scene scene(false);
        std::vector<Pose> starts;
        for (int i = 0; i < 5; ++i) {
            starts.push_back({{0, 0, (i + 0.5) * size}, {}});
            scene.add(box(cube(size)), starts.back());
        }
        double most = 0;
        for (int second = 0; second < 60; ++second) {
            scene.run(1);
            for (int i = 0; i < 5; ++i) {
                most = std::max(most, movedBetween(*scene.things[i + 1].shape, starts[i], scene.world.pose(i + 1)));
            }
        }
        CHECK_MSG(most < 0.001, sizeName(size) + "moved " + number(most * 1000) + " mm");
        const Depth depth = deepestIn(scene);
        CHECK_MSG(depth.shareOfAllowed <= 1, sizeName(size) + "inside each other by " + number(depth.metres * 1000) + " mm");
    }
    test("stack: it also stands if the boxes are put askew and dropped a little");
    for (double size : sizes({0.01, 0.02, 0.04, 0.3})) {
        const int kStacks = 16;
        int fell = 0;
        double most = 0;
        for (int stack = 1; stack <= kStacks; ++stack) {
            Scene scene(false);
            Random random(stack);
            for (int i = 0; i < 5; ++i) {
                scene.add(box(cube(size)), {{random.between(-0.1, 0.1) * size, random.between(-0.1, 0.1) * size,
                                             (i + 0.5) * size * 1.02},
                                            turnedBy({0, 0, 1}, random.between(-40, 40))});
            }
            scene.run(3);
            std::vector<Pose> settled;
            for (int i = 1; i <= 5; ++i) settled.push_back(scene.world.pose(i));
            scene.run(5);
            bool stands = true;
            for (int i = 1; i <= 5; ++i) {
                stands &= std::fabs(scene.world.pose(i).position.z / size - (i - 0.5)) < 0.05;
                most = std::max(most, movedBetween(*scene.things[i].shape, settled[i - 1], scene.world.pose(i)));
            }
            fell += !stands;
        }
        CHECK_MSG(fell == 0, sizeName(size) + number(fell) + " of " + number(kStacks) + " fell");
        CHECK_MSG(most < 0.0002, sizeName(size) + "one box still moved by " + number(most * 1000) + " mm");
    }
    test("stack: a box carries one that is ten times as heavy");
    for (double size : sizes()) {
        Scene scene(false);
        Material heavy;
        heavy.density *= 10;
        scene.add(box(cube(size)), {{0, 0, size / 2}, {}});
        const int top = scene.add(box(cube(size)), {{0.1 * size, 0, 1.5 * size}, {}}, heavy);
        scene.run(5);
        const Pose settled = scene.world.pose(top);
        scene.run(10);
        CHECK_NEAR(scene.world.pose(top).position.z / size, 1.5, 0.02);
        CHECK(movedBetween(*scene.things[top].shape, settled, scene.world.pose(top)) < 0.0002);
        CHECK_MSG(deepestIn(scene).shareOfAllowed <= 1, sizeName(size) + number(deepestIn(scene).metres * 1000) + " mm");
    }
}

struct Resting {
    const char* name;
    ShapePtr shape;
    Pose pose;
};

std::vector<Resting> thingsAtRest(double size) {
    const Quat lying = turnedBy({1, 0, 0}, 90);
    return {{"cube", box(cube(size)), {{0, 0, size / 2}, {}}},
            {"tall box", box({size, size, 2 * size}), {{0, 0, size}, {}}},
            {"flat box", box({3 * size, 2 * size, size}), {{0, 0, size / 2}, {}}},
            {"ball", ball(cube(size)), {{0, 0, size / 2}, {}}},
            {"cylinder that stands", cylinder({size, size, 2 * size}), {{0, 0, size}, {}}},
            {"cylinder that lies", cylinder({size, size, 2 * size}), {{0, 0, size / 2}, lying}},
            {"disc", cylinder({3 * size, 3 * size, size}), {{0, 0, size / 2}, {}}},
            {"stretched ball", ball({2 * size, 1.5 * size, size}), {{0, 0, size / 2}, {}}},
            {"stretched cylinder that lies", cylinder({2 * size, size, 2 * size}), {{0, 0, size / 2}, lying}}};
}

void testSleep() {
    test("sleep: things at rest fall asleep within 1 second and then do not move at all");
    for (double size : sizes()) {
        for (const Resting& resting : thingsAtRest(size)) {
            Scene scene;
            const int body = scene.add(resting.shape, resting.pose);
            scene.run(1);
            CHECK_MSG(scene.world.isAsleep(body), sizeName(size) + resting.name + " is awake");
            const Pose asleep = scene.world.pose(body);
            CHECK_MSG(movedBetween(*resting.shape, resting.pose, asleep) < 0.0005 * std::min(1.0, 100 * size),
                      sizeName(size) + resting.name + " moved before it slept");
            scene.run(10);
            CHECK_MSG(isSame(asleep, scene.world.pose(body)), sizeName(size) + resting.name + " moved in its sleep");
        }
        Scene stack;
        for (int i = 0; i < 5; ++i) stack.add(box(cube(size)), {{0, 0, (i + 0.5) * size}, {}});
        stack.run(1);
        for (int i = 1; i <= 5; ++i) CHECK_MSG(stack.world.isAsleep(i), sizeName(size) + "a box of the stack is awake");
    }
    test("sleep: things that were dropped come to rest and sleep");
    Random random(3);
    for (double size : sizes()) {
        for (const Resting& resting : thingsAtRest(size)) {
            Scene scene;
            const int body =
                scene.add(resting.shape, {{0, 0, 3 * size + random.between(0, 0.1)}, randomTurn(random)});
            double restedFrom = -1;
            const double enough = 10 + 40 * std::sqrt(size);  // Big round things rock for long, as they should.
            for (int i = 0; i < enough / kStep && !scene.world.isAsleep(body); ++i) {
                scene.world.step();
                const double speed = length(scene.world.velocity(body)) + length(scene.world.spin(body)) * size;
                if (speed > 0.003) restedFrom = scene.world.seconds();
            }
            CHECK_MSG(scene.world.isAsleep(body), sizeName(size) + resting.name + " is awake after " + number(enough) + " s");
            CHECK_MSG(scene.world.seconds() - restedFrom < 1,
                      sizeName(size) + resting.name + " slept only " + number(scene.world.seconds() - restedFrom) + " s later");
        }
    }
    test("sleep: a hit wakes a sleeping thing and all that lean on it");
    {
        Scene scene;
        for (int i = 0; i < 3; ++i) scene.add(box(cube(0.04)), {{0, 0, (i + 0.5) * 0.04}, {}});
        const int away = scene.add(box(cube(0.04)), {{0.5, 0, 0.02}, {}});
        scene.run(2);
        const int thrown = scene.add(ball(cube(0.03)), {{-0.3, 0, 0.02}, {}}, physicsOf(kMetal), Motion::Free, {2, 0, 0.7});
        const double before = scene.world.velocity(thrown).x;
        CHECK(scene.world.isAsleep(1) && scene.world.isAsleep(2) && scene.world.isAsleep(3));
        while (scene.world.isAsleep(1) && scene.world.seconds() < 3) scene.world.step();
        CHECK(!scene.world.isAsleep(1) && !scene.world.isAsleep(2) && !scene.world.isAsleep(3));
        CHECK_MSG(scene.world.isAsleep(away), "a thing that nothing touched woke up");
        CHECK_MSG(scene.world.velocity(1).x + scene.world.velocity(2).x + scene.world.velocity(3).x > 0,
                  "the hit was lost; the ball had " + number(before));
    }
}

// Shapes of all kinds, of about one size.
ShapePtr randomShape(Random& random, double size) {
    const auto side = [&] { return size * random.between(0.7, 1.3); };
    const int kind = static_cast<int>(random.between(0, 4));
    if (kind == 0) return ball(cube(side()));
    const double across = side();
    if (kind == 1) return cylinder({across, across, side()});
    return box({side(), side(), side()});
}

void testSlowThings() {
    test("sleep: a box on a slope 0.1 degrees steeper than friction holds slides on, and a ball rolls down one that hardly falls");
    for (double size : sizes()) {
        const double seconds = 4, friction = 0.4;
        const double slope = std::atan(friction) + 0.1 * kRadiansPerDegree;
        const double slid = putOnSlope(box(cube(size)), size / 2, slope / kRadiansPerDegree, friction, seconds, 0, true).slid;
        const double slides = kGravity * (std::sin(slope) - friction * std::cos(slope)) * seconds * seconds / 2;
        CHECK_MSG(std::fabs(slid / slides - 1) < 0.1, sizeName(size) + "the box slid " + number(slid) + " m, formula " + number(slides));
        const double slight = std::atan(1.15 * Material().rollingResistance);
        const double rolled = putOnSlope(ball(cube(size)), size / 2, slight / kRadiansPerDegree, 1, seconds, 0, true).slid;
        const double rolls = 5.0 / 7 * kGravity * (std::sin(slight) - Material().rollingResistance * std::cos(slight)) * seconds * seconds / 2;
        CHECK_MSG(std::fabs(rolled / rolls - 1) < 0.1, sizeName(size) + "the ball rolled " + number(rolled) + " m, formula " + number(rolls));
    }
    test("sleep: a box whose middle is a fiftieth of its side past the edge it stands on tips off, and one as far inside stays");
    for (double size : sizes()) {
        for (double past : {-0.02, 0.02}) {
            Scene scene;
            scene.add(box({2 * size, 2 * size, size}), {{-size, 0, size / 2}, {}}, tableTop(), Motion::Still);
            const int body = scene.add(box(cube(size)), {{past * size, 0, 1.5 * size}, {}});
            scene.run(4);
            const bool isUp = scene.world.pose(body).position.z > 1.4 * size;
            CHECK_MSG(isUp == (past < 0), sizeName(size) + number(past) + " of its side past it: its middle is at " +
                                              number(scene.world.pose(body).position.z / size) + " sides");
        }
    }
    test("sleep: a ball that nothing slows down rolls on at 2 mm/s");
    for (double size : sizes()) {
        Scene scene;
        Material smooth;
        smooth.rollingResistance = 0;
        scene.add(table({3, 3, 0.1}, 0.03), {{0, 0, 0.05}, {}}, smooth, Motion::Still);
        const double speed = 0.002;
        const int body = scene.add(ball(cube(size)), {{0, 0, 0.1 + size / 2}, {}}, smooth, Motion::Free, {speed, 0, 0},
                                   {0, speed / (size / 2), 0});
        scene.run(10);
        CHECK_MSG(std::fabs(scene.world.pose(body).position.x / (10 * speed) - 1) < 0.05,
                  sizeName(size) + "it went " + number(scene.world.pose(body).position.x * 1000) + " mm");
    }
}

// Four blocks of different heights fill a narrow pit, and a thing falls onto them. It comes to rest on edges and corners.
bool comesToRestOnBlocks(double size, uint64_t seed, double seconds) {
    Random random(seed);
    Scene scene;
    const double inner = 2 * size, height = 4 * size;
    for (int side = 0; side < 4; ++side) {
        const Quat turn = turnedBy({0, 0, 1}, 90 * side);
        scene.add(box({size, inner + 2 * size, height}), {mat3Of(turn) * Vec3{(inner + size) / 2, 0, height / 2}, turn},
                  tableTop(), Motion::Still);
    }
    for (int i = 0; i < 4; ++i) {
        const double high = random.between(0.1, 0.9) * size;
        scene.add(box({size, size, high}), {{(i % 2 - 0.5) * size, (i / 2 - 0.5) * size, high / 2}, {}}, tableTop(), Motion::Still);
    }
    const ShapePtr shape = randomShape(random, size);
    const Quat turn = randomTurn(random);
    const double x = random.between(-0.05, 0.05) * size, y = random.between(-0.05, 0.05) * size;
    const int body = scene.add(shape, {{x, y, 2 * size}, turn});
    scene.run(seconds);
    return scene.world.isAsleep(body);
}

void testRestOnEdges() {
    // Without anything that resists turning on an edge 19 of them still rock or spin then, and most of those for minutes.
    test("sleep: of 2000 things of 1 m that fall onto the edges of blocks nearly all are at rest after 20 s");
    int awake = 0;
    for (int i = 0; i < 2000; ++i) awake += !comesToRestOnBlocks(1, 1000 + i, 20);
    CHECK_MSG(awake <= 5, number(awake) + " are awake");
}

// A box without a lid, and shapes above it that fall in.
void fillHeap(Scene& scene, int count, double size, uint64_t seed) {
    Random random(seed);
    const double inner = 4.5 * size, wall = size, height = 6 * size;
    for (int side = 0; side < 4; ++side) {
        const Quat turn = turnedBy({0, 0, 1}, 90 * side);
        scene.add(box({wall, inner + 2 * wall, height}), {mat3Of(turn) * Vec3{(inner + wall) / 2, 0, height / 2}, turn},
                  tableTop(), Motion::Still);
    }
    for (int i = 0; i < count; ++i) {
        const Vec3 cell{static_cast<double>(i % 2), static_cast<double>(i / 2 % 2), static_cast<double>(i / 4)};
        scene.add(randomShape(random, size), {{(cell.x - 0.5) * 2 * size + random.between(-0.1, 0.1) * size,
                                               (cell.y - 0.5) * 2 * size + random.between(-0.1, 0.1) * size,
                                               (1.5 + 2 * cell.z) * size},
                                              randomTurn(random)});
    }
}

void testDepth() {
    test("depth: at rest things are inside each other by at most 1 mm or a tenth of the smallest side");
    for (double size : sizes()) {
        for (const Resting& resting : thingsAtRest(size)) {
            Scene scene;
            scene.add(resting.shape, resting.pose);
            scene.run(1);
            const Depth depth = deepestIn(scene);
            CHECK_MSG(depth.shareOfAllowed <= 1, sizeName(size) + resting.name + ": " + number(depth.metres * 1000) + " mm");
        }
    }
    test("depth: of 5000 things let down onto a box, over its edges too, the points where they touch show how deep each is");
    Random random(17);
    int missed = 0;
    double mostMissed = 0;
    for (int i = 0; i < 5000; ++i) {
        const double size = 0.3, wanted = -0.001;
        const ShapePtr below = box({size, size, size}), above = randomShape(random, size);
        const Placed lies{below.get(), {}, {}};
        const Vec3 over{random.between(-0.9, 0.9) * size, random.between(-0.9, 0.9) * size, 2 * size};
        Placed comes{above.get(), over, mat3Of(randomTurn(random))};
        Nearest near = nearest(lies, comes, {});
        for (int k = 0; k < 20 && near.normal.z > 0.1 && std::fabs(near.gap - wanted) > 1e-6; ++k) {
            comes.position.z -= (near.gap - wanted) / near.normal.z;
            near = nearest(lies, comes, near.normal);
        }
        if (std::fabs(near.gap - wanted) > 1e-6) continue;  // It passes beside the box.
        const ContactPoints points = contactPoints(lies, comes, near, 0.0001);
        double deepest = 1;
        for (int k = 0; k < points.count; ++k) deepest = std::min(deepest, points.points[k].gap);
        missed += deepest > near.gap + 0.0003;
        mostMissed = std::max(mostMissed, deepest - near.gap);
    }
    CHECK_MSG(missed == 0, number(missed) + " show less, by up to " + number(mostMissed * 1000) + " mm");
    test("depth: in a heap too, and nothing gets out of its box");
    for (double size : sizes()) {
        Scene scene;
        fillHeap(scene, 30, size, 11);
        const double seconds = 6 + 6 * std::sqrt(size);
        scene.run(seconds);
        const Depth depth = deepestIn(scene);
        CHECK_MSG(depth.shareOfAllowed <= 1, sizeName(size) + number(depth.metres * 1000) + " mm");
        int awake = 0;
        for (const Thing& thing : scene.things) {
            if (scene.world.massKg(thing.body) == 0) continue;
            const Vec3 at = scene.world.pose(thing.body).position;
            CHECK_MSG(std::fabs(at.x) < 3.2 * size && std::fabs(at.y) < 3.2 * size && at.z > 0,
                      sizeName(size) + "one is at " + words(at * (1 / size)));
            awake += !scene.world.isAsleep(thing.body);
        }
        CHECK_MSG(awake == 0, sizeName(size) + number(awake) + " are awake after " + number(seconds) + " s");
    }
}

// ------------------------------------------------------------------------------------------------------- fast and overlapping

// Two things of ice that hit each other after a fall and then spin fast. They come from heaps in which such two sank deep into each
// other. Written to the last bit, as a little to the side they may miss.
void addBallAndBox(Scene& scene) {
    scene.add(ball(cube(0x1.03e540c354122p-3)),
              {{-0x1.1e98f93e6f16bp-7, -0x1.e90200ec1b64fp-2, 0x1.36a47c9727505p+0},
               {0x1.721eac5acd898p-3, -0x1.c29a640ed57bep-1, -0x1.98202c3f47275p-2, 0x1.794df93532a34p-3}}, physicsOf(kIce));
    scene.add(box({0x1.1d56e558a1288p-3, 0x1.649321560094bp-4, 0x1.c715bfb586877p-4}),
              {{-0x1.0773968601a8ep-7, -0x1.ead4eccee7803p-2, 0x1.b27119a68f028p+0},
               {0x1.86600dd541e44p-6, 0x1.b7918e06007e9p-1, -0x1.e4e0c75ca751ep-4, -0x1.fe4c61c414f96p-2}}, physicsOf(kIce));
}
void addTwoCylinders(Scene& scene) {
    scene.add(cylinder({0x1.999060ba7e833p-4, 0x1.999060ba7e833p-4, 0x1.d2282fbfc3ea5p-4}),
              {{0x1.7662c817fbc8ep-3, -0x1.7ce767afd063cp-3, 0x1.89c880a851152p-3},
               {0x1.2628b13791e38p-2, 0x1.5c58185bbeeeap-2, -0x1.614b944013014p-2, -0x1.a70ccfc084fdfp-1}}, physicsOf(kIce));
    scene.add(cylinder({0x1.0c1cf1d798ee1p-4, 0x1.0c1cf1d798ee1p-4, 0x1.80c7d21c9b0ebp-4}),
              {{0x1.6c444e6d6506ap-3, -0x1.70e6d3f7080cfp-3, 0x1.1dd69948a3a60p-1},
               {0x1.5c26c0b1d9666p-1, -0x1.f8244d717607cp-3, 0x1.275d17e8586ecp-1, 0x1.84e557d07bfd3p-2}}, physicsOf(kIce));
}

double deepestWhile(Scene& scene, double seconds) {
    double deepest = 0;
    for (long i = std::lround(seconds / kStep); i > 0; --i) {
        scene.world.step();
        deepest = std::max(deepest, deepestIn(scene).metres);
    }
    return deepest;
}

void testHardHits() {
    test("fast: what spins after a hard hit is never 5 mm deep in anything");
    for (const auto& [name, add] : {std::pair("a box on a ball", addBallAndBox), std::pair("two cylinders", addTwoCylinders)}) {
        Scene scene;
        add(scene);
        const double deepest = deepestWhile(scene, 1.5);
        CHECK_MSG(deepest < 0.005, std::string(name) + ": " + number(deepest * 1000) + " mm");
    }
    test("fast: a light thing on the floor is not pressed deep into it by one 17 times as heavy that falls on it");
    for (double height : {0.1, 0.3, 1.0}) {
        Scene scene;
        const int light = scene.add(ball(cube(0.05)), {{0, 0, 0.025}, {}}, physicsOf(kPlastic));
        const int heavy = scene.add(box(cube(0.1)), {{0, 0, 0.1 + height}, {}}, physicsOf(kWood));
        CHECK_NEAR(scene.world.massKg(heavy) / scene.world.massKg(light), 17, 1);
        const double deepest = deepestWhile(scene, 1);
        CHECK_MSG(deepest < 0.003, "from " + number(height) + " m: " + number(deepest * 1000) + " mm");
    }
    test("fast: one that stood still is not knocked into the next");
    for (double gap : {0.002, 0.005}) {
        Scene scene(true, {0, 0, 0}, false);
        scene.add(ball(cube(0.1)), {{-0.11, 0, 0}, {}}, physicsOf(kMetal), Motion::Free, {2, 0, 0});
        const Thing hit = scene.things[scene.add(ball(cube(0.1)), {}, physicsOf(kWood))];
        const Thing next = scene.things[scene.add(ball(cube(0.1)), {{0.1 + gap, 0, 0}, {}}, physicsOf(kWood))];
        double deepest = 0;
        for (int i = 0; i < 24; ++i) {
            scene.world.step();
            deepest = std::max(deepest, depthInside(*hit.shape, scene.world.pose(hit.body), *next.shape, scene.world.pose(next.body)));
        }
        CHECK_MSG(deepest < 0.001, number(gap * 1000) + " mm apart: " + number(deepest * 1000) + " mm");
    }
}

void testTunnelling() {
    test("fast: a 1 cm ball at 5 m/s never goes through a table 1 cm thick");
    Random random(5);
    for (double size : sizes({0.01})) {
        const int kShots = 3000;
        int wrong = 0;
        for (int i = 0; i < kShots; ++i) {
            Scene scene(true, {0, 0, -kGravity}, false);
            const Vec3 tableSize{0.3, 0.3, size};
            scene.add(i % 2 ? box(tableSize) : table(tableSize, 0.03), {{0, 0, -size / 2}, {}}, tableTop(), Motion::Still);
            Vec3 way = random.direction();
            way.z = -std::fabs(way.z) - 0.05;
            way = normalize(way);
            const Vec3 aim{random.between(-0.1, 0.1), random.between(-0.1, 0.1), size / 2};
            const int body = scene.add(ball(cube(size)), {aim - way * random.between(0.0, 0.1), {}}, {}, Motion::Free,
                                       way * 5, random.direction() * 100);
            double lowest = 1;
            for (int k = 0; k < 30; ++k) {
                scene.world.step();
                const Vec3 at = scene.world.pose(body).position;
                if (std::fabs(at.x) < 0.12 && std::fabs(at.y) < 0.12) lowest = std::min(lowest, at.z);
            }
            wrong += lowest < 0.4 * size;
        }
        CHECK_MSG(wrong == 0, sizeName(size) + number(wrong) + " of " + number(kShots) + " went in or through");
    }
    if (g_onlySize > 0) return;
    test("fast: nor do other shapes, nor between two tables, nor at 20 m/s");
    int out = 0;
    for (int i = 0; i < 300; ++i) {
        Scene scene(false, {0, 0, 0}, false);
        for (int axis = 0; axis < 3; ++axis) {
            for (int sign : {-1, 1}) {
                const double at = sign * 0.035;
                const Vec3 size = axis == 0 ? Vec3{0.01, 0.1, 0.1} : axis == 1 ? Vec3{0.1, 0.01, 0.1} : Vec3{0.1, 0.1, 0.01};
                scene.add(box(size), {axis == 0 ? Vec3{at, 0, 0} : axis == 1 ? Vec3{0, at, 0} : Vec3{0, 0, at}, {}},
                          tableTop(), Motion::Still);
            }
        }
        const Material lively = bouncing(1);
        const ShapePtr shapes[] = {ball(cube(0.01)), box(cube(0.01)), cylinder({0.01, 0.01, 0.01})};
        std::vector<int> bodies;
        for (int k = 0; k < 3; ++k) {
            bodies.push_back(scene.add(shapes[(i + k) % 3], {{0.018 * (k - 1), random.between(-0.01, 0.01), 0}, randomTurn(random)},
                                       lively, Motion::Free, random.direction() * (i % 2 ? 20 : 5)));
        }
        scene.run(1);
        for (int body : bodies) {
            const Vec3 at = scene.world.pose(body).position;
            out += std::max({std::fabs(at.x), std::fabs(at.y), std::fabs(at.z)}) > 0.031;
        }
    }
    CHECK_MSG(out == 0, number(out) + " of 900 got out of a closed box");
}

// How many of the things that fly about in closed boxes, four of one shape in each, get out within half a second.
int gotOut(const ShapePtr& shape, int boxes, double speed) {
    int out = 0;
    for (int i = 0; i < boxes; ++i) {
        Random random(1000 + i);
        Scene scene(false, {0, 0, 0}, false);
        for (int axis = 0; axis < 3; ++axis) {
            for (int sign : {-1, 1}) {
                const double at = sign * 0.035;
                const Vec3 size = axis == 0 ? Vec3{0.01, 0.1, 0.1} : axis == 1 ? Vec3{0.1, 0.01, 0.1} : Vec3{0.1, 0.1, 0.01};
                scene.add(box(size), {axis == 0 ? Vec3{at, 0, 0} : axis == 1 ? Vec3{0, at, 0} : Vec3{0, 0, at}, {}}, tableTop(), Motion::Still);
            }
        }
        std::vector<int> bodies;
        for (int k = 0; k < 4; ++k) {
            const Vec3 place{0.02 * (k % 2) - 0.01, 0.02 * (k / 2) - 0.01, random.between(-0.01, 0.01)};
            bodies.push_back(scene.add(shape, {place, randomTurn(random)}, bouncing(1), Motion::Free, random.direction() * speed,
                                       random.direction() * (i % 2 ? 500 : 20)));
        }
        scene.run(0.5);
        for (int body : bodies) {
            const Vec3 at = scene.world.pose(body).position;
            FINITE(length(at));
            out += std::max({std::fabs(at.x), std::fabs(at.y), std::fabs(at.z)}) > 0.031;
        }
    }
    return out;
}

double mostEnergyGained(const ShapePtr& shape, int throws, double speed) {
    const Mass mass = massOf({{shape, {}, bouncing(1)}});
    double most = 0;
    for (int i = 0; i < throws; ++i) {
        Random random(5000 + i);
        Scene scene(false, {0, 0, 0}, false);
        for (int sign : {-1, 1}) scene.add(box({0.1, 0.1, 0.01}), {{0, 0, sign * 0.035}, {}}, tableTop(), Motion::Still);
        const int body = scene.add(shape, {{}, randomTurn(random)}, bouncing(1), Motion::Free, normalize(Vec3{random.between(-0.1, 0.1), 0, 1}) * speed,
                                   random.direction() * random.between(0, 500));
        const auto energy = [&] {
            const Vec3 velocity = scene.world.velocity(body);
            const Vec3 spin = intoAxesOf(mat3Of(scene.world.pose(body).turn), scene.world.spin(body));
            return mass.kg * dot(velocity, velocity) + mass.inertia.x.x * spin.x * spin.x + mass.inertia.y.y * spin.y * spin.y +
                   mass.inertia.z.z * spin.z * spin.z;
        };
        const double atFirst = energy();
        for (int step = 0; step < 24; ++step) {
            scene.world.step();
            most = std::max(most, FINITE(energy() / atFirst - 1));
        }
    }
    return most;
}

void testThinInClosedBox() {
    const std::pair<const char*, ShapePtr> thin[] = {{"sticks", box({0.002, 0.002, 0.014})}, {"rods", cylinder({0.003, 0.003, 0.014})},
                                                     {"needles", cylinder({0.002, 0.002, 0.03})}, {"strips", box({0.002, 0.006, 0.02})}};
    test("fast: thin sticks, rods, needles and strips stay in closed boxes too");
    for (const auto& [name, shape] : thin) {
        for (double speed : {5.0, 20.0}) {
            const int out = gotOut(shape, 250, speed);
            CHECK_MSG(out == 0, std::string(name) + " at " + number(speed) + " m/s: " + number(out) + " of 1,000 got out");
        }
    }
    test("fast: thin things that fly to and fro between two tables gain no energy");
    for (const auto& [name, shape] : thin) {
        for (double speed : {5.0, 20.0}) {
            const double gained = mostEnergyGained(shape, 300, speed);
            CHECK_MSG(gained < 0.001, std::string(name) + " at " + number(speed) + " m/s gained " + number(gained) + " of what they had");
        }
    }
}

void testClosedBox() {
    test("fast: things that fly about in closed boxes at 20 m/s stay in them, small ones, flat ones and fast spinning ones too");
    const int kBoxes = 1000;
    int out = 0;
    for (const ShapePtr& shape : {ball(cube(0.01)), box(cube(0.01)), cylinder({0.01, 0.01, 0.01}), ball(cube(0.004))}) out += gotOut(shape, kBoxes, 20);
    CHECK_MSG(out <= 1, number(out) + " of 16,000 got out");
    int flatOut = 0;
    for (const ShapePtr& shape : {box({0.012, 0.01, 0.002}), cylinder({0.012, 0.012, 0.002})}) flatOut += gotOut(shape, kBoxes, 20);
    CHECK_MSG(flatOut <= 16, number(flatOut) + " flat ones of 8,000 got out");
}

void testFast() {
    testTunnelling();
    testClosedBox();
    testThinInClosedBox();
    testHardHits();
}

void testOverlap() {
    test("overlap: shapes that start inside each other separate slower than 0.5 m/s and are not thrown");
    Random random(9);
    for (double size : sizes()) {
        double fastest = 0, fastestAfter = 0, farthest = 0;
        int stillInside = 0;
        for (int i = 0; i < 60; ++i) {
            Scene scene(false, {0, 0, 0}, false);
            const ShapePtr shapes[] = {randomShape(random, size), randomShape(random, size)};
            const double apart = i % 4 == 0 ? 0 : random.between(0, 0.6) * size;
            int bodies[2];
            for (int k = 0; k < 2; ++k) {
                bodies[k] = scene.add(shapes[k], {random.direction() * (k * apart), i % 8 == 0 ? Quat{} : randomTurn(random)});
            }
            const auto between = [&] {
                return scene.world.pose(bodies[1]).position - scene.world.pose(bodies[0]).position;
            };
            Vec3 before = between();
            for (int step = 0; step < (1 + 10 * size) / kStep; ++step) {
                scene.world.step();
                fastest = std::max(fastest, length(between() - before) / kStep);
                before = between();
            }
            for (int body : bodies) {
                fastestAfter = std::max(fastestAfter, length(scene.world.velocity(body)) +
                                                          length(scene.world.spin(body)) * size / 2);
                farthest = std::max(farthest, length(scene.world.pose(body).position));
            }
            stillInside += deepestIn(scene).shareOfAllowed > 1;
        }
        CHECK_MSG(fastest < 0.5, sizeName(size) + "they separated at " + number(fastest) + " m/s");
        CHECK_MSG(fastestAfter < 0.05, sizeName(size) + "one went on at " + number(fastestAfter) + " m/s");
        CHECK_MSG(farthest < 2.5 * size, sizeName(size) + "one went " + number(farthest / size) + " sizes away");
        CHECK_MSG(stillInside == 0, sizeName(size) + number(stillInside) + " of 60 pairs are still inside each other");
    }
    test("overlap: ten things in one place on the floor get apart, and none is thrown");
    for (double size : sizes({0.01, 0.04, 0.3})) {
        Scene scene;
        for (int i = 0; i < 10; ++i) {
            scene.add(randomShape(random, size),
                      {{random.between(-0.3, 0.3) * size, random.between(-0.3, 0.3) * size, size}, randomTurn(random)});
        }
        double highest = 0;
        for (int step = 0; step < 5 / kStep; ++step) {
            scene.world.step();
            for (size_t i = 1; i < scene.things.size(); ++i) {
                highest = std::max(highest, scene.world.pose(scene.things[i].body).position.z);
            }
        }
        CHECK_MSG(highest < 4.5 * size, sizeName(size) + "one flew " + number(highest / size) + " sizes high");
        CHECK_MSG(deepestIn(scene).shareOfAllowed <= 1, sizeName(size) + "still " + number(deepestIn(scene).metres * 1000) + " mm");
    }
}

// ------------------------------------------------------------------------------------------------------------ always the same

void addLivelyScene(Scene& scene) {
    fillHeap(scene, 20, 0.04, 21);
    scene.addOnPath(box({0.03, 0.1, 0.03}), [](double seconds) {
        return Pose{{0.05 * std::sin(2 * seconds), 0, 0.05 + 0.02 * std::sin(3 * seconds)}, turnAlong({0, 0, seconds})};
    });
}

uint64_t markOf(const Scene& scene) {
    uint64_t mark = 14695981039346656037ull;
    for (const Thing& thing : scene.things) {
        const Pose pose = scene.world.pose(thing.body);
        unsigned char bytes[sizeof pose];
        std::memcpy(bytes, &pose, sizeof pose);
        for (unsigned char byte : bytes) mark = (mark ^ byte) * 1099511628211ull;
    }
    return mark;
}

uint64_t markOfLivelyScene(bool isLookedAt = false) {
    Scene scene;
    addLivelyScene(scene);
    for (long i = std::lround(5 / kStep); i > 0; --i) {
        scene.world.step();
        if (isLookedAt) lookAtTouches(scene.world);
    }
    return markOf(scene);
}

void testSameness(const std::string& program) {
    test("same: drawn at 30, 60 and 180 frames a second the motion is the same to the last bit");
    {
        Scene scene;
        addLivelyScene(scene);
        Playback at30(scene.world), at60(scene.world), at180(scene.world);
        int different = 0;
        double farthest = 0;
        for (int frame = 0; frame < 30 * 5; ++frame) {
            at30.advance(1.0 / 30);
            for (int i = 0; i < 2; ++i) at60.advance(1.0 / 60);
            for (int i = 0; i < 6; ++i) at180.advance(1.0 / 180);
            for (const Thing& thing : scene.things) {
                const Pose pose = at30.shownPose(thing.body);
                different += !isSame(pose, at60.shownPose(thing.body)) || !isSame(pose, at180.shownPose(thing.body));
                farthest = std::max(farthest, length(pose.position - scene.world.pose(thing.body).position));
            }
        }
        CHECK_MSG(different == 0, number(different) + " poses differ");
        CHECK(farthest > 0.05);
        CHECK_NEAR(at180.world().seconds(), 5, 1e-9);
    }
    test("same: pictures that come unevenly change nothing, and between steps things move smoothly");
    {
        Scene scene(true, {0, 0, 0}, false);
        const int body = scene.add(ball(cube(0.04)), {}, {}, Motion::Free, {1, 0, 0});
        Playback playback(scene.world);
        Random random(4);
        double sum = 0;
        for (int i = 0; i < 2000; ++i) {
            const double frame = random.between(0.0001, 0.03);
            playback.advance(frame);
            sum += frame;
            CHECK_NEAR(playback.shownPose(body).position.x, sum, 1e-7);
        }
    }
    test("same: from run to run, in this program and when it is started again");
    {
        const uint64_t mark = markOfLivelyScene();
        CHECK(mark == markOfLivelyScene());
        CHECK(mark == markOfLivelyScene(true));
        char printed[64]{};
        if (FILE* const other = popen(("\"" + program + "\" --mark").c_str(), "r")) {
            CHECK(std::fgets(printed, sizeof printed, other) != nullptr);
            pclose(other);
        }
        CHECK_MSG(std::strtoull(printed, nullptr, 10) == mark, std::string("the other run said ") + printed);
    }
    test("same: also if that is while things hit hard and spin");
    for (const auto& add : {addBallAndBox, addTwoCylinders}) {
        Scene scene;
        add(scene);
        std::vector<World> saved;
        for (int i = 0; i < 240; ++i) saved.push_back(scene.world), scene.world.step();
        const uint64_t mark = markOf(scene);
        int different = 0;
        for (size_t i = 60; i < saved.size(); ++i) {
            scene.world = saved[i];
            for (size_t k = i; k < saved.size(); ++k) scene.world.step();
            different += markOf(scene) != mark;
        }
        CHECK_MSG(different == 0, number(different) + " end elsewhere");
    }
    test("same: after the state is saved and put back");
    for (double savedAt : {0.0, 0.3, 1.0, 4.0}) {
        Scene scene;
        addLivelyScene(scene);
        scene.run(savedAt);
        const World saved = scene.world;
        const uint64_t markThen = markOf(scene);
        scene.run(3);
        const uint64_t markLater = markOf(scene);
        scene.world = saved;
        CHECK(markOf(scene) == markThen && scene.world.seconds() == saved.seconds());
        scene.run(3);
        CHECK_MSG(markOf(scene) == markLater, "saved at " + number(savedAt) + " s");
        CHECK(markLater != markThen);
    }
}

// ------------------------------------------------------------------------------------------------------------------ on a path

void testPaths() {
    test("path: a block that moves pushes a box along, wakes it, and stays on its path");
    for (double size : sizes()) {
        for (double speed : {0.05, 0.3}) {
            Scene scene;
            const double startsAt = 1.5;
            const auto path = [=](double seconds) {
                return Pose{{speed * std::max(seconds - startsAt, 0.0) - 1.2 * size, 0, size / 2}, {}};
            };
            const int pushed = scene.add(box(cube(size)), {{0, 0, size / 2}, {}});
            const int pusher = scene.addOnPath(box(cube(size)), path);
            const int ballBody = scene.add(ball(cube(size)), {{1.1 * size, 0, size / 2}, {}});
            const std::string where = sizeName(size) + number(speed) + " m/s: ";
            scene.run(startsAt);
            CHECK_MSG(scene.world.isAsleep(pushed), where + "it was not asleep");
            const double seconds = 0.4 * size / speed + 2;
            double deepest = 0;
            for (int i = 0; i < seconds / kStep; ++i) {
                scene.world.step();
                CHECK(length(scene.world.pose(pusher).position - path(scene.world.seconds()).position) == 0);
                if (i % 24 == 0) deepest = std::max(deepest, deepestIn(scene).shareOfAllowed);
            }
            const double gap = scene.world.pose(pushed).position.x - scene.world.pose(pusher).position.x - size;
            CHECK_MSG(gap > -0.0002 && gap < 0.02 * size + 0.02 * speed, where + "there is a gap of " + number(gap * 1000) + " mm");
            CHECK_MSG(std::fabs(scene.world.pose(pushed).position.z - size / 2) < 0.02 * size, where + "it was lifted");
            CHECK_MSG(scene.world.pose(ballBody).position.x > scene.world.pose(pushed).position.x + 0.98 * size,
                      where + "the ball in front was run over");
            CHECK_MSG(deepest <= 1, where + "it went in by " + number(deepest) + " of what is allowed");
        }
    }
    test("path: two blocks grip a box, lift it and hold it for a minute");
    for (double size : sizes({0.01, 0.04, 0.2})) {
        Scene scene(false);
        const int held = scene.add(box(cube(size)), {{0, 0, size / 2}, {}});
        const double squeeze = 0.002 * size;
        const auto padAt = [=](double sign) {
            return [=](double seconds) {
                const double closed = std::min(seconds / 0.5, 1.0), lifted = std::clamp(seconds - 0.7, 0.0, 1.0);
                const double gap = (1 - closed) * 0.3 * size - closed * squeeze;
                return Pose{{sign * (0.75 * size + gap), 0, size / 2 + lifted * 2 * size}, {}};
            };
        };
        scene.addOnPath(box({size / 2, size, size}), padAt(-1), withFriction(0.8));
        scene.addOnPath(box({size / 2, size, size}), padAt(1), withFriction(0.8));
        scene.run(2);
        const Pose start = scene.world.pose(held);
        CHECK_NEAR(start.position.z / size, 2.5, 0.02);
        scene.run(60);
        const double crept = movedBetween(*scene.things[1].shape, start, scene.world.pose(held));
        CHECK_MSG(crept < 0.001, sizeName(size) + "it slipped by " + number(crept * 1000) + " mm");
    }
    test("path: a turning table takes things with it, a lift lifts them");
    {
        Scene scene;
        scene.addOnPath(cylinder({0.4, 0.4, 0.02}), [](double seconds) {
            return Pose{{0, 0, 0.05 + 0.1 * std::min(seconds, 1.0)}, turnAlong({0, 0, 0.8 * seconds})};
        });
        const int rider = scene.add(box(cube(0.04)), {{0.1, 0, 0.08}, {}});
        scene.run(3);
        const Vec3 at = scene.world.pose(rider).position;
        CHECK_NEAR(at.z, 0.18, 0.001);
        CHECK_NEAR(std::atan2(at.y, at.x), 0.8 * 3, 0.03);
        CHECK_NEAR(std::hypot(at.x, at.y), 0.1, 0.002);
    }
    test("path: a box squeezed against a wall is not thrown when it is let go");
    for (double size : sizes({0.01, 0.04, 0.3})) {
        Scene scene;
        scene.add(box({size, 4 * size, 4 * size}), {{size, 0, 2 * size}, {}}, tableTop(), Motion::Still);
        const int squeezed = scene.add(box(cube(size)), {{0, 0, size / 2}, {}});
        scene.addOnPath(box(cube(size)), [=](double seconds) {
            const double in = seconds < 1 ? 0.3 * seconds : std::max(0.3 - 0.6 * (seconds - 1), -0.3);
            return Pose{{(in - 1.1) * size, 0, size / 2}, {}};
        });
        double fastest = 0;
        for (int i = 0; i < 4 / kStep; ++i) {
            scene.world.step();
            fastest = std::max(fastest, length(scene.world.velocity(squeezed)));
        }
        CHECK_MSG(fastest < 0.5 + 0.6 * size, sizeName(size) + "it was thrown at " + number(fastest) + " m/s");
    }
}

// ------------------------------------------------------------------------------------------------------- weight, free motion

void testWeight() {
    test("weight: from size and density, for each shape");
    Scene scene;
    Material water;
    water.density = 1000;
    const Pose high{{0, 0, 5}, {}};
    CHECK_NEAR(scene.world.massKg(scene.add(box({0.1, 0.2, 0.3}), high, water)), 6, 1e-9);
    CHECK_NEAR(scene.world.massKg(scene.add(ball(cube(0.2)), high, water)), 1000 * 4.0 / 3 * M_PI * 0.001, 1e-9);
    CHECK_NEAR(scene.world.massKg(scene.add(ball({0.2, 0.1, 0.4}), high, water)), 1000 * 4.0 / 3 * M_PI * 0.001, 1e-9);
    CHECK_NEAR(scene.world.massKg(scene.add(cylinder({0.2, 0.2, 0.3}), high, water)), 1000 * M_PI * 0.01 * 0.3, 1e-9);
    CHECK_NEAR(scene.world.massKg(scene.add(cylinder({0.2, 0.1, 0.3}), high, water)), 1000 * M_PI * 0.005 * 0.3, 1e-9);
    CHECK_NEAR(scene.world.massKg(0), 0, 0);
    CHECK_NEAR(scene.world.massKg(scene.add(box(cube(0.04)), high)), 0.0397, 0.0001);

    test("weight: inertia against sums over many small parts of the shape");
    for (const ShapePtr& shape : {box({0.1, 0.2, 0.3}), ball({0.2, 0.1, 0.3}), cylinder({0.2, 0.1, 0.3}),
                                  table({0.2, 0.3, 0.1}, 0.05)}) {
        const int kParts = 80;
        double volume = 0, xx = 0, yy = 0, zz = 0;
        const Vec3 part = shape->half * (2.0 / kParts);
        for (int i = 0; i < kParts * kParts * kParts; ++i) {
            const Vec3 at{(i % kParts + 0.5) * part.x - shape->half.x, (i / kParts % kParts + 0.5) * part.y - shape->half.y,
                          (i / kParts / kParts + 0.5) * part.z - shape->half.z};
            if (depthOf(*shape, at) <= 0) continue;
            const double here = part.x * part.y * part.z;
            volume += here, xx += here * at.x * at.x, yy += here * at.y * at.y, zz += here * at.z * at.z;
        }
        CHECK_NEAR(shape->volume / volume, 1, 0.01);
        CHECK_NEAR(shape->inertiaPerDensity.x.x / (yy + zz), 1, 0.01);
        CHECK_NEAR(shape->inertiaPerDensity.y.y / (xx + zz), 1, 0.01);
        CHECK_NEAR(shape->inertiaPerDensity.z.z / (xx + yy), 1, 0.01);
    }
    test("weight: a body of several pieces weighs and moves like the same body in one piece");
    {
        BodyPlan halves;
        halves.pieces = {{box({0.05, 0.04, 0.03}), {{-0.025, 0, 0}, {}}, {}}, {box({0.05, 0.04, 0.03}), {{0.025, 0, 0}, {}}, {}}};
        halves.pose = {{0, 0, 0.2}, turnedBy({1, 2, 3}, 50)};
        halves.spin = {3, 1, 2};
        BodyPlan whole = halves;
        whole.pieces = {{box({0.1, 0.04, 0.03}), {}, {}}};
        World a, b;
        a.add(halves), b.add(whole);
        CHECK_NEAR(a.massKg(0), b.massKg(0), 1e-12);
        for (int i = 0; i < 200; ++i) a.step(), b.step();
        CHECK(movedBetween(*whole.pieces[0].shape, a.pose(0), b.pose(0)) < 1e-9);

        // An L, whose middle is not where its axes meet.
        BodyPlan bracket;
        bracket.pieces = {{box({0.1, 0.02, 0.02}), {{0.05, 0, 0.01}, {}}, {}}, {box({0.02, 0.02, 0.06}), {{0.01, 0, 0.05}, {}}, {}}};
        bracket.pose = {{0.2, 0.1, 0}, turnedBy({0, 0, 1}, 30)};
        World c;
        c.add(bodyOf(floorBelow(), {}, tableTop(), Motion::Still));
        const int body = c.add(bracket);
        CHECK(length(c.pose(body).position - bracket.pose.position) < 1e-12);
        CHECK(turnBetween(c.pose(body).turn, bracket.pose.turn) < 1e-12);
        for (int i = 0; i < 240; ++i) c.step();
        CHECK_MSG(length(c.pose(body).position - bracket.pose.position) < 0.0003, words(c.pose(body).position));
        CHECK(c.isAsleep(body));
    }
    test("weight: a body that is given its own mass moves by that and not by its pieces");
    {
        // One solid box, but as heavy as if it were steel in its right half and nothing in its left.
        BodyPlan loaded = bodyOf(box({0.1, 0.04, 0.04}), {});
        const double kg = 7850 * 0.05 * 0.04 * 0.04;
        loaded.mass = Mass{kg, {0.025, 0, 0}, {{kg / 12 * 0.0032, 0, 0}, {0, kg / 12 * 0.0041, 0}, {0, 0, kg / 12 * 0.0041}}};
        World space(Settings{{0, 0, 0}});
        BodyPlan thrown = loaded;
        thrown.spin = {0, 0, 7}, thrown.velocity = {0.2, 0, 0};
        CHECK(space.massKg(space.add(thrown)) == kg);
        for (int i = 0; i < 240; ++i) space.step();
        const Pose flown = space.pose(0);
        CHECK(length(flown.position + mat3Of(flown.turn) * Vec3{0.025, 0, 0} - Vec3{0.225, 0, 0}) < 1e-6);
        CHECK(length(flown.position - Vec3{0.225 - 0.025 * std::cos(7), -0.025 * std::sin(7), 0}) < 1e-6);

        for (double over : {-0.003, 0.003}) {
            World edge;
            edge.add(bodyOf(box({0.2, 0.2, 0.2}), {{-0.1, 0, -0.1}, {}}, tableTop(), Motion::Still));
            loaded.pose = {{over - 0.025, 0, 0.02}, {}};
            const int body = edge.add(loaded);
            for (int i = 0; i < 480; ++i) edge.step();
            CHECK_MSG((edge.pose(body).position.z < 0) == (over > 0), number(over) + ": " + words(edge.pose(body).position));
        }
    }
    test("weight: a stretched mass is that of the stretched shape");
    Random random(17);
    for (int i = 0; i < 200; ++i) {
        std::vector<Plane> planes = {{{1, 0, 0}, 1}, {{-1, 0, 0}, 1}, {{0, 1, 0}, 1}, {{0, -1, 0}, 1}, {{0, 0, 1}, 1}, {{0, 0, -1}, 1}};
        for (int k = 0; k < 6; ++k) planes.push_back({random.direction(), random.between(0.3, 0.9)});
        const Vec3 stretch{random.between(0.3, 3), random.between(0.3, 3), random.between(0.3, 3)};
        std::vector<Plane> wider;
        for (const Plane& plane : planes) {
            const Vec3 normal{plane.normal.x / stretch.x, plane.normal.y / stretch.y, plane.normal.z / stretch.z};
            wider.push_back({normalize(normal), plane.offset / length(normal)});
        }
        const ShapePtr shape = polytope(planes), whole = polytope(wider);
        const Mass mass = stretched({shape->volume, shape->centreOfMass, shape->inertiaPerDensity}, stretch);
        CHECK_NEAR(mass.kg / whole->volume, 1, 1e-9);
        CHECK(length(mass.centre - whole->centreOfMass) < 1e-9);
        const Mat3& inertia = whole->inertiaPerDensity;
        const double off = length(mass.inertia.x - inertia.x) + length(mass.inertia.y - inertia.y) + length(mass.inertia.z - inertia.z);
        CHECK_MSG(off < 1e-9 * length(inertia.x), number(off / length(inertia.x)));
    }
}

double howFarOutside(const Hull& hull, const std::vector<Vec3>& points) {
    double most = -1e300;
    for (Vec3 point : points) {
        for (const Plane& side : hull.sides) most = std::max(most, dot(side.normal, point - hull.middle) - side.offset);
    }
    return most;
}

// Things with a hollow, of several convex pieces. Their middle is at the origin. All pieces go down to the ground, so that
// they touch it one by one.
BodyPlan cupOf(double across, double high, double wall, const Material& material) {
    const int kSides = 24;
    const double outside = across / 2, inside = outside - wall;
    BodyPlan plan;
    const auto addAround = [&](const std::vector<Vec3>& points) {
        const Hull hull = hullAround(points);
        plan.pieces.push_back({shapeOf(hull), {hull.middle, {}}, material});
    };
    std::vector<Vec3> floor;
    for (int side = 0; side < kSides; ++side) {
        std::vector<Vec3> wallPiece;
        for (const double end : {side - 0.5, side + 0.5}) {
            const double angle = 2 * M_PI * end / kSides;
            const Vec3 outward{std::cos(angle), std::sin(angle), 0};
            for (const double z : {-high / 2, high / 2}) {
                wallPiece.push_back(outward * inside + Vec3{0, 0, z});
                wallPiece.push_back(outward * outside + Vec3{0, 0, z});
            }
            for (const double z : {-high / 2, -high / 2 + wall}) floor.push_back(outward * inside + Vec3{0, 0, z});
        }
        addAround(wallPiece);
    }
    addAround(floor);
    return plan;
}

BodyPlan binOf(Vec3 size, double wall, const Material& material) {
    const Vec3 half = size * 0.5;
    BodyPlan plan;
    const auto add = [&](Vec3 low, Vec3 high) {
        plan.pieces.push_back({box(high - low), {(low + high) * 0.5, {}}, material});
    };
    for (const int sign : {-1, 1}) {
        const double y = sign * (half.y - wall / 2), x = sign * (half.x - wall / 2);
        add({-half.x, y - wall / 2, -half.z}, {half.x, y + wall / 2, half.z});
        add({x - wall / 2, -half.y + wall, -half.z}, {x + wall / 2, half.y - wall, half.z});
    }
    add({-half.x + wall, -half.y + wall, -half.z}, {half.x - wall, half.y - wall, -half.z + wall});
    return plan;
}

// Each point where two things touch must get its share of a hit, whichever is worked out first.
void testEvenHits() {
    const double kFalls = 0.2, speed = std::sqrt(2 * 9.81 * kFalls);
    test("even hit: a box that lands evenly across a bar does not go off to the side, whichever way the two are turned");
    for (const double degrees : {0.0, 30.0, 90.0}) {
        for (const double across : {0.02, 0.1, 0.4}) {
            for (const double bounce : {0.0, 0.75}) {
                World world;
                const Material material{1100, 0.9, bounce, 0.02};
                const Quat turned = turnedBy({0, 0, 1}, degrees);
                const Mat3 turn = mat3Of(turned);
                world.add(bodyOf(box({0.02, across, 0.02}), {turn * Vec3{0.03, 0, 0}, turned}, material, Motion::Still));
                const int thrown = world.add(bodyOf(box({0.08, 0.03, 0.08}), {{0, 0, 0.05 + kFalls}, turned}, material));
                while (world.seconds() < 0.3) world.step();
                const double sideways = std::fabs(dot(world.velocity(thrown), turn.y)) / speed;
                CHECK_MSG(sideways < 0.01, number(degrees) + " degrees, " + number(across) + " m, bounce " + number(bounce) + ": " + number(sideways));
            }
        }
    }

    test("even hit: nor do a cup and a bin of many pieces, on a bar or on a table, and they don't start to turn");
    for (const double degrees : {0.0, 30.0, 90.0}) {
        for (const double bounce : {0.0, 0.75}) {
            const Material material{620, 0.9, bounce, 0.02};
            const double kCupHigh = 0.08, kBinHigh = 0.06;
            const std::tuple<const char*, double, BodyPlan> cups[] = {
                {"cup", kCupHigh, cupOf(0.07, kCupHigh, 0.0025, material)},
                {"bin", kBinHigh, binOf({0.12, 0.09, kBinHigh}, 0.003, material)},
                {"cup of the Toolbox", kCupHigh, cup({0.07, 0.07, kCupHigh}, 0.0025, material)},
                {"bin of the Toolbox", kBinHigh, bin({0.12, 0.09, kBinHigh}, 0.0025, material)}};
            for (const auto& [name, high, plan] : cups) {
                for (const bool isUpsideDown : {false, true}) {
                    for (const double barAt : {0.01, 0.025, 0.0}) {
                        const bool isOnBar = barAt > 0;
                        World world;
                        const Quat turned = turnedBy({0, 0, 1}, degrees);
                        const Mat3 turn = mat3Of(turned);
                        const Vec3 below = isOnBar ? Vec3{0.03, 0.4, 0.02} : Vec3{0.5, 0.5, 0.02};
                        world.add(bodyOf(box(below), {turn * Vec3{barAt, 0, -0.01}, turned}, material, Motion::Still));
                        BodyPlan thrown = plan;
                        thrown.pose = {{0, 0, high / 2 + kFalls},
                                       isUpsideDown ? turned * turnedBy({1, 0, 0}, 180) : turned};
                        const int body = world.add(thrown);
                        while (world.seconds() < 0.26) world.step();
                        // On the bar, which is not below its middle, it tips over the bar and goes away from it. That is right.
                        const Vec3 velocity = intoAxesOf(turn, world.velocity(body)), spin = intoAxesOf(turn, world.spin(body));
                        const double sideways = std::hypot(velocity.y, isOnBar ? 0 : velocity.x) / speed;
                        const double kReach = 0.05;
                        const double turning = std::hypot(std::hypot(spin.x, spin.z), isOnBar ? 0 : spin.y) * kReach / speed;
                        const std::string which = std::string(name) + (isUpsideDown ? " upside down" : "") +
                                                  (isOnBar ? " on a bar at " + number(barAt) : " on a table") + ", " + number(degrees) + " degrees, bounce " +
                                                  number(bounce) + ": ";
                        CHECK_MSG(sideways < 0.01, which + "goes sideways by " + number(sideways));
                        CHECK_MSG(turning < 0.01, which + "turns by " + number(turning));
                    }
                }
            }
        }
    }
}

void testHulls() {
    test("hull: that of a box, however it is turned, has its six sides, its weight, its middle and its inertia");
    Random random(23);
    for (int i = 0; i < 50; ++i) {
        const Vec3 size{random.between(0.005, 0.5), random.between(0.005, 0.5), random.between(0.005, 0.5)};
        const Mat3 turn = mat3Of(randomTurn(random));
        const Vec3 at = random.direction() * random.between(0, 0.3);
        std::vector<Vec3> points;
        for (int k = 0; k < 400; ++k) {
            const auto along = [&](double side) { return random.between(-0.5, 0.5) * side; };
            points.push_back(at + turn * Vec3{along(size.x), along(size.y), along(size.z)});
        }
        for (int k = 0; k < 8; ++k) {
            points.push_back(at + turn * Vec3{(k & 1 ? 0.5 : -0.5) * size.x, (k & 2 ? 0.5 : -0.5) * size.y, (k & 4 ? 0.5 : -0.5) * size.z});
        }
        const Hull hull = hullAround(points);
        CHECK_MSG(hull.sides.size() == 6, std::to_string(hull.sides.size()));
        CHECK(length(hull.middle - at) < 1e-9);
        const ShapePtr plain = box(size);
        const Mass wanted = movedBy({plain->volume, {}, plain->inertiaPerDensity}, {at, quatOf(turn)});
        CHECK_NEAR(hull.massPerDensity.kg / wanted.kg, 1, 1e-9);
        CHECK(length(hull.massPerDensity.inertia.x - wanted.inertia.x) < 1e-9 * length(wanted.inertia.x));
        CHECK_NEAR(shapeOf(hull)->volume / wanted.kg, 1, 1e-9);
        const Vec3 stretch{random.between(0.3, 3), random.between(0.3, 3), random.between(0.3, 3)};
        CHECK_NEAR(shapeOf(hull, stretch)->volume / (wanted.kg * stretch.x * stretch.y * stretch.z), 1, 1e-9);
    }

    test("hull: every point is in it, and it stands out little with few sides");
    for (int i = 0; i < 300; ++i) {
        const int count = 4 + i * 7;
        const bool isRound = i % 3 == 0, isOnLattice = i % 3 == 1;
        std::vector<Vec3> points;
        for (int k = 0; k < count; ++k) {
            const Vec3 any{random.between(-0.05, 0.05), random.between(-0.05, 0.05), random.between(-0.05, 0.05)};
            const auto onLattice = [](double x) { return std::round(x * 60) / 60; };
            points.push_back(isRound ? random.direction() * 0.05 : isOnLattice ? Vec3{onLattice(any.x), onLattice(any.y), onLattice(any.z)} : any);
        }
        const Hull hull = hullAround(points);
        const ShapePtr shape = shapeOf(hull);
        const std::string which = std::to_string(count) + " points";
        CHECK_MSG(howFarOutside(hull, points) < 1e-12, which + ": " + number(howFarOutside(hull, points)));
        CHECK_MSG(hull.sides.size() >= 4 && hull.sides.size() <= 40, which + ": " + std::to_string(hull.sides.size()) + " sides");
        for (const Plane& side : hull.sides) CHECK_MSG(side.offset > 0, which);
        const double bigger = shape->volume / hull.massPerDensity.kg;
        CHECK_MSG(bigger > 1 - 1e-9 && bigger < 1.12, which + ": " + number(bigger));
    }

    test("hull: what is flat, or thin as a line, is a millimetre thick");
    std::vector<Vec3> flat, line;
    for (int k = 0; k < 100; ++k) {
        flat.push_back({(k % 10) * 0.01, 0.02, (k / 10) * 0.005});
        line.push_back(Vec3{0.6, 0, 0.8} * (k * 0.001));
    }
    CHECK_NEAR(hullAround(flat).massPerDensity.kg, 0.09 * 0.045 * 0.001, 1e-12);
    CHECK_NEAR(hullAround(line).massPerDensity.kg, 0.099 * 0.001 * 0.001, 1e-12);
    CHECK_NEAR(hullAround({Vec3{0.1, 0.2, 0.3}}).massPerDensity.kg, 1e-9, 1e-15);
}

void testFreeMotion() {
    test("free: a tumbling box keeps its spin and its energy, a long thin one too");
    std::vector<Vec3> boxes;
    for (double size : sizes({0.01, 0.1, 1.0})) {
        for (double longer : {3, 30, 1000}) boxes.push_back({size, 2 * size, longer * size});
    }
    for (Vec3 sides : boxes) {
        const double size = sides.x;
        Scene scene(false, {0, 0, 0}, false);
        const int body = scene.add(box(sides), {{}, turnedBy({1, 1, 0}, 40)}, {}, Motion::Free, {1, 2, 3}, {0.5, 20, 1});
        const double part = scene.world.massKg(body) / 12;
        const Vec3 inertia{part * (sides.y * sides.y + sides.z * sides.z), part * (sides.x * sides.x + sides.z * sides.z),
                           part * (sides.x * sides.x + sides.y * sides.y)};
        const auto inBody = [&](Vec3 v) { return intoAxesOf(mat3Of(scene.world.pose(body).turn), v); };
        const auto momentum = [&] {
            const Vec3 spin = inBody(scene.world.spin(body));
            return mat3Of(scene.world.pose(body).turn) * Vec3{spin.x * inertia.x, spin.y * inertia.y, spin.z * inertia.z};
        };
        const auto energy = [&] { return dot(momentum(), scene.world.spin(body)) / 2; };
        const Vec3 momentumBefore = momentum();
        const double energyBefore = energy();
        const Quat turnBefore = scene.world.pose(body).turn;
        scene.run(5);
        CHECK_MSG(length(momentum() - momentumBefore) < 1e-6 * length(momentumBefore), sizeName(size) + "momentum");
        CHECK_MSG(std::fabs(energy() / energyBefore - 1) < 0.02, sizeName(size) + "energy " + number(energy() / energyBefore));
        CHECK(turnBetween(turnBefore, scene.world.pose(body).turn) > 0.1);
        CHECK_VEC(scene.world.pose(body).position, (Vec3{5, 10, 15}), 1e-9);
    }
    test("free: balls that meet hand on their momentum, and equal ones swap their speeds");
    {
        Scene scene(false, {0, 0, 0}, false);
        const Material lively = bouncing(1);
        const int a = scene.add(ball(cube(0.04)), {{-0.1, 0, 0}, {}}, lively, Motion::Free, {1, 0, 0});
        const int b = scene.add(ball(cube(0.04)), {}, lively);
        const int heavy = scene.add(ball(cube(0.08)), {{0, 1, 0}, {}}, lively, Motion::Free, {0.5, 0, 0});
        const int light = scene.add(ball(cube(0.04)), {{0.2, 1.01, 0}, {}}, lively, Motion::Free, {-0.5, 0, 0});
        const auto momentum = [&] {
            return scene.world.velocity(heavy) * scene.world.massKg(heavy) + scene.world.velocity(light) * scene.world.massKg(light);
        };
        const Vec3 before = momentum();
        scene.run(1);
        CHECK_VEC(scene.world.velocity(a), (Vec3{0, 0, 0}), 0.001);
        CHECK_VEC(scene.world.velocity(b), (Vec3{1, 0, 0}), 0.001);
        CHECK(length(scene.world.velocity(light) - Vec3{-0.5, 0, 0}) > 0.5);
        CHECK_VEC(momentum(), before, 1e-9);
    }
}

// ----------------------------------------------------------------------------------------------------------------- the shapes

// Their weight is almost all along one line, so the least push makes them spin fast about it.
void testLongThinThings() {
    test("thin: things a metre long that are thrown gain no energy, do not sink in and come to rest");
    for (double size : sizes({0.01, 0.02, 0.05})) {
        Random random(17);
        const int kThrows = 32;
        double gained = 0, deepest = 0;
        int awake = 0;
        for (int i = 0; i < kThrows; ++i) {
            Scene scene;
            scene.add(box({0.3, 0.3, 0.03}), {{0, 0, 0.285}, {}}, tableTop(), Motion::Still);
            const bool isRound = i % 2 == 0;
            const Vec3 sides{i % 4 < 2 ? size : 2 * size, size, 1};
            const Pose start{{random.between(-0.3, 0.3), random.between(-0.3, 0.3), 0.85}, randomTurn(random)};
            const int body = scene.add(isRound ? cylinder(sides) : box(sides), start, {}, Motion::Free,
                                       random.direction() * random.between(0, 2), random.direction() * random.between(0, 15));
            const double part = isRound ? 1.0 / 16 : 1.0 / 12;
            const Vec3 inertia{part * sides.y * sides.y + 1.0 / 12, part * sides.x * sides.x + 1.0 / 12,
                               part * (sides.x * sides.x + sides.y * sides.y)};
            const auto energyPerKg = [&] {
                const Pose pose = scene.world.pose(body);
                const Vec3 velocity = scene.world.velocity(body), spin = intoAxesOf(mat3Of(pose.turn), scene.world.spin(body));
                return kGravity * pose.position.z + dot(velocity, velocity) / 2 +
                       dot(spin, {spin.x * inertia.x, spin.y * inertia.y, spin.z * inertia.z}) / 2;
            };
            double least = energyPerKg();
            for (int k = 0; k < 40 / kStep && !scene.world.isAsleep(body); ++k) {
                scene.world.step();
                gained = std::max(gained, FINITE(energyPerKg() - least));
                least = std::min(least, energyPerKg());
                const Pose pose = scene.world.pose(body);
                const Vec3 toEnd = mat3Of(pose.turn) * Vec3{0, 0, 0.5};
                deepest = std::max({deepest, FINITE(-(pose.position + toEnd).z), FINITE(-(pose.position - toEnd).z)});
            }
            awake += !scene.world.isAsleep(body);
        }
        CHECK_MSG(gained < 0.05, sizeName(size) + "gained " + number(gained) + " J for each kg");
        CHECK_MSG(deepest < 0.5 * size, sizeName(size) + "an end was " + number(deepest) + " m under the floor");
        CHECK_MSG(awake == 0, sizeName(size) + number(awake) + " of " + number(kThrows) + " never came to rest");
    }
}

void testPlanksInARow() {
    const Material rubber{1100, 0.9, 0.75, 0.02};
    const int kTries = 200;
    for (bool isOnBars : {true, false}) {
        test(std::string("planks: long ones in a row that hit ") + (isOnBars ? "two bars" : "the floor") + " hard gain no energy");
        Random random(isOnBars ? 71 : 72);
        int gaining = 0;
        double most = 0;
        for (int i = 0; i < kTries; ++i) {
            Scene scene;
            const int count = 3 + static_cast<int>(random.between(0, 3));
            const Vec3 size{random.between(0.2, 0.6), random.between(0.07, 0.12), random.between(0.008, 0.04)};
            const double apart = size.y + random.between(0.0002, 0.01), speed = random.between(4, 10), barHigh = isOnBars ? 0.05 : 0;
            for (int side : {-1, 1}) {
                if (isOnBars) scene.add(box({0.05, 2, 0.05}), {{side * 0.35 * size.x, 0, barHigh / 2}, {}}, {}, Motion::Still);
            }
            const Quat lean = turnAlong({random.between(-0.1, 0.1), random.between(-0.1, 0.1), 0});
            const Pose middle{{0, 0, barHigh + 0.1 + 0.06 * (count * apart + size.x)}, lean};
            std::vector<int> planks;
            for (int k = 0; k < count; ++k) {
                planks.push_back(scene.add(box(size), middle * Pose{{0, (k - (count - 1) / 2.0) * apart, 0}, {}}, rubber, Motion::Free, {0, 0, -speed}));
            }
            const Vec3 inertia = Vec3{size.y * size.y + size.z * size.z, size.x * size.x + size.z * size.z, size.x * size.x + size.y * size.y} * (1.0 / 12);
            const auto energyPerKg = [&] {
                double sum = 0;
                for (int plank : planks) {
                    const Pose pose = scene.world.pose(plank);
                    const Vec3 velocity = scene.world.velocity(plank), spin = intoAxesOf(mat3Of(pose.turn), scene.world.spin(plank));
                    sum += kGravity * pose.position.z + dot(velocity, velocity) / 2 +
                           dot(spin, {spin.x * inertia.x, spin.y * inertia.y, spin.z * inertia.z}) / 2;
                }
                return sum;
            };
            const double atFirst = energyPerKg();
            double least = atFirst, gained = 0;
            for (long k = std::lround(2 / kStep); k > 0; --k) {
                scene.world.step();
                const double now = energyPerKg();
                gained = std::max(gained, FINITE(now - least)), least = std::min(least, now);
            }
            gaining += gained > 0.001 * atFirst;
            most = std::max(most, gained / atFirst);
        }
        CHECK_MSG(gaining == 0, number(gaining) + " of " + number(kTries) + " gained, at most " + number(most) + " of what they had");
    }
}

void testPlanksOnBars() {
    test("planks: next to none sinks into a bar on which it falls while it spins about its length");
    Random random(73);
    const int kTries = 2000;
    const Vec3 barSize{0.05, 2, 0.05};
    const ShapePtr bar = box(barSize);
    int sunk = 0;
    for (int i = 0; i < kTries; ++i) {
        Scene scene;
        const Vec3 size{random.between(0.6, 1), random.between(0.05, 0.1), random.between(0.005, 0.03)};
        const Pose bars[] = {{{-0.35 * size.x, 0, barSize.z / 2}, {}}, {{0.35 * size.x, 0, barSize.z / 2}, {}}};
        for (const Pose& at : bars) scene.add(bar, at, {}, Motion::Still);
        const double tilt = random.between(0.1, 0.3);
        const Quat turn = turnAlong({random.between(1.2, 3.1), tilt, 0});
        const double height = barSize.z + (size.x * std::sin(tilt) + size.y + size.z) / 2 + random.between(0.005, 0.05);
        const ShapePtr shape = box(size);
        const int plank = scene.add(shape, {{0, 0, height}, turn}, {}, Motion::Free, {0, 0, -random.between(1, 25)}, {random.between(300, 400), 0, 0});
        double deepest = 0;
        for (long k = std::lround(0.25 / kStep); k > 0; --k) {
            scene.world.step();
            const Pose pose = scene.world.pose(plank);
            const Placed placed{shape.get(), pose.position, mat3Of(pose.turn)};
            FINITE(length(pose.position));
            for (const Pose& at : bars) deepest = std::max(deepest, FINITE(-nearest(placed, {bar.get(), at.position, mat3Of(at.turn)}, {}).gap));
        }
        sunk += deepest > size.z / 2;
    }
    CHECK_MSG(sunk < 30, number(sunk) + " of " + number(kTries) + " were over half their thickness deep in one");
}

void testShapes() {
    test("shapes: the round corners of a table hold nothing up");
    for (bool isOverCorner : {true, false}) {
        Scene scene;
        scene.add(table({0.5, 0.4, 0.03}, 0.03), {{0, 0, 0.3}, {}}, tableTop(), Motion::Still);
        const double in = isOverCorner ? 0.002 : 0.02;
        const int body = scene.add(ball(cube(0.01)), {{0.25 - in, 0.2 - in, 0.33}, {}}, bouncing(0));
        scene.run(0.5);
        CHECK_MSG((scene.world.pose(body).position.z < 0.2) == isOverCorner, number(scene.world.pose(body).position.z));
    }
    test("shapes: the nearest points of shapes that are apart, against many points on both");
    Random random(13);
    double farthestOff = 0;
    for (int i = 0; i < 400; ++i) {
        const ShapePtr a = randomShape(random, 0.05), b = i % 5 ? randomShape(random, 0.05) : table({0.2, 0.1, 0.02}, 0.03);
        const Pose poseA{{}, randomTurn(random)}, poseB{random.direction() * random.between(0.08, 0.2), randomTurn(random)};
        const Placed placedA{a.get(), poseA.position, mat3Of(poseA.turn)}, placedB{b.get(), poseB.position, mat3Of(poseB.turn)};
        const Nearest found = nearest(placedA, placedB, {});
        if (found.isDeep || found.gap < 0.001) continue;
        CHECK_NEAR(length(found.normal), 1, 1e-9);
        // The plane between them must leave as much room as they are apart, and no direction leaves more.
        const double gap = gapAlong(placedA, placedB, found.normal);
        double most = -1;
        for (int k = 0; k < 2000; ++k) {
            const Vec3 tried = normalize(found.normal + random.direction() * random.between(0, 0.3));
            most = std::max(most, gapAlong(placedA, placedB, tried));
        }
        farthestOff = std::max({farthestOff, most - gap, gap - found.gap});
    }
    CHECK_MSG(farthestOff < 0.0004, "off by " + number(farthestOff * 1000) + " mm");
    test("shapes: logs that lie side by side stay a pile");
    for (double size : sizes({0.01, 0.05, 0.3})) {
        Scene scene;
        const Quat lying = turnedBy({1, 0, 0}, 90);
        const ShapePtr log = cylinder({size, size, 4 * size});
        for (int sign : {-1, 1}) {
            scene.add(box({size, 4 * size, size}), {{sign * 1.5 * size, 0, size / 2}, {}}, tableTop(), Motion::Still);
            scene.add(log, {{sign * size / 2, 0, size / 2}, lying});
        }
        const int top = scene.add(log, {{0, 0, size * (0.5 + std::sqrt(3) / 2)}, lying});
        scene.run(3);
        CHECK_NEAR(scene.world.pose(top).position.z / size, 0.5 + std::sqrt(3) / 2, 0.01);
        CHECK(scene.world.isAsleep(top));
    }
    test("shapes: a stretched ball that is stood on its tip falls onto its flat side, and rocks less and less");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        Scene scene;
        const Vec3 sides{2 * size, 1.5 * size, size};
        const int body = scene.add(ball(sides), {{0, 0, size}, turnedBy({0, 1, 0}, 88)});
        const double part = scene.world.massKg(body) / 20;
        const auto energy = [&] {
            const Pose pose = scene.world.pose(body);
            const Vec3 speed = scene.world.velocity(body), spin = intoAxesOf(mat3Of(pose.turn), scene.world.spin(body));
            return scene.world.massKg(body) * (kGravity * pose.position.z + dot(speed, speed) / 2) +
                   part / 2 * (spin.x * spin.x * (sides.y * sides.y + sides.z * sides.z) +
                               spin.y * spin.y * (sides.x * sides.x + sides.z * sides.z) +
                               spin.z * spin.z * (sides.x * sides.x + sides.y * sides.y));
        };
        const double atFirst = energy();
        double least = atFirst, gained = 0;
        for (int i = 0; i < 50 * std::sqrt(size) / kStep; ++i) {
            scene.world.step();
            gained = std::max(gained, FINITE(energy() - least));
            least = std::min(least, energy());
        }
        CHECK_MSG(gained < 0.001 * atFirst, sizeName(size) + "it gained " + number(gained / atFirst) + " of its energy");
        CHECK_NEAR(scene.world.pose(body).position.z / size, 0.5, 0.02);
        CHECK_MSG(scene.world.isAsleep(body), sizeName(size) + "awake");
    }
}

// ------------------------------------------------------------------------------------------------------------- what is asked for

int timeHeap() {
    const int kShapes = 50, kTimes = 5;
    std::printf("A heap of %d shapes, all awake. Milliseconds for each 1/60 second of physics. It moves the same way each\n"
                "time, so of %d times the least counts for each moment: the rest is what else the Mac did.\n", kShapes, kTimes);
    std::printf("%10s %10s %10s %10s %10s %14s\n", "size", "middle", "99 of 100", "slowest", "at second", "of one time");
    bool isFast = true;
    for (double size : sizes({0.01, 0.04, 0.2, 1.0})) {
        std::vector<double> times(60 * 8, 1e300);
        double slowestOfOne = 0;
        for (int time = 0; time < kTimes; ++time) {
            Scene scene(false);
            fillHeap(scene, kShapes, size, 31);
            for (double& least : times) {
                const auto start = std::chrono::steady_clock::now();
                scene.run(1.0 / 60);
                const double took = secondsSince(start) * 1000;
                least = std::min(least, took);
                if (time == 0) slowestOfOne = std::max(slowestOfOne, took);
            }
        }
        const double slowestAt = (std::max_element(times.begin(), times.end()) - times.begin()) / 60.0;
        std::sort(times.begin(), times.end());
        std::printf("%7g cm %10.3f %10.3f %10.3f %10.2f %14.3f\n", size * 100, times[times.size() / 2],
                    times[times.size() * 99 / 100], times.back(), slowestAt, slowestOfOne);
        isFast &= times.back() < 2;
    }
    return isFast ? 0 : 1;
}

}

int main(int argc, char** argv) {
    const std::string asked = argc > 1 ? argv[1] : "";
    if (asked == "--mark") {
        const std::vector<std::string> how(argv + 2, argv + argc);
        const auto isAsked = [&](const char* word) { return std::count(how.begin(), how.end(), word) > 0; };
        const bool isLookedAt = isAsked("looked-at");
        std::printf("%llu\n", static_cast<unsigned long long>(isAsked("hinges") ? markOfHinges(isLookedAt) : markOfLivelyScene(isLookedAt)));
        return 0;
    }
    if (asked == "--timing") return std::max({timeHeap(), timeArm(), timeLooseArms(), timeThingsThatOpen(), timeArmsThatBeginInside()});
    const bool triesSizes = asked == "--sizes";
    const std::pair<const char*, std::function<void()>> parts[] = {
        {"drop bounce", testFalling}, {"slope tipping", testSlopes},   {"rolling", testRolling},
        {"stack", testStacks},        {"sleep", testSleep},            {"depth heap", testDepth},
        {"sleep slow", testSlowThings}, {"sleep edges", testRestOnEdges},
        {"fast", testFast},           {"overlap", testOverlap},        {"same", [&] { testSameness(argv[0]); }},
        {"path", testPaths},          {"weight", testWeight},          {"free", testFreeMotion},
        {"thin", testLongThinThings}, {"planks", [] { testPlanksInARow(), testPlanksOnBars(); }}, {"shapes", testShapes},      {"hull", testHulls},
        {"nearest", testNearest},
        {"even hit", testEvenHits},   {"hinge", testHinges},
        {"hinge friction", testHingeFriction},
        {"motor", testMotors},        {"supply", testPowerSupply},
        {"pieces", testPieces},        {"hollow", testHollowThings}, {"arm", testArm},
        {"loose hinge", testLooseHinges}, {"loose arm", testLooseArm},
        {"began inside", testBeganInside}, {"held from inside", testGripOnWhatBeganInside}, {"lid on things", testLidOnThings},
        {"slide", testSlides},        {"open", testThingsThatOpen},
        {"control formulas", testControlFormulas}, {"control rest", testControlsAtRest}, {"control jolts", testControlsJolted},
        {"control button", testArmPressesButtons}, {"control switch", testArmFlipsSwitches}, {"control knob", testArmTurnsKnobs},
        {"real arm", testRealRuns},   {"real grip", testRealGrip},
        {"pretend hand", testPretendHand}, {"far off", testHandOff},
    };
    const auto start = std::chrono::steady_clock::now();
    if (triesSizes) {
        std::vector<double> tried;
        for (int i = 2; i < argc; ++i) tried.push_back(std::atof(argv[i]) / 1000);
        if (tried.empty()) tried = {0.01, 0.007, 0.005, 0.004, 0.003, 0.002, 0.0015, 0.001};
        for (double size : tried) {
            if (!(size > 0)) continue;
            g_onlySize = size;
            std::printf("\n%g mm\n", size * 1000);
            const int failedBefore = g_testsFailed;
            for (const auto& run : {testFalling, testSlopes, testRolling, testStacks, testSleep, testDepth, testTunnelling,
                                    testOverlap, testPaths, testLongThinThings}) {
                run();
            }
            endTest();
            std::printf("%g mm: %d tests failed\n", size * 1000, g_testsFailed - failedBefore);
        }
        return 0;
    }
    for (const auto& [names, run] : parts) {
        if (std::string(names).find(asked) != std::string::npos) run();
    }
    endTest();
    std::printf("\n%d tests, %d checks, %d failed, in %.1f s.\n", g_tests, g_checks, g_failures, secondsSince(start));
    if (!g_tests) {
        std::printf("There is no such test.\n");
        return 1;
    }
    std::printf(g_failures ? "%d of the tests failed.\n" : "All physics tests passed.\n", g_testsFailed);
    return g_failures ? 1 : 0;
}
