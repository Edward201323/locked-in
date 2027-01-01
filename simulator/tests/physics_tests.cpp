
#include <algorithm>
#include <cstring>
#include <optional>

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
const Vec3 kWeight{0, 0, -kGravity};
const double kStep = World::kStepSeconds;

long stepsIn(double seconds) { return std::lround(seconds / kStep); }

double g_onlySize = 0;
std::vector<double> sizes(const std::vector<double>& usual = {0.01, 0.02, 0.05, 0.1, 0.3, 1.0}) {
    return g_onlySize > 0 ? std::vector<double>{g_onlySize} : usual;
}

Vec3 cube(double side) { return {side, side, side}; }
Quat turnedBy(Vec3 axis, double degrees) { return turnAlong(normalize(axis) * (degrees * kRadiansPerDegree)); }
Quat randomTurn(Random& random) { return turnAlong(random.direction() * random.between(0, M_PI)); }

Material tableTopMaterial() { return physicsOf(kTableTop); }
Material withFriction(double friction) {
    Material material;
    material.friction = friction;
    return material;
}
Material withRestitution(double restitution) {
    Material material;
    material.restitution = restitution;
    return material;
}

enum class Sleeping { Off, On };

struct Thing {
    ShapePtr shape;
    int body = 0;
};

struct Scene {
    World world;
    std::vector<Thing> things;

    explicit Scene(Sleeping sleeping = Sleeping::On) : Scene(withoutFloor(sleeping, kWeight)) {
        add(floorBelow(), {}, tableTopMaterial(), Motion::Still);
    }
    static Scene withoutFloor(Sleeping sleeping, Vec3 gravity) {
        return Scene(Settings{gravity, sleeping == Sleeping::On});
    }
    static Scene inEmptySpace(Sleeping sleeping) { return withoutFloor(sleeping, {0, 0, 0}); }
    int add(ShapePtr shape, const Pose& pose, const Material& material = {}, Motion motion = Motion::Free,
            Vec3 velocity = {}, Vec3 spin = {}) {
        BodyPlan plan = bodyOf(shape, pose, material, motion);
        plan.velocity = velocity;
        plan.spin = spin;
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
        for (long i = stepsIn(seconds); i > 0; --i) world.step();
    }

private:
    explicit Scene(const Settings& settings) : world(settings) {}
};

// It must not use the code under test, or the checks of depths compare that with itself.
double depthOfPointIn(const Shape& shape, Vec3 p) {
    switch (shape.kind) {
        case Shape::Kind::Floor:
            return std::max(-p.z, 0.0);
        case Shape::Kind::Ball: {
            const double shareOfRadius = length({p.x / shape.half.x, p.y / shape.half.y, p.z / shape.half.z});
            return std::max((1 - shareOfRadius) * std::min({shape.half.x, shape.half.y, shape.half.z}), 0.0);
        }
        case Shape::Kind::Cylinder: {
            const double shareOfRadius = std::hypot(p.x / shape.half.x, p.y / shape.half.y);
            const double fromSide = (1 - shareOfRadius) * std::min(shape.half.x, shape.half.y);
            return std::max(std::min(fromSide, shape.half.z - std::fabs(p.z)), 0.0);
        }
        default: {
            double least = 1e300;
            for (const Shape::Face& face : shape.faces) {
                least = std::min(least, face.plane.offset - dot(face.plane.normal, p));
            }
            return std::max(least, 0.0);
        }
    }
}

const int kPointsPerEdge = 24;

std::vector<Vec3> pointsOnBall(Vec3 half) {
    const int kRings = 2 * kPointsPerEdge, kPerRing = 4 * kPointsPerEdge;
    std::vector<Vec3> points;
    for (int ring = 0; ring <= kRings; ++ring) {
        for (int k = 0; k < kPerRing; ++k) {
            const double polar = M_PI * ring / kRings, around = 2 * M_PI * k / kPerRing;
            points.push_back({half.x * std::sin(polar) * std::cos(around), half.y * std::sin(polar) * std::sin(around),
                              half.z * std::cos(polar)});
        }
    }
    return points;
}

std::vector<Vec3> pointsAroundCylinder(Vec3 half) {
    const int kPerRing = 8 * kPointsPerEdge;
    std::vector<Vec3> points;
    for (int ring = 0; ring <= kPointsPerEdge; ++ring) {
        for (int k = 0; k < kPerRing; ++k) {
            const double around = 2 * M_PI * k / kPerRing;
            const double z = half.z * (2.0 * ring / kPointsPerEdge - 1);
            points.push_back({half.x * std::cos(around), half.y * std::sin(around), z});
        }
    }
    return points;
}

std::vector<Vec3> pointsOnEdges(const Shape& shape) {
    std::vector<Vec3> points;
    for (const Shape::Face& face : shape.faces) {
        for (int k = 0; k < face.count; ++k) {
            const Vec3 from = shape.corners[shape.faceCorners[face.first + k]];
            const Vec3 to = shape.corners[shape.faceCorners[face.first + (k + 1) % face.count]];
            for (int i = 0; i < kPointsPerEdge; ++i) {
                points.push_back(from + (to - from) * (static_cast<double>(i) / kPointsPerEdge));
            }
        }
    }
    return points;
}

std::vector<Vec3> pointsOn(const Shape& shape) {
    if (shape.kind == Shape::Kind::Ball) return pointsOnBall(shape.half);
    if (shape.kind == Shape::Kind::Cylinder) return pointsAroundCylinder(shape.half);
    return pointsOnEdges(shape);
}

double deepestPointOf(const Shape& shape, const Pose& pose, const Shape& other, const Pose& poseOfOther) {
    const Pose inOther = inverseOf(poseOfOther) * pose;
    const Mat3 turn = mat3Of(inOther.turn);
    double deepest = 0;
    for (Vec3 p : pointsOn(shape)) deepest = std::max(deepest, depthOfPointIn(other, inOther.position + turn * p));
    return deepest;
}

double overlapDepth(const Shape& a, const Pose& poseA, const Shape& b, const Pose& poseB) {
    double deepest = 0;
    if (a.kind != Shape::Kind::Floor) deepest = deepestPointOf(a, poseA, b, poseB);
    if (b.kind != Shape::Kind::Floor) deepest = std::max(deepest, deepestPointOf(b, poseB, a, poseA));
    return deepest;
}

struct Depth {
    double metres = 0;
    double shareOfAllowed = 0;
};

double allowedDepth(const Shape& a, const Shape& b) {
    return std::min(0.001, 0.1 * std::min(a.smallestSide, b.smallestSide));
}

bool areFarApart(const Shape& a, const Pose& poseA, const Shape& b, const Pose& poseB) {
    if (a.kind == Shape::Kind::Floor) return false;
    return length(poseA.position - poseB.position) > length(a.half) + length(b.half);
}

Depth deepestOverlapIn(const Scene& scene) {
    const World& world = scene.world;
    Depth most;
    for (size_t i = 0; i < scene.things.size(); ++i) {
        for (size_t j = i + 1; j < scene.things.size(); ++j) {
            const Thing &a = scene.things[i], &b = scene.things[j];
            if (world.massKg(a.body) == 0 && world.massKg(b.body) == 0) continue;
            const Pose poseA = world.pose(a.body), poseB = world.pose(b.body);
            if (areFarApart(*a.shape, poseA, *b.shape, poseB)) continue;
            const double depth = overlapDepth(*a.shape, poseA, *b.shape, poseB);
            most.metres = std::max(most.metres, depth);
            most.shareOfAllowed = std::max(most.shareOfAllowed, depth / allowedDepth(*a.shape, *b.shape));
        }
    }
    return most;
}

double radiansBetween(Quat a, Quat b) { return length(rotationVectorBetween(a, b)); }

double farthestCornerMove(const Shape& shape, const Pose& before, const Pose& after) {
    double farthest = 0;
    for (int corner = 0; corner < 8; ++corner) {
        const Vec3 p = boxCorner(shape.half * -1, shape.half, corner);
        const Vec3 moved = before.position + mat3Of(before.turn) * p - after.position - mat3Of(after.turn) * p;
        farthest = std::max(farthest, length(moved));
    }
    return farthest;
}

bool isBitIdentical(const Pose& a, const Pose& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

struct EnergyWatch {
    double atFirst;
    double least = atFirst;
    double mostGained = 0;

    void take(double now) {
        mostGained = std::max(mostGained, FINITE(now - least));
        least = std::min(least, now);
    }
};

double energyPerKg(const World& world, int body, Vec3 inertiaPerKg) {
    const Pose pose = world.pose(body);
    const Vec3 velocity = world.velocity(body), spin = intoAxesOf(mat3Of(pose.turn), world.spin(body));
    const Vec3 spinMomentum{spin.x * inertiaPerKg.x, spin.y * inertiaPerKg.y, spin.z * inertiaPerKg.z};
    return kGravity * pose.position.z + dot(velocity, velocity) / 2 + dot(spin, spinMomentum) / 2;
}

Vec3 boxInertia(double kg, Vec3 sides) {
    const double twelfth = kg / 12;
    return {twelfth * (sides.y * sides.y + sides.z * sides.z), twelfth * (sides.x * sides.x + sides.z * sides.z),
            twelfth * (sides.x * sides.x + sides.y * sides.y)};
}

std::string sizeName(double size) { return number(size * 100) + " cm: "; }

struct Landing {
    double seconds = -1;
    double bouncedTo = 0;
    double lowest = 1e300;
    double farthestFromFallCurve = 0;
};

double fallSecondsFrom(double height) { return std::sqrt(2 * height / kGravity); }

Landing drop(double size, double height, double restitution) {
    Scene scene;
    const double restHeight = size / 2;
    const int ballBody = scene.add(ball(cube(size)), {{0, 0, restHeight + height}, {}}, withRestitution(restitution));
    Landing landing;
    const double fallSeconds = fallSecondsFrom(height);
    double heightBefore = 1e300;
    bool isRising = false;
    while (scene.world.seconds() < 4 * fallSeconds + 0.1) {
        scene.world.step();
        const double heightAboveRest = scene.world.pose(ballBody).position.z - restHeight, now = scene.world.seconds();
        landing.lowest = std::min(landing.lowest, heightAboveRest);
        if (now < fallSeconds) {
            landing.farthestFromFallCurve =
                std::max(landing.farthestFromFallCurve, std::fabs(heightAboveRest - height + kGravity * now * now / 2));
        }
        const std::vector<Touch> touches = scene.world.touches();
        if (landing.seconds < 0 && !touches.empty()) landing.seconds = touches[0].sinceSeconds;
        if (landing.seconds >= 0) {
            if (heightAboveRest > heightBefore) isRising = true;
            const bool isFirstBounceOver = isRising && heightAboveRest < heightBefore;
            if (isFirstBounceOver) break;
            landing.bouncedTo = std::max(landing.bouncedTo, heightAboveRest);
        }
        heightBefore = heightAboveRest;
    }
    return landing;
}

void testFalling() {
    test("drop: a ball lands within 2 ms of the formula, from 5 cm, 30 cm and 1 m");
    for (double size : sizes()) {
        for (double height : {0.05, 0.3, 1.0}) {
            const Landing landing = drop(size, height, 0.5);
            const std::string where = sizeName(size) + number(height) + " m: ";
            const double formula = fallSecondsFrom(height);
            CHECK_MSG(std::fabs(landing.seconds - formula) < 0.002,
                      where + "landed after " + number(landing.seconds) + " s, formula " + number(formula));
            CHECK_MSG(landing.farthestFromFallCurve < 1e-6,
                      where + "off the curve by " + number(landing.farthestFromFallCurve));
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

struct SlopeMotion {
    double slidMetres = 0, turnedDegrees = 0;
};

SlopeMotion motionOnSlope(ShapePtr shape, double middleHeight, double degrees, double friction, double seconds,
                          double shapeTurnDegrees = 0, Sleeping sleeping = Sleeping::Off) {
    Scene scene = Scene::withoutFloor(sleeping, kWeight);
    const Quat slopeTurn = turnedBy({0, 1, 0}, degrees);
    const Vec3 up = mat3Of(slopeTurn).z;
    const double slopeSize = std::max(20 * 2 * middleHeight, 6.0);
    scene.add(box({slopeSize, slopeSize, 0.1}), {up * -0.05, slopeTurn}, withFriction(friction), Motion::Still);
    const Pose start{up * middleHeight, slopeTurn * turnedBy({0, 0, 1}, shapeTurnDegrees)};
    const int body = scene.add(shape, start, withFriction(friction));
    scene.run(seconds);
    const Pose end = scene.world.pose(body);
    const Vec3 moved = end.position - start.position;
    return {length(moved - up * dot(moved, up)), radiansBetween(start.turn, end.turn) / kRadiansPerDegree};
}

double metresSlid(double slopeRadians, double resistance, double seconds) {
    const double acceleration = kGravity * (std::sin(slopeRadians) - resistance * std::cos(slopeRadians));
    return acceleration * seconds * seconds / 2;
}

const double kRollingShareOfBall = 5.0 / 7;

void testSlidingAngle() {
    test("slope: a box starts to slide within 1 degree of the angle that its friction gives");
    for (double size : sizes()) {
        for (double friction : {0.2, 0.4, 0.7}) {
            for (double turned : {0.0, 30.0, 45.0}) {
                const double angle = std::atan(friction) / kRadiansPerDegree;
                const std::string where =
                    sizeName(size) + "friction " + number(friction) + ", turned by " + number(turned) + ": ";
                const ShapePtr shape = box({size, size, size * 0.8});
                const double seconds = 1.5;
                const double below = motionOnSlope(shape, size * 0.4, angle - 1, friction, seconds, turned).slidMetres;
                const double above = motionOnSlope(shape, size * 0.4, angle + 1, friction, seconds, turned).slidMetres;
                const double formula = metresSlid((angle + 1) * kRadiansPerDegree, friction, seconds);
                CHECK_MSG(below < std::max(0.001 * size, 0.00001),
                          where + "slid " + number(below) + " m on the slope it should stay on");
                CHECK_MSG(std::fabs(above / formula - 1) < 0.05,
                          where + "slid " + number(above) + " m, formula " + number(formula));
            }
        }
    }
}

void testNoCreepOnSlope() {
    test("slope: a thing that holds does not creep in a minute");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        const double angle = std::atan(0.4) / kRadiansPerDegree;
        const double slid = motionOnSlope(box(cube(size)), size / 2, angle - 1, 0.4, 60, 20).slidMetres;
        CHECK_MSG(slid < 0.0002, sizeName(size) + "crept " + number(slid) + " m");
    }
}

void testTipping() {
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
                const SlopeMotion below = motionOnSlope(shape, 1.5 * size, angle - 1, 0.9, 3, turned);
                const SlopeMotion above = motionOnSlope(shape, 1.5 * size, angle + 1, 0.9, 3, turned);
                CHECK_MSG(below.turnedDegrees < 0.5,
                          where + "leaned by " + number(below.turnedDegrees) + " degrees too soon");
                CHECK_MSG(above.turnedDegrees > 45,
                          where + "only leaned by " + number(above.turnedDegrees) + " degrees");
            }
        }
    }
}

void testSlopes() {
    testSlidingAngle();
    testNoCreepOnSlope();
    testTipping();
}

void testBallStops() {
    test("rolling: a ball at 20 cm/s on a table stops by itself");
    for (double size : sizes()) {
        Scene scene;
        scene.add(table({2, 1, 0.03}, 0.03), {{0, 0, 0.485}, {}}, tableTopMaterial(), Motion::Still);
        const double radius = size / 2, speed = 0.2;
        const Pose start{{-0.3, 0, 0.5 + radius}, {}};
        const int body = scene.add(ball(cube(size)), start, {}, Motion::Free, {speed, 0, 0}, {0, speed / radius, 0});
        scene.run(4);
        const double rolled = scene.world.pose(body).position.x - start.position.x;
        const double deceleration = kRollingShareOfBall * Material().rollingResistance * kGravity;
        const double formula = speed * speed / (2 * deceleration);
        CHECK_MSG(length(scene.world.velocity(body)) == 0 && scene.world.isAsleep(body),
                  sizeName(size) + "still moves at " + number(length(scene.world.velocity(body))));
        CHECK_MSG(std::fabs(rolled / formula - 1) < 0.05,
                  sizeName(size) + "rolled " + number(rolled) + " m, formula " + number(formula));
    }
}

void testThrownBallRolls() {
    test("rolling: a ball that is thrown along the table slides, then rolls at 5/7 of its speed");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        Scene scene;
        Material smooth = withFriction(0.4);
        smooth.rollingResistance = 0;
        const int body = scene.add(ball(cube(size)), {{0, 0, size / 2}, {}}, smooth, Motion::Free, {1, 0, 0});
        scene.run(1);
        CHECK_NEAR(scene.world.velocity(body).x, kRollingShareOfBall, 0.01);
        CHECK_NEAR(scene.world.spin(body).y * size / 2, kRollingShareOfBall, 0.01);
    }
}

void testCylinderAndSpinningBallStop() {
    test("rolling: a cylinder rolls and stops, and a ball that spins on the spot stops too");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        Scene scene;
        const Quat lying = turnedBy({1, 0, 0}, 90);
        const int rolls = scene.add(cylinder({size, size, 2 * size}), {{0, 0, size / 2}, lying}, {}, Motion::Free,
                                    {0.2, 0, 0}, {0, 0.4 / size, 0});
        const int spins =
            scene.add(ball(cube(size)), {{0, 5 * size, size / 2}, {}}, {}, Motion::Free, {}, {0, 0, 0.2 / size});
        scene.run(5);
        CHECK_MSG(scene.world.isAsleep(rolls), sizeName(size) + "the cylinder still rolls");
        CHECK_MSG(scene.world.isAsleep(spins), sizeName(size) + "the ball still spins");
        CHECK_MSG(scene.world.pose(rolls).position.x > 0.15, sizeName(size) + "the cylinder stopped at once");
    }
}

void testRodSlowsDown() {
    test("rolling: a rod a metre long slows down as the formula says");
    for (double size : sizes({0.01, 0.05})) {
        Scene scene;
        const double speed = 0.4;
        const Pose lying{{0, 0, size / 2}, turnedBy({1, 0, 0}, 90)};
        const int body = scene.add(cylinder({size, size, 1}), lying, {}, Motion::Free, {speed, 0, 0},
                                   {0, 2 * speed / size, 0});
        const double kRollingInertiaFactor = 1.5;
        const double deceleration = Material().rollingResistance * kGravity / kRollingInertiaFactor;
        scene.run(3);
        CHECK_NEAR(scene.world.velocity(body).x, speed - deceleration * 3, 0.005);
        scene.run(4);
        CHECK_MSG(scene.world.isAsleep(body), sizeName(size) + "it still rolls");
    }
}

void testBallCrossesTables() {
    test("rolling: a ball crosses from table to table without a jump");
    for (double size : sizes({0.01, 0.04})) {
        for (double speed : {0.3, 1.0, 3.0}) {
            Scene scene;
            scene.add(box({1, 1, 0.03}), {{-0.5, 0, 0.485}, {}}, tableTopMaterial(), Motion::Still);
            scene.add(box({1, 1, 0.03}), {{0.5, 0, 0.485}, {}}, tableTopMaterial(), Motion::Still);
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

void testRolling() {
    testBallStops();
    testThrownBallRolls();
    testCylinderAndSpinningBallStop();
    testRodSlowsDown();
    testBallCrossesTables();
}

void testStackStands() {
    test("stack: with sleeping off, five boxes move less than 1 mm in a minute");
    for (double size : sizes()) {
        Scene scene(Sleeping::Off);
        std::vector<Pose> starts;
        for (int i = 0; i < 5; ++i) {
            starts.push_back({{0, 0, (i + 0.5) * size}, {}});
            scene.add(box(cube(size)), starts.back());
        }
        double most = 0;
        for (int second = 0; second < 60; ++second) {
            scene.run(1);
            for (int i = 0; i < 5; ++i) {
                const Pose now = scene.world.pose(i + 1);
                most = std::max(most, farthestCornerMove(*scene.things[i + 1].shape, starts[i], now));
            }
        }
        CHECK_MSG(most < 0.001, sizeName(size) + "moved " + number(most * 1000) + " mm");
        const Depth depth = deepestOverlapIn(scene);
        CHECK_MSG(depth.shareOfAllowed <= 1,
                  sizeName(size) + "inside each other by " + number(depth.metres * 1000) + " mm");
    }
}

void testAskewStackStands() {
    test("stack: it also stands if the boxes are put askew and dropped a little");
    for (double size : sizes({0.01, 0.02, 0.04, 0.3})) {
        const int kStacks = 16;
        int fell = 0;
        double most = 0;
        for (int stack = 1; stack <= kStacks; ++stack) {
            Scene scene(Sleeping::Off);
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
                most = std::max(most, farthestCornerMove(*scene.things[i].shape, settled[i - 1], scene.world.pose(i)));
            }
            fell += !stands;
        }
        CHECK_MSG(fell == 0, sizeName(size) + number(fell) + " of " + number(kStacks) + " fell");
        CHECK_MSG(most < 0.0002, sizeName(size) + "one box still moved by " + number(most * 1000) + " mm");
    }
}

void testHeavyBoxOnLightOne() {
    test("stack: a box carries one that is ten times as heavy");
    for (double size : sizes()) {
        Scene scene(Sleeping::Off);
        Material heavy;
        heavy.density *= 10;
        scene.add(box(cube(size)), {{0, 0, size / 2}, {}});
        const int top = scene.add(box(cube(size)), {{0.1 * size, 0, 1.5 * size}, {}}, heavy);
        scene.run(5);
        const Pose settled = scene.world.pose(top);
        scene.run(10);
        CHECK_NEAR(scene.world.pose(top).position.z / size, 1.5, 0.02);
        CHECK(farthestCornerMove(*scene.things[top].shape, settled, scene.world.pose(top)) < 0.0002);
        CHECK_MSG(deepestOverlapIn(scene).shareOfAllowed <= 1,
                  sizeName(size) + number(deepestOverlapIn(scene).metres * 1000) + " mm");
    }
}

void testStacks() {
    testStackStands();
    testAskewStackStands();
    testHeavyBoxOnLightOne();
}

struct RestingThing {
    const char* name;
    ShapePtr shape;
    Pose pose;
};

std::vector<RestingThing> thingsAtRest(double size) {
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

void testRestingThingsSleep() {
    test("sleep: things at rest fall asleep within 1 second and then do not move at all");
    for (double size : sizes()) {
        for (const RestingThing& resting : thingsAtRest(size)) {
            Scene scene;
            const int body = scene.add(resting.shape, resting.pose);
            scene.run(1);
            CHECK_MSG(scene.world.isAsleep(body), sizeName(size) + resting.name + " is awake");
            const Pose asleep = scene.world.pose(body);
            CHECK_MSG(farthestCornerMove(*resting.shape, resting.pose, asleep) < 0.0005 * std::min(1.0, 100 * size),
                      sizeName(size) + resting.name + " moved before it slept");
            scene.run(10);
            CHECK_MSG(isBitIdentical(asleep, scene.world.pose(body)),
                      sizeName(size) + resting.name + " moved in its sleep");
        }
        Scene stack;
        for (int i = 0; i < 5; ++i) stack.add(box(cube(size)), {{0, 0, (i + 0.5) * size}, {}});
        stack.run(1);
        for (int i = 1; i <= 5; ++i) CHECK_MSG(stack.world.isAsleep(i), sizeName(size) + "a box of the stack is awake");
    }
}

void testDroppedThingsSleep() {
    test("sleep: things that were dropped come to rest and sleep");
    Random random(3);
    for (double size : sizes()) {
        for (const RestingThing& resting : thingsAtRest(size)) {
            Scene scene;
            const int body =
                scene.add(resting.shape, {{0, 0, 3 * size + random.between(0, 0.1)}, randomTurn(random)});
            double lastMovedAt = -1;
            const double longestRockingSeconds = 10 + 40 * std::sqrt(size);
            for (int i = 0; i < longestRockingSeconds / kStep && !scene.world.isAsleep(body); ++i) {
                scene.world.step();
                const double speed = length(scene.world.velocity(body)) + length(scene.world.spin(body)) * size;
                if (speed > 0.003) lastMovedAt = scene.world.seconds();
            }
            const std::string where = sizeName(size) + resting.name;
            CHECK_MSG(scene.world.isAsleep(body), where + " is awake after " + number(longestRockingSeconds) + " s");
            CHECK_MSG(scene.world.seconds() - lastMovedAt < 1,
                      where + " slept only " + number(scene.world.seconds() - lastMovedAt) + " s later");
        }
    }
}

void testHitWakesSleepers() {
    test("sleep: a hit wakes a sleeping thing and all that lean on it");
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

void testSleep() {
    testRestingThingsSleep();
    testDroppedThingsSleep();
    testHitWakesSleepers();
}

ShapePtr randomShape(Random& random, double size) {
    const auto side = [&] { return size * random.between(0.7, 1.3); };
    const int kind = static_cast<int>(random.between(0, 4));
    if (kind == 0) return ball(cube(side()));
    const double across = side();
    if (kind == 1) return cylinder({across, across, side()});
    return box({side(), side(), side()});
}

void testBarelySlidingAndRolling() {
    test("sleep: a box on a slope 0.1 degrees steeper than friction holds slides on, and a ball rolls down one that hardly falls");
    for (double size : sizes()) {
        const double seconds = 4, friction = 0.4;
        const double slidingAngle = std::atan(friction) + 0.1 * kRadiansPerDegree;
        const SlopeMotion ofBox = motionOnSlope(box(cube(size)), size / 2, slidingAngle / kRadiansPerDegree, friction,
                                                seconds, 0, Sleeping::On);
        const double slid = ofBox.slidMetres, slideFormula = metresSlid(slidingAngle, friction, seconds);
        CHECK_MSG(std::fabs(slid / slideFormula - 1) < 0.1,
                  sizeName(size) + "the box slid " + number(slid) + " m, formula " + number(slideFormula));
        const double resistance = Material().rollingResistance;
        const double rollingAngle = std::atan(1.15 * resistance);
        const SlopeMotion ofBall = motionOnSlope(ball(cube(size)), size / 2, rollingAngle / kRadiansPerDegree, 1,
                                                 seconds, 0, Sleeping::On);
        const double rolled = ofBall.slidMetres;
        const double rollFormula = kRollingShareOfBall * metresSlid(rollingAngle, resistance, seconds);
        CHECK_MSG(std::fabs(rolled / rollFormula - 1) < 0.1,
                  sizeName(size) + "the ball rolled " + number(rolled) + " m, formula " + number(rollFormula));
    }
}

void testTippingPastEdge() {
    test("sleep: a box whose middle is a fiftieth of its side past the edge it stands on tips off, and one as far inside stays");
    for (double size : sizes()) {
        for (double past : {-0.02, 0.02}) {
            Scene scene;
            scene.add(box({2 * size, 2 * size, size}), {{-size, 0, size / 2}, {}}, tableTopMaterial(), Motion::Still);
            const int body = scene.add(box(cube(size)), {{past * size, 0, 1.5 * size}, {}});
            scene.run(4);
            const bool isUp = scene.world.pose(body).position.z > 1.4 * size;
            CHECK_MSG(isUp == (past < 0), sizeName(size) + number(past) + " of its side past it: its middle is at " +
                                              number(scene.world.pose(body).position.z / size) + " sides");
        }
    }
}

void testSlowBallRollsOn() {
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

void testSlowThings() {
    testBarelySlidingAndRolling();
    testTippingPastEdge();
    testSlowBallRollsOn();
}

void addFourWalls(Scene& scene, double innerSide, double thickness, double height) {
    for (int side = 0; side < 4; ++side) {
        const Quat turn = turnedBy({0, 0, 1}, 90 * side);
        const Vec3 middle = mat3Of(turn) * Vec3{(innerSide + thickness) / 2, 0, height / 2};
        const Vec3 size{thickness, innerSide + 2 * thickness, height};
        scene.add(box(size), {middle, turn}, tableTopMaterial(), Motion::Still);
    }
}

bool comesToRestOnBlocks(double size, uint64_t seed, double seconds) {
    Random random(seed);
    Scene scene;
    addFourWalls(scene, 2 * size, size, 4 * size);
    for (int i = 0; i < 4; ++i) {
        const double blockHeight = random.between(0.1, 0.9) * size;
        const Vec3 middle{(i % 2 - 0.5) * size, (i / 2 - 0.5) * size, blockHeight / 2};
        scene.add(box({size, size, blockHeight}), {middle, {}}, tableTopMaterial(), Motion::Still);
    }
    const ShapePtr shape = randomShape(random, size);
    const Quat turn = randomTurn(random);
    const double x = random.between(-0.05, 0.05) * size, y = random.between(-0.05, 0.05) * size;
    const int body = scene.add(shape, {{x, y, 2 * size}, turn});
    scene.run(seconds);
    return scene.world.isAsleep(body);
}

void testRestOnEdges() {
    test("sleep: of 2000 things of 1 m that fall onto the edges of blocks nearly all are at rest after 20 s");
    int awake = 0;
    for (int i = 0; i < 2000; ++i) awake += !comesToRestOnBlocks(1, 1000 + i, 20);
    CHECK_MSG(awake <= 5, number(awake) + " are awake");
}

void addHeapInOpenBox(Scene& scene, int count, double size, uint64_t seed) {
    Random random(seed);
    addFourWalls(scene, 4.5 * size, size, 6 * size);
    for (int i = 0; i < count; ++i) {
        const Vec3 cell{static_cast<double>(i % 2), static_cast<double>(i / 2 % 2), static_cast<double>(i / 4)};
        scene.add(randomShape(random, size), {{(cell.x - 0.5) * 2 * size + random.between(-0.1, 0.1) * size,
                                               (cell.y - 0.5) * 2 * size + random.between(-0.1, 0.1) * size,
                                               (1.5 + 2 * cell.z) * size},
                                              randomTurn(random)});
    }
}

void testDepthAtRest() {
    test("depth: at rest things are inside each other by at most 1 mm or a tenth of the smallest side");
    for (double size : sizes()) {
        for (const RestingThing& resting : thingsAtRest(size)) {
            Scene scene;
            scene.add(resting.shape, resting.pose);
            scene.run(1);
            const Depth depth = deepestOverlapIn(scene);
            CHECK_MSG(depth.shareOfAllowed <= 1,
                      sizeName(size) + resting.name + ": " + number(depth.metres * 1000) + " mm");
        }
    }
}

void testDepthOfContactPoints() {
    test("depth: of 5000 things let down onto a box, over its edges too, the points where they touch show how deep each is");
    Random random(17);
    int missed = 0;
    double mostMissed = 0;
    for (int i = 0; i < 5000; ++i) {
        const double size = 0.3, wantedGap = -0.001;
        const ShapePtr lowerShape = box({size, size, size}), upperShape = randomShape(random, size);
        const Placed lower{lowerShape.get(), {}, {}};
        const Vec3 over{random.between(-0.9, 0.9) * size, random.between(-0.9, 0.9) * size, 2 * size};
        Placed upper{upperShape.get(), over, mat3Of(randomTurn(random))};
        Nearest touching = nearest(lower, upper, {});
        for (int k = 0; k < 20 && touching.normal.z > 0.1 && std::fabs(touching.gap - wantedGap) > 1e-6; ++k) {
            upper.position.z -= (touching.gap - wantedGap) / touching.normal.z;
            touching = nearest(lower, upper, touching.normal);
        }
        const bool passesBesideBox = std::fabs(touching.gap - wantedGap) > 1e-6;
        if (passesBesideBox) continue;
        const ContactPoints points = contactPoints(lower, upper, touching, 0.0001);
        double deepest = 1;
        for (int k = 0; k < points.count; ++k) deepest = std::min(deepest, points.points[k].gap);
        missed += deepest > touching.gap + 0.0003;
        mostMissed = std::max(mostMissed, deepest - touching.gap);
    }
    CHECK_MSG(missed == 0, number(missed) + " show less, by up to " + number(mostMissed * 1000) + " mm");
}

void testDepthInHeap() {
    test("depth: in a heap too, and nothing gets out of its box");
    for (double size : sizes()) {
        Scene scene;
        addHeapInOpenBox(scene, 30, size, 11);
        const double seconds = 6 + 6 * std::sqrt(size);
        scene.run(seconds);
        const Depth depth = deepestOverlapIn(scene);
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

void testDepth() {
    testDepthAtRest();
    testDepthOfContactPoints();
    testDepthInHeap();
}

// Rounded, these numbers make the two miss, and the tests pass without the hit that once sank deep.
void addBallAndBox(Scene& scene) {
    scene.add(ball(cube(0x1.03e540c354122p-3)),
              {{-0x1.1e98f93e6f16bp-7, -0x1.e90200ec1b64fp-2, 0x1.36a47c9727505p+0},
               {0x1.721eac5acd898p-3, -0x1.c29a640ed57bep-1, -0x1.98202c3f47275p-2, 0x1.794df93532a34p-3}},
              physicsOf(kIce));
    scene.add(box({0x1.1d56e558a1288p-3, 0x1.649321560094bp-4, 0x1.c715bfb586877p-4}),
              {{-0x1.0773968601a8ep-7, -0x1.ead4eccee7803p-2, 0x1.b27119a68f028p+0},
               {0x1.86600dd541e44p-6, 0x1.b7918e06007e9p-1, -0x1.e4e0c75ca751ep-4, -0x1.fe4c61c414f96p-2}},
              physicsOf(kIce));
}
void addTwoCylinders(Scene& scene) {
    scene.add(cylinder({0x1.999060ba7e833p-4, 0x1.999060ba7e833p-4, 0x1.d2282fbfc3ea5p-4}),
              {{0x1.7662c817fbc8ep-3, -0x1.7ce767afd063cp-3, 0x1.89c880a851152p-3},
               {0x1.2628b13791e38p-2, 0x1.5c58185bbeeeap-2, -0x1.614b944013014p-2, -0x1.a70ccfc084fdfp-1}},
              physicsOf(kIce));
    scene.add(cylinder({0x1.0c1cf1d798ee1p-4, 0x1.0c1cf1d798ee1p-4, 0x1.80c7d21c9b0ebp-4}),
              {{0x1.6c444e6d6506ap-3, -0x1.70e6d3f7080cfp-3, 0x1.1dd69948a3a60p-1},
               {0x1.5c26c0b1d9666p-1, -0x1.f8244d717607cp-3, 0x1.275d17e8586ecp-1, 0x1.84e557d07bfd3p-2}},
              physicsOf(kIce));
}

double deepestOverlapDuring(Scene& scene, double seconds) {
    double deepest = 0;
    for (long i = stepsIn(seconds); i > 0; --i) {
        scene.world.step();
        deepest = std::max(deepest, deepestOverlapIn(scene).metres);
    }
    return deepest;
}

void testHardHits() {
    test("fast: what spins after a hard hit is never 5 mm deep in anything");
    for (const auto& [name, add] :
         {std::pair("a box on a ball", addBallAndBox), std::pair("two cylinders", addTwoCylinders)}) {
        Scene scene;
        add(scene);
        const double deepest = deepestOverlapDuring(scene, 1.5);
        CHECK_MSG(deepest < 0.005, std::string(name) + ": " + number(deepest * 1000) + " mm");
    }
    test("fast: a light thing on the floor is not pressed deep into it by one 17 times as heavy that falls on it");
    for (double height : {0.1, 0.3, 1.0}) {
        Scene scene;
        const int light = scene.add(ball(cube(0.05)), {{0, 0, 0.025}, {}}, physicsOf(kPlastic));
        const int heavy = scene.add(box(cube(0.1)), {{0, 0, 0.1 + height}, {}}, physicsOf(kWood));
        CHECK_NEAR(scene.world.massKg(heavy) / scene.world.massKg(light), 17, 1);
        const double deepest = deepestOverlapDuring(scene, 1);
        CHECK_MSG(deepest < 0.003, "from " + number(height) + " m: " + number(deepest * 1000) + " mm");
    }
    test("fast: one that stood still is not knocked into the next");
    for (double gap : {0.002, 0.005}) {
        Scene scene = Scene::inEmptySpace(Sleeping::On);
        scene.add(ball(cube(0.1)), {{-0.11, 0, 0}, {}}, physicsOf(kMetal), Motion::Free, {2, 0, 0});
        const Thing hit = scene.things[scene.add(ball(cube(0.1)), {}, physicsOf(kWood))];
        const Thing next = scene.things[scene.add(ball(cube(0.1)), {{0.1 + gap, 0, 0}, {}}, physicsOf(kWood))];
        double deepest = 0;
        for (int i = 0; i < 24; ++i) {
            scene.world.step();
            const Pose poseOfHit = scene.world.pose(hit.body), poseOfNext = scene.world.pose(next.body);
            deepest = std::max(deepest, overlapDepth(*hit.shape, poseOfHit, *next.shape, poseOfNext));
        }
        CHECK_MSG(deepest < 0.001, number(gap * 1000) + " mm apart: " + number(deepest * 1000) + " mm");
    }
}

const double kClosedBoxWallMiddle = 0.035, kClosedBoxWall = 0.01, kOutsideClosedBox = 0.031;

void addClosedBox(Scene& scene) {
    for (int axis = 0; axis < 3; ++axis) {
        for (int sign : {-1, 1}) {
            Vec3 size{0.1, 0.1, 0.1}, middle;
            alongAxis(size, axis) = kClosedBoxWall;
            alongAxis(middle, axis) = sign * kClosedBoxWallMiddle;
            scene.add(box(size), {middle, {}}, tableTopMaterial(), Motion::Still);
        }
    }
}

bool isOutsideClosedBox(Vec3 at) {
    return std::max({std::fabs(at.x), std::fabs(at.y), std::fabs(at.z)}) > kOutsideClosedBox;
}

void testBallAgainstTable(Random& random) {
    test("fast: a 1 cm ball at 5 m/s never goes through a table 1 cm thick");
    for (double size : sizes({0.01})) {
        const int kShots = 3000;
        int throughCount = 0;
        for (int i = 0; i < kShots; ++i) {
            Scene scene = Scene::withoutFloor(Sleeping::On, kWeight);
            const Vec3 tableSize{0.3, 0.3, size};
            const ShapePtr shape = i % 2 ? box(tableSize) : table(tableSize, 0.03);
            scene.add(shape, {{0, 0, -size / 2}, {}}, tableTopMaterial(), Motion::Still);
            Vec3 direction = random.direction();
            direction.z = -std::fabs(direction.z) - 0.05;
            direction = normalize(direction);
            const Vec3 aim{random.between(-0.1, 0.1), random.between(-0.1, 0.1), size / 2};
            const Pose start{aim - direction * random.between(0.0, 0.1), {}};
            const int body =
                scene.add(ball(cube(size)), start, {}, Motion::Free, direction * 5, random.direction() * 100);
            double lowest = 1;
            for (int k = 0; k < 30; ++k) {
                scene.world.step();
                const Vec3 at = scene.world.pose(body).position;
                if (std::fabs(at.x) < 0.12 && std::fabs(at.y) < 0.12) lowest = std::min(lowest, at.z);
            }
            throughCount += lowest < 0.4 * size;
        }
        CHECK_MSG(throughCount == 0,
                  sizeName(size) + number(throughCount) + " of " + number(kShots) + " went in or through");
    }
}

void testShapesBetweenWalls(Random& random) {
    test("fast: nor do other shapes, nor between two tables, nor at 20 m/s");
    int out = 0;
    for (int i = 0; i < 300; ++i) {
        Scene scene = Scene::inEmptySpace(Sleeping::Off);
        addClosedBox(scene);
        const Material lively = withRestitution(1);
        const ShapePtr shapes[] = {ball(cube(0.01)), box(cube(0.01)), cylinder({0.01, 0.01, 0.01})};
        std::vector<int> bodies;
        for (int k = 0; k < 3; ++k) {
            const Pose start{{0.018 * (k - 1), random.between(-0.01, 0.01), 0}, randomTurn(random)};
            const Vec3 velocity = random.direction() * (i % 2 ? 20 : 5);
            bodies.push_back(scene.add(shapes[(i + k) % 3], start, lively, Motion::Free, velocity));
        }
        scene.run(1);
        for (int body : bodies) out += isOutsideClosedBox(scene.world.pose(body).position);
    }
    CHECK_MSG(out == 0, number(out) + " of 900 got out of a closed box");
}

void testTunnelling() {
    Random random(5);
    testBallAgainstTable(random);
    const bool triesOneSize = g_onlySize > 0;
    if (!triesOneSize) testShapesBetweenWalls(random);
}

int countEscapes(const ShapePtr& shape, int boxes, double speed) {
    const int kPerBox = 4;
    int out = 0;
    for (int i = 0; i < boxes; ++i) {
        Random random(1000 + i);
        Scene scene = Scene::inEmptySpace(Sleeping::Off);
        addClosedBox(scene);
        std::vector<int> bodies;
        for (int k = 0; k < kPerBox; ++k) {
            const Vec3 place{0.02 * (k % 2) - 0.01, 0.02 * (k / 2) - 0.01, random.between(-0.01, 0.01)};
            const Pose start{place, randomTurn(random)};
            const Vec3 velocity = random.direction() * speed, spin = random.direction() * (i % 2 ? 500 : 20);
            bodies.push_back(scene.add(shape, start, withRestitution(1), Motion::Free, velocity, spin));
        }
        scene.run(0.5);
        for (int body : bodies) {
            const Vec3 at = scene.world.pose(body).position;
            FINITE(length(at));
            out += isOutsideClosedBox(at);
        }
    }
    return out;
}

double twiceKineticEnergy(const World& world, int body, const Mass& mass) {
    const Vec3 velocity = world.velocity(body);
    const Vec3 spin = intoAxesOf(mat3Of(world.pose(body).turn), world.spin(body));
    return mass.kg * dot(velocity, velocity) + mass.inertia.x.x * spin.x * spin.x + mass.inertia.y.y * spin.y * spin.y +
           mass.inertia.z.z * spin.z * spin.z;
}

double mostEnergyShareGained(const ShapePtr& shape, int throws, double speed) {
    const Mass mass = massOf({{shape, {}, withRestitution(1)}});
    double most = 0;
    for (int i = 0; i < throws; ++i) {
        Random random(5000 + i);
        Scene scene = Scene::inEmptySpace(Sleeping::Off);
        for (int sign : {-1, 1}) {
            const Vec3 middle{0, 0, sign * kClosedBoxWallMiddle};
            scene.add(box({0.1, 0.1, kClosedBoxWall}), {middle, {}}, tableTopMaterial(), Motion::Still);
        }
        const Pose start{{}, randomTurn(random)};
        const Vec3 velocity = normalize(Vec3{random.between(-0.1, 0.1), 0, 1}) * speed;
        const Vec3 spin = random.direction() * random.between(0, 500);
        const int body = scene.add(shape, start, withRestitution(1), Motion::Free, velocity, spin);
        const double atFirst = twiceKineticEnergy(scene.world, body, mass);
        for (int step = 0; step < 24; ++step) {
            scene.world.step();
            most = std::max(most, FINITE(twiceKineticEnergy(scene.world, body, mass) / atFirst - 1));
        }
    }
    return most;
}

void testThinInClosedBox() {
    const std::pair<const char*, ShapePtr> thin[] = {{"sticks", box({0.002, 0.002, 0.014})},
                                                     {"rods", cylinder({0.003, 0.003, 0.014})},
                                                     {"needles", cylinder({0.002, 0.002, 0.03})},
                                                     {"strips", box({0.002, 0.006, 0.02})}};
    test("fast: thin sticks, rods, needles and strips stay in closed boxes too");
    for (const auto& [name, shape] : thin) {
        for (double speed : {5.0, 20.0}) {
            const int out = countEscapes(shape, 250, speed);
            CHECK_MSG(out == 0,
                      std::string(name) + " at " + number(speed) + " m/s: " + number(out) + " of 1,000 got out");
        }
    }
    test("fast: thin things that fly to and fro between two tables gain no energy");
    for (const auto& [name, shape] : thin) {
        for (double speed : {5.0, 20.0}) {
            const double gained = mostEnergyShareGained(shape, 300, speed);
            CHECK_MSG(gained < 0.001, std::string(name) + " at " + number(speed) + " m/s gained " + number(gained) +
                                          " of what they had");
        }
    }
}

void testClosedBox() {
    test("fast: things that fly about in closed boxes at 20 m/s stay in them, small ones, flat ones and fast spinning ones too");
    const int kBoxes = 1000;
    int out = 0;
    for (const ShapePtr& shape :
         {ball(cube(0.01)), box(cube(0.01)), cylinder({0.01, 0.01, 0.01}), ball(cube(0.004))}) {
        out += countEscapes(shape, kBoxes, 20);
    }
    CHECK_MSG(out <= 1, number(out) + " of 16,000 got out");
    int flatOut = 0;
    for (const ShapePtr& shape : {box({0.012, 0.01, 0.002}), cylinder({0.012, 0.012, 0.002})}) {
        flatOut += countEscapes(shape, kBoxes, 20);
    }
    CHECK_MSG(flatOut <= 16, number(flatOut) + " flat ones of 8,000 got out");
}

void testFast() {
    testTunnelling();
    testClosedBox();
    testThinInClosedBox();
    testHardHits();
}

void testOverlappingPairs(Random& random) {
    test("overlap: shapes that start inside each other separate slower than 0.5 m/s and are not thrown");
    for (double size : sizes()) {
        double fastest = 0, fastestAfter = 0, farthest = 0;
        int stillInside = 0;
        for (int i = 0; i < 60; ++i) {
            Scene scene = Scene::inEmptySpace(Sleeping::Off);
            const ShapePtr shapes[] = {randomShape(random, size), randomShape(random, size)};
            const double apart = i % 4 == 0 ? 0 : random.between(0, 0.6) * size;
            int bodies[2];
            for (int k = 0; k < 2; ++k) {
                const Vec3 at = random.direction() * (k * apart);
                bodies[k] = scene.add(shapes[k], {at, i % 8 == 0 ? Quat{} : randomTurn(random)});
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
            stillInside += deepestOverlapIn(scene).shareOfAllowed > 1;
        }
        CHECK_MSG(fastest < 0.5, sizeName(size) + "they separated at " + number(fastest) + " m/s");
        CHECK_MSG(fastestAfter < 0.05, sizeName(size) + "one went on at " + number(fastestAfter) + " m/s");
        CHECK_MSG(farthest < 2.5 * size, sizeName(size) + "one went " + number(farthest / size) + " sizes away");
        CHECK_MSG(stillInside == 0, sizeName(size) + number(stillInside) + " of 60 pairs are still inside each other");
    }
}

void testTenThingsInOnePlace(Random& random) {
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
        CHECK_MSG(deepestOverlapIn(scene).shareOfAllowed <= 1,
                  sizeName(size) + "still " + number(deepestOverlapIn(scene).metres * 1000) + " mm");
    }
}

void testOverlap() {
    Random random(9);
    testOverlappingPairs(random);
    testTenThingsInOnePlace(random);
}

void addLivelyScene(Scene& scene) {
    addHeapInOpenBox(scene, 20, 0.04, 21);
    scene.addOnPath(box({0.03, 0.1, 0.03}), [](double seconds) {
        const Vec3 at{0.05 * std::sin(2 * seconds), 0, 0.05 + 0.02 * std::sin(3 * seconds)};
        return Pose{at, turnAlong({0, 0, seconds})};
    });
}

uint64_t hashOfPoses(const Scene& scene) {
    const uint64_t kFnvOffsetBasis = 14695981039346656037ull, kFnvPrime = 1099511628211ull;
    uint64_t hash = kFnvOffsetBasis;
    for (const Thing& thing : scene.things) {
        const Pose pose = scene.world.pose(thing.body);
        unsigned char bytes[sizeof pose];
        std::memcpy(bytes, &pose, sizeof pose);
        for (unsigned char byte : bytes) hash = (hash ^ byte) * kFnvPrime;
    }
    return hash;
}

uint64_t markOfLivelyScene(bool readsTouches = false) {
    Scene scene;
    addLivelyScene(scene);
    for (long i = stepsIn(5); i > 0; --i) {
        scene.world.step();
        if (readsTouches) lookAtTouches(scene.world);
    }
    return hashOfPoses(scene);
}

void testSameAtAnyFrameRate() {
    test("same: drawn at 30, 60 and 180 frames a second the motion is the same to the last bit");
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
            different += !isBitIdentical(pose, at60.shownPose(thing.body)) ||
                         !isBitIdentical(pose, at180.shownPose(thing.body));
            farthest = std::max(farthest, length(pose.position - scene.world.pose(thing.body).position));
        }
    }
    CHECK_MSG(different == 0, number(different) + " poses differ");
    CHECK(farthest > 0.05);
    CHECK_NEAR(at180.world().seconds(), 5, 1e-9);
}

void testUnevenFrames() {
    test("same: pictures that come unevenly change nothing, and between steps things move smoothly");
    Scene scene = Scene::inEmptySpace(Sleeping::On);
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

void testSameFromRunToRun(const std::string& program) {
    test("same: from run to run, in this program and when it is started again");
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

void testSameWhileThingsHitHard() {
    test("same: also if that is while things hit hard and spin");
    for (const auto& add : {addBallAndBox, addTwoCylinders}) {
        Scene scene;
        add(scene);
        std::vector<World> saved;
        for (int i = 0; i < 240; ++i) {
            saved.push_back(scene.world);
            scene.world.step();
        }
        const uint64_t hash = hashOfPoses(scene);
        int different = 0;
        for (size_t i = 60; i < saved.size(); ++i) {
            scene.world = saved[i];
            for (size_t k = i; k < saved.size(); ++k) scene.world.step();
            different += hashOfPoses(scene) != hash;
        }
        CHECK_MSG(different == 0, number(different) + " end elsewhere");
    }
}

void testSameAfterRestoring() {
    test("same: after the state is saved and put back");
    for (double savedAt : {0.0, 0.3, 1.0, 4.0}) {
        Scene scene;
        addLivelyScene(scene);
        scene.run(savedAt);
        const World saved = scene.world;
        const uint64_t hashWhenSaved = hashOfPoses(scene);
        scene.run(3);
        const uint64_t hashLater = hashOfPoses(scene);
        scene.world = saved;
        CHECK(hashOfPoses(scene) == hashWhenSaved && scene.world.seconds() == saved.seconds());
        scene.run(3);
        CHECK_MSG(hashOfPoses(scene) == hashLater, "saved at " + number(savedAt) + " s");
        CHECK(hashLater != hashWhenSaved);
    }
}

void testSameness(const std::string& program) {
    testSameAtAnyFrameRate();
    testUnevenFrames();
    testSameFromRunToRun(program);
    testSameWhileThingsHitHard();
    testSameAfterRestoring();
}

void testBlockPushesBox() {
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
                if (i % 24 == 0) deepest = std::max(deepest, deepestOverlapIn(scene).shareOfAllowed);
            }
            const double gap = scene.world.pose(pushed).position.x - scene.world.pose(pusher).position.x - size;
            CHECK_MSG(gap > -0.0002 && gap < 0.02 * size + 0.02 * speed,
                      where + "there is a gap of " + number(gap * 1000) + " mm");
            CHECK_MSG(std::fabs(scene.world.pose(pushed).position.z - size / 2) < 0.02 * size, where + "it was lifted");
            CHECK_MSG(scene.world.pose(ballBody).position.x > scene.world.pose(pushed).position.x + 0.98 * size,
                      where + "the ball in front was run over");
            CHECK_MSG(deepest <= 1, where + "it went in by " + number(deepest) + " of what is allowed");
        }
    }
}

void testGripAndLift() {
    test("path: two blocks grip a box, lift it and hold it for a minute");
    for (double size : sizes({0.01, 0.04, 0.2})) {
        Scene scene(Sleeping::Off);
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
        const double crept = farthestCornerMove(*scene.things[1].shape, start, scene.world.pose(held));
        CHECK_MSG(crept < 0.001, sizeName(size) + "it slipped by " + number(crept * 1000) + " mm");
    }
}

void testTurningTableAndLift() {
    test("path: a turning table takes things with it, a lift lifts them");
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

void testSqueezedAgainstWall() {
    test("path: a box squeezed against a wall is not thrown when it is let go");
    for (double size : sizes({0.01, 0.04, 0.3})) {
        Scene scene;
        scene.add(box({size, 4 * size, 4 * size}), {{size, 0, 2 * size}, {}}, tableTopMaterial(), Motion::Still);
        const int squeezed = scene.add(box(cube(size)), {{0, 0, size / 2}, {}});
        scene.addOnPath(box(cube(size)), [=](double seconds) {
            const double pushedShare = seconds < 1 ? 0.3 * seconds : std::max(0.3 - 0.6 * (seconds - 1), -0.3);
            return Pose{{(pushedShare - 1.1) * size, 0, size / 2}, {}};
        });
        double fastest = 0;
        for (int i = 0; i < 4 / kStep; ++i) {
            scene.world.step();
            fastest = std::max(fastest, length(scene.world.velocity(squeezed)));
        }
        CHECK_MSG(fastest < 0.5 + 0.6 * size, sizeName(size) + "it was thrown at " + number(fastest) + " m/s");
    }
}

void testPaths() {
    testBlockPushesBox();
    testGripAndLift();
    testTurningTableAndLift();
    testSqueezedAgainstWall();
}

void testWeightOfShapes() {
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
}

void testInertiaOfShapes() {
    test("weight: inertia against sums over many small parts of the shape");
    for (const ShapePtr& shape : {box({0.1, 0.2, 0.3}), ball({0.2, 0.1, 0.3}), cylinder({0.2, 0.1, 0.3}),
                                  table({0.2, 0.3, 0.1}, 0.05)}) {
        const int kParts = 80;
        double volume = 0, xx = 0, yy = 0, zz = 0;
        const Vec3 part = shape->half * (2.0 / kParts);
        for (int i = 0; i < kParts * kParts * kParts; ++i) {
            const int alongX = i % kParts, alongY = i / kParts % kParts, alongZ = i / kParts / kParts;
            const Vec3 at{(alongX + 0.5) * part.x - shape->half.x, (alongY + 0.5) * part.y - shape->half.y,
                          (alongZ + 0.5) * part.z - shape->half.z};
            if (depthOfPointIn(*shape, at) <= 0) continue;
            const double here = part.x * part.y * part.z;
            volume += here;
            xx += here * at.x * at.x;
            yy += here * at.y * at.y;
            zz += here * at.z * at.z;
        }
        CHECK_NEAR(shape->volume / volume, 1, 0.01);
        CHECK_NEAR(shape->inertiaPerDensity.x.x / (yy + zz), 1, 0.01);
        CHECK_NEAR(shape->inertiaPerDensity.y.y / (xx + zz), 1, 0.01);
        CHECK_NEAR(shape->inertiaPerDensity.z.z / (xx + yy), 1, 0.01);
    }
}

void testBodyOfSeveralPieces() {
    test("weight: a body of several pieces weighs and moves like the same body in one piece");
    BodyPlan halves;
    halves.pieces = {{box({0.05, 0.04, 0.03}), {{-0.025, 0, 0}, {}}, {}},
                     {box({0.05, 0.04, 0.03}), {{0.025, 0, 0}, {}}, {}}};
    halves.pose = {{0, 0, 0.2}, turnedBy({1, 2, 3}, 50)};
    halves.spin = {3, 1, 2};
    BodyPlan whole = halves;
    whole.pieces = {{box({0.1, 0.04, 0.03}), {}, {}}};
    World ofHalves, ofWhole;
    ofHalves.add(halves);
    ofWhole.add(whole);
    CHECK_NEAR(ofHalves.massKg(0), ofWhole.massKg(0), 1e-12);
    for (int i = 0; i < 200; ++i) {
        ofHalves.step();
        ofWhole.step();
    }
    CHECK(farthestCornerMove(*whole.pieces[0].shape, ofHalves.pose(0), ofWhole.pose(0)) < 1e-9);

    BodyPlan offCentreL;
    offCentreL.pieces = {{box({0.1, 0.02, 0.02}), {{0.05, 0, 0.01}, {}}, {}},
                         {box({0.02, 0.02, 0.06}), {{0.01, 0, 0.05}, {}}, {}}};
    offCentreL.pose = {{0.2, 0.1, 0}, turnedBy({0, 0, 1}, 30)};
    World world;
    world.add(bodyOf(floorBelow(), {}, tableTopMaterial(), Motion::Still));
    const int body = world.add(offCentreL);
    CHECK(length(world.pose(body).position - offCentreL.pose.position) < 1e-12);
    CHECK(radiansBetween(world.pose(body).turn, offCentreL.pose.turn) < 1e-12);
    for (int i = 0; i < 240; ++i) world.step();
    CHECK_MSG(length(world.pose(body).position - offCentreL.pose.position) < 0.0003, words(world.pose(body).position));
    CHECK(world.isAsleep(body));
}

void testBodyWithGivenMass() {
    test("weight: a body that is given its own mass moves by that and not by its pieces");
    const double kSteel = 7850;
    const double kg = kSteel * 0.05 * 0.04 * 0.04;
    const double inertiaAlong = kg / 12 * 0.0032, inertiaAcross = kg / 12 * 0.0041;
    const Vec3 middleOfRightHalf{0.025, 0, 0};
    BodyPlan steelInRightHalf = bodyOf(box({0.1, 0.04, 0.04}), {});
    steelInRightHalf.mass =
        Mass{kg, middleOfRightHalf, {{inertiaAlong, 0, 0}, {0, inertiaAcross, 0}, {0, 0, inertiaAcross}}};
    World space(Settings{{0, 0, 0}});
    BodyPlan thrown = steelInRightHalf;
    thrown.spin = {0, 0, 7};
    thrown.velocity = {0.2, 0, 0};
    CHECK(space.massKg(space.add(thrown)) == kg);
    for (int i = 0; i < 240; ++i) space.step();
    const Pose flown = space.pose(0);
    CHECK(length(flown.position + mat3Of(flown.turn) * middleOfRightHalf - Vec3{0.225, 0, 0}) < 1e-6);
    CHECK(length(flown.position - Vec3{0.225 - 0.025 * std::cos(7), -0.025 * std::sin(7), 0}) < 1e-6);

    for (double pastEdge : {-0.003, 0.003}) {
        World edge;
        edge.add(bodyOf(box({0.2, 0.2, 0.2}), {{-0.1, 0, -0.1}, {}}, tableTopMaterial(), Motion::Still));
        BodyPlan laid = steelInRightHalf;
        laid.pose = {{pastEdge - middleOfRightHalf.x, 0, 0.02}, {}};
        const int body = edge.add(laid);
        for (int i = 0; i < 480; ++i) edge.step();
        const Vec3 at = edge.pose(body).position;
        CHECK_MSG((at.z < 0) == (pastEdge > 0), number(pastEdge) + ": " + words(at));
    }
}

void testStretchedMass() {
    test("weight: a stretched mass is that of the stretched shape");
    Random random(17);
    for (int i = 0; i < 200; ++i) {
        std::vector<Plane> planes = {{{1, 0, 0}, 1},  {{-1, 0, 0}, 1}, {{0, 1, 0}, 1},
                                     {{0, -1, 0}, 1}, {{0, 0, 1}, 1},  {{0, 0, -1}, 1}};
        for (int k = 0; k < 6; ++k) planes.push_back({random.direction(), random.between(0.3, 0.9)});
        const Vec3 stretch{random.between(0.3, 3), random.between(0.3, 3), random.between(0.3, 3)};
        std::vector<Plane> stretchedPlanes;
        for (const Plane& plane : planes) {
            const Vec3 normal{plane.normal.x / stretch.x, plane.normal.y / stretch.y, plane.normal.z / stretch.z};
            stretchedPlanes.push_back({normalize(normal), plane.offset / length(normal)});
        }
        const ShapePtr shape = polytope(planes), stretchedShape = polytope(stretchedPlanes);
        const Mass mass = stretched({shape->volume, shape->centreOfMass, shape->inertiaPerDensity}, stretch);
        CHECK_NEAR(mass.kg / stretchedShape->volume, 1, 1e-9);
        CHECK(length(mass.centre - stretchedShape->centreOfMass) < 1e-9);
        const Mat3& inertia = stretchedShape->inertiaPerDensity;
        const double off = length(mass.inertia.x - inertia.x) + length(mass.inertia.y - inertia.y) +
                           length(mass.inertia.z - inertia.z);
        CHECK_MSG(off < 1e-9 * length(inertia.x), number(off / length(inertia.x)));
    }
}

void testWeight() {
    testWeightOfShapes();
    testInertiaOfShapes();
    testBodyOfSeveralPieces();
    testBodyWithGivenMass();
    testStretchedMass();
}

double farthestOutside(const Hull& hull, const std::vector<Vec3>& points) {
    double most = -1e300;
    for (Vec3 point : points) {
        for (const Plane& side : hull.sides) {
            most = std::max(most, dot(side.normal, point - hull.middle) - side.offset);
        }
    }
    return most;
}

BodyPlan cupOfGroundedPieces(double diameter, double height, double wall, const Material& material) {
    const int kSides = 24;
    const double outerRadius = diameter / 2, innerRadius = outerRadius - wall;
    BodyPlan plan;
    const auto addHullAround = [&](const std::vector<Vec3>& points) {
        const Hull hull = hullAround(points);
        plan.pieces.push_back({shapeOf(hull), {hull.middle, {}}, material});
    };
    std::vector<Vec3> floor;
    for (int side = 0; side < kSides; ++side) {
        std::vector<Vec3> wallPiece;
        for (const double end : {side - 0.5, side + 0.5}) {
            const double angle = 2 * M_PI * end / kSides;
            const Vec3 outward{std::cos(angle), std::sin(angle), 0};
            for (const double z : {-height / 2, height / 2}) {
                wallPiece.push_back(outward * innerRadius + Vec3{0, 0, z});
                wallPiece.push_back(outward * outerRadius + Vec3{0, 0, z});
            }
            for (const double z : {-height / 2, -height / 2 + wall}) {
                floor.push_back(outward * innerRadius + Vec3{0, 0, z});
            }
        }
        addHullAround(wallPiece);
    }
    addHullAround(floor);
    return plan;
}

BodyPlan binOfGroundedPieces(Vec3 size, double wall, const Material& material) {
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

const double kEvenHitFall = 0.2, kEvenHitSpeed = std::sqrt(2 * 9.81 * kEvenHitFall);

void testBoxOnBar() {
    test("even hit: a box that lands evenly across a bar does not go off to the side, whichever way the two are turned");
    for (const double degrees : {0.0, 30.0, 90.0}) {
        for (const double barLength : {0.02, 0.1, 0.4}) {
            for (const double bounce : {0.0, 0.75}) {
                World world;
                const Material material{1100, 0.9, bounce, 0.02};
                const Quat rotation = turnedBy({0, 0, 1}, degrees);
                const Mat3 turn = mat3Of(rotation);
                const Pose barPose{turn * Vec3{0.03, 0, 0}, rotation}, boxPose{{0, 0, 0.05 + kEvenHitFall}, rotation};
                world.add(bodyOf(box({0.02, barLength, 0.02}), barPose, material, Motion::Still));
                const int thrown = world.add(bodyOf(box({0.08, 0.03, 0.08}), boxPose, material));
                while (world.seconds() < 0.3) world.step();
                const double sideways = std::fabs(dot(world.velocity(thrown), turn.y)) / kEvenHitSpeed;
                CHECK_MSG(sideways < 0.01, number(degrees) + " degrees, " + number(barLength) + " m, bounce " +
                                               number(bounce) + ": " + number(sideways));
            }
        }
    }
}

struct Vessel {
    std::string name;
    double height;
    BodyPlan plan;
};

std::vector<Vessel> vesselsOf(const Material& material) {
    const double kCupHeight = 0.08, kBinHeight = 0.06;
    return {{"cup", kCupHeight, cupOfGroundedPieces(0.07, kCupHeight, 0.0025, material)},
            {"bin", kBinHeight, binOfGroundedPieces({0.12, 0.09, kBinHeight}, 0.003, material)},
            {"cup of the Toolbox", kCupHeight, cup({0.07, 0.07, kCupHeight}, 0.0025, material)},
            {"bin of the Toolbox", kBinHeight, bin({0.12, 0.09, kBinHeight}, 0.0025, material)}};
}

void checkVesselLandsEvenly(const Vessel& vessel, const Material& material, double degrees, bool isUpsideDown,
                            std::optional<double> barAt) {
    World world;
    const Quat rotation = turnedBy({0, 0, 1}, degrees);
    const Mat3 turn = mat3Of(rotation);
    const Vec3 size = barAt ? Vec3{0.03, 0.4, 0.02} : Vec3{0.5, 0.5, 0.02};
    const Pose below{turn * Vec3{barAt.value_or(0), 0, -0.01}, rotation};
    world.add(bodyOf(box(size), below, material, Motion::Still));
    BodyPlan thrown = vessel.plan;
    thrown.pose = {{0, 0, vessel.height / 2 + kEvenHitFall},
                   isUpsideDown ? rotation * turnedBy({1, 0, 0}, 180) : rotation};
    const int body = world.add(thrown);
    while (world.seconds() < 0.26) world.step();

    const Vec3 velocity = intoAxesOf(turn, world.velocity(body)), spin = intoAxesOf(turn, world.spin(body));
    const bool mayTipOverBar = barAt.has_value();
    const double unwantedVelocity = std::hypot(velocity.y, mayTipOverBar ? 0 : velocity.x);
    const double unwantedSpin = std::hypot(std::hypot(spin.x, spin.z), mayTipOverBar ? 0 : spin.y);
    const double kReach = 0.05;
    const double sideways = unwantedVelocity / kEvenHitSpeed, turning = unwantedSpin * kReach / kEvenHitSpeed;
    const std::string which = vessel.name + (isUpsideDown ? " upside down" : "") +
                              (barAt ? " on a bar at " + number(*barAt) : " on a table") + ", " + number(degrees) +
                              " degrees, bounce " + number(material.restitution) + ": ";
    CHECK_MSG(sideways < 0.01, which + "goes sideways by " + number(sideways));
    CHECK_MSG(turning < 0.01, which + "turns by " + number(turning));
}

void testVesselsLandEvenly() {
    test("even hit: nor do a cup and a bin of many pieces, on a bar or on a table, and they don't start to turn");
    const std::optional<double> kOnTable;
    for (const double degrees : {0.0, 30.0, 90.0}) {
        for (const double bounce : {0.0, 0.75}) {
            const Material material{620, 0.9, bounce, 0.02};
            for (const Vessel& vessel : vesselsOf(material)) {
                for (const bool isUpsideDown : {false, true}) {
                    for (const std::optional<double> barAt : {std::optional(0.01), std::optional(0.025), kOnTable}) {
                        checkVesselLandsEvenly(vessel, material, degrees, isUpsideDown, barAt);
                    }
                }
            }
        }
    }
}

void testEvenHits() {
    testBoxOnBar();
    testVesselsLandEvenly();
}

void testHullOfBox(Random& random) {
    test("hull: that of a box, however it is turned, has its six sides, its weight, its middle and its inertia");
    for (int i = 0; i < 50; ++i) {
        const Vec3 size{random.between(0.005, 0.5), random.between(0.005, 0.5), random.between(0.005, 0.5)};
        const Mat3 turn = mat3Of(randomTurn(random));
        const Vec3 middle = random.direction() * random.between(0, 0.3);
        std::vector<Vec3> points;
        for (int k = 0; k < 400; ++k) {
            const auto along = [&](double side) { return random.between(-0.5, 0.5) * side; };
            points.push_back(middle + turn * Vec3{along(size.x), along(size.y), along(size.z)});
        }
        for (int k = 0; k < 8; ++k) points.push_back(middle + turn * boxCorner(size * -0.5, size * 0.5, k));
        const Hull hull = hullAround(points);
        CHECK_MSG(hull.sides.size() == 6, std::to_string(hull.sides.size()));
        CHECK(length(hull.middle - middle) < 1e-9);
        const ShapePtr plain = box(size);
        const Mass expected = movedBy({plain->volume, {}, plain->inertiaPerDensity}, {middle, quatOf(turn)});
        CHECK_NEAR(hull.massPerDensity.kg / expected.kg, 1, 1e-9);
        CHECK(length(hull.massPerDensity.inertia.x - expected.inertia.x) < 1e-9 * length(expected.inertia.x));
        CHECK_NEAR(shapeOf(hull)->volume / expected.kg, 1, 1e-9);
        const Vec3 stretch{random.between(0.3, 3), random.between(0.3, 3), random.between(0.3, 3)};
        CHECK_NEAR(shapeOf(hull, stretch)->volume / (expected.kg * stretch.x * stretch.y * stretch.z), 1, 1e-9);
    }
}

void testHullOfManyPoints(Random& random) {
    test("hull: every point is in it, and it stands out little with few sides");
    for (int i = 0; i < 300; ++i) {
        const int count = 4 + i * 7;
        const bool isRound = i % 3 == 0, isOnLattice = i % 3 == 1;
        std::vector<Vec3> points;
        for (int k = 0; k < count; ++k) {
            const Vec3 any{random.between(-0.05, 0.05), random.between(-0.05, 0.05), random.between(-0.05, 0.05)};
            const auto onLattice = [](double x) { return std::round(x * 60) / 60; };
            const Vec3 nearestOnLattice{onLattice(any.x), onLattice(any.y), onLattice(any.z)};
            points.push_back(isRound ? random.direction() * 0.05 : isOnLattice ? nearestOnLattice : any);
        }
        const Hull hull = hullAround(points);
        const ShapePtr shape = shapeOf(hull);
        const std::string which = std::to_string(count) + " points";
        CHECK_MSG(farthestOutside(hull, points) < 1e-12, which + ": " + number(farthestOutside(hull, points)));
        CHECK_MSG(hull.sides.size() >= 4 && hull.sides.size() <= 40,
                  which + ": " + std::to_string(hull.sides.size()) + " sides");
        for (const Plane& side : hull.sides) CHECK_MSG(side.offset > 0, which);
        const double bigger = shape->volume / hull.massPerDensity.kg;
        CHECK_MSG(bigger > 1 - 1e-9 && bigger < 1.12, which + ": " + number(bigger));
    }
}

void testHullOfFlatThings() {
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

void testHulls() {
    Random random(23);
    testHullOfBox(random);
    testHullOfManyPoints(random);
    testHullOfFlatThings();
}

void testTumblingBoxes() {
    test("free: a tumbling box keeps its spin and its energy, a long thin one too");
    std::vector<Vec3> boxes;
    for (double size : sizes({0.01, 0.1, 1.0})) {
        for (double longer : {3, 30, 1000}) boxes.push_back({size, 2 * size, longer * size});
    }
    for (Vec3 sides : boxes) {
        const double size = sides.x;
        Scene scene = Scene::inEmptySpace(Sleeping::Off);
        const Pose start{{}, turnedBy({1, 1, 0}, 40)};
        const int body = scene.add(box(sides), start, {}, Motion::Free, {1, 2, 3}, {0.5, 20, 1});
        const Vec3 inertia = boxInertia(scene.world.massKg(body), sides);
        const auto inBody = [&](Vec3 v) { return intoAxesOf(mat3Of(scene.world.pose(body).turn), v); };
        const auto momentum = [&] {
            const Vec3 spin = inBody(scene.world.spin(body));
            const Vec3 momentumInBody{spin.x * inertia.x, spin.y * inertia.y, spin.z * inertia.z};
            return mat3Of(scene.world.pose(body).turn) * momentumInBody;
        };
        const auto energy = [&] { return dot(momentum(), scene.world.spin(body)) / 2; };
        const Vec3 momentumBefore = momentum();
        const double energyBefore = energy();
        const Quat turnBefore = scene.world.pose(body).turn;
        scene.run(5);
        CHECK_MSG(length(momentum() - momentumBefore) < 1e-6 * length(momentumBefore), sizeName(size) + "momentum");
        CHECK_MSG(std::fabs(energy() / energyBefore - 1) < 0.02,
                  sizeName(size) + "energy " + number(energy() / energyBefore));
        CHECK(radiansBetween(turnBefore, scene.world.pose(body).turn) > 0.1);
        CHECK_VEC(scene.world.pose(body).position, (Vec3{5, 10, 15}), 1e-9);
    }
}

void testMomentumOfHits() {
    test("free: balls that meet hand on their momentum, and equal ones swap their speeds");
    Scene scene = Scene::inEmptySpace(Sleeping::Off);
    const Material lively = withRestitution(1);
    const int a = scene.add(ball(cube(0.04)), {{-0.1, 0, 0}, {}}, lively, Motion::Free, {1, 0, 0});
    const int b = scene.add(ball(cube(0.04)), {}, lively);
    const int heavy = scene.add(ball(cube(0.08)), {{0, 1, 0}, {}}, lively, Motion::Free, {0.5, 0, 0});
    const int light = scene.add(ball(cube(0.04)), {{0.2, 1.01, 0}, {}}, lively, Motion::Free, {-0.5, 0, 0});
    const auto momentum = [&] {
        return scene.world.velocity(heavy) * scene.world.massKg(heavy) +
               scene.world.velocity(light) * scene.world.massKg(light);
    };
    const Vec3 before = momentum();
    scene.run(1);
    CHECK_VEC(scene.world.velocity(a), (Vec3{0, 0, 0}), 0.001);
    CHECK_VEC(scene.world.velocity(b), (Vec3{1, 0, 0}), 0.001);
    CHECK(length(scene.world.velocity(light) - Vec3{-0.5, 0, 0}) > 0.5);
    CHECK_VEC(momentum(), before, 1e-9);
}

void testFreeMotion() {
    testTumblingBoxes();
    testMomentumOfHits();
}

void testLongThinThings() {
    test("thin: things a metre long that are thrown gain no energy, do not sink in and come to rest");
    for (double size : sizes({0.01, 0.02, 0.05})) {
        Random random(17);
        const int kThrows = 32;
        double gained = 0, deepest = 0;
        int awake = 0;
        for (int i = 0; i < kThrows; ++i) {
            Scene scene;
            scene.add(box({0.3, 0.3, 0.03}), {{0, 0, 0.285}, {}}, tableTopMaterial(), Motion::Still);
            const bool isRound = i % 2 == 0;
            const Vec3 sides{i % 4 < 2 ? size : 2 * size, size, 1};
            const Pose start{{random.between(-0.3, 0.3), random.between(-0.3, 0.3), 0.85}, randomTurn(random)};
            const Vec3 velocity = random.direction() * random.between(0, 2);
            const Vec3 spin = random.direction() * random.between(0, 15);
            const int body =
                scene.add(isRound ? cylinder(sides) : box(sides), start, {}, Motion::Free, velocity, spin);
            const double crossFactor = isRound ? 1.0 / 16 : 1.0 / 12, ofLength = 1.0 / 12;
            const Vec3 inertiaPerKg{crossFactor * sides.y * sides.y + ofLength,
                                    crossFactor * sides.x * sides.x + ofLength,
                                    crossFactor * (sides.x * sides.x + sides.y * sides.y)};
            EnergyWatch energy{energyPerKg(scene.world, body, inertiaPerKg)};
            for (int k = 0; k < 40 / kStep && !scene.world.isAsleep(body); ++k) {
                scene.world.step();
                energy.take(energyPerKg(scene.world, body, inertiaPerKg));
                const Pose pose = scene.world.pose(body);
                const Vec3 toEnd = mat3Of(pose.turn) * Vec3{0, 0, 0.5};
                deepest = std::max({deepest, FINITE(-(pose.position + toEnd).z), FINITE(-(pose.position - toEnd).z)});
            }
            gained = std::max(gained, energy.mostGained);
            awake += !scene.world.isAsleep(body);
        }
        CHECK_MSG(gained < 0.05, sizeName(size) + "gained " + number(gained) + " J for each kg");
        CHECK_MSG(deepest < 0.5 * size, sizeName(size) + "an end was " + number(deepest) + " m under the floor");
        CHECK_MSG(awake == 0, sizeName(size) + number(awake) + " of " + number(kThrows) + " never came to rest");
    }
}

EnergyWatch energyOfFallingPlanks(Random& random, bool isOnBars) {
    const Material rubber{1100, 0.9, 0.75, 0.02};
    Scene scene;
    const int count = 3 + static_cast<int>(random.between(0, 3));
    const Vec3 size{random.between(0.2, 0.6), random.between(0.07, 0.12), random.between(0.008, 0.04)};
    const double apart = size.y + random.between(0.0002, 0.01), speed = random.between(4, 10);
    const double barHeight = isOnBars ? 0.05 : 0;
    if (isOnBars) {
        for (int side : {-1, 1}) {
            scene.add(box({0.05, 2, 0.05}), {{side * 0.35 * size.x, 0, barHeight / 2}, {}}, {}, Motion::Still);
        }
    }
    const Quat lean = turnAlong({random.between(-0.1, 0.1), random.between(-0.1, 0.1), 0});
    const Pose middle{{0, 0, barHeight + 0.1 + 0.06 * (count * apart + size.x)}, lean};
    std::vector<int> planks;
    for (int k = 0; k < count; ++k) {
        const Pose start = middle * Pose{{0, (k - (count - 1) / 2.0) * apart, 0}, {}};
        planks.push_back(scene.add(box(size), start, rubber, Motion::Free, {0, 0, -speed}));
    }
    const Vec3 inertiaPerKg = boxInertia(1, size);
    const auto energyOfAll = [&] {
        double sum = 0;
        for (int plank : planks) sum += energyPerKg(scene.world, plank, inertiaPerKg);
        return sum;
    };
    EnergyWatch energy{energyOfAll()};
    for (long k = stepsIn(2); k > 0; --k) {
        scene.world.step();
        energy.take(energyOfAll());
    }
    return energy;
}

void testPlanksInARow() {
    const int kTries = 200;
    for (bool isOnBars : {true, false}) {
        test(std::string("planks: long ones in a row that hit ") + (isOnBars ? "two bars" : "the floor") +
             " hard gain no energy");
        Random random(isOnBars ? 71 : 72);
        int gaining = 0;
        double most = 0;
        for (int i = 0; i < kTries; ++i) {
            const EnergyWatch energy = energyOfFallingPlanks(random, isOnBars);
            gaining += energy.mostGained > 0.001 * energy.atFirst;
            most = std::max(most, energy.mostGained / energy.atFirst);
        }
        CHECK_MSG(gaining == 0, number(gaining) + " of " + number(kTries) + " gained, at most " + number(most) +
                                    " of what they had");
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
        const Vec3 velocity{0, 0, -random.between(1, 25)}, spin{random.between(300, 400), 0, 0};
        const int plank = scene.add(shape, {{0, 0, height}, turn}, {}, Motion::Free, velocity, spin);
        double deepest = 0;
        for (long k = stepsIn(0.25); k > 0; --k) {
            scene.world.step();
            const Pose pose = scene.world.pose(plank);
            const Placed placed{shape.get(), pose.position, mat3Of(pose.turn)};
            FINITE(length(pose.position));
            for (const Pose& at : bars) {
                const Placed placedBar{bar.get(), at.position, mat3Of(at.turn)};
                deepest = std::max(deepest, FINITE(-nearest(placed, placedBar, {}).gap));
            }
        }
        sunk += deepest > size.z / 2;
    }
    CHECK_MSG(sunk < 30, number(sunk) + " of " + number(kTries) + " were over half their thickness deep in one");
}

void testPlanks() {
    testPlanksInARow();
    testPlanksOnBars();
}

void testRoundTableCorners() {
    test("shapes: the round corners of a table hold nothing up");
    for (bool isOverCorner : {true, false}) {
        Scene scene;
        scene.add(table({0.5, 0.4, 0.03}, 0.03), {{0, 0, 0.3}, {}}, tableTopMaterial(), Motion::Still);
        const double insetFromCorner = isOverCorner ? 0.002 : 0.02;
        const Vec3 start{0.25 - insetFromCorner, 0.2 - insetFromCorner, 0.33};
        const int body = scene.add(ball(cube(0.01)), {start, {}}, withRestitution(0));
        scene.run(0.5);
        CHECK_MSG((scene.world.pose(body).position.z < 0.2) == isOverCorner, number(scene.world.pose(body).position.z));
    }
}

void testNearestPoints() {
    test("shapes: the nearest points of shapes that are apart, against many points on both");
    Random random(13);
    double farthestOff = 0;
    for (int i = 0; i < 400; ++i) {
        const ShapePtr a = randomShape(random, 0.05);
        const ShapePtr b = i % 5 ? randomShape(random, 0.05) : table({0.2, 0.1, 0.02}, 0.03);
        const Placed placedA{a.get(), {}, mat3Of(randomTurn(random))};
        const Placed placedB{b.get(), random.direction() * random.between(0.08, 0.2), mat3Of(randomTurn(random))};
        const Nearest found = nearest(placedA, placedB, {});
        if (found.isDeep || found.gap < 0.001) continue;
        CHECK_NEAR(length(found.normal), 1, 1e-9);
        const double gap = gapAlong(placedA, placedB, found.normal);
        double widestGap = -1;
        for (int k = 0; k < 2000; ++k) {
            const Vec3 tried = normalize(found.normal + random.direction() * random.between(0, 0.3));
            widestGap = std::max(widestGap, gapAlong(placedA, placedB, tried));
        }
        farthestOff = std::max({farthestOff, widestGap - gap, gap - found.gap});
    }
    CHECK_MSG(farthestOff < 0.0004, "off by " + number(farthestOff * 1000) + " mm");
}

void testPileOfLogs() {
    test("shapes: logs that lie side by side stay a pile");
    for (double size : sizes({0.01, 0.05, 0.3})) {
        Scene scene;
        const Quat lying = turnedBy({1, 0, 0}, 90);
        const ShapePtr log = cylinder({size, size, 4 * size});
        for (int sign : {-1, 1}) {
            const Vec3 besideLogs{sign * 1.5 * size, 0, size / 2};
            scene.add(box({size, 4 * size, size}), {besideLogs, {}}, tableTopMaterial(), Motion::Still);
            scene.add(log, {{sign * size / 2, 0, size / 2}, lying});
        }
        const int top = scene.add(log, {{0, 0, size * (0.5 + std::sqrt(3) / 2)}, lying});
        scene.run(3);
        CHECK_NEAR(scene.world.pose(top).position.z / size, 0.5 + std::sqrt(3) / 2, 0.01);
        CHECK(scene.world.isAsleep(top));
    }
}

void testRockingBall() {
    test("shapes: a stretched ball that is stood on its tip falls onto its flat side, and rocks less and less");
    for (double size : sizes({0.01, 0.1, 1.0})) {
        Scene scene;
        const Vec3 sides{2 * size, 1.5 * size, size};
        const int body = scene.add(ball(sides), {{0, 0, size}, turnedBy({0, 1, 0}, 88)});
        const double twentiethOfMass = scene.world.massKg(body) / 20;
        const auto energy = [&] {
            const Pose pose = scene.world.pose(body);
            const Vec3 velocity = scene.world.velocity(body);
            const Vec3 spin = intoAxesOf(mat3Of(pose.turn), scene.world.spin(body));
            return scene.world.massKg(body) * (kGravity * pose.position.z + dot(velocity, velocity) / 2) +
                   twentiethOfMass / 2 * (spin.x * spin.x * (sides.y * sides.y + sides.z * sides.z) +
                                          spin.y * spin.y * (sides.x * sides.x + sides.z * sides.z) +
                                          spin.z * spin.z * (sides.x * sides.x + sides.y * sides.y));
        };
        EnergyWatch watch{energy()};
        for (int i = 0; i < 50 * std::sqrt(size) / kStep; ++i) {
            scene.world.step();
            watch.take(energy());
        }
        CHECK_MSG(watch.mostGained < 0.001 * watch.atFirst,
                  sizeName(size) + "it gained " + number(watch.mostGained / watch.atFirst) + " of its energy");
        CHECK_NEAR(scene.world.pose(body).position.z / size, 0.5, 0.02);
        CHECK_MSG(scene.world.isAsleep(body), sizeName(size) + "awake");
    }
}

void testShapes() {
    testRoundTableCorners();
    testNearestPoints();
    testPileOfLogs();
    testRockingBall();
}

int timeHeap() {
    const int kShapes = 50, kTimes = 5;
    std::printf("A heap of %d shapes, all awake. Milliseconds for each 1/60 second of physics. It moves the same way "
                "each\ntime, so of %d times the least counts for each moment: the rest is what else the Mac did.\n",
                kShapes, kTimes);
    std::printf("%10s %10s %10s %10s %10s %14s\n", "size", "middle", "99 of 100", "slowest", "at second",
                "of one time");
    bool isFast = true;
    for (double size : sizes({0.01, 0.04, 0.2, 1.0})) {
        std::vector<double> times(60 * 8, 1e300);
        double slowestOfOne = 0;
        for (int time = 0; time < kTimes; ++time) {
            Scene scene(Sleeping::Off);
            addHeapInOpenBox(scene, kShapes, size, 31);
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

int printMark(const std::vector<std::string>& options) {
    const auto isGiven = [&](const char* option) { return std::count(options.begin(), options.end(), option) > 0; };
    const bool readsTouches = isGiven("looked-at");
    const uint64_t mark = isGiven("hinges") ? markOfHinges(readsTouches) : markOfLivelyScene(readsTouches);
    std::printf("%llu\n", static_cast<unsigned long long>(mark));
    return 0;
}

int timeEverything() {
    return std::max({timeHeap(), timeArm(), timeLooseArms(), timeThingsThatOpen(), timeArmsThatBeginInside()});
}

int runForEachSize(const std::vector<std::string>& millimetres) {
    std::vector<double> sizesToTry;
    for (const std::string& text : millimetres) sizesToTry.push_back(std::atof(text.c_str()) / 1000);
    if (sizesToTry.empty()) sizesToTry = {0.01, 0.007, 0.005, 0.004, 0.003, 0.002, 0.0015, 0.001};
    for (double size : sizesToTry) {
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

int runPartsNamed(const std::string& asked, const std::string& program) {
    const std::pair<const char*, std::function<void()>> parts[] = {
        {"drop bounce", testFalling},
        {"slope tipping", testSlopes},
        {"rolling", testRolling},
        {"stack", testStacks},
        {"sleep", testSleep},
        {"depth heap", testDepth},
        {"sleep slow", testSlowThings},
        {"sleep edges", testRestOnEdges},
        {"fast", testFast},
        {"overlap", testOverlap},
        {"same", [&] { testSameness(program); }},
        {"path", testPaths},
        {"weight", testWeight},
        {"free", testFreeMotion},
        {"thin", testLongThinThings},
        {"planks", testPlanks},
        {"shapes", testShapes},
        {"hull", testHulls},
        {"nearest", testNearest},
        {"even hit", testEvenHits},
        {"hinge", testHinges},
        {"hinge friction", testHingeFriction},
        {"motor", testMotors},
        {"supply", testPowerSupply},
        {"pieces", testPieces},
        {"hollow", testHollowThings},
        {"arm", testArm},
        {"loose hinge", testLooseHinges},
        {"loose arm", testLooseArm},
        {"began inside", testBeganInside},
        {"held from inside", testGripOnWhatBeganInside},
        {"lid on things", testLidOnThings},
        {"slide", testSlides},
        {"open", testThingsThatOpen},
        {"control formulas", testControlFormulas},
        {"control rest", testControlsAtRest},
        {"control jolts", testControlsJolted},
        {"control button", testArmPressesButtons},
        {"control switch", testArmFlipsSwitches},
        {"control knob", testArmTurnsKnobs},
        {"real arm", testRealRuns},
        {"led arm", testLedStraight},
        {"real grip", testRealGrip},
        {"pretend hand", testPretendHand},
        {"far off", testHandOff},
    };
    const auto start = std::chrono::steady_clock::now();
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

}

int main(int argc, char** argv) {
    const std::vector<std::string> arguments(argv + 1, argv + argc);
    const std::string asked = arguments.empty() ? "" : arguments[0];
    const std::vector<std::string> options(arguments.begin() + (arguments.empty() ? 0 : 1), arguments.end());
    if (asked == "--mark") return printMark(options);
    if (asked == "--timing") return timeEverything();
    if (asked == "--sizes") return runForEachSize(options);
    return runPartsNamed(asked, argv[0]);
}
