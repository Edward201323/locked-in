#include "scene_physics_tests.h"

#include <cstring>
#include <future>

#include <pthread/qos.h>

#include "app/scene_physics.h"
#include "part_file.h"
#include "ready_mesh.h"
#include "scene_layout.h"
#include "scene_with_arm.h"
#include "unit_testing.h"

namespace {
const double kPictureSeconds = 1.0 / 60;

Vec3 cube(double side) { return {side, side, side}; }

Part partOf(int id, PartShape shape, Vec3 sizeMetres, double x, double y, double up,
            const PartMaterial& material = kPlastic) {
    Part part;
    part.id = id;
    part.name = "part " + std::to_string(id);
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    part.xMetres = x;
    part.yMetres = y;
    part.upMetres = up;
    makeOf(part, material);
    return part;
}

Part anchored(Part part) {
    part.isAnchored = true;
    return part;
}

Part slopeOf(int id, double degrees, const PartMaterial& material = kPlastic) {
    const double kMiddleUpMetres = 0.3;
    const Vec3 downTowardsX{0, degrees, 0};
    Part plate = anchored(partOf(id, PartShape::Box, {0.8, 0.4, 0.04}, 0, 0, 0, material));
    plate.turnDegrees = downTowardsX;
    plate.upMetres = kMiddleUpMetres - reachMetres(plate, {0, 0, -1});
    return plate;
}

Part onSlope(Part part, const Part& slope, double along, double across) {
    part.turnDegrees = slope.turnDegrees;
    const Vec3 at =
        transformPoint(worldFromPart(slope, 0), {along, across, slope.sizeMetres.z / 2 + part.sizeMetres.z / 2});
    part.xMetres = at.x;
    part.yMetres = at.y;
    part.upMetres = at.z - reachMetres(part, {0, 0, -1});
    return part;
}

Vec3 middleOf(const Mat4& place) { return transformPoint(place, {}); }

double degreesBetween(const Mat4& a, const Mat4& b) {
    double trace = 0;
    for (int row = 0; row < 3; ++row) {
        for (int k = 0; k < 3; ++k) trace += a.at(row, k) * b.at(row, k);
    }
    return std::acos(std::min(std::max((trace - 1) / 2, -1.0), 1.0)) / kRadiansPerDegree;
}

bool isSamePlace(const Mat4& a, const Mat4& b) { return std::equal(std::begin(a.m), std::end(a.m), std::begin(b.m)); }

struct Fallen {
    ScenePhysics physics;
    PartPlaces placed;

    double movedMetres(int id) const { return length(middleOf(physics.moved().at(id)) - middleOf(placed.at(id))); }
    double turnedDegrees(int id) const { return degreesBetween(physics.moved().at(id), placed.at(id)); }
};

Fallen letFall(const SceneLayout& layout, double seconds) {
    Fallen fallen;
    for (const Part& part : layout.parts) {
        if (part.stl) part.stl->pieces.wait();
    }
    fallen.physics.play(layout);
    for (const Part& part : layout.parts) fallen.placed[part.id] = worldFromPart(part, layout.floorZ);
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) {
        fallen.physics.letTimePass(kPictureSeconds);
    }
    return fallen;
}

void testFalling() {
    test("scene physics: a ball that falls 30 cm lands within a picture of the time that the formula gives");
    for (const GravityOfPlace& place : kGravityOfPlaces) {
        if (place.metresPerSecond2 == 0) continue;
        const double kFloorZ = -0.02, kFallMetres = 0.3, kBallRadius = 0.02;
        SceneLayout layout{
            kFloorZ, {partOf(1, PartShape::Ball, cube(0.04), 0.1, 0.2, kFallMetres)}, place.metresPerSecond2};
        layout.parts[0].bounce = 0;
        ScenePhysics physics;
        physics.play(layout);
        const auto isFalling = [&] { return middleOf(physics.moved().at(1)).z > kFloorZ + kBallRadius + 0.0005; };
        while (isFalling() && physics.seconds() < 5) physics.letTimePass(kPictureSeconds);
        const double secondsByFormula = std::sqrt(2 * kFallMetres / place.metresPerSecond2);
        CHECK_NEAR(physics.seconds(), secondsByFormula, kPictureSeconds);
        CHECK_VEC(middleOf(physics.moved().at(1)), Vec3({0.1, 0.2, 0}), 0.0006);
    }

    test("scene physics: with no gravity nothing moves");
    SceneLayout inSpace{
        0, {partOf(1, PartShape::Box, cube(0.04), 0, 0, 0.3), partOf(2, PartShape::Ball, cube(0.04), 0, 0, 0)}, 0};
    const Fallen floating = letFall(inSpace, 3);
    CHECK(floating.movedMetres(1) == 0 && floating.movedMetres(2) < 1e-6);

    test("scene physics: what is anchored hangs in the air and holds what falls on it, and a table that is not falls");
    Part shelf = anchored(partOf(1, PartShape::Cylinder, {0.2, 0.2, 0.02}, 0, 0, 0.4));
    Part table = partOf(3, PartShape::Table, {0.4, 0.4, 0.03}, 1, 0, 0.2, kTableTop);
    const Fallen fallen = letFall({0, {shelf, partOf(2, PartShape::Box, cube(0.04), 0.01, 0.02, 0.6), table}, 9.8}, 3);
    CHECK(fallen.physics.moved().count(1) == 0);
    CHECK_VEC(middleOf(fallen.physics.moved().at(2)), Vec3({0.01, 0.02, 0.44}), 0.003);
    CHECK_NEAR(middleOf(fallen.physics.moved().at(3)).z, 0.015, 0.0005);
}

void testMaterials() {
    test("scene physics: ice slides down a plate on which rubber stays");
    const Part slope = slopeOf(1, 25);
    const Part ice = onSlope(partOf(2, PartShape::Box, cube(0.04), 0, 0, 0, kIce), slope, -0.3, -0.1);
    const Part rubber = onSlope(partOf(3, PartShape::Box, cube(0.04), 0, 0, 0, kRubber), slope, -0.3, 0.1);
    const Fallen onPlate = letFall({0, {slope, ice, rubber}, 9.8}, 0.5);
    CHECK_MSG(onPlate.movedMetres(3) < 0.001, number(onPlate.movedMetres(3)));
    const double steep = 25 * kRadiansPerDegree, friction = std::sqrt(kIce.friction * kPlastic.friction);
    const double acceleration = 9.8 * (std::sin(steep) - friction * std::cos(steep)), seconds = 0.5;
    const double metresByFormula = acceleration * seconds * seconds / 2;
    CHECK_NEAR(onPlate.movedMetres(2) / metresByFormula, 1, 0.05);

    test("scene physics: numbers of one's own count, not those of the material that a part looks like");
    Part slippery = rubber;
    slippery.friction = 0;
    CHECK(letFall({0, {slope, ice, slippery}, 9.8}, 0.5).movedMetres(3) > onPlate.movedMetres(2));
    Part lively = partOf(1, PartShape::Ball, cube(0.04), 0, 0, 0.3);
    lively.bounce = 1;
    ScenePhysics physics;
    physics.play({0, {lively}, 9.8});
    double highest = 0;
    while (physics.seconds() < 0.75) {
        physics.letTimePass(kPictureSeconds);
        if (physics.seconds() > 0.3) highest = std::max(highest, middleOf(physics.moved().at(1)).z);
    }
    CHECK_NEAR(highest, 0.32, 0.01);

    test("scene physics: a metal ball rolls off by itself where one of rubber stays");
    const Part gentle = slopeOf(1, 0.6, kMetal);
    const auto ballOf = [&](int id, const PartMaterial& material, double across) {
        return onSlope(partOf(id, PartShape::Ball, cube(0.04), 0, 0, 0, material), gentle, -0.3, across);
    };
    const Fallen balls = letFall({0, {gentle, ballOf(2, kMetal, -0.1), ballOf(3, kRubber, 0.1)}, 9.8}, 3);
    CHECK_MSG(balls.movedMetres(2) > 0.1, number(balls.movedMetres(2)));
    CHECK_MSG(balls.movedMetres(3) < 0.001, number(balls.movedMetres(3)));

    test("scene physics: how hard a part is to roll goes with its look when its other numbers are its own");
    for (const PartMaterial& material : kPartMaterials) {
        for (PartShape shape : {PartShape::Ball, PartShape::Table}) {
            Part part = partOf(1, shape, cube(0.1), 0, 0, 0, material);
            if (!isOfferedFor(material, part)) continue;
            CHECK_MSG(physicsOf(part).rollingResistance == material.rollingResistance, material.name);
            part.friction = 0.123;
            const bool looksLikeTableTop = shape == PartShape::Table && material.look == kTableTop.look;
            CHECK_MSG(physicsOf(part).rollingResistance ==
                          (looksLikeTableTop ? kTableTop : material).rollingResistance, material.name);
            CHECK(physicsOf(part).friction == 0.123 && physicsOf(part).density == material.densityKgPerM3);
        }
    }
}

void testTipping() {
    test("scene physics: a tall box on a tilted plate tips at the angle that the formula gives");
    const double width = 0.04, height = 0.12;
    const double tipsAtDegrees = std::atan(width / height) / kRadiansPerDegree;
    for (double degreesPastTipping : {-1.0, 1.0}) {
        const double degrees = tipsAtDegrees + degreesPastTipping;
        const Part slope = slopeOf(1, degrees, kRubber);
        const Part tall = onSlope(partOf(2, PartShape::Box, {width, width, height}, 0, 0, 0, kRubber), slope, 0, 0);
        const double turned = letFall({0, {slope, tall}, 9.8}, 3).turnedDegrees(2);
        CHECK_MSG(degreesPastTipping < 0 ? turned < 0.5 : turned > 45,
                  number(degrees) + " degrees: turned by " + number(turned));
    }
}

SceneLayout heap() {
    SceneLayout layout{-0.03, {partOf(1, PartShape::Table, {0.5, 0.4, 0.03}, 0, 0, 0, kTableTop), slopeOf(2, 20)}, 9.8};
    layout.parts[0].isAnchored = true;
    const PartShape shapes[] = {PartShape::Box, PartShape::Ball, PartShape::Cylinder};
    const PartMaterial materials[] = {kPlastic, kWood, kMetal, kRubber};
    for (int i = 0; i < 9; ++i) {
        Part part = partOf(3 + i, shapes[i % 3], {0.04, 0.05, 0.06}, 0.03 * (i % 4) - 0.2, 0.02 * (i % 3) - 0.02,
                           0.5 + 0.07 * i, materials[i % 4]);
        if (part.shape == PartShape::Ball) part.sizeMetres = cube(0.05);
        part.turnDegrees = {20.0 * i, 35.0 * i, 10.0 * i};
        layout.parts.push_back(part);
    }
    return layout;
}

void testComingToRest(const SceneLayout& layout) {
    test("scene physics: a heap comes to rest, and then stands still to the last bit");
    const double kUntilBallsRestSeconds = 40;
    Fallen fallen = letFall(layout, kUntilBallsRestSeconds);
    const PartPlaces atRest = fallen.physics.moved();
    CHECK(atRest.size() == 9);
    for (int i = 0; i < 50; ++i) {
        fallen.physics.letTimePass(0.0123);
        for (const auto& [id, place] : fallen.physics.moved()) CHECK(isSamePlace(place, atRest.at(id)));
    }

    test("scene physics: the same scene ends the same, however fast the time and the pictures go");
    for (double timeSpeed : {0.25, 0.5, 2.0}) {
        ScenePhysics again;
        again.timeSpeed = timeSpeed;
        again.play(layout);
        while (again.seconds() < kUntilBallsRestSeconds) again.letTimePass(0.0071);
        for (const auto& [id, place] : again.moved()) CHECK_MSG(isSamePlace(place, atRest.at(id)), number(timeSpeed));
    }
}

void testTimeSpeedPauseStepAndReset(const SceneLayout& layout) {
    test("scene physics: half the time speed is half as far, and pausing holds everything and the clock, while the one for what a hand moves goes on");
    ScenePhysics slow;
    slow.timeSpeed = 0.5;
    slow.play(layout);
    for (int i = 0; i < 30; ++i) slow.letTimePass(kPictureSeconds);
    CHECK_NEAR(slow.seconds(), 0.25, 1e-9);
    CHECK_NEAR(slow.worldSeconds(), 0.25, 1e-9);
    const Fallen quarter = letFall(layout, 0.25);
    for (const auto& [id, place] : slow.moved()) {
        CHECK_VEC(middleOf(place), middleOf(quarter.physics.moved().at(id)), 1e-9);
    }
    slow.pause();
    const PartPlaces paused = slow.moved();
    const double clock = slow.seconds();
    slow.letTimePass(1);
    CHECK(slow.isOn() && !slow.isPlaying() && slow.seconds() == clock);
    const double worldClock = slow.worldSeconds();
    slow.letTimePass(0.05);
    CHECK_NEAR(slow.worldSeconds() - worldClock, 0.05, 1e-9);
    for (const auto& [id, place] : slow.moved()) CHECK(isSamePlace(place, paused.at(id)));

    test("scene physics: a step goes on by 1/60 s and stays there, also from standstill");
    ScenePhysics stepped;
    stepped.timeSpeed = 0.25;
    for (int i = 1; i <= 15; ++i) {
        stepped.step(layout);
        CHECK(stepped.isOn() && !stepped.isPlaying());
        CHECK_NEAR(stepped.seconds(), i * kPictureSeconds, 1e-12);
    }
    for (const auto& [id, place] : stepped.moved()) {
        CHECK_VEC(middleOf(place), middleOf(quarter.physics.moved().at(id)), 1e-9);
    }

    test("scene physics: after Reset nothing of the run is left, and the layout is as it was placed");
    stepped.reset();
    CHECK(!stepped.isOn() && !stepped.isPlaying() && stepped.seconds() == 0 && stepped.moved().empty());
    CHECK(layout == heap());
}

void testClockOfCamera(const SceneLayout& layout) {
    test("scene physics: in every order of play, pause, step and reset, the clock of the wrist camera's exposure stands still in a pause and only there");
    const double kPassed = 0.05;
    const std::vector<std::function<void(ScenePhysics&)>> actions = {
        [&](ScenePhysics& physics) { physics.play(layout); }, [](ScenePhysics& physics) { physics.pause(); },
        [&](ScenePhysics& physics) { physics.step(layout); }, [](ScenePhysics& physics) { physics.reset(); },
    };
    const size_t count = actions.size(), kStep = 2;
    for (size_t order = 0; order < count * count * count; ++order) {
        ScenePhysics physics;
        physics.timeSpeed = order % 2 ? 0.5 : 2;
        for (const size_t action : {order / count / count, order / count % count, order % count}) {
            const double beforeAction = physics.secondsNotPaused();
            actions[action](physics);
            const double before = physics.secondsNotPaused(), worldBefore = physics.worldSeconds();
            CHECK_MSG(std::fabs(before - beforeAction - (action == kStep ? kPictureSeconds : 0)) < 1e-9, "order " + number(order));
            const bool isPaused = physics.isOn() && !physics.isPlaying();
            const double passes = kPassed * (physics.isPlaying() ? physics.timeSpeed : 1);
            physics.letTimePass(kPassed);
            CHECK_MSG(std::fabs(physics.secondsNotPaused() - before - (isPaused ? 0 : passes)) < 1e-9, "order " + number(order));
            CHECK_MSG(std::fabs(physics.worldSeconds() - worldBefore - passes) < 1e-9, "order " + number(order));
        }
    }
}

void testHitch(const SceneLayout& layout) {
    test("scene physics: after a hitch things go on from where they are");
    ScenePhysics hitched;
    hitched.play(layout);
    hitched.letTimePass(30);
    CHECK_MSG(hitched.seconds() <= 0.1, number(hitched.seconds()));
}

void testPartsInsideEachOther() {
    test("scene physics: parts that are inside each other are not thrown about");
    SceneLayout inside{0, {}, 9.8};
    for (int i = 0; i < 6; ++i) {
        inside.parts.push_back(
            partOf(i + 1, i % 2 ? PartShape::Cylinder : PartShape::Box, cube(0.05), 0.005 * i, 0.003 * i, 0.002 * i));
    }
    inside.parts.push_back(partOf(7, PartShape::Table, {0.3, 0.3, 0.03}, 0, 0, 0.01, kTableTop));
    inside.parts.back().isAnchored = true;
    ScenePhysics physics;
    physics.play(inside);
    double highest = 0;
    while (physics.seconds() < 3) {
        physics.letTimePass(kPictureSeconds);
        for (const auto& [id, place] : physics.moved()) highest = std::max(highest, middleOf(place).z);
    }
    CHECK_MSG(highest < 0.3, number(highest));
    for (const auto& [id, place] : physics.moved()) {
        const Vec3 middle = middleOf(place);
        CHECK_MSG(std::hypot(middle.x, middle.y) < 0.35, words(middle));
    }
}

Part partOfFile(int id, const std::vector<Triangle>& trianglesInMillimetres, const std::string& folder) {
    const std::string path = folder + "/physics.stl";
    writeFile(path, binaryStl(trianglesInMillimetres));
    PartFile file;
    std::string error;
    const std::atomic<bool> isCancelled{false};
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, isCancelled, file, error), error);
    Part part = partOf(id, PartShape::Stl, file.mesh->mesh.high - file.mesh->mesh.low, 0, 0, 0);
    part.stl = file.mesh;
    return part;
}

std::vector<Triangle> joined(std::vector<Triangle> a, const std::vector<Triangle>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

std::vector<Triangle> turnedInsideOut(std::vector<Triangle> triangles) {
    for (Triangle& triangle : triangles) std::swap(triangle[0], triangle[1]);
    return triangles;
}

std::vector<Triangle> lTrianglesInMillimetres() {
    return joined(boxTriangles({0, 0, 0}, {80, 30, 20}), boxTriangles({0, 0, 20}, {20, 30, 80}));
}

double differenceBetween(const physics::Mat3& a, const physics::Mat3& b) {
    return length(a.x - b.x) + length(a.y - b.y) + length(a.z - b.z);
}

double massShareOfHull(const Part& part) {
    const StlBody& body = part.stl->body.get();
    return body.massPerDensity.kg / body.hull.massPerDensity.kg;
}

void testBoxFromFile(const std::string& folder) {
    test("scene physics: a box from a file has the weight, the middle and the inertia of a plain box, also stretched");
    Part fromFile = partOfFile(1, boxTriangles({10, 20, 30}, {50, 50, 80}), folder);
    for (const Vec3 stretch : {Vec3{1, 1, 1}, Vec3{2, 0.5, 1.3}}) {
        Part stretched = fromFile;
        stretched.sizeMetres = {0.04 * stretch.x, 0.03 * stretch.y, 0.05 * stretch.z};
        const physics::Mass mass = physics::stretched(stretched.stl->body.get().massPerDensity, stretchOf(stretched));
        const physics::ShapePtr plain = physics::box(stretched.sizeMetres);
        CHECK_NEAR(mass.kg / plain->volume, 1, 1e-6);
        CHECK_MSG(length(mass.centre) < 1e-8, words(mass.centre));
        const double off =
            differenceBetween(mass.inertia, plain->inertiaPerDensity) / length(plain->inertiaPerDensity.x);
        CHECK_MSG(off < 1e-5, number(off));
        CHECK_NEAR(massKg(stretched) / (plain->volume * kPlastic.densityKgPerM3), 1, 1e-6);
    }

    test("scene physics: a box from a file falls, turned and stretched, as a plain box does");
    Part plain = partOf(2, PartShape::Box, {0.08, 0.015, 0.065}, 0, 0.3, 0.2);
    Part same = fromFile;
    same.sizeMetres = plain.sizeMetres;
    same.upMetres = plain.upMetres;
    plain.turnDegrees = same.turnDegrees = {20, 35, 50};
    const Fallen both = letFall({0, {same, plain}, 9.8}, 0.25);
    const Vec3 apart = middleOf(both.physics.moved().at(2)) - middleOf(both.physics.moved().at(1));
    CHECK_MSG(length(apart - Vec3{0, 0.3, 0}) < 1e-4, words(apart));
    CHECK(degreesBetween(both.physics.moved().at(1), both.physics.moved().at(2)) < 0.1);
    CHECK(both.turnedDegrees(2) > 5);
}

void testWeightOfFiles(const std::string& folder) {
    test("scene physics: an L weighs and balances as its two arms do, not as its hull");
    const Part l = partOfFile(1, lTrianglesInMillimetres(), folder);
    const auto armOf = [](Vec3 low, Vec3 high) {
        const physics::ShapePtr arm = physics::box(high - low);
        const Vec3 middleOfL{0.04, 0.015, 0.04};
        return physics::movedBy({arm->volume, {}, arm->inertiaPerDensity}, {(low + high) * 0.5 - middleOfL, {}});
    };
    const physics::Mass wanted =
        physics::combined(armOf({0, 0, 0}, {0.08, 0.03, 0.02}), armOf({0, 0, 0.02}, {0.02, 0.03, 0.08}));
    const StlBody& body = l.stl->body.get();
    CHECK_NEAR(body.massPerDensity.kg / wanted.kg, 1, 1e-6);
    CHECK_MSG(length(body.massPerDensity.centre - wanted.centre) < 1e-8, words(body.massPerDensity.centre));
    CHECK(differenceBetween(body.massPerDensity.inertia, wanted.inertia) < 1e-5 * length(wanted.inertia.x));
    CHECK(length(body.hull.massPerDensity.centre - wanted.centre) > 0.005);

    test("scene physics: a file with its faces inside out weighs the same, and one with a hollow inside weighs less");
    const std::vector<Triangle> outer = boxTriangles({0, 0, 0}, {40, 40, 40});
    const std::vector<Triangle> hollow = turnedInsideOut(boxTriangles({10, 10, 10}, {30, 30, 30}));
    CHECK_NEAR(massShareOfHull(partOfFile(1, turnedInsideOut(outer), folder)), 1, 1e-6);
    CHECK_NEAR(massShareOfHull(partOfFile(1, joined(outer, hollow), folder)), 1 - 0.125, 1e-6);

    test("scene physics: a file with a hairline crack keeps its own weight, and one that is open or flat has that of its hull");
    std::vector<Triangle> cracked = lTrianglesInMillimetres();
    const Triangle whole = cracked[0];
    const Vec3 onSide = (whole[0] + whole[1]) * 0.5;
    cracked[0] = {whole[0], onSide, whole[2]};
    cracked.push_back({onSide, whole[1], whole[2]});
    const double kProfileOfL = 0.0028, kProfileOfHull = 0.0046;
    CHECK_NEAR(massShareOfHull(partOfFile(1, cracked, folder)), kProfileOfL / kProfileOfHull, 1e-6);
    std::vector<Triangle> tube = boxTriangles({0, 0, 0}, {40, 40, 40});
    const int kTrianglesOfTwoOppositeSides = 4;
    tube.erase(tube.begin(), tube.begin() + kTrianglesOfTwoOppositeSides);
    CHECK_NEAR(massShareOfHull(partOfFile(1, tube, folder)), 1, 1e-12);
    const std::vector<Triangle> sheet = {{Vec3{0, 0, 0}, Vec3{50, 0, 0}, Vec3{50, 50, 0}},
                                         {Vec3{0, 0, 0}, Vec3{50, 50, 0}, Vec3{0, 50, 0}}};
    const Part flat = partOfFile(1, sheet, folder);
    CHECK_NEAR(massKg(flat), 0.05 * 0.05 * 0.001 * kPlastic.densityKgPerM3, 1e-9);
    const Fallen landed = letFall({0, {flat}, 9.8}, 2);
    CHECK_MSG(landed.movedMetres(1) < 0.001 && landed.turnedDegrees(1) < 0.5,
              words(middleOf(landed.physics.moved().at(1))));
}

const int kSidesOfCup = 64;

std::vector<Triangle> cupTrianglesInMillimetres() {
    const double kRadius = 35, kInnerRadius = 32.5, kHeight = 80, kFloor = 3;
    return turnedRound(
        {{0, 0}, {kRadius, 0}, {kRadius, kHeight}, {kInnerRadius, kHeight}, {kInnerRadius, kFloor}, {0, kFloor}},
        kSidesOfCup);
}

const Part& cupFromFile(const std::string& folder) {
    static const Part cup = partOfFile(1, cupTrianglesInMillimetres(), folder);
    return cup;
}

Part ballOverCup() { return partOf(2, PartShape::Ball, cube(0.03), 0.004, 0.003, 0.12); }

void testBallInCup(const std::string& folder) {
    test("scene physics: a ball that is dropped into a cup from a file comes to rest on the cup's inner floor and stays there");
    const Part &cup = cupFromFile(folder), ball = ballOverCup();
    for (const double stretch : {1.0, 1.5}) {
        Part sized = cup;
        sized.sizeMetres = cup.sizeMetres * stretch;
        Fallen dropped = letFall({0, {sized, ball}, 9.8}, 3);
        const auto middleOfBall = [&] { return middleOf(dropped.physics.moved().at(2)); };
        const Vec3 inCup = middleOfBall();
        CHECK_NEAR(inCup.z, 0.003 * stretch + 0.015, 0.0005);
        CHECK_MSG(std::hypot(inCup.x, inCup.y) < 0.0325 * stretch - 0.015 + 0.0005, words(inCup));
        while (dropped.physics.seconds() < 13) dropped.physics.letTimePass(kPictureSeconds);
        CHECK_MSG(length(middleOfBall() - inCup) < 0.0005, words(middleOfBall()));
        CHECK_MSG(dropped.movedMetres(1) < 0.0005, number(dropped.movedMetres(1)));
    }

    test("scene physics: a ball that is dropped into a cup or a bin rests on its inner floor, however large it is");
    for (const PartShape shape : {PartShape::Cup, PartShape::Bin}) {
        for (const Vec3 size : {Vec3{0.07, 0.07, 0.07}, Vec3{0.12, 0.09, 0.05}, Vec3{0.05, 0.05, 0.2}}) {
            const Part container = partOf(1, shape, size, 0.1, -0.05, 0);
            const Part ball = partOf(2, PartShape::Ball, cube(0.03), 0.104, -0.047, size.z + 0.05);
            const Fallen dropped = letFall({-0.2, {container, ball}, 9.8}, 3);
            const Vec3 inside = middleOf(dropped.physics.moved().at(2)) - Vec3{0.1, -0.05, -0.2};
            CHECK_NEAR(inside.z, wallMetres(container) + 0.015, 0.0005);
            CHECK_MSG(std::fabs(inside.x) < size.x / 2 - 0.017 && std::fabs(inside.y) < size.y / 2 - 0.017,
                      words(inside));
            CHECK_MSG(dropped.movedMetres(1) < 0.0005, number(dropped.movedMetres(1)));
        }
    }
}

void testRingAndNotch(const std::string& folder) {
    test("scene physics: a ring from a file falls over a peg to the ground");
    const Part ring = partOfFile(1, turnedRound({{10, 0}, {20, 0}, {20, 10}, {10, 10}}, 48), folder);
    Part above = ring;
    above.xMetres = 0.001;
    above.upMetres = 0.08;
    const Part peg = anchored(partOf(2, PartShape::Cylinder, {0.016, 0.016, 0.06}, 0, 0, 0));
    const Fallen onPeg = letFall({0, {above, peg}, 9.8}, 2);
    const Vec3 middleOfRing = middleOf(onPeg.physics.moved().at(1));
    CHECK_VEC(middleOfRing, (Vec3{0, 0, 0.005}), 0.0025);
    CHECK_MSG(onPeg.turnedDegrees(1) < 200 && middleOfRing.z < 0.0055, words(middleOfRing));

    test("scene physics: a box fits into the notch of an L without touching the hull that used to fill it");
    const Part l = anchored(partOfFile(1, lTrianglesInMillimetres(), folder));
    const double kGap = 0.001;
    const Part inNotch = partOf(2, PartShape::Box, {0.04, 0.03, 0.04}, -0.02 + kGap + 0.02, 0, 0.02);
    const Fallen rests = letFall({0, {l, inNotch}, 9.8}, 1);
    CHECK_MSG(rests.movedMetres(2) < 0.0001 && rests.turnedDegrees(2) < 0.05, number(rests.movedMetres(2)));
}

void testUnknownInside(const std::string& folder) {
    test("scene physics: a file with a hole or with faces that look the wrong way is as full as its hull, and says so");
    std::vector<Triangle> open = cupTrianglesInMillimetres(), muddled = cupTrianglesInMillimetres();
    const int kTrianglesUnderItsBottom = kSidesOfCup;
    open.erase(open.begin(), open.begin() + kTrianglesUnderItsBottom);
    for (size_t i = 0; i < muddled.size() / 2; ++i) std::swap(muddled[i][0], muddled[i][1]);
    for (const std::vector<Triangle>& triangles : {open, muddled}) {
        const Part part = partOfFile(1, triangles, folder);
        CHECK(!part.stl->body.get().isInsideKnown && part.stl->pieces.get().hulls.size() == 1);
    }
    CHECK(cupFromFile(folder).stl->body.get().isInsideKnown);
}

void testWaitingForPieces(const std::string& folder) {
    test("scene physics: Play and Step wait for the pieces of a part and begin by themselves, and Reset calls that off");
    for (const bool isStep : {false, true}) {
        const SceneLayout layout{0, {partOfFile(1, cupTrianglesInMillimetres(), folder), ballOverCup()}, 9.8};
        ScenePhysics physics;
        const auto begin = [&] {
            if (isStep) physics.step(layout);
            else physics.play(layout);
        };
        begin();
        CHECK(physics.isWaiting() && !physics.isOn() && physics.moved().empty());
        physics.reset();
        CHECK(!physics.isWaiting());
        begin();
        const auto isOnOncePrepared = [&] {
            physics.prepare(layout);
            return physics.isOn();
        };
        const Part sameCup = partOfFile(1, cupTrianglesInMillimetres(), folder);
        const std::future<void> sameWork = std::async(std::launch::async, [&sameCup] {
            pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
            sameCup.stl->pieces.wait();
        });
        const auto isOnOrShouldBeSoon = [&] {
            return isOnOncePrepared() || sameWork.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        };
        while (!isOnOrShouldBeSoon()) std::this_thread::sleep_for(std::chrono::milliseconds(3));
        CHECK(waitUntil(isOnOncePrepared, 20));
        CHECK(!physics.isWaiting() && physics.isPlaying() == !isStep && physics.moved().size() == 2);
        CHECK_NEAR(physics.seconds(), isStep ? kPictureSeconds : 0, 1e-12);
    }
}

double degreesApart(const std::vector<double>& a, const std::vector<double>& b) {
    double most = 0;
    for (size_t i = 0; i < a.size(); ++i) most = std::max(most, std::fabs(a[i] - b[i]) / kRadiansPerDegree);
    return most;
}

bool isSame(const std::vector<double>& a, const std::vector<double>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0;
}

const SceneWithArm& anchoredArmScene() {
    static const SceneWithArm scene(true);
    return scene;
}

const Pose kAhead{0, 23.5, 10, 63.2, 0, 0.3};
const int kBoxId = 77;
const double kFastestSweepDegreesPerSecond = 47;

std::vector<double> sweptAcrossTable(double seconds) {
    const double kUntilItStaysSeconds = 2;
    Pose degrees = kAhead;
    degrees[0] = -30 * (1 - std::cos(M_PI * std::min(seconds, kUntilItStaysSeconds) / 2));
    return anchoredArmScene().joints(degrees);
}

Part boxInTheWay() {
    return partOf(kBoxId, PartShape::Box, {0.04, 0.04, 0.05}, 0.23, 0.13, anchoredArmScene().layout.arm()->upMetres);
}

void testArmHeldByMotors() {
    const SceneWithArm& scene = anchoredArmScene();
    const int armId = scene.layout.arm()->id;
    test("scene physics: without a lead there is no arm, and with one the motors hold it a little below that");
    ScenePhysics physics;
    physics.play(scene.layout);
    CHECK(!physics.armJoints() && physics.motorLoadsOf(armId).empty());
    physics.reset();
    const std::vector<double> held = scene.joints(kAhead);
    physics.leadArm({held, false});
    CHECK(!physics.armJoints());
    physics.play(scene.layout);
    CHECK(isSame(*physics.armJoints(), held));
    for (int i = 0; i < 120; ++i) physics.letTimePass(kPictureSeconds);
    const double sag = degreesApart(*physics.armJoints(), held);
    CHECK_MSG(sag > 0.3 && sag < 3, number(sag));
    CHECK(physics.motorLoadsOf(armId).size() == held.size());
    const std::vector<double> atRest = *physics.armJoints();
    for (int i = 0; i < 60; ++i) physics.letTimePass(0.0123);
    CHECK(isSame(*physics.armJoints(), atRest));
    physics.reset();
    CHECK(!physics.armJoints() && physics.motorLoadsOf(armId).empty());
}

struct Sweep {
    ScenePhysics physics;
    double farthestBehindDegrees = 0, boxMovedMetres = 0;
};

Sweep sweepAcrossTable(const std::optional<Part>& box) {
    SceneLayout layout = anchoredArmScene().layout;
    if (box) layout.parts.push_back(*box);
    Sweep sweep;
    sweep.physics.leadArm({sweptAcrossTable(0), false});
    sweep.physics.play(layout);
    for (int i = 1; i <= 180; ++i) {
        const std::vector<double> lead = sweptAcrossTable(i * kPictureSeconds);
        sweep.physics.leadArm({lead, false});
        sweep.physics.letTimePass(kPictureSeconds);
        sweep.farthestBehindDegrees =
            std::max(sweep.farthestBehindDegrees, degreesApart(*sweep.physics.armJoints(), lead));
    }
    if (box && !box->isAnchored) {
        sweep.boxMovedMetres =
            length(middleOf(sweep.physics.moved().at(kBoxId)) - middleOf(worldFromPart(*box, layout.floorZ)));
    }
    return sweep;
}

Part boxOf50Grams() {
    Part box = boxInTheWay();
    box.densityKgPerM3 = 0.05 / 8e-5;
    return box;
}

Sweep testPushingAndBeingStopped() {
    test("scene physics: the arm goes where its lead goes, pushes a free box and is stopped by an anchored one");
    const Sweep alone = sweepAcrossTable(std::nullopt);
    CHECK_MSG(alone.farthestBehindDegrees < 4, number(alone.farthestBehindDegrees));
    Sweep pushing = sweepAcrossTable(boxOf50Grams());
    CHECK_MSG(pushing.boxMovedMetres > 0.05, number(pushing.boxMovedMetres));
    CHECK_MSG(pushing.farthestBehindDegrees < 5, number(pushing.farthestBehindDegrees));
    const Sweep stopped = sweepAcrossTable(anchored(boxOf50Grams()));
    CHECK_MSG(stopped.farthestBehindDegrees > 15, number(stopped.farthestBehindDegrees));
    const int pan = anchoredArmScene().arm.jointMaps[0].modelJoint, armId = anchoredArmScene().layout.arm()->id;
    CHECK_NEAR(stopped.physics.motorLoadsOf(armId)[pan], 1, 0.005);
    CHECK(pushing.physics.motorLoadsOf(armId)[pan] < 0.5);
    return pushing;
}

struct HandWithBallAndCup {
    static constexpr int kBallId = 77, kCupId = 78;
    static constexpr double kHalfCup = 0.035, kCupWall = 0.0025, kBallRadius = 0.015;
    ScenePhysics physics;
    double tableZ = 0;

    explicit HandWithBallAndCup(const Pose& startDegrees) {
        SceneLayout layout = anchoredArmScene().layout;
        const double tableUp = layout.arm()->upMetres;
        layout.parts.push_back(partOf(kBallId, PartShape::Ball, cube(0.03), 0.2, -0.1, tableUp));
        layout.parts.push_back(partOf(kCupId, PartShape::Cup, cube(0.07), 0.24, 0.05, tableUp));
        tableZ = layout.floorZ + tableUp;
        lead(startDegrees);
        physics.play(layout);
    }
    void lead(const Pose& degrees) { physics.leadArm({anchoredArmScene().joints(degrees), false}); }
    Vec3 ball() const { return middleOf(physics.moved().at(kBallId)); }
    Vec3 cup() const { return middleOf(physics.moved().at(kCupId)); }
    double ballOverTable() const { return ball().z - tableZ; }
    double cupOverTable() const { return cup().z - tableZ - kHalfCup; }
    Vec3 ballInAxesOfCup() const { return transformPoint(inverse(physics.moved().at(kCupId)), ball()); }
    bool isBallInCup() const {
        const Vec3 at = ballInAxesOfCup();
        return std::hypot(at.x, at.y) < kHalfCup - kCupWall - kBallRadius + 0.0005 &&
               std::fabs(at.z + kHalfCup - kCupWall - kBallRadius) < 0.001;
    }
};

struct TimedPose {
    double seconds;
    Pose degrees;
};

void testPickingUp() {
    test("scene physics: the arm picks up a ball, drops it into a cup, lifts the cup by its wall and puts it down elsewhere with the ball in it");
    const double kOpen = 0.35, kShut = 0, kShutPastThinWall = -0.05;
    const auto poseOf = [](double pan, double lift, double elbow, double flex, double gripper) {
        return Pose{pan, lift, elbow, flex, -13, gripper};
    };
    const auto overBall = [&](double gripper) { return poseOf(32.27, -1.79, 21.67, 84.72, gripper); };
    const auto atBall = [&](double gripper) { return poseOf(32.27, 12.13, 34.8, 62.66, gripper); };
    const auto overCup = [&](double gripper) { return poseOf(-14.25, 3.19, -0.28, 96.70, gripper); };
    const auto overWall = [&](double gripper) { return poseOf(-14.55, -12.11, 25.65, 84.06, gripper); };
    const auto atWall = [&](double gripper) { return poseOf(-14.55, 4.83, 25.4, 79.37, gripper); };
    const auto cupLifted = [&](double gripper) { return poseOf(-14.55, -6.61, 20.18, 88.04, gripper); };
    const auto cupCarried = [&](double gripper) { return poseOf(-54.01, -2.79, 16.51, 87.88, gripper); };
    const auto cupPutDown = [&](double gripper) { return poseOf(-54.01, 4.38, 24.95, 77.27, gripper); };
    const std::vector<TimedPose> keys = {
        {0, overBall(kOpen)},
        {1.2, atBall(kOpen)},
        {1, atBall(kShut)},
        {0.2, atBall(kShut)},
        {1.2, overBall(kShut)},
        {1.6, overCup(kShut)},
        {0.5, overCup(kOpen)},
        {0.8, overCup(kOpen)},
        {1, overWall(kOpen)},
        {1, atWall(kOpen)},
        {1, atWall(kShutPastThinWall)},
        {0.2, atWall(kShutPastThinWall)},
        {1.2, cupLifted(kShutPastThinWall)},
        {2, cupCarried(kShutPastThinWall)},
        {1.2, cupPutDown(kShutPastThinWall)},
        {0.5, cupPutDown(kOpen)},
        {1, cupPutDown(kOpen)},
    };
    const size_t kPickedUp = 4, kDropped = 7, kLifted = 12, kCarried = 13;
    HandWithBallAndCup hand(keys[0].degrees);
    for (size_t key = 1; key < keys.size(); ++key) {
        const long pictures = std::lround(keys[key].seconds / kPictureSeconds);
        const Pose &from = keys[key - 1].degrees, &to = keys[key].degrees;
        for (long i = 1; i <= pictures; ++i) {
            const double share = (1 - std::cos(M_PI * i / pictures)) / 2;
            Pose degrees;
            for (size_t k = 0; k < degrees.size(); ++k) degrees[k] = from[k] * (1 - share) + to[k] * share;
            hand.lead(degrees);
            hand.physics.letTimePass(kPictureSeconds);
            if (key > kDropped) {
                CHECK_MSG(hand.isBallInCup(), "key " + number(key) + ": " + words(hand.ballInAxesOfCup()));
            }
        }
        if (key == kPickedUp) CHECK_MSG(hand.ballOverTable() > 0.06, number(hand.ballOverTable()));
        if (key == kDropped) {
            CHECK_MSG(hand.isBallInCup() && hand.cupOverTable() < 0.0005, words(hand.ballInAxesOfCup()));
        }
        if (key == kLifted || key == kCarried) CHECK_MSG(hand.cupOverTable() > 0.03, number(hand.cupOverTable()));
    }
    const Vec3 end = hand.cup();
    CHECK_NEAR(end.z - hand.tableZ, 0.035, 0.0005);
    CHECK_MSG(length(end - Vec3{0.17, 0.17, end.z}) < 0.02, words(end));
    CHECK_NEAR(turned(hand.physics.moved().at(HandWithBallAndCup::kCupId), {0, 0, 1}).z, 1, 1e-5);
}

void testSameMotionAgain(const Sweep& pushing) {
    test("scene physics: the same start and the same lead give the arm and the box the same motion, to the last bit");
    const Sweep again = sweepAcrossTable(boxOf50Grams());
    CHECK(isSame(*again.physics.armJoints(), *pushing.physics.armJoints()));
    CHECK(isSamePlace(again.physics.moved().at(kBoxId), pushing.physics.moved().at(kBoxId)) &&
          again.boxMovedMetres == pushing.boxMovedMetres);
}

void testMeasuredArm() {
    const SceneWithArm& scene = anchoredArmScene();
    test("scene physics: an arm that is measured is where it is measured, has no loads, and pushes all the same");
    SceneLayout layout = scene.layout;
    layout.parts.push_back(boxInTheWay());
    layout.parts.push_back(
        anchored(partOf(78, PartShape::Box, {0.04, 0.04, 0.05}, 0.27, 0.05, layout.arm()->upMetres)));
    ScenePhysics physics;
    physics.leadArm({sweptAcrossTable(0), true});
    physics.play(layout);
    double farthest = 0;
    for (int i = 1; i <= 180; ++i) {
        const std::vector<double> measured = sweptAcrossTable(i * kPictureSeconds);
        physics.leadArm({measured, true});
        physics.letTimePass(kPictureSeconds);
        farthest = std::max(farthest, degreesApart(*physics.armJoints(), measured));
    }
    const double goalIsThirtiethOfSecondBehind = kFastestSweepDegreesPerSecond / 30;
    CHECK_MSG(farthest < goalIsThirtiethOfSecondBehind + 0.5, number(farthest));
    const std::vector<double> atEnd = sweptAcrossTable(3);
    CHECK_MSG(degreesApart(*physics.armJoints(), atEnd) < 1e-4, number(degreesApart(*physics.armJoints(), atEnd)));
    CHECK(physics.motorLoadsOf(scene.layout.arm()->id).empty());
    CHECK(length(middleOf(physics.moved().at(kBoxId)) - middleOf(worldFromPart(boxInTheWay(), layout.floorZ))) > 0.05);

    test("scene physics: while it is paused a measured arm goes on, and one with motors stands still");
    physics.pause();
    CHECK(!physics.armJoints());
    physics.leadArm({scene.joints(kAhead), false});
    CHECK(physics.armJoints() && degreesApart(*physics.armJoints(), atEnd) < 1e-4);
}

void testSuddenlyElsewhere() {
    test("scene physics: when the lead is suddenly somewhere else, the arm is put there and touches nothing on its way");
    const std::vector<double> ahead = anchoredArmScene().joints(kAhead);
    SceneLayout layout = anchoredArmScene().layout;
    layout.parts.push_back(boxInTheWay());
    ScenePhysics physics;
    physics.leadArm({sweptAcrossTable(2), false});
    physics.play(layout);
    for (int i = 0; i < 60; ++i) physics.letTimePass(kPictureSeconds);
    const Mat4 before = physics.moved().at(kBoxId);
    physics.leadArm({ahead, false});
    physics.letTimePass(kPictureSeconds);
    CHECK_MSG(degreesApart(*physics.armJoints(), ahead) < 1, number(degreesApart(*physics.armJoints(), ahead)));
    for (int i = 0; i < 60; ++i) physics.letTimePass(kPictureSeconds);
    CHECK(isSamePlace(physics.moved().at(kBoxId), before));
}

}

void testScenePhysics(const std::string& folder) {
    testArmHeldByMotors();
    const Sweep pushing = testPushingAndBeingStopped();
    testPickingUp();
    testSameMotionAgain(pushing);
    testMeasuredArm();
    testSuddenlyElsewhere();
    testFalling();
    testMaterials();
    testTipping();
    const SceneLayout layout = heap();
    testComingToRest(layout);
    testTimeSpeedPauseStepAndReset(layout);
    testClockOfCamera(layout);
    testHitch(layout);
    testPartsInsideEachOther();
    testBoxFromFile(folder);
    testWeightOfFiles(folder);
    testBallInCup(folder);
    testRingAndNotch(folder);
    testUnknownInside(folder);
    testWaitingForPieces(folder);
}
