#include "scene_physics_tests.h"

#include <cstring>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "app/scene_physics.h"
#include "part_file.h"
#include "ready_mesh.h"
#include "scene_layout.h"
#include "unit_testing.h"

namespace {

const double kPicture = 1.0 / 60;

Vec3 cube(double side) { return {side, side, side}; }

Part partOf(int id, PartShape shape, Vec3 sizeMetres, double x, double y, double up, const PartMaterial& material = kPlastic) {
    Part part;
    part.id = id;
    part.name = "part " + std::to_string(id);
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    part.xMetres = x, part.yMetres = y, part.upMetres = up;
    makeOf(part, material);
    return part;
}

Part anchored(Part part) {
    part.isAnchored = true;
    return part;
}

// A thick anchored plate that goes down towards +x, with its middle 30 cm over the floor.
Part slopeOf(int id, double degrees, const PartMaterial& material = kPlastic) {
    Part plate = anchored(partOf(id, PartShape::Box, {0.8, 0.4, 0.04}, 0, 0, 0, material));
    plate.turnDegrees = {0, degrees, 0};
    plate.upMetres = 0.3 - reachMetres(plate, {0, 0, -1});
    return plate;
}

Part onSlope(Part part, const Part& slope, double along, double across) {
    part.turnDegrees = slope.turnDegrees;
    const Vec3 at = transformPoint(worldFromPart(slope, 0), {along, across, slope.sizeMetres.z / 2 + part.sizeMetres.z / 2});
    part.xMetres = at.x, part.yMetres = at.y;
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
    for (long picture = std::lround(seconds / kPicture); picture > 0; --picture) fallen.physics.letTimePass(kPicture);
    return fallen;
}

void testFalling() {
    test("scene physics: a ball that falls 30 cm lands within a picture of the time that the formula gives");
    for (const GravityOfPlace& place : kGravityOfPlaces) {
        if (place.metresPerSecond2 == 0) continue;
        SceneLayout layout{-0.02, {partOf(1, PartShape::Ball, cube(0.04), 0.1, 0.2, 0.3)}, place.metresPerSecond2};
        layout.parts[0].bounce = 0;
        ScenePhysics physics;
        physics.play(layout);
        while (middleOf(physics.moved().at(1)).z > -0.02 + 0.02 + 0.0005 && physics.seconds() < 5) physics.letTimePass(kPicture);
        CHECK_NEAR(physics.seconds(), std::sqrt(2 * 0.3 / place.metresPerSecond2), kPicture);
        CHECK_VEC(middleOf(physics.moved().at(1)), Vec3({0.1, 0.2, 0}), 0.0006);
    }

    test("scene physics: with no gravity nothing moves");
    SceneLayout inSpace{0, {partOf(1, PartShape::Box, cube(0.04), 0, 0, 0.3), partOf(2, PartShape::Ball, cube(0.04), 0, 0, 0)}, 0};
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
    const double formula = 9.8 * (std::sin(steep) - friction * std::cos(steep)) * 0.5 * 0.5 / 2;
    CHECK_NEAR(onPlate.movedMetres(2) / formula, 1, 0.05);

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
        physics.letTimePass(kPicture);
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
    const double angle = std::atan(1.0 / 3) / kRadiansPerDegree;
    for (double off : {-1.0, 1.0}) {
        const Part slope = slopeOf(1, angle + off, kRubber);
        const Part tall = onSlope(partOf(2, PartShape::Box, {0.04, 0.04, 0.12}, 0, 0, 0, kRubber), slope, 0, 0);
        const double turned = letFall({0, {slope, tall}, 9.8}, 3).turnedDegrees(2);
        CHECK_MSG(off < 0 ? turned < 0.5 : turned > 45, number(angle + off) + " degrees: turned by " + number(turned));
    }
}

SceneLayout heap() {
    SceneLayout layout{-0.03, {partOf(1, PartShape::Table, {0.5, 0.4, 0.03}, 0, 0, 0, kTableTop), slopeOf(2, 20)}, 9.8};
    layout.parts[0].isAnchored = true;
    const PartShape shapes[] = {PartShape::Box, PartShape::Ball, PartShape::Cylinder};
    const PartMaterial materials[] = {kPlastic, kWood, kMetal, kRubber};
    for (int i = 0; i < 9; ++i) {
        Part part = partOf(3 + i, shapes[i % 3], {0.04, 0.05, 0.06}, 0.03 * (i % 4) - 0.2, 0.02 * (i % 3) - 0.02, 0.5 + 0.07 * i,
                           materials[i % 4]);
        if (part.shape == PartShape::Ball) part.sizeMetres = cube(0.05);
        part.turnDegrees = {20.0 * i, 35.0 * i, 10.0 * i};
        layout.parts.push_back(part);
    }
    return layout;
}

void testRuns() {
    test("scene physics: a heap comes to rest, and then stands still to the last bit");
    const SceneLayout layout = heap();
    const SceneLayout before = layout;
    const double kUntilRestSeconds = 40;  // The balls roll off the table and across the floor.
    Fallen fallen = letFall(layout, kUntilRestSeconds);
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
        while (again.seconds() < kUntilRestSeconds) again.letTimePass(0.0071);
        for (const auto& [id, place] : again.moved()) CHECK_MSG(isSamePlace(place, atRest.at(id)), number(timeSpeed));
    }

    test("scene physics: half the time speed is half as far, and pausing holds everything and the clock");
    ScenePhysics slow;
    slow.timeSpeed = 0.5;
    slow.play(layout);
    for (int i = 0; i < 30; ++i) slow.letTimePass(kPicture);
    CHECK_NEAR(slow.seconds(), 0.25, 1e-9);
    const Fallen quarter = letFall(layout, 0.25);
    for (const auto& [id, place] : slow.moved()) CHECK_VEC(middleOf(place), middleOf(quarter.physics.moved().at(id)), 1e-9);
    slow.pause();
    const PartPlaces paused = slow.moved();
    const double clock = slow.seconds();
    slow.letTimePass(1);
    CHECK(slow.isOn() && !slow.isPlaying() && slow.seconds() == clock);
    for (const auto& [id, place] : slow.moved()) CHECK(isSamePlace(place, paused.at(id)));

    test("scene physics: a step goes on by 1/60 s and stays there, also from standstill");
    ScenePhysics stepped;
    stepped.timeSpeed = 0.25;
    for (int i = 1; i <= 15; ++i) {
        stepped.step(layout);
        CHECK(stepped.isOn() && !stepped.isPlaying());
        CHECK_NEAR(stepped.seconds(), i * kPicture, 1e-12);
    }
    for (const auto& [id, place] : stepped.moved()) CHECK_VEC(middleOf(place), middleOf(quarter.physics.moved().at(id)), 1e-9);

    test("scene physics: after Stop nothing of the run is left, and the layout is as it was placed");
    stepped.stop();
    CHECK(!stepped.isOn() && !stepped.isPlaying() && stepped.seconds() == 0 && stepped.moved().empty());
    CHECK(layout == before);

    test("scene physics: after a hitch things go on from where they are");
    ScenePhysics hitched;
    hitched.play(layout);
    hitched.letTimePass(30);
    CHECK_MSG(hitched.seconds() <= 0.1, number(hitched.seconds()));

    test("scene physics: parts that are inside each other are not thrown about");
    SceneLayout inside{0, {}, 9.8};
    for (int i = 0; i < 6; ++i) {
        inside.parts.push_back(partOf(i + 1, i % 2 ? PartShape::Cylinder : PartShape::Box, cube(0.05), 0.005 * i, 0.003 * i, 0.002 * i));
    }
    inside.parts.push_back(partOf(7, PartShape::Table, {0.3, 0.3, 0.03}, 0, 0, 0.01, kTableTop));
    inside.parts.back().isAnchored = true;
    ScenePhysics apart;
    apart.play(inside);
    double highest = 0;
    while (apart.seconds() < 3) {
        apart.letTimePass(kPicture);
        for (const auto& [id, place] : apart.moved()) highest = std::max(highest, middleOf(place).z);
    }
    CHECK_MSG(highest < 0.3, number(highest));
    for (const auto& [id, place] : apart.moved()) CHECK_MSG(std::hypot(middleOf(place).x, middleOf(place).y) < 0.35, words(middleOf(place)));
}

// The triangles are in millimetres.
Part partOfFile(int id, const std::vector<Triangle>& triangles, const std::string& folder) {
    const std::string path = folder + "/physics.stl";
    writeFile(path, binaryStl(triangles));
    PartFile file;
    std::string error;
    const std::atomic<bool> isCancelled{false};
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, isCancelled, file, error), error);
    Part part = partOf(id, PartShape::Stl, file.mesh->mesh.high - file.mesh->mesh.low, 0, 0, 0);
    part.stl = file.mesh;
    return part;
}

std::vector<Triangle> together(std::vector<Triangle> a, const std::vector<Triangle>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

double howFarApart(const physics::Mat3& a, const physics::Mat3& b) {
    return length(a.x - b.x) + length(a.y - b.y) + length(a.z - b.z);
}

double shareOfHull(const Part& part) {
    const StlBody& body = part.stl->body.get();
    return body.massPerDensity.kg / body.hull.massPerDensity.kg;
}

void testStlParts(const std::string& folder) {
    test("scene physics: a box from a file has the weight, the middle and the inertia of a plain box, also stretched");
    Part fromFile = partOfFile(1, boxTriangles({10, 20, 30}, {50, 50, 80}), folder);
    for (const Vec3 stretch : {Vec3{1, 1, 1}, Vec3{2, 0.5, 1.3}}) {
        Part stretched = fromFile;
        stretched.sizeMetres = {0.04 * stretch.x, 0.03 * stretch.y, 0.05 * stretch.z};
        const physics::Mass mass = physics::stretched(stretched.stl->body.get().massPerDensity, stretchOf(stretched));
        const physics::ShapePtr plain = physics::box(stretched.sizeMetres);
        CHECK_NEAR(mass.kg / plain->volume, 1, 1e-6);
        CHECK_MSG(length(mass.centre) < 1e-8, words(mass.centre));
        const double off = howFarApart(mass.inertia, plain->inertiaPerDensity) / length(plain->inertiaPerDensity.x);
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

    test("scene physics: an L weighs and balances as its two arms do, not as its hull");
    const std::vector<Triangle> lying = boxTriangles({0, 0, 0}, {80, 30, 20}), standing = boxTriangles({0, 0, 20}, {20, 30, 80});
    const Part l = partOfFile(1, together(lying, standing), folder);
    const auto armOf = [](Vec3 low, Vec3 high) {
        const physics::ShapePtr arm = physics::box(high - low);
        const Vec3 middleOfL{0.04, 0.015, 0.04};
        return physics::movedBy({arm->volume, {}, arm->inertiaPerDensity}, {(low + high) * 0.5 - middleOfL, {}});
    };
    const physics::Mass wanted = physics::together(armOf({0, 0, 0}, {0.08, 0.03, 0.02}), armOf({0, 0, 0.02}, {0.02, 0.03, 0.08}));
    const StlBody& body = l.stl->body.get();
    CHECK_NEAR(body.massPerDensity.kg / wanted.kg, 1, 1e-6);
    CHECK_MSG(length(body.massPerDensity.centre - wanted.centre) < 1e-8, words(body.massPerDensity.centre));
    CHECK(howFarApart(body.massPerDensity.inertia, wanted.inertia) < 1e-5 * length(wanted.inertia.x));
    CHECK(length(body.hull.massPerDensity.centre - wanted.centre) > 0.005);

    test("scene physics: a file with its faces inside out weighs the same, and one with a hollow inside weighs less");
    const std::vector<Triangle> outer = boxTriangles({0, 0, 0}, {40, 40, 40});
    std::vector<Triangle> insideOut = outer, hollow = boxTriangles({10, 10, 10}, {30, 30, 30});
    for (Triangle& triangle : insideOut) std::swap(triangle[0], triangle[1]);
    for (Triangle& triangle : hollow) std::swap(triangle[0], triangle[1]);
    CHECK_NEAR(shareOfHull(partOfFile(1, insideOut, folder)), 1, 1e-6);
    CHECK_NEAR(shareOfHull(partOfFile(1, together(outer, hollow), folder)), 1 - 0.125, 1e-6);

    test("scene physics: a file with a hairline crack keeps its own weight, and one that is open or flat has that of its hull");
    std::vector<Triangle> cracked = together(lying, standing);
    const Triangle whole = cracked[0];
    const Vec3 onSide = (whole[0] + whole[1]) * 0.5;
    cracked[0] = {whole[0], onSide, whole[2]};
    cracked.push_back({onSide, whole[1], whole[2]});
    CHECK_NEAR(shareOfHull(partOfFile(1, cracked, folder)), 0.0028 / 0.0046, 1e-6);
    std::vector<Triangle> tube = boxTriangles({0, 0, 0}, {40, 40, 40});
    tube.erase(tube.begin(), tube.begin() + 4);  // Two sides that are across from each other.
    CHECK_NEAR(shareOfHull(partOfFile(1, tube, folder)), 1, 1e-12);
    const std::vector<Triangle> sheet = {{Vec3{0, 0, 0}, Vec3{50, 0, 0}, Vec3{50, 50, 0}}, {Vec3{0, 0, 0}, Vec3{50, 50, 0}, Vec3{0, 50, 0}}};
    const Part flat = partOfFile(1, sheet, folder);
    CHECK_NEAR(massKg(flat), 0.05 * 0.05 * 0.001 * kPlastic.densityKgPerM3, 1e-9);
    const Fallen landed = letFall({0, {flat}, 9.8}, 2);
    CHECK_MSG(landed.movedMetres(1) < 0.001 && landed.turnedDegrees(1) < 0.5, words(middleOf(landed.physics.moved().at(1))));
}

// 7 cm across and 8 cm high, with a floor of 3 mm and a wall of 2.5 mm. In millimetres.
std::vector<Triangle> cupTriangles() {
    return turnedRound({{0, 0}, {35, 0}, {35, 80}, {32.5, 80}, {32.5, 3}, {0, 3}}, 64);
}

void testHollowParts(const std::string& folder) {
    test("scene physics: a ball that is dropped into a cup from a file comes to rest on the cup's inner floor and stays there");
    const Part cup = partOfFile(1, cupTriangles(), folder), ball = partOf(2, PartShape::Ball, cube(0.03), 0.004, 0.003, 0.12);
    for (const double stretch : {1.0, 1.5}) {
        Part sized = cup;
        sized.sizeMetres = cup.sizeMetres * stretch;
        Fallen dropped = letFall({0, {sized, ball}, 9.8}, 3);
        const Vec3 inCup = middleOf(dropped.physics.moved().at(2));
        CHECK_NEAR(inCup.z, 0.003 * stretch + 0.015, 0.0005);
        CHECK_MSG(std::hypot(inCup.x, inCup.y) < 0.0325 * stretch - 0.015 + 0.0005, words(inCup));
        while (dropped.physics.seconds() < 13) dropped.physics.letTimePass(kPicture);
        CHECK_MSG(length(middleOf(dropped.physics.moved().at(2)) - inCup) < 0.0005, words(middleOf(dropped.physics.moved().at(2))));
        CHECK_MSG(dropped.movedMetres(1) < 0.0005, number(dropped.movedMetres(1)));
    }

    test("scene physics: a ball that is dropped into a cup or a bin rests on its inner floor, however large it is");
    for (const PartShape shape : {PartShape::Cup, PartShape::Bin}) {
        for (const Vec3 size : {Vec3{0.07, 0.07, 0.07}, Vec3{0.12, 0.09, 0.05}, Vec3{0.05, 0.05, 0.2}}) {
            const Part container = partOf(1, shape, size, 0.1, -0.05, 0);
            const Fallen dropped = letFall({-0.2, {container, partOf(2, PartShape::Ball, cube(0.03), 0.104, -0.047, size.z + 0.05)}, 9.8}, 3);
            const Vec3 inside = middleOf(dropped.physics.moved().at(2)) - Vec3{0.1, -0.05, -0.2};
            CHECK_NEAR(inside.z, wallMetres(container) + 0.015, 0.0005);
            CHECK_MSG(std::fabs(inside.x) < size.x / 2 - 0.017 && std::fabs(inside.y) < size.y / 2 - 0.017, words(inside));
            CHECK_MSG(dropped.movedMetres(1) < 0.0005, number(dropped.movedMetres(1)));
        }
    }

    test("scene physics: a ring from a file falls over a peg to the ground");
    const Part ring = partOfFile(1, turnedRound({{10, 0}, {20, 0}, {20, 10}, {10, 10}}, 48), folder);
    Part above = ring;
    above.xMetres = 0.001, above.upMetres = 0.08;
    const Fallen onPeg = letFall({0, {above, anchored(partOf(2, PartShape::Cylinder, {0.016, 0.016, 0.06}, 0, 0, 0))}, 9.8}, 2);
    CHECK_VEC(middleOf(onPeg.physics.moved().at(1)), (Vec3{0, 0, 0.005}), 0.0025);
    CHECK_MSG(onPeg.turnedDegrees(1) < 200 && middleOf(onPeg.physics.moved().at(1)).z < 0.0055, words(middleOf(onPeg.physics.moved().at(1))));

    test("scene physics: a box fits into the notch of an L without touching the hull that used to fill it");
    const Part l = anchored(partOfFile(1, together(boxTriangles({0, 0, 0}, {80, 30, 20}), boxTriangles({0, 0, 20}, {20, 30, 80})), folder));
    const double kGap = 0.001;
    const Part inNotch = partOf(2, PartShape::Box, {0.04, 0.03, 0.04}, -0.02 + kGap + 0.02, 0, 0.02);
    const Fallen rests = letFall({0, {l, inNotch}, 9.8}, 1);
    CHECK_MSG(rests.movedMetres(2) < 0.0001 && rests.turnedDegrees(2) < 0.05, number(rests.movedMetres(2)));

    test("scene physics: a file with a hole or with faces that look the wrong way is as full as its hull, and says so");
    std::vector<Triangle> open = cupTriangles(), muddled = cupTriangles();
    open.erase(open.begin(), open.begin() + 64);  // The outside of its bottom.
    for (size_t i = 0; i < muddled.size() / 2; ++i) std::swap(muddled[i][0], muddled[i][1]);
    for (const std::vector<Triangle>& triangles : {open, muddled}) {
        const Part part = partOfFile(1, triangles, folder);
        CHECK(!part.stl->body.get().isInsideKnown && part.stl->pieces.get().hulls.size() == 1);
    }
    CHECK(cup.stl->body.get().isInsideKnown);

    test("scene physics: Play and Step wait for the pieces of a part and begin by themselves, and Stop calls that off");
    for (const bool isStep : {false, true}) {
        const SceneLayout layout{0, {partOfFile(1, cupTriangles(), folder), ball}, 9.8};
        ScenePhysics physics;
        isStep ? physics.step(layout) : physics.play(layout);
        CHECK(physics.isWaiting() && !physics.isOn() && physics.moved().empty());
        physics.stop();
        CHECK(!physics.isWaiting());
        isStep ? physics.step(layout) : physics.play(layout);
        CHECK(waitUntil([&] { return physics.prepare(layout), physics.isOn(); }, 20));
        CHECK(!physics.isWaiting() && physics.isPlaying() == !isStep && physics.moved().size() == 2);
        CHECK_NEAR(physics.seconds(), isStep ? kPicture : 0, 1e-12);
    }
}

struct SceneWithArm {
    Arm arm;
    MeshFiles meshes;
    SceneLayout layout;

    SceneWithArm() {
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, arm, error), error);
        CHECK_MSG(loadArmMeshes(arm, TEST_NORMALS, meshes, error), error);
        layout = startingLayout(makeRobotModel(arm.robot, meshes, modelJointsFor(arm, kFoldedPose)));
    }
    std::vector<double> joints(const Pose& degrees) const { return modelJointsFor(arm, poseFromDegrees(degrees)); }
};

// By how many degrees two poses differ, in the joint where it is most.
double apart(const std::vector<double>& a, const std::vector<double>& b) {
    double most = 0;
    for (size_t i = 0; i < a.size(); ++i) most = std::max(most, std::fabs(a[i] - b[i]) / kRadiansPerDegree);
    return most;
}

bool isSame(const std::vector<double>& a, const std::vector<double>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0;
}

void testArmInScene() {
    static const SceneWithArm scene;
    const Pose ahead{0, 20, 10, 60, 0, 0.3};
    const auto swept = [&](double seconds) {  // Across the table to the left at up to 47 degrees a second, and there it stays.
        Pose degrees = ahead;
        degrees[0] = -30 * (1 - std::cos(M_PI * std::min(seconds, 2.0) / 2));
        return scene.joints(degrees);
    };

    test("scene physics: without a lead there is no arm, and with one the motors hold it a little below that");
    ScenePhysics physics;
    physics.play(scene.layout);
    CHECK(!physics.armJoints() && physics.motorLoads().empty());
    physics.stop();
    const std::vector<double> held = scene.joints(ahead);
    physics.leadArm({held, false});
    CHECK(!physics.armJoints());
    physics.play(scene.layout);
    CHECK(isSame(*physics.armJoints(), held));
    for (int i = 0; i < 120; ++i) physics.letTimePass(kPicture);
    const double sag = apart(*physics.armJoints(), held);
    CHECK_MSG(sag > 0.3 && sag < 3, number(sag));
    CHECK(physics.motorLoads().size() == held.size());
    const std::vector<double> atRest = *physics.armJoints();
    for (int i = 0; i < 60; ++i) physics.letTimePass(0.0123);
    CHECK(isSame(*physics.armJoints(), atRest));
    physics.stop();
    CHECK(!physics.armJoints() && physics.motorLoads().empty());

    test("scene physics: the arm goes where its lead goes, pushes a free box and is stopped by an anchored one");
    // Its fingertips are 27 cm from its axis and close to the table.
    const auto sweep = [&](bool hasBox, bool isAnchored) {
        SceneLayout layout = scene.layout;
        Part box = partOf(77, PartShape::Box, {0.04, 0.04, 0.05}, 0.23, 0.13, layout.arm()->upMetres);
        box.densityKgPerM3 = 0.05 / 8e-5;
        box.isAnchored = isAnchored;
        if (hasBox) layout.parts.push_back(box);
        ScenePhysics run;
        run.leadArm({swept(0), false});
        run.play(layout);
        double farthestBehind = 0;
        for (int i = 1; i <= 180; ++i) {
            run.leadArm({swept(i * kPicture), false});
            run.letTimePass(kPicture);
            farthestBehind = std::max(farthestBehind, apart(*run.armJoints(), swept(i * kPicture)));
        }
        const double boxMoved = hasBox && !isAnchored ? length(middleOf(run.moved().at(77)) - middleOf(worldFromPart(box, layout.floorZ))) : 0;
        return std::tuple(std::move(run), farthestBehind, boxMoved);
    };
    const auto [alone, behind, none] = sweep(false, false);
    CHECK_MSG(behind < 4, number(behind));
    const auto [pushing, behindBox, boxMoved] = sweep(true, false);
    CHECK_MSG(boxMoved > 0.05, number(boxMoved));
    CHECK_MSG(behindBox < 5, number(behindBox));
    const auto [stopped, behindWall, wallMoved] = sweep(true, true);
    CHECK_MSG(behindWall > 15, number(behindWall));
    const int pan = scene.arm.jointMaps[0].modelJoint;
    CHECK_NEAR(stopped.motorLoads()[pan], 1, 0.005);
    CHECK(pushing.motorLoads()[pan] < 0.5);

    test("scene physics: the arm picks up a ball, drops it into a cup, lifts the cup by its wall and puts it down elsewhere with the ball in it");
    struct Key {
        double seconds;
        Pose degrees;  // The last one is how far the gripper is open.
    };
    // The cup's wall is so thin that a jaw which only wants to be closed is a degree away from that, and presses with next to nothing. So it
    // wants to be 6 degrees past it.
    const double kOpen = 0.35, kShut = 0, kPressed = -0.05;
    const auto poseOf = [](double pan, double lift, double elbow, double flex, double gripper) { return Pose{pan, lift, elbow, flex, -13, gripper}; };
    const auto atBall = [&](double gripper) { return poseOf(32.27, 8.63, 34.8, 59.46, gripper); };
    const auto overCup = [&](double gripper) { return poseOf(-14.25, -0.31, -0.28, 93.5, gripper); };
    const auto atWall = [&](double gripper) { return poseOf(-14.55, 1.33, 25.4, 76.17, gripper); };
    const auto putDown = [&](double gripper) { return poseOf(-54.01, 0.88, 24.95, 74.07, gripper); };
    const std::vector<Key> keys = {
        {0, poseOf(32.27, -5.29, 21.67, 81.52, kOpen)}, {1.2, atBall(kOpen)}, {1, atBall(kShut)}, {0.2, atBall(kShut)},
        {1.2, poseOf(32.27, -5.29, 21.67, 81.52, kShut)}, {1.6, overCup(kShut)}, {0.5, overCup(kOpen)}, {0.8, overCup(kOpen)},
        {1, poseOf(-14.55, -15.61, 25.65, 80.86, kOpen)}, {1, atWall(kOpen)}, {1, atWall(kPressed)}, {0.2, atWall(kPressed)},
        {1.2, poseOf(-14.55, -10.11, 20.18, 84.84, kPressed)}, {2, poseOf(-54.01, -6.29, 16.51, 84.68, kPressed)}, {1.2, putDown(kPressed)}, {0.5, putDown(kOpen)}, {1, putDown(kOpen)}};
    const size_t kPickedUp = 4, kDropped = 7, kLifted = 12, kCarried = 13;
    SceneLayout withCup = scene.layout;
    const Part ball = partOf(77, PartShape::Ball, cube(0.03), 0.2, -0.1, withCup.arm()->upMetres);
    const Part cup = partOf(78, PartShape::Cup, cube(0.07), 0.24, 0.05, withCup.arm()->upMetres);
    withCup.parts.push_back(ball), withCup.parts.push_back(cup);
    const double tableZ = withCup.floorZ + withCup.arm()->upMetres;
    ScenePhysics hand;
    hand.leadArm({scene.joints(keys[0].degrees), false});
    hand.play(withCup);
    const auto ballInCup = [&] { return transformPoint(inverse(hand.moved().at(78)), middleOf(hand.moved().at(77))); };
    const auto isInCup = [&] { return std::hypot(ballInCup().x, ballInCup().y) < 0.035 - 0.0025 - 0.015 + 0.0005 && std::fabs(ballInCup().z + 0.035 - 0.0025 - 0.015) < 0.001; };
    for (size_t key = 1; key < keys.size(); ++key) {
        const long pictures = std::lround(keys[key].seconds / kPicture);
        for (long i = 1; i <= pictures; ++i) {
            const double share = (1 - std::cos(M_PI * i / pictures)) / 2;
            Pose degrees;
            for (size_t k = 0; k < degrees.size(); ++k) degrees[k] = keys[key - 1].degrees[k] * (1 - share) + keys[key].degrees[k] * share;
            hand.leadArm({scene.joints(degrees), false});
            hand.letTimePass(kPicture);
            if (key > kDropped) CHECK_MSG(isInCup(), "key " + number(key) + ": " + words(ballInCup()));
        }
        const double ballUp = middleOf(hand.moved().at(77)).z - tableZ, cupUp = middleOf(hand.moved().at(78)).z - tableZ - 0.035;
        if (key == kPickedUp) CHECK_MSG(ballUp > 0.06, number(ballUp));
        if (key == kDropped) CHECK_MSG(isInCup() && cupUp < 0.0005, words(ballInCup()));
        if (key == kLifted || key == kCarried) CHECK_MSG(cupUp > 0.03, number(cupUp));
    }
    const Vec3 end = middleOf(hand.moved().at(78));
    CHECK_NEAR(end.z - tableZ, 0.035, 0.0005);
    CHECK_MSG(length(end - Vec3{0.17, 0.17, end.z}) < 0.02, words(end));
    CHECK_NEAR(turned(hand.moved().at(78), {0, 0, 1}).z, 1, 1e-5);

    test("scene physics: the same start and the same lead give the arm and the box the same motion, to the last bit");
    const auto [again, behindAgain, movedAgain] = sweep(true, false);
    CHECK(isSame(*again.armJoints(), *pushing.armJoints()));
    CHECK(isSamePlace(again.moved().at(77), pushing.moved().at(77)) && movedAgain == boxMoved);

    test("scene physics: an arm that is measured is where it is measured, has no loads, and pushes all the same");
    SceneLayout layout = scene.layout;
    layout.parts.push_back(partOf(77, PartShape::Box, {0.04, 0.04, 0.05}, 0.23, 0.13, layout.arm()->upMetres));
    layout.parts.push_back(anchored(partOf(78, PartShape::Box, {0.04, 0.04, 0.05}, 0.27, 0.05, layout.arm()->upMetres)));
    ScenePhysics real;
    real.leadArm({swept(0), true});
    real.play(layout);
    double farthest = 0;
    for (int i = 1; i <= 180; ++i) {
        real.leadArm({swept(i * kPicture), true});
        real.letTimePass(kPicture);
        farthest = std::max(farthest, apart(*real.armJoints(), swept(i * kPicture)));
    }
    CHECK_MSG(farthest < 47.0 / 30 + 0.5, number(farthest));  // The goal is a thirtieth of a second behind.
    CHECK_MSG(apart(*real.armJoints(), swept(3)) < 1e-4, number(apart(*real.armJoints(), swept(3))));
    CHECK(real.motorLoads().empty());
    CHECK(length(middleOf(real.moved().at(77)) - middleOf(worldFromPart(layout.parts[layout.parts.size() - 2], layout.floorZ))) > 0.05);

    test("scene physics: while it is paused a measured arm goes on, and one with motors stands still");
    real.pause();
    CHECK(!real.armJoints());
    real.leadArm({held, false});
    CHECK(real.armJoints() && apart(*real.armJoints(), swept(3)) < 1e-4);

    test("scene physics: when the lead is suddenly somewhere else, the arm is put there and touches nothing on its way");
    ScenePhysics cut;
    cut.leadArm({swept(2), false});
    SceneLayout between = scene.layout;
    between.parts.push_back(partOf(77, PartShape::Box, {0.04, 0.04, 0.05}, 0.23, 0.13, between.arm()->upMetres));
    cut.play(between);
    for (int i = 0; i < 60; ++i) cut.letTimePass(kPicture);
    const Mat4 before = cut.moved().at(77);
    cut.leadArm({held, false});
    cut.letTimePass(kPicture);
    CHECK_MSG(apart(*cut.armJoints(), held) < 1, number(apart(*cut.armJoints(), held)));
    for (int i = 0; i < 60; ++i) cut.letTimePass(kPicture);
    CHECK(isSamePlace(cut.moved().at(77), before));
}

}

void testScenePhysics(const std::string& folder) {
    testArmInScene();
    testFalling();
    testMaterials();
    testTipping();
    testRuns();
    testStlParts(folder);
    testHollowParts(folder);
}
