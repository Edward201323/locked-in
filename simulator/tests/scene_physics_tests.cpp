#include "scene_physics_tests.h"

#include "app/scene_physics.h"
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

}

void testScenePhysics(const std::string&) {
    testFalling();
    testMaterials();
    testTipping();
    testRuns();
}
