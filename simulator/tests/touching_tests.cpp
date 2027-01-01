#include "touching_tests.h"

#include <array>
#include <memory>

#include "shapes.h"
#include "solids/touching.h"
#include "styles/studio/geometry.h"
#include "unit_testing.h"

namespace {
using SolidPointer = std::shared_ptr<const Solid>;

SolidPointer solidOf(const Mesh& mesh) {
    return std::make_shared<const Solid>(studio::makeWelded(mesh));
}

Mesh meshFrom(const std::vector<Triangle>& triangles) {
    Mesh mesh;
    for (const Triangle& t : triangles) {
        for (const Vec3& p : t) {
            for (const double value : {p.x, p.y, p.z, 0.0, 0.0, 0.0}) {
                mesh.vertices.push_back(static_cast<float>(value));
            }
        }
    }
    setFacetNormalsAndBounds(mesh);
    return mesh;
}

SolidPointer solidOf(const std::vector<Triangle>& triangles) {
    return solidOf(meshFrom(triangles));
}

SolidPointer boxSolid(Vec3 size) {
    return solidOf(boxTriangles(size * -0.5, size * 0.5));
}

SolidPointer cubeOf4Centimetres() { return boxSolid({0.04, 0.04, 0.04}); }
SolidPointer cubeOf4Millimetres() { return boxSolid({0.004, 0.004, 0.004}); }

Body placedAt(const SolidPointer& solid, const Mat4& place) {
    Body body;
    body.add(PlacedSolid(solid, place));
    return body;
}

Body placedAt(const SolidPointer& solid, Vec3 place) {
    return placedAt(solid, translation(place));
}

std::vector<Triangle> turnedInsideOut(std::vector<Triangle> triangles) {
    for (Triangle& t : triangles) std::swap(t[1], t[2]);
    return triangles;
}

std::vector<Triangle> joined(std::vector<Triangle> a, const std::vector<Triangle>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

std::vector<Triangle> flatRingTriangles(double innerRadius, double outerRadius, double height, int sides) {
    const auto rim = [&](int side, double radius, double z) {
        const double around = 2 * M_PI * (side % sides) / sides;
        return asFloats({radius * std::cos(around), radius * std::sin(around), z});
    };
    std::vector<Triangle> triangles;
    const auto quad = [&](Vec3 a, Vec3 b, Vec3 c, Vec3 d) {
        triangles.push_back({a, b, c});
        triangles.push_back({a, c, d});
    };
    const double low = -height / 2, high = height / 2;
    for (int i = 0; i < sides; ++i) {
        quad(rim(i, outerRadius, low), rim(i + 1, outerRadius, low), rim(i + 1, outerRadius, high),
             rim(i, outerRadius, high));
        quad(rim(i + 1, innerRadius, low), rim(i, innerRadius, low), rim(i, innerRadius, high),
             rim(i + 1, innerRadius, high));
        quad(rim(i, innerRadius, high), rim(i, outerRadius, high), rim(i + 1, outerRadius, high),
             rim(i + 1, innerRadius, high));
        quad(rim(i, outerRadius, low), rim(i, innerRadius, low), rim(i + 1, innerRadius, low),
             rim(i + 1, outerRadius, low));
    }
    return triangles;
}

SolidPointer ringSolid() { return solidOf(flatRingTriangles(0.015, 0.03, 0.01, 96)); }
SolidPointer rodSolid() { return solidOf(cylinderTriangles(0.01, 0.12, 64)); }

Mat4 anyTurn(Random& random) {
    return rotationAboutAxis(random.direction(), random.between(-M_PI, M_PI));
}

struct PlainBox {
    Vec3 size;
    Mat4 place;
};

Vec3 randomSize(Random& random, double longestMetres) {
    return {random.between(0.01, longestMetres), random.between(0.01, longestMetres),
            random.between(0.01, longestMetres)};
}

double separatingAxisGap(const PlainBox& a, const PlainBox& b) {
    const auto axis = [](const PlainBox& box, int i) {
        return turned(box.place, {i == 0 ? 1.0 : 0, i == 1 ? 1.0 : 0, i == 2 ? 1.0 : 0});
    };
    const auto reach = [&](const PlainBox& box, Vec3 along) {
        const double width = std::fabs(dot(axis(box, 0), along)) * box.size.x +
                             std::fabs(dot(axis(box, 1), along)) * box.size.y +
                             std::fabs(dot(axis(box, 2), along)) * box.size.z;
        return width / 2;
    };
    std::vector<Vec3> directions;
    for (int i = 0; i < 3; ++i) {
        directions.push_back(axis(a, i));
        directions.push_back(axis(b, i));
        for (int k = 0; k < 3; ++k) directions.push_back(cross(axis(a, i), axis(b, k)));
    }
    const double kLowest = -1e300;
    double widest = kLowest;
    for (const Vec3& direction : directions) {
        if (length(direction) < 1e-6) continue;
        const Vec3 along = normalize(direction);
        const double apart = std::fabs(dot(positionOf(a.place) - positionOf(b.place), along));
        widest = std::max(widest, apart - reach(a, along) - reach(b, along));
    }
    return widest;
}

const double kTouchingGapMetres = 2 * Solid::kDrawnInMetres;

void testTwoBoxes() {
    const SolidPointer box = cubeOf4Centimetres();

    test("touching: two boxes may touch, side by side, on top of each other, and edge to edge");
    for (const Vec3 beside : {Vec3{0.04, 0, 0}, Vec3{-0.04, 0.01, 0}, Vec3{0, 0.04, 0.02}, Vec3{0, 0, 0.04},
                              Vec3{0.013, 0.007, -0.04}, Vec3{0.04, 0.04, 0}, Vec3{0.04, 0.04, 0.04}}) {
        CHECK_MSG(!areInsideEachOther(placedAt(box, Vec3{}), placedAt(box, beside)), words(beside));
        CHECK_MSG(!areInsideEachOther(placedAt(box, beside), placedAt(box, Vec3{})), words(beside));
    }

    test("touching: boxes that go a hundredth of a millimetre and a bit into each other are found, also when all their faces line up");
    for (const Vec3 beside : {Vec3{0.03998, 0, 0}, Vec3{0.02, 0, 0}, Vec3{0, -0.03998, 0}, Vec3{0, 0, 0.03998},
                              Vec3{0, 0, 0.01}, Vec3{}, Vec3{0.03998, 0.03998, 0.03998}, Vec3{0.02, 0.02, 0}}) {
        CHECK_MSG(areInsideEachOther(placedAt(box, Vec3{}), placedAt(box, beside)), words(beside));
        CHECK_MSG(areInsideEachOther(placedAt(box, beside), placedAt(box, Vec3{})), words(beside));
    }

    test("touching: a thing wholly inside another is found, whichever of them is asked about first");
    const SolidPointer small = cubeOf4Millimetres();
    CHECK(areInsideEachOther(placedAt(box, Vec3{}), placedAt(small, Vec3{0.01, 0.002, -0.004})));
    CHECK(areInsideEachOther(placedAt(small, Vec3{0.01, 0.002, -0.004}), placedAt(box, Vec3{})));
    CHECK(!areInsideEachOther(placedAt(small, Vec3{0.03, 0.002, -0.004}), placedAt(box, Vec3{})));
}

void testHollow() {
    test("touching: a thing in the hollow of a hollow one is free, but not in its wall, also if the file has its triangles the wrong way round");
    const SolidPointer small = cubeOf4Millimetres();
    const std::vector<Triangle> hollow =
        joined(boxTriangles({-0.03, -0.03, -0.03}, {0.03, 0.03, 0.03}),
               turnedInsideOut(boxTriangles({-0.02, -0.02, -0.02}, {0.02, 0.02, 0.02})));
    for (const SolidPointer& thing : {solidOf(hollow), solidOf(turnedInsideOut(hollow))}) {
        CHECK(!areInsideEachOther(placedAt(thing, Vec3{}), placedAt(small, Vec3{0.01, 0, 0})));
        CHECK(!areInsideEachOther(placedAt(thing, Vec3{}), placedAt(small, Vec3{0.018, 0, 0})));
        CHECK(areInsideEachOther(placedAt(thing, Vec3{}), placedAt(small, Vec3{0.01802, 0, 0})));
        CHECK(areInsideEachOther(placedAt(thing, Vec3{}), placedAt(small, Vec3{0.025, 0, 0})));
        CHECK(!areInsideEachOther(placedAt(thing, Vec3{}), placedAt(small, Vec3{0.032, 0, 0})));
    }
}

void testInsideOut() {
    test("touching: a file with its triangles the wrong way round can be stood on just the same");
    const SolidPointer box = cubeOf4Centimetres();
    const SolidPointer insideOut = solidOf(turnedInsideOut(boxTriangles({-0.02, -0.02, -0.02}, {0.02, 0.02, 0.02})));
    CHECK(!areInsideEachOther(placedAt(insideOut, Vec3{}), placedAt(box, Vec3{0, 0, 0.04})));
    CHECK(!areInsideEachOther(placedAt(insideOut, Vec3{}), placedAt(insideOut, Vec3{0, 0, 0.04})));
    CHECK(areInsideEachOther(placedAt(insideOut, Vec3{}), placedAt(box, Vec3{0, 0, 0.03998})));
}

void testRodInRing() {
    test("touching: a thin rod goes through the hole of a ring, and not through the ring");
    const SolidPointer ring = ringSolid(), rod = rodSolid();
    CHECK(!areInsideEachOther(placedAt(ring, Vec3{}), placedAt(rod, Vec3{0, 0, -0.06})));
    CHECK(!areInsideEachOther(placedAt(ring, Vec3{}), placedAt(rod, Vec3{0.0049, 0, -0.06})));
    CHECK(areInsideEachOther(placedAt(ring, Vec3{}), placedAt(rod, Vec3{0.0053, 0, -0.06})));
    CHECK(areInsideEachOther(placedAt(ring, Vec3{}), placedAt(rod, Vec3{0.0225, 0, -0.06})));
}

void testFlatSheet() {
    test("touching: a flat sheet has no inside, but nothing goes through it");
    const SolidPointer small = cubeOf4Millimetres();
    const SolidPointer sheet =
        solidOf(std::vector<Triangle>{{Vec3{-0.05, -0.05, 0}, Vec3{0.05, -0.05, 0}, Vec3{0.05, 0.05, 0}},
                                      {Vec3{-0.05, -0.05, 0}, Vec3{0.05, 0.05, 0}, Vec3{-0.05, 0.05, 0}}});
    CHECK(!areInsideEachOther(placedAt(sheet, Vec3{}), placedAt(small, Vec3{0, 0, 0.003})));
    CHECK(!areInsideEachOther(placedAt(sheet, Vec3{}), placedAt(small, Vec3{0, 0, 0.002})));
    CHECK(areInsideEachOther(placedAt(sheet, Vec3{}), placedAt(small, Vec3{0, 0, 0.0019})));
}

void testRandomBoxes() {
    test("touching: for 4,000 pairs of boxes at any angle the answer is that of the exact rule for boxes");
    Random random(5);
    int inside = 0, unsure = 0;
    for (int i = 0; i < 4000; ++i) {
        PlainBox a{randomSize(random, 0.1), anyTurn(random)};
        PlainBox b{randomSize(random, 0.1),
                   translation(random.direction() * random.between(0, 0.12)) * anyTurn(random)};
        const double gap = separatingAxisGap(a, b);
        if (gap < 0 && gap > -4 * kTouchingGapMetres) {
            ++unsure;
            continue;
        }
        const bool found = areInsideEachOther(placedAt(boxSolid(a.size), a.place), placedAt(boxSolid(b.size), b.place));
        CHECK_MSG(found == (gap < 0), "pair " + std::to_string(i) + ", gap " + number(gap));
        inside += found;
    }
    CHECK_MSG(inside > 1000 && inside < 3500 && unsure < 40,
              std::to_string(inside) + " inside, " + std::to_string(unsure) + " unsure");
}

void testStretch() {
    test("touching: a stretched solid is where the stretched mesh is");
    const SolidPointer unit = solidOf(boxTriangles({-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}));
    const auto stretched = std::make_shared<const Solid>(*unit, Vec3{0.02, 0.1, 0.06});
    const SolidPointer box = cubeOf4Centimetres();
    CHECK_VEC(stretched->high(), (Vec3{0.01, 0.05, 0.03}), 0.00005);
    CHECK(stretched->high().x < 0.01 && stretched->high().y < 0.05 && stretched->high().z < 0.03);
    CHECK(!areInsideEachOther(placedAt(stretched, Vec3{}), placedAt(box, Vec3{0.03, 0, 0})));
    CHECK(areInsideEachOther(placedAt(stretched, Vec3{}), placedAt(box, Vec3{0.02997, 0, 0})));
    CHECK(!areInsideEachOther(placedAt(stretched, Vec3{}), placedAt(box, Vec3{0, 0.07, 0})));
    CHECK(areInsideEachOther(placedAt(stretched, Vec3{}), placedAt(box, Vec3{0, 0.0698, 0})));
}

void testMovingBoxes() {
    const SolidPointer box = cubeOf4Centimetres();

    test("moving: a box stops where it meets another, and is told the way straight out of its side");
    const Body still = placedAt(box, Vec3{0.1, 0.01, 0});
    const std::optional<Contact> contact = firstContact(placedAt(box, Vec3{}), {0.2, 0, 0}, still);
    CHECK(contact.has_value());
    if (contact) {
        CHECK_NEAR(contact->shareOfWay * 0.2, 0.06 + kTouchingGapMetres, 1e-7);
        CHECK_VEC(contact->away, (Vec3{-1, 0, 0}), 1e-6);
    }
    CHECK(!firstContact(placedAt(box, Vec3{}), {0.05, 0, 0}, still));
    CHECK(!firstContact(placedAt(box, Vec3{}), {-0.2, 0, 0}, still));
    CHECK(!firstContact(placedAt(box, Vec3{}), {0, 0.2, 0}, still));

    test("moving: a box that stands on another slides along it, and does not go down into it");
    const Body top = placedAt(box, Vec3{0.01, 0, 0.04});
    const Body under = placedAt(box, Vec3{});
    CHECK(!firstContact(top, {0.3, 0.1, 0}, under));
    CHECK(!firstContact(top, {0, 0, 0.1}, under));
    const std::optional<Contact> down = firstContact(top, {0, 0, -0.01}, under);
    CHECK(down.has_value());
    if (down) {
        CHECK_NEAR(down->shareOfWay * 0.01, kTouchingGapMetres, 1e-7);
        CHECK_VEC(down->away, (Vec3{0, 0, 1}), 1e-6);
    }
}

void testRodMovingThroughRing() {
    test("moving: a rod goes down through a ring, and stops on it beside the hole");
    const SolidPointer ring = ringSolid(), rod = rodSolid();
    CHECK(!firstContact(placedAt(rod, Vec3{0, 0.002, 0.05}), {0, 0, -0.3}, placedAt(ring, Vec3{})));
    const std::optional<Contact> onRing =
        firstContact(placedAt(rod, Vec3{0.02, 0, 0.05}), {0, 0, -0.3}, placedAt(ring, Vec3{}));
    CHECK(onRing.has_value());
    if (onRing) {
        CHECK_NEAR(onRing->shareOfWay * 0.3, 0.045 + kTouchingGapMetres, 1e-6);
        CHECK_VEC(onRing->away, (Vec3{0, 0, 1}), 1e-6);
    }
}

void testRandomMoves() {
    test("moving: for 3,000 pairs of boxes at any angle the way ends where the exact rule for boxes says they meet");
    Random random(11);
    int met = 0;
    for (int i = 0; i < 3000; ++i) {
        const PlainBox a{randomSize(random, 0.08), anyTurn(random)};
        const PlainBox b{randomSize(random, 0.08),
                         translation(random.direction() * random.between(0.06, 0.2)) * anyTurn(random)};
        if (separatingAxisGap(a, b) < 0.0001) continue;
        const Vec3 toOther = positionOf(b.place) - positionOf(a.place);
        const Vec3 way = toOther * random.between(0.3, 2) + random.direction() * random.between(0, 0.08);
        const auto gapAt = [&](double share) {
            return separatingAxisGap({a.size, translation(way * share) * a.place}, b);
        };
        const std::optional<Contact> first =
            firstContact(placedAt(boxSolid(a.size), a.place), way, placedAt(boxSolid(b.size), b.place));
        const double end = first ? first->shareOfWay : 1;
        double narrowest = gapAt(0);
        for (int k = 1; k <= 200; ++k) narrowest = std::min(narrowest, gapAt(end * k / 200));
        CHECK_MSG(narrowest > -2 * kTouchingGapMetres, "pair " + std::to_string(i) + ", " + number(narrowest));
        if (!first) continue;
        ++met;
        CHECK_MSG(std::fabs(gapAt(end)) < 2 * kTouchingGapMetres,
                  "pair " + std::to_string(i) + ", " + number(gapAt(end)));
        CHECK_NEAR(length(first->away), 1, 1e-9);
        CHECK(dot(first->away, way) < 0);
        CHECK_MSG(separatingAxisGap({a.size, translation(way * end + first->away * 0.001) * a.place}, b) > 0.0005,
                  "pair " + std::to_string(i) + ": the way out does not lead out");
    }
    CHECK_MSG(met > 1000, std::to_string(met));
}

void testMetresUntilPast() {
    test("moving: how far a thing has to go until it is past another");
    const SolidPointer box = cubeOf4Centimetres();
    CHECK_NEAR(metresUntilPast(placedAt(box, Vec3{0.01, 0, 0}), placedAt(box, Vec3{}), {1, 0, 0}), 0.03, 0.00002);
    CHECK_NEAR(metresUntilPast(placedAt(box, Vec3{0.01, 0, 0}), placedAt(box, Vec3{}), {-1, 0, 0}), 0.05, 0.00002);
    CHECK_NEAR(metresUntilPast(placedAt(box, Vec3{0.01, 0, 0}), placedAt(box, Vec3{}), {0, 0, 1}), 0.04, 0.00002);
    CHECK(metresUntilPast(placedAt(box, Vec3{0.05, 0, 0}), placedAt(box, Vec3{}), {1, 0, 0}) == 0);
    CHECK(metresUntilPast(placedAt(box, Vec3{0.05, 0, 0}), placedAt(box, Vec3{}), {0, 0, 1}) == 0);
}

struct BigBalls {
    SolidPointer ball = solidOf(makeSphere(0.05, 354));
    Mat4 turn = rotationAboutAxis({0.3, 0.5, 0.8}, 0.7);
    Vec3 toward = normalize({0.6, 0.64, 0.48});

    Body first() const { return placedAt(ball, Vec3{}); }
    Body second(double apart) const { return placedAt(ball, translation(toward * apart) * turn); }
    std::optional<Contact> meeting() const { return firstContact(second(0.12), toward * -0.05, first()); }
    std::optional<Contact> sliding() const { return firstContact(second(0.1), {0.0128, -0.012, 0}, first()); }
};

void testBigOnes() {
    test("touching: two balls with half a million triangles each are checked like small ones");
    const BigBalls balls;
    CHECK_MSG(balls.ball->triangleCount() > 490000, std::to_string(balls.ball->triangleCount()));
    CHECK(!areInsideEachOther(balls.first(), balls.second(0.1001)));
    CHECK(!areInsideEachOther(balls.first(), balls.second(0.1)));
    CHECK(areInsideEachOther(balls.first(), balls.second(0.0995)));
    CHECK(balls.meeting().has_value());
}

}

void testTouching(const std::string&) {
    testTwoBoxes();
    testHollow();
    testInsideOut();
    testRodInRing();
    testFlatSheet();
    testRandomBoxes();
    testStretch();
    testMovingBoxes();
    testRodMovingThroughRing();
    testRandomMoves();
    testMetresUntilPast();
    testBigOnes();
}

void testSpeedOfTouching() {
    test("speed: two balls with half a million triangles each are quick to check, also while they touch");
    const BigBalls balls;
    const auto time = [](const std::function<void()>& work) {
        const int kTimes = 20;
        const auto begin = std::chrono::steady_clock::now();
        for (int i = 0; i < kTimes; ++i) work();
        return secondsSince(begin) / kTimes * 1000;
    };
    const double apart = time([&] { areInsideEachOther(balls.first(), balls.second(0.1001)); });
    const double touching = time([&] { areInsideEachOther(balls.first(), balls.second(0.1)); });
    const double inside = time([&] { areInsideEachOther(balls.first(), balls.second(0.0995)); });
    const double meeting = time([&] { balls.meeting(); });
    const double sliding = time([&] { balls.sliding(); });
    std::printf("      apart %.3f, touching %.3f, inside %.3f, meeting %.3f, sliding %.3f ms\n",
                apart, touching, inside, meeting, sliding);
    for (const double milliseconds : {apart, touching, inside, meeting, sliding}) {
        CHECK_MSG(milliseconds < 30, number(milliseconds));
    }
}
