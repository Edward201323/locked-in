#include "hollow_tests.h"

#include <atomic>

#include "physics/convex_pieces.h"
#include "unit_testing.h"

namespace {

using namespace physics;

struct Block {
    Vec3 low, high;
};

double wayTo(const Block& block, Vec3 p) {
    const Vec3 middle = (block.low + block.high) * 0.5, half = (block.high - block.low) * 0.5;
    const Vec3 beyond{std::fabs(p.x - middle.x) - half.x, std::fabs(p.y - middle.y) - half.y, std::fabs(p.z - middle.z) - half.z};
    const double outside = length(maxPerAxis(beyond, {}));
    return outside > 0 ? outside : std::max({beyond.x, beyond.y, beyond.z});
}

// A mesh, and how far a point is from what is solid of it by formula. Less than 0 inside. In millimetres.
struct Solid {
    std::vector<Triangle> triangles;
    std::function<double(Vec3)> wayTo;
};

Solid ofBlocks(const std::vector<Triangle>& triangles, const std::vector<Block>& blocks) {
    return {triangles, [blocks](Vec3 p) {
        double least = 1e9;
        for (const Block& block : blocks) least = std::min(least, wayTo(block, p));
        return least;
    }};
}

// Every block is a ring here: x is how far it is from the axis.
Solid ofRings(const std::vector<std::pair<double, double>>& line, int sides, const std::vector<Block>& rings) {
    const Solid cut = ofBlocks({}, rings);
    return {turnedRound(line, sides), [cut](Vec3 p) { return cut.wayTo({std::hypot(p.x, p.y), 0, p.z}); }};
}

// What stands on an outline that goes round to the left, `deep` along y, with triangles between the corners given.
std::vector<Triangle> pulledAlongY(const std::vector<std::pair<double, double>>& outline, double deep, const std::vector<std::array<int, 3>>& faces) {
    std::vector<Triangle> triangles;
    const auto at = [&](size_t i, double y) { return Vec3{outline[i % outline.size()].first, y, outline[i % outline.size()].second}; };
    for (size_t i = 0; i < outline.size(); ++i) {
        triangles.push_back({at(i, 0), at(i + 1, 0), at(i + 1, deep)});
        triangles.push_back({at(i, 0), at(i + 1, deep), at(i, deep)});
    }
    for (const auto& [a, b, c] : faces) {
        triangles.push_back({at(a, deep), at(b, deep), at(c, deep)});
        triangles.push_back({at(a, 0), at(c, 0), at(b, 0)});
    }
    for (Triangle& t : triangles) std::swap(t[1], t[2]);  // With y going away from who looks, left and right change places.
    return triangles;
}

const double kDeep = 30;
Solid anL() {
    return ofBlocks(pulledAlongY({{0, 0}, {80, 0}, {80, 20}, {20, 20}, {20, 80}, {0, 80}}, kDeep, {{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 5}}),
                    {{{0, 0, 0}, {80, kDeep, 20}}, {{0, 0, 0}, {20, kDeep, 80}}});
}
Solid aU() {
    return ofBlocks(pulledAlongY({{0, 0}, {80, 0}, {80, 50}, {65, 50}, {65, 10}, {15, 10}, {15, 50}, {0, 50}}, kDeep,
                                 {{0, 1, 4}, {0, 4, 5}, {1, 2, 3}, {1, 3, 4}, {0, 5, 6}, {0, 6, 7}}),
                    {{{0, 0, 0}, {80, kDeep, 10}}, {{0, 0, 0}, {15, kDeep, 50}}, {{65, 0, 0}, {80, kDeep, 50}}});
}
Solid aRing() { return ofRings({{12, 0}, {20, 0}, {20, 10}, {12, 10}}, 64, {{{12, -1, 0}, {20, 1, 10}}}); }
Solid aCup() {
    return ofRings({{0, 0}, {35, 0}, {35, 80}, {32.5, 80}, {32.5, 3}, {0, 3}}, 64,
                   {{{0, -1, 0}, {35, 1, 3}}, {{32.5, -1, 0}, {35, 1, 80}}});
}
Solid aBowl() {
    const double kOuter = 50, kWall = 3;
    const int kSteps = 24;
    std::vector<std::pair<double, double>> line;
    for (int i = 0; i <= kSteps; ++i) line.push_back({kOuter * std::sin(M_PI / 2 * i / kSteps), -kOuter * std::cos(M_PI / 2 * i / kSteps)});
    for (int i = kSteps; i >= 0; --i) {
        line.push_back({(kOuter - kWall) * std::sin(M_PI / 2 * i / kSteps), -(kOuter - kWall) * std::cos(M_PI / 2 * i / kSteps)});
    }
    line.front().second = -kOuter, line.back().first = line.front().first = 0;
    line[kSteps].second = line[kSteps + 1].second = 0;
    return {turnedRound(line, 48), [=](Vec3 p) {
        const double far = length(p);
        if (p.z <= 0) return std::max(far - kOuter, kOuter - kWall - far);
        return std::hypot(p.z, std::max({std::hypot(p.x, p.y) - kOuter, kOuter - kWall - std::hypot(p.x, p.y), 0.0}));
    }};
}

struct Surface {
    std::vector<Vec3> points;  // In metres. Each place is there once.
    std::vector<uint32_t> corners;
};

Surface surfaceOf(const std::vector<Triangle>& triangles, Quat turn = {}) {
    Surface mesh;
    std::map<std::array<double, 3>, uint32_t> known;
    for (const Triangle& t : triangles) {
        for (const Vec3 corner : t) {
            const auto [place, isNew] = known.try_emplace({corner.x, corner.y, corner.z}, static_cast<uint32_t>(mesh.points.size()));
            if (isNew) mesh.points.push_back(mat3Of(turn) * corner * 0.001);
            mesh.corners.push_back(place->second);
        }
    }
    return mesh;
}

ConvexPieces cut(const Surface& mesh) {
    const std::atomic<bool> isCalledOff{false};
    return convexPiecesOf(mesh.points, mesh.corners, isCalledOff);
}

bool isIn(const Hull& hull, Vec3 metres) {
    return std::all_of(hull.sides.begin(), hull.sides.end(), [&](const Plane& side) { return dot(side.normal, metres - hull.middle) <= side.offset; });
}

struct Misses {
    double farthestOutside = 0;  // Of a point that a piece holds, from what is solid.
    double deepestLeftOut = 0;   // Of a solid point that no piece holds, from the surface.
};

Misses missesOf(const ConvexPieces& pieces, const Solid& solid) {
    const int kPoints = 200000;
    Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
    for (const Triangle& t : solid.triangles) {
        for (const Vec3 corner : t) low = minPerAxis(low, corner), high = maxPerAxis(high, corner);
    }
    Random random(3);
    Misses misses;
    for (int i = 0; i < kPoints; ++i) {
        const Vec3 p{random.between(low.x, high.x), random.between(low.y, high.y), random.between(low.z, high.z)};
        const double way = solid.wayTo(p);
        const bool isHeld = std::any_of(pieces.hulls.begin(), pieces.hulls.end(), [&](const Hull& hull) { return isIn(hull, p * 0.001); });
        if (isHeld) misses.farthestOutside = std::max(misses.farthestOutside, way);
        if (!isHeld) misses.deepestLeftOut = std::max(misses.deepestLeftOut, -way);
    }
    return misses;
}

}

void testPieces() {
    test("pieces: an L is cut into two and a U into three, which are exact, however it is turned");
    for (const Quat turn : {Quat{}, turnAlong({0.3, -0.9, 0.5})}) {
        for (const auto& [solid, count] : {std::pair<Solid, size_t>{anL(), 2}, std::pair<Solid, size_t>{aU(), 3}}) {
            const ConvexPieces pieces = cut(surfaceOf(solid.triangles, turn));
            CHECK_MSG(pieces.hulls.size() == count, number(pieces.hulls.size()));
            CHECK_MSG(pieces.farthestOff < 1e-6, number(pieces.farthestOff));
        }
    }
    for (const Solid& solid : {anL(), aU()}) {
        const Misses misses = missesOf(cut(surfaceOf(solid.triangles)), solid);
        CHECK_MSG(misses.farthestOutside < 0.001 && misses.deepestLeftOut < 0.001,
                  number(misses.farthestOutside) + " " + number(misses.deepestLeftOut));
    }

    test("pieces: what is convex stays in one piece, with the same hull as ever");
    for (const std::vector<Triangle>& convex : {boxTriangles({0, 0, 0}, {40, 30, 20}), ballTriangles(20, 24, 48), cylinderTriangles(20, 60, 64)}) {
        const Surface mesh = surfaceOf(convex, turnAlong({0.4, 0.2, -0.7}));
        const ConvexPieces pieces = cut(mesh);
        const Hull hull = hullAround(mesh.points);
        CHECK_MSG(pieces.hulls.size() == 1 && pieces.hulls[0].sides.size() == hull.sides.size(), number(pieces.hulls.size()));
        CHECK(length(pieces.hulls[0].middle - hull.middle) == 0);
        for (size_t i = 0; i < std::min(hull.sides.size(), pieces.hulls[0].sides.size()); ++i) {
            const Plane &one = hull.sides[i], &other = pieces.hulls[0].sides[i];
            CHECK(length(one.normal - other.normal) == 0 && one.offset == other.offset);
        }
    }

    test("pieces: those of a ring and of a cup leave the hollow free, and hold all that is solid");
    for (const Solid& solid : {aRing(), aCup()}) {
        const ConvexPieces pieces = cut(surfaceOf(solid.triangles));
        CHECK_MSG(pieces.hulls.size() <= 40, number(pieces.hulls.size()));
        CHECK_MSG(pieces.farthestOff < 0.0003, number(pieces.farthestOff));
        const Misses misses = missesOf(pieces, solid);
        const double kFlatSides = 0.05;  // The mesh is not quite round either.
        CHECK_MSG(misses.farthestOutside < pieces.farthestOff * 1000 + kFlatSides, number(misses.farthestOutside));
        CHECK_MSG(misses.deepestLeftOut < kFlatSides, number(misses.deepestLeftOut));
    }

    test("pieces: a bowl would need more than 40, so it gets 40, and how far off they are is true");
    const ConvexPieces ofBowl = cut(surfaceOf(aBowl().triangles));
    CHECK_MSG(ofBowl.hulls.size() == 40, number(ofBowl.hulls.size()));
    const Misses misses = missesOf(ofBowl, aBowl());
    // A 40th of its inside is a patch of 20 by 20 mm, and the flat side of a piece is 47 * (1 - cos(14 / 47)) mm off there.
    const double kBestPossible = 0.0021, kFlatSides = 2 * 50 * (1 - std::cos(M_PI / 48));
    CHECK_MSG(ofBowl.farthestOff < 1.6 * kBestPossible, number(ofBowl.farthestOff));
    CHECK_NEAR(misses.farthestOutside, ofBowl.farthestOff * 1000, 0.3);
    CHECK_MSG(misses.deepestLeftOut < kFlatSides, number(misses.deepestLeftOut));

    test("pieces: when it is called off, it ends at once");
    const std::atomic<bool> isCalledOff{true};
    const Surface mesh = surfaceOf(aCup().triangles);
    const auto start = std::chrono::steady_clock::now();
    convexPiecesOf(mesh.points, mesh.corners, isCalledOff);
    CHECK_MSG(secondsSince(start) < 0.05, number(secondsSince(start)));
}
