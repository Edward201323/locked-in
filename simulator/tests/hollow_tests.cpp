#include "hollow_tests.h"

#include <atomic>
#include <future>

#include "materials.h"
#include "physics/convex_pieces.h"
#include "physics/hollow.h"
#include "unit_testing.h"

namespace {

using namespace physics;
using physics::Material;

const double kMetresPerMillimetre = 0.001, kMillimetresPerMetre = 1000;

struct Block {
    Vec3 low, high;
};

double signedDistance(const Block& block, Vec3 p) {
    const Vec3 middle = (block.low + block.high) * 0.5, half = (block.high - block.low) * 0.5;
    const Vec3 beyond{std::fabs(p.x - middle.x) - half.x, std::fabs(p.y - middle.y) - half.y,
                      std::fabs(p.z - middle.z) - half.z};
    const double outside = length(maxPerAxis(beyond, {}));
    return outside > 0 ? outside : std::max({beyond.x, beyond.y, beyond.z});
}

using Outline = std::vector<std::pair<double, double>>;

struct Solid {
    std::vector<Triangle> triangles;
    std::function<double(Vec3)> signedDistance;
};

Solid solidOfBlocks(const std::vector<Triangle>& triangles, const std::vector<Block>& blocks) {
    return {triangles, [blocks](Vec3 p) {
        double least = 1e9;
        for (const Block& block : blocks) least = std::min(least, signedDistance(block, p));
        return least;
    }};
}

Solid solidOfRings(const Outline& outline, int sides, const std::vector<Block>& rings) {
    const Solid crossSection = solidOfBlocks({}, rings);
    return {turnedRound(outline, sides), [crossSection](Vec3 p) {
        const double fromAxis = std::hypot(p.x, p.y);
        return crossSection.signedDistance({fromAxis, 0, p.z});
    }};
}

std::vector<Triangle> extrudedAlongY(const Outline& outline, double depth,
                                     const std::vector<std::array<int, 3>>& faces) {
    std::vector<Triangle> triangles;
    const auto at = [&](size_t i, double y) {
        const auto& [x, z] = outline[i % outline.size()];
        return Vec3{x, y, z};
    };
    for (size_t i = 0; i < outline.size(); ++i) {
        triangles.push_back({at(i, 0), at(i + 1, 0), at(i + 1, depth)});
        triangles.push_back({at(i, 0), at(i + 1, depth), at(i, depth)});
    }
    for (const auto& [a, b, c] : faces) {
        triangles.push_back({at(a, depth), at(b, depth), at(c, depth)});
        triangles.push_back({at(a, 0), at(c, 0), at(b, 0)});
    }
    for (Triangle& facingInward : triangles) std::swap(facingInward[1], facingInward[2]);
    return triangles;
}

const double kDepth = 30;

Solid lShape() {
    const Outline outline{{0, 0}, {80, 0}, {80, 20}, {20, 20}, {20, 80}, {0, 80}};
    return solidOfBlocks(extrudedAlongY(outline, kDepth, {{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 5}}),
                         {{{0, 0, 0}, {80, kDepth, 20}}, {{0, 0, 0}, {20, kDepth, 80}}});
}

Solid uShape() {
    const Outline outline{{0, 0}, {80, 0}, {80, 50}, {65, 50}, {65, 10}, {15, 10}, {15, 50}, {0, 50}};
    return solidOfBlocks(
        extrudedAlongY(outline, kDepth, {{0, 1, 4}, {0, 4, 5}, {1, 2, 3}, {1, 3, 4}, {0, 5, 6}, {0, 6, 7}}),
        {{{0, 0, 0}, {80, kDepth, 10}}, {{0, 0, 0}, {15, kDepth, 50}}, {{65, 0, 0}, {80, kDepth, 50}}});
}

Solid ringShape() {
    return solidOfRings({{12, 0}, {20, 0}, {20, 10}, {12, 10}}, 64, {{{12, -1, 0}, {20, 1, 10}}});
}

Solid cupShape() {
    return solidOfRings({{0, 0}, {35, 0}, {35, 80}, {32.5, 80}, {32.5, 3}, {0, 3}}, 64,
                        {{{0, -1, 0}, {35, 1, 3}}, {{32.5, -1, 0}, {35, 1, 80}}});
}

const double kBowlRadius = 50;
const int kBowlSides = 48;

Solid bowlShape() {
    const double kWall = 3, kInnerRadius = kBowlRadius - kWall;
    const int kSteps = 24;
    Outline outline;
    const auto addPoint = [&](double radius, int step) {
        const double angle = M_PI / 2 * step / kSteps;
        outline.push_back({radius * std::sin(angle), -radius * std::cos(angle)});
    };
    for (int i = 0; i <= kSteps; ++i) addPoint(kBowlRadius, i);
    for (int i = kSteps; i >= 0; --i) addPoint(kInnerRadius, i);
    outline.front() = {0, -kBowlRadius};
    outline.back().first = 0;
    outline[kSteps].second = outline[kSteps + 1].second = 0;
    return {turnedRound(outline, kBowlSides), [=](Vec3 p) {
        const double fromCentre = length(p), fromAxis = std::hypot(p.x, p.y);
        if (p.z <= 0) return std::max(fromCentre - kBowlRadius, kInnerRadius - fromCentre);
        return std::hypot(p.z, std::max({fromAxis - kBowlRadius, kInnerRadius - fromAxis, 0.0}));
    }};
}

struct Surface {
    std::vector<Vec3> pointsInMetres;
    std::vector<uint32_t> corners;
};

Surface surfaceOf(const std::vector<Triangle>& triangles, Quat turn = {}) {
    Surface mesh;
    std::map<std::array<double, 3>, uint32_t> indexOfPlace;
    for (const Triangle& t : triangles) {
        for (const Vec3 corner : t) {
            const auto nextIndex = static_cast<uint32_t>(mesh.pointsInMetres.size());
            const auto [place, isNew] = indexOfPlace.try_emplace({corner.x, corner.y, corner.z}, nextIndex);
            if (isNew) mesh.pointsInMetres.push_back(mat3Of(turn) * corner * kMetresPerMillimetre);
            mesh.corners.push_back(place->second);
        }
    }
    return mesh;
}

ConvexPieces cutIntoPieces(const Surface& mesh) {
    const std::atomic<bool> isCancelled{false};
    return convexPiecesOf(mesh.pointsInMetres, mesh.corners, isCancelled);
}

bool isInside(const Hull& hull, Vec3 metres) {
    return std::all_of(hull.sides.begin(), hull.sides.end(), [&](const Plane& side) {
        return dot(side.normal, metres - hull.middle) <= side.offset;
    });
}

struct Misses {
    double millimetresOutside = 0;
    double millimetresLeftOut = 0;
};

Misses missesOf(const ConvexPieces& pieces, const Solid& solid) {
    const int kPoints = 200000;
    Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
    for (const Triangle& t : solid.triangles) {
        for (const Vec3 corner : t) {
            low = minPerAxis(low, corner);
            high = maxPerAxis(high, corner);
        }
    }
    Random random(3);
    Misses misses;
    for (int i = 0; i < kPoints; ++i) {
        const Vec3 p{random.between(low.x, high.x), random.between(low.y, high.y), random.between(low.z, high.z)};
        const double distance = solid.signedDistance(p);
        const bool isHeld = std::any_of(pieces.hulls.begin(), pieces.hulls.end(), [&](const Hull& hull) {
            return isInside(hull, p * kMetresPerMillimetre);
        });
        if (isHeld) misses.millimetresOutside = std::max(misses.millimetresOutside, distance);
        if (!isHeld) misses.millimetresLeftOut = std::max(misses.millimetresLeftOut, -distance);
    }
    return misses;
}

void testBlocksAreCutExactly() {
    test("pieces: an L is cut into two and a U into three, which are exact, however it is turned");
    for (const Quat turn : {Quat{}, turnAlong({0.3, -0.9, 0.5})}) {
        for (const auto& [solid, count] :
             {std::pair<Solid, size_t>{lShape(), 2}, std::pair<Solid, size_t>{uShape(), 3}}) {
            const ConvexPieces pieces = cutIntoPieces(surfaceOf(solid.triangles, turn));
            CHECK_MSG(pieces.hulls.size() == count, number(pieces.hulls.size()));
            CHECK_MSG(pieces.maxDeviationMetres < 1e-6, number(pieces.maxDeviationMetres));
        }
    }
    for (const Solid& solid : {lShape(), uShape()}) {
        const Misses misses = missesOf(cutIntoPieces(surfaceOf(solid.triangles)), solid);
        CHECK_MSG(misses.millimetresOutside < 0.001 && misses.millimetresLeftOut < 0.001,
                  number(misses.millimetresOutside) + " " + number(misses.millimetresLeftOut));
    }
}

void testConvexStaysWhole() {
    test("pieces: what is convex stays in one piece, with the same hull as ever");
    for (const std::vector<Triangle>& convex :
         {boxTriangles({0, 0, 0}, {40, 30, 20}), ballTriangles(20, 24, 48), cylinderTriangles(20, 60, 64)}) {
        const Surface mesh = surfaceOf(convex, turnAlong({0.4, 0.2, -0.7}));
        const ConvexPieces pieces = cutIntoPieces(mesh);
        const Hull hull = hullAround(mesh.pointsInMetres);
        CHECK_MSG(pieces.hulls.size() == 1 && pieces.hulls[0].sides.size() == hull.sides.size(),
                  number(pieces.hulls.size()));
        CHECK(length(pieces.hulls[0].middle - hull.middle) == 0);
        for (size_t i = 0; i < std::min(hull.sides.size(), pieces.hulls[0].sides.size()); ++i) {
            const Plane &one = hull.sides[i], &other = pieces.hulls[0].sides[i];
            CHECK(length(one.normal - other.normal) == 0 && one.offset == other.offset);
        }
    }
}

void testHollowsStayFree() {
    test("pieces: those of a ring and of a cup leave the hollow free, and hold all that is solid");
    for (const Solid& solid : {ringShape(), cupShape()}) {
        const ConvexPieces pieces = cutIntoPieces(surfaceOf(solid.triangles));
        CHECK_MSG(pieces.hulls.size() <= 40, number(pieces.hulls.size()));
        CHECK_MSG(pieces.maxDeviationMetres < 0.0003, number(pieces.maxDeviationMetres));
        const Misses misses = missesOf(pieces, solid);
        const double kOffRoundOfMesh = 0.05;
        CHECK_MSG(misses.millimetresOutside < pieces.maxDeviationMetres * kMillimetresPerMetre + kOffRoundOfMesh,
                  number(misses.millimetresOutside));
        CHECK_MSG(misses.millimetresLeftOut < kOffRoundOfMesh, number(misses.millimetresLeftOut));
    }
}

void testBowlGetsMostPieces() {
    test("pieces: a bowl would need more than 40, so it gets 40, and how far off they are is true");
    const ConvexPieces ofBowl = cutIntoPieces(surfaceOf(bowlShape().triangles));
    CHECK_MSG(ofBowl.hulls.size() == 40, number(ofBowl.hulls.size()));
    const Misses misses = missesOf(ofBowl, bowlShape());
    const double kBestPossibleWith40Pieces = 0.0021;
    const double kOffRoundOfMesh = 2 * kBowlRadius * (1 - std::cos(M_PI / kBowlSides));
    CHECK_MSG(ofBowl.maxDeviationMetres < 1.6 * kBestPossibleWith40Pieces, number(ofBowl.maxDeviationMetres));
    CHECK_NEAR(misses.millimetresOutside, ofBowl.maxDeviationMetres * kMillimetresPerMetre, 0.3);
    CHECK_MSG(misses.millimetresLeftOut < kOffRoundOfMesh, number(misses.millimetresLeftOut));
}

void testCallingOff() {
    test("pieces: when it is called off, it ends at once");
    const std::atomic<bool> isCancelled{true};
    const Surface mesh = surfaceOf(cupShape().triangles);
    const auto start = std::chrono::steady_clock::now();
    convexPiecesOf(mesh.pointsInMetres, mesh.corners, isCancelled);
    CHECK_MSG(secondsSince(start) < 0.05, number(secondsSince(start)));
}

void testCallingOffInTheMiddle() {
    test("pieces: when it is called off in the middle, it ends soon, also with many triangles in one place");
    const Surface once = surfaceOf(lShape().triangles);
    Surface mesh{once.pointsInMetres, {}};
    for (int i = 0; i < 2000; ++i) mesh.corners.insert(mesh.corners.end(), once.corners.begin(), once.corners.end());
    for (const double secondsBefore : {0.0, 0.3, 1.0, 2.5}) {
        std::atomic<bool> isCancelled{false};
        std::future<void> work = std::async(std::launch::async, [&] { convexPiecesOf(mesh.pointsInMetres, mesh.corners, isCancelled); });
        const bool wasDone = work.wait_for(std::chrono::duration<double>(secondsBefore)) == std::future_status::ready;
        CHECK_MSG(!wasDone, "it was done before " + number(secondsBefore) + " s, so nothing was called off");
        const auto start = std::chrono::steady_clock::now();
        isCancelled = true;
        work.wait();
        CHECK_MSG(secondsSince(start) < 0.5, "after " + number(secondsBefore) + " s: " + number(secondsSince(start)));
    }
}

}

void testPieces() {
    testBlocksAreCutExactly();
    testConvexStaysWhole();
    testHollowsStayFree();
    testBowlGetsMostPieces();
    testCallingOff();
    testCallingOffInTheMiddle();
}

namespace {

struct Vessel {
    bool isCup;
    Vec3 size;
    double wall;

    BodyPlan plan(const Material& material) const {
        return isCup ? cup(size, wall, material) : bin(size, wall, material);
    }
    std::string name() const { return std::string(isCup ? "cup" : "bin") + " of " + words(size); }
    bool isWithinOutline(Vec3 p, Vec3 sides) const {
        const Vec3 share{2 * p.x / sides.x, 2 * p.y / sides.y, 0};
        const double shareOutward = isCup ? length(share) : std::max(std::fabs(share.x), std::fabs(share.y));
        return shareOutward < 1 && std::fabs(p.z) < sides.z / 2;
    }
    Vec3 inside() const { return {size.x - 2 * wall, size.y - 2 * wall, size.z - wall}; }
    bool isInHollow(Vec3 p) const { return isWithinOutline(p - Vec3{0, 0, wall / 2}, inside()); }
    bool isSolid(Vec3 p) const { return isWithinOutline(p, size) && !isInHollow(p); }
};

const Vessel kCup{true, {0.07, 0.07, 0.07}, 0.0025}, kBin{false, {0.12, 0.09, 0.05}, 0.0025};

int addFloor(World& world) { return world.add(bodyOf(floorBelow(), {}, physicsOf(kTableTop), Motion::Still)); }

int addBall(World& world, double across, Vec3 at, Vec3 velocity = {}, const PartMaterial& material = kPlastic) {
    BodyPlan plan = bodyOf(ball({across, across, across}), {at, {}}, physicsOf(material));
    plan.velocity = velocity;
    return world.add(plan);
}

Vec3 placeIn(const World& world, int vessel, int thing) {
    return (inverseOf(world.pose(vessel)) * world.pose(thing)).position;
}

bool isInPiece(const Piece& piece, Vec3 p) {
    const Vec3 at = p - piece.pose.position;
    const Shape& shape = *piece.shape;
    if (shape.kind == Shape::Kind::Cylinder) {
        return std::hypot(at.x / shape.half.x, at.y / shape.half.y) < 1 && std::fabs(at.z) < shape.half.z;
    }
    return std::all_of(shape.faces.begin(), shape.faces.end(), [&](const Shape::Face& face) {
        return dot(face.plane.normal, at) <= face.plane.offset;
    });
}

const double kBallAcross = 0.03;

double eased(double share) { return (1 - std::cos(M_PI * std::clamp(share, 0.0, 1.0))) / 2; }

struct VesselSample {
    int points = 300000, solid = 0, wrong = 0;
    Vec3 sum, sumOfSquares;
};

VesselSample sampleOf(const Vessel& vessel, const BodyPlan& plan) {
    const int kFewestFlatWalls = 32;
    const double radius = std::max(vessel.size.x, vessel.size.y) / 2;
    const double offRound = vessel.isCup ? radius * (1 - std::cos(M_PI / kFewestFlatWalls)) + 1e-9 : 1e-9;
    Random random(11);
    VesselSample sample;
    for (int i = 0; i < sample.points; ++i) {
        const Vec3 p{random.between(-0.5, 0.5) * vessel.size.x, random.between(-0.5, 0.5) * vessel.size.y,
                     random.between(-0.5, 0.5) * vessel.size.z};
        const bool isHeld = std::any_of(plan.pieces.begin(), plan.pieces.end(),
                                        [&](const Piece& piece) { return isInPiece(piece, p); });
        const auto isSolidFurtherOut = [&](double metres) {
            return vessel.isSolid(p + normalize({p.x, p.y, 0}) * metres);
        };
        const bool isSolid = vessel.isSolid(p);
        sample.wrong +=
            isHeld != isSolid && isHeld != isSolidFurtherOut(offRound) && isHeld != isSolidFurtherOut(-offRound);
        if (!isSolid) continue;
        ++sample.solid;
        sample.sum = sample.sum + p;
        sample.sumOfSquares = sample.sumOfSquares + Vec3{p.x * p.x, p.y * p.y, p.z * p.z};
    }
    return sample;
}


void testVesselsAreWhatTheyLookLike() {
    test("hollow: a cup and a bin have the pieces, the weight, the middle and the inertia of what they look like");
    for (const Vessel& vessel :
         {kCup, kBin, Vessel{true, {0.05, 0.03, 0.08}, 0.0025}, Vessel{false, {0.3, 0.2, 0.4}, 0.0025},
          Vessel{true, {0.01, 0.01, 0.01}, 0.002}}) {
        const BodyPlan plan = vessel.plan(physicsOf(kPlastic));
        CHECK_MSG(plan.pieces.size() <= 40, number(plan.pieces.size()));
        const VesselSample sample = sampleOf(vessel, plan);
        CHECK_MSG(sample.wrong == 0, vessel.name() + ": " + number(sample.wrong));
        const double boxVolume = vessel.size.x * vessel.size.y * vessel.size.z;
        const double kg = kPlastic.densityKgPerM3 * boxVolume * sample.solid / sample.points;
        const Vec3 centre = sample.sum * (1.0 / sample.solid);
        const Vec3 spread = sample.sumOfSquares * (kg / sample.solid) - Vec3{0, 0, centre.z * centre.z * kg};
        const double kSamplingError = 0.02;
        CHECK_NEAR(plan.mass->kg, kg, kSamplingError * kg);
        CHECK_VEC(plan.mass->centre, centre, 0.01 * vessel.size.z);
        const Mat3& inertia = plan.mass->inertia;
        CHECK_NEAR(inertia.x.x, spread.y + spread.z, kSamplingError * inertia.x.x);
        CHECK_NEAR(inertia.y.y, spread.x + spread.z, kSamplingError * inertia.y.y);
        CHECK_NEAR(inertia.z.z, spread.x + spread.y, kSamplingError * inertia.z.z);
    }
}

void testDroppedBallRests() {
    test("hollow: a ball that is dropped into a cup or a bin comes to rest on its inner floor and stays there");
    for (const Vessel& vessel : {kCup, kBin}) {
        World world;
        addFloor(world);
        BodyPlan plan = vessel.plan(physicsOf(kPlastic));
        plan.pose.position.z = vessel.size.z / 2;
        const int held = world.add(plan), dropped = addBall(world, kBallAcross, {0.006, 0.004, 0.2});
        while (world.seconds() < 3) world.step();
        const Vec3 rests = world.pose(dropped).position;
        while (world.seconds() < 13) world.step();
        CHECK_NEAR(rests.z, vessel.wall + kBallAcross / 2, 0.0005);
        CHECK_MSG(vessel.isInHollow(placeIn(world, held, dropped)), words(placeIn(world, held, dropped)));
        CHECK_MSG(length(world.pose(dropped).position - rests) < 0.0005, words(world.pose(dropped).position));
        CHECK_MSG(length(world.pose(held).position - plan.pose.position) < 0.0005, words(world.pose(held).position));
    }
}

void testBallInCarriedCup() {
    test("hollow: a ball stays in a cup that is carried in a curve, and rolls out when the cup is tipped past the level");
    const double kTipsAt = 5;
    for (const double tippedDegrees : {85.0, 95.0}) {
        World world;
        addFloor(world);
        BodyPlan plan = kCup.plan(physicsOf(kPlastic));
        plan.motion = Motion::OnPath;
        plan.path = [=](double seconds) {
            const double kArmLength = 0.25, kLift = 0.15;
            const double carriedShare = eased((seconds - 1) / 2), tippedShare = eased((seconds - kTipsAt) / 3);
            const double around = 60 * kRadiansPerDegree * carriedShare;
            const double over = tippedDegrees * kRadiansPerDegree * tippedShare;
            const Vec3 at{kArmLength * std::cos(around), kArmLength * std::sin(around),
                          kCup.size.z / 2 + kLift * carriedShare};
            return Pose{at, turnAlong({0, 0, around}) * turnAlong({0, over, 0})};
        };
        const int held = world.add(plan);
        const int carried = addBall(world, kBallAcross, {0.25, 0, kCup.wall + kBallAcross / 2 + 0.0001});
        double highest = -1;
        while (world.seconds() < kTipsAt) {
            world.step();
            const Vec3 at = placeIn(world, held, carried);
            CHECK(kCup.isInHollow(at));
            highest = std::max(highest, at.z);
        }
        const double restingHeight = -kCup.size.z / 2 + kCup.wall + kBallAcross / 2;
        CHECK_MSG(highest < restingHeight + 0.001, "it left the floor of the cup: " + number(highest));
        while (world.seconds() < kTipsAt + 6) world.step();
        const bool isStillIn = kCup.isInHollow(placeIn(world, held, carried));
        CHECK_MSG(isStillIn == (tippedDegrees < 90),
                  number(tippedDegrees) + " degrees: " + words(placeIn(world, held, carried)));
    }
}

struct ThrowResult {
    bool hasHit = false, wentThrough = false;
};

ThrowResult throwAtWall(const Vessel& vessel, bool isFree, bool isInside, double around, Random& random) {
    const double kAcross = 0.02, kSpeed = 3;
    World world(Settings{{}, false});
    BodyPlan plan = vessel.plan(physicsOf(kPlastic));
    plan.motion = isFree ? Motion::Free : Motion::Still;
    const int held = world.add(plan);
    const Vec3 outward{std::cos(around), std::sin(around), 0}, sideways{-outward.y, outward.x, 0};
    const Vec3 onAxis{0, 0, random.between(-0.02, 0.005)};
    const Vec3 from = isInside ? onAxis : onAxis + outward * 0.11 + sideways * random.between(-0.02, 0.02);
    const int thrown = addBall(world, kAcross, from, outward * (isInside ? kSpeed : -kSpeed));
    ThrowResult result;
    while (world.seconds() < (isFree ? 0.06 : 0.2)) {
        world.step();
        result.hasHit |= !world.touches().empty();
        const Vec3 now = placeIn(world, held, thrown);
        const bool isBelowRim = now.z < vessel.size.z / 2;
        result.wentThrough |= isBelowRim && vessel.isInHollow(now) != isInside;
    }
    return result;
}

void testThrownBalls() {
    test("hollow: a ball of 2 cm that is thrown at a wall of 1.5 mm at 3 m/s does not go through, from inside and from outside");
    const int kThrows = 60;
    int throws = 0;
    for (const bool isFree : {false, true}) {
        for (const Vessel& vessel :
             {Vessel{true, {0.07, 0.07, 0.08}, 0.0015}, Vessel{false, {0.12, 0.09, 0.08}, 0.0015}}) {
            for (const bool isInside : {true, false}) {
                Random random(8);
                for (int i = 0; i < kThrows; ++i) {
                    const double around = 2 * M_PI * (i + random.next()) / kThrows;
                    const ThrowResult result = throwAtWall(vessel, isFree, isInside, around, random);
                    CHECK_MSG(result.hasHit && !result.wentThrough,
                              vessel.name() + (isInside ? " from inside " : " from outside ") + number(i));
                    ++throws;
                }
            }
        }
    }
    CHECK(throws == 480);
}

void testTenBallsFallAsleep() {
    test("hollow: ten balls in a bin come to rest and fall asleep");
    World world;
    addFloor(world);
    BodyPlan plan = kBin.plan(physicsOf(kPlastic));
    plan.pose.position.z = kBin.size.z / 2;
    const int held = world.add(plan);
    std::vector<int> balls;
    for (int i = 0; i < 10; ++i) {
        const Vec3 at{0.022 * (i % 5) - 0.043, 0.024 * (i / 5) - 0.011 + 0.001 * (i % 3), 0.08 + 0.015 * (i % 4)};
        balls.push_back(addBall(world, 0.02, at));
    }
    const auto allSleep = [&] {
        return std::all_of(balls.begin(), balls.end(), [&](int one) { return world.isAsleep(one); });
    };
    while (world.seconds() < 20 && !allSleep()) world.step();
    std::printf("      asleep after %.1f s\n", world.seconds());
    CHECK(allSleep() && world.isAsleep(held));
    for (const int one : balls) {
        CHECK_MSG(kBin.isInHollow(placeIn(world, held, one)), words(placeIn(world, held, one)));
    }
}

}

void testHollowThings() {
    testVesselsAreWhatTheyLookLike();
    testDroppedBallRests();
    testBallInCarriedCup();
    testThrownBalls();
    testTenBallsFallAsleep();
}
