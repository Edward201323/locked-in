#include "placement_tests.h"

#include "app/arm_model.h"
#include "part_file.h"
#include "robot_model.h"
#include "scene_layout.h"
#include "solids/placement.h"
#include "unit_testing.h"

namespace {
const double kTouchingGapMetres = 0.00003;
const Vec3 kCube{0.04, 0.04, 0.04};

Part partOf(int id, PartShape shape, Vec3 sizeMetres, double x, double y, double up = 0, Vec3 turnDegrees = {}) {
    Part part;
    part.id = id;
    part.name = "part-" + std::to_string(id);
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    part.xMetres = x;
    part.yMetres = y;
    part.upMetres = up;
    part.turnDegrees = turnDegrees;
    return part;
}

Part boxOf(int id, Vec3 sizeMetres, double x, double y, double up = 0, Vec3 turnDegrees = {}) {
    return partOf(id, PartShape::Box, sizeMetres, x, y, up, turnDegrees);
}

SceneLayout layoutOf(const std::vector<Part>& parts) {
    SceneLayout layout;
    layout.parts = parts;
    return layout;
}

Part movedBy(Part part, Vec3 way) {
    part.xMetres += way.x;
    part.yMetres += way.y;
    part.upMetres += way.z;
    return part;
}

SceneLayout with(SceneLayout layout, const Part& changed) {
    *layout.find(changed.id) = changed;
    return layout;
}

Part flatRingPart(int id, const std::string& folder, double x, double y, double up) {
    std::vector<Triangle> trianglesInMillimetres;
    const int kSides = 64;
    const double kOuter = 30, kInner = 15, kHeight = 10;
    const auto rim = [&](int side, double radius, double z) {
        const double around = 2 * M_PI * (side % kSides) / kSides;
        return Vec3{radius * std::cos(around), radius * std::sin(around), z};
    };
    const auto quad = [&](Vec3 a, Vec3 b, Vec3 c, Vec3 d) {
        trianglesInMillimetres.push_back({a, b, c});
        trianglesInMillimetres.push_back({a, c, d});
    };
    for (int i = 0; i < kSides; ++i) {
        quad(rim(i, kOuter, 0), rim(i + 1, kOuter, 0), rim(i + 1, kOuter, kHeight), rim(i, kOuter, kHeight));
        quad(rim(i + 1, kInner, 0), rim(i, kInner, 0), rim(i, kInner, kHeight), rim(i + 1, kInner, kHeight));
        quad(rim(i, kInner, kHeight), rim(i, kOuter, kHeight), rim(i + 1, kOuter, kHeight),
             rim(i + 1, kInner, kHeight));
        quad(rim(i, kOuter, 0), rim(i, kInner, 0), rim(i + 1, kInner, 0), rim(i + 1, kOuter, 0));
    }
    const std::string path = folder + "/ring-part.stl";
    writeFile(path, binaryStl(trianglesInMillimetres));
    PartFile file;
    std::string error;
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, std::atomic<bool>{false}, file, error), error);
    Part part = partOf(id, PartShape::Stl, file.mesh->mesh.high - file.mesh->mesh.low, x, y, up);
    part.stl = file.mesh;
    return part;
}

struct TestArm {
    TestArm() {
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, TEST_CALIBRATION, arm, error), error);
        meshes = loadMeshesOf(arm.robot);
        folded = modelJointsFor(arm, kFoldedPose);
        robot = makeRobotModel(arm.robot, meshes, folded);
    }

    Arm arm;
    std::map<std::string, Mesh> meshes;
    std::vector<double> folded;
    std::shared_ptr<const RobotModel> robot;
};

void testDragging(Placement& placement) {
    test("placing: a part that is dragged stops at the surface of another");
    const SceneLayout two = layoutOf({boxOf(1, kCube, 0, 0), boxOf(2, kCube, 0.2, 0)});
    CHECK_VEC(placement.levelWay(two, two.parts[0], {0.1, 0, 0}), Vec3({0.1, 0, 0}), 1e-12);
    for (const double far : {0.17, 0.3, 1.0}) {
        const Vec3 way = placement.levelWay(two, two.parts[0], {far, 0, 0});
        CHECK_MSG(way.x <= 0.16 + 1e-9 && way.x > 0.16 - kTouchingGapMetres, number(way.x));
        CHECK_NEAR(way.y, 0, 0.0001);
        CHECK(placement.insideEachOther(with(two, movedBy(two.parts[0], way))).empty());
    }

    test("placing: it slides along what it touches, and goes on when it is past it");
    const Vec3 along = placement.levelWay(two, two.parts[0], {0.2, 0.02, 0});
    CHECK_MSG(along.x > 0.16 - kTouchingGapMetres && along.x <= 0.16 + 1e-9, number(along.x));
    CHECK_NEAR(along.y, 0.02, 1e-6);
    const Vec3 past = placement.levelWay(two, two.parts[0], {0.3, 0.05, 0});
    CHECK_VEC(past, Vec3({0.3, 0.05, 0}), 1e-6);

    test("placing: in a corner it stops, and comes out again");
    const SceneLayout corner = layoutOf({boxOf(1, kCube, 0, 0), boxOf(2, {0.02, 0.3, 0.04}, 0.1, 0),
                                         boxOf(3, {0.3, 0.02, 0.04}, 0, 0.17)});
    const Vec3 into = placement.levelWay(corner, corner.parts[0], {0.2, 0.3, 0});
    CHECK_VEC(into, Vec3({0.07, 0.14, 0}), 3 * kTouchingGapMetres);
    const SceneLayout inCorner = with(corner, movedBy(corner.parts[0], into));
    CHECK(placement.insideEachOther(inCorner).empty());
    CHECK_VEC(placement.levelWay(inCorner, inCorner.parts[0], {-0.05, -0.05, 0}), Vec3({-0.05, -0.05, 0}), 1e-9);
}

void testManySmallDrags(Placement& placement) {
    test("placing: a long run of small drags never ends up inside anything");
    Random random(91);
    SceneLayout crowd;
    for (int id = 1; id <= 12; ++id) {
        const PartShape shape = id % 3 == 0 ? PartShape::Ball : id % 3 == 1 ? PartShape::Box : PartShape::Cylinder;
        Part part =
            partOf(id, shape, {random.between(0.02, 0.06), random.between(0.02, 0.06), random.between(0.02, 0.06)},
                   ((id - 1) % 4) * 0.08, ((id - 1) / 4) * 0.08, 0,
                   {random.between(-90, 90), random.between(-90, 90), random.between(-90, 90)});
        crowd.parts.push_back(part);
    }
    int asFarAsAsked = 0, stopped = 0;
    if (!placement.insideEachOther(crowd).empty()) CHECK(false);
    for (int trial = 0; trial < 400; ++trial) {
        const Part part = crowd.parts[static_cast<size_t>(random.between(0, 12))];
        const Vec3 way{random.between(-0.06, 0.06), random.between(-0.06, 0.06), 0};
        const Vec3 done = placement.levelWay(crowd, part, way);
        CHECK_MSG(length(way - done) <= length(way) + 1e-9, "it went away from where it was dragged to");
        CHECK(done.z == 0);
        const SceneLayout after = with(crowd, movedBy(part, done));
        CHECK(placement.insideEachOther(after).empty());
        CHECK(!placement.hindrance(crowd, after));
        ++(length(done - way) < 1e-9 ? asFarAsAsked : stopped);
        crowd = after;
    }
    CHECK_MSG(asFarAsAsked > 50 && stopped > 50, std::to_string(asFarAsAsked) + " and " + std::to_string(stopped));
}

void testPuttingDown(Placement& placement, const std::string& folder) {
    test("placing: what is put down lands on what is below it");
    const SceneLayout stack = layoutOf({boxOf(1, kCube, 0, 0, 0.3), boxOf(2, {0.1, 0.1, 0.05}, 0.05, 0)});
    CHECK(placement.hangsInTheAir(stack, stack.parts[0]));
    const Placement::StraightWay down = placement.straightWay(stack, stack.parts[0], {0, 0, -0.3});
    CHECK_NEAR(down.done.z, -0.25, kTouchingGapMetres);
    CHECK(down.done.z >= -0.25 - 1e-9 && down.stoppedBy == 2);
    const SceneLayout standing = with(stack, movedBy(stack.parts[0], down.done));
    CHECK(placement.insideEachOther(standing).empty());
    CHECK(!placement.hangsInTheAir(standing, standing.parts[0]));
    CHECK(!placement.hangsInTheAir(standing, standing.parts[1]));

    test("placing: on a slope and on a ball too");
    const SceneLayout slope =
        layoutOf({partOf(1, PartShape::Ball, kCube, 0, 0, 0.3), boxOf(2, {0.2, 0.2, 0.02}, 0, 0, 0, {30, 0, 0}),
                  partOf(3, PartShape::Ball, {0.1, 0.1, 0.1}, 0.4, 0), boxOf(4, kCube, 0.42, 0, 0.3)});
    for (const size_t i : {size_t(0), size_t(3)}) {
        const Placement::StraightWay way = placement.straightWay(slope, slope.parts[i], {0, 0, -0.3});
        CHECK(way.stoppedBy == slope.parts[i == 0 ? 1 : 2].id);
        const SceneLayout after = with(slope, movedBy(slope.parts[i], way.done));
        CHECK(placement.insideEachOther(after).empty());
        CHECK(!placement.hangsInTheAir(after, after.parts[i]));
        CHECK(!placement.insideEachOther(with(after, movedBy(after.parts[i], {0, 0, -0.0002}))).empty());
    }

    test("placing: a thin part goes through the hole of a ring, and one that is too thick does not");
    const Part thin = partOf(2, PartShape::Cylinder, {0.029, 0.029, 0.1}, 0, 0, 0.2);
    const Part thick = partOf(2, PartShape::Cylinder, {0.05, 0.05, 0.1}, 0, 0, 0.2);
    const Part ring = flatRingPart(1, folder, 0, 0, 0);
    const SceneLayout withThin = layoutOf({ring, thin}), withThick = layoutOf({ring, thick});
    CHECK_NEAR(placement.straightWay(withThin, thin, {0, 0, -0.2}).done.z, -0.2, 0);
    CHECK_NEAR(placement.straightWay(withThick, thick, {0, 0, -0.2}).done.z, -0.19, kTouchingGapMetres);
    const SceneLayout inHole = with(withThin, movedBy(thin, {0, 0, -0.2}));
    CHECK(placement.insideEachOther(inHole).empty());
    const Vec3 inside = placement.levelWay(inHole, inHole.parts[1], {0.1, 0, 0});
    CHECK_MSG(inside.x > 0.0003 && inside.x < 0.0006, "it can go " + number(inside.x) + " in the hole");
}

void testBallInContainer(Placement& placement) {
    test("placing: a ball can be let down into a cup or a bin, and be moved in it as far as the wall");
    for (const PartShape shape : {PartShape::Cup, PartShape::Bin}) {
        const Part container = partOf(1, shape, {0.07, 0.07, 0.07}, 0, 0);
        const double wall = wallMetres(container);
        const SceneLayout above = layoutOf({container, partOf(2, PartShape::Ball, {0.03, 0.03, 0.03}, 0.005, 0, 0.1)});
        const Placement::StraightWay let = placement.straightWay(above, above.parts[1], {0, 0, -0.1});
        CHECK_NEAR(let.done.z, wall - 0.1, kTouchingGapMetres);
        CHECK(let.stoppedBy == 1);
        const SceneLayout in = with(above, movedBy(above.parts[1], let.done));
        CHECK(placement.insideEachOther(in).empty() && !placement.hindrance(above, in) &&
              !placement.hangsInTheAir(in, in.parts[1]));
        const Vec3 toWall = placement.levelWay(in, in.parts[1], {0.1, 0, 0});
        const double kHalfContainer = 0.035, kBallRadius = 0.015, kBallStartsAt = 0.005;
        CHECK_NEAR(toWall.x, kHalfContainer - wall - kBallRadius - kBallStartsAt, 0.0001);
        CHECK(!placement.insideEachOther(with(in, movedBy(in.parts[1], {0, 0, -0.0002}))).empty());
        CHECK(!placement.insideEachOther(with(in, movedBy(in.parts[1], {0.0127, 0, 0}))).empty());
        CHECK(placement.carriedBy(in, 1, true) == std::vector<int>({2}));
    }
}

void testWhatIsCarried(Placement& placement) {
    test("placing: what stands on a part goes along when its top goes up, and what stands on that too");
    const SceneLayout tower = layoutOf({boxOf(1, {0.2, 0.2, 0.05}, 0, 0), boxOf(2, kCube, 0.05, 0, 0.05),
                                        boxOf(3, kCube, 0.05, 0, 0.09), boxOf(4, kCube, -0.05, 0, 0.06),
                                        boxOf(5, kCube, 0.3, 0), boxOf(6, {0.4, 0.02, 0.01}, 0.2, 0.05, 0.05),
                                        boxOf(7, {0.02, 0.02, 0.05}, 0.35, 0.05)});
    CHECK(placement.insideEachOther(tower).empty());
    const auto sorted = [](std::vector<int> ids) {
        std::sort(ids.begin(), ids.end());
        return ids;
    };
    CHECK(sorted(placement.carriedBy(tower, 1, false)) == std::vector<int>({2, 3, 6}));
    CHECK_MSG(sorted(placement.carriedBy(tower, 1, true)) == std::vector<int>({2, 3}), "the plank rests on part 7 too");
    CHECK(placement.carriedBy(tower, 3, false).empty());
}

void testRefusals(Placement& placement) {
    const SceneLayout before = layoutOf({boxOf(1, kCube, 0, 0), boxOf(2, kCube, 0.05, 0), boxOf(3, kCube, 0.5, 0)});

    test("placing: a turn, a size or a place that does not fit is found, with what is in the way");
    const auto expect = [&](const Part& changed, std::optional<int> inTheWay) {
        const std::optional<Placement::Pair> pair = placement.hindrance(before, with(before, changed));
        CHECK(pair.has_value() == inTheWay.has_value());
        if (pair && inTheWay) CHECK(pair->partId == changed.id && pair->otherId == *inTheWay);
    };
    Part wider = before.parts[0];
    wider.sizeMetres.x = 0.0599;
    expect(wider, std::nullopt);
    wider.sizeMetres.x = 0.0601;
    expect(wider, 2);
    Part turnedPart = before.parts[0];
    turnedPart.turnDegrees.z = 45;
    expect(turnedPart, std::nullopt);
    turnedPart.sizeMetres.x = turnedPart.sizeMetres.y = 0.045;
    expect(turnedPart, 2);
    expect(movedBy(before.parts[2], {-0.409, 0, 0}), std::nullopt);
    expect(movedBy(before.parts[2], {-0.411, 0, 0}), 2);
    expect(movedBy(before.parts[2], {-0.5, 0, 0.041}), std::nullopt);

    test("placing: a small thing cannot be put into the middle of a big one either");
    const SceneLayout big =
        layoutOf({partOf(1, PartShape::Ball, {0.3, 0.3, 0.3}, 0, 0), boxOf(2, kCube, 0.4, 0, 0.13)});
    const std::optional<Placement::Pair> pair =
        placement.hindrance(big, with(big, movedBy(big.parts[1], {-0.4, 0, 0})));
    CHECK(pair && pair->partId == 2 && pair->otherId == 1);
}

void testFreePlaces(Placement& placement) {
    test("placing: a new part goes to a free place nearby, rather on a table");
    SceneLayout table = layoutOf({partOf(1, PartShape::Table, {0.52, 0.4, 0.03}, 0.09, 0)});
    for (int id = 2; id < 40; ++id) {
        const std::optional<Part> placed = placement.onFreePlace(table, boxOf(id, kCube, 0, 0), 0.25, -0.12);
        CHECK(placed.has_value());
        if (!placed) break;
        table.parts.push_back(*placed);
        if (id < 10) CHECK_NEAR(placed->upMetres, 0.03, 0);
        CHECK(!placement.hangsInTheAir(table, *placed));
    }
    CHECK(placement.insideEachOther(table).empty());
    const std::optional<Part> another =
        placement.onFreePlace(table, partOf(99, PartShape::Table, {0.52, 0.4, 0.03}, 0, 0), 0.25, -0.12);
    CHECK(another && another->upMetres == 0);

    test("placing: on a turned table a new part stands on it with its whole foot");
    SceneLayout turnedTable = layoutOf({partOf(1, PartShape::Table, {0.52, 0.4, 0.03}, 0.1, 0.06, 0, {0, 0, 20})});
    for (int id = 2; id < 12; ++id) {
        const std::optional<Part> placed = placement.onFreePlace(turnedTable, boxOf(id, kCube, 0, 0), 0.25, -0.12);
        CHECK(placed && placed->upMetres == 0.03);
        if (!placed) break;
        for (const double x : {-0.02, 0.02}) {
            for (const double y : {-0.02, 0.02}) {
                CHECK_NEAR(groundUpAt(turnedTable, placed->xMetres + x, placed->yMetres + y), 0.03, 1e-12);
            }
        }
        turnedTable.parts.push_back(*placed);
    }

    test("placing: where there is no room left, no place is found");
    const SceneLayout full = layoutOf({boxOf(1, {1, 1, 1}, 0, 0)});
    CHECK(!placement.onFreePlace(full, partOf(99, PartShape::Table, {2, 2, 0.03}, 0, 0), 0, 0));
    CHECK(placement.onFreePlace(full, partOf(99, PartShape::Table, {1, 1, 0.03}, 0, 0), 0, 0).has_value());
}

void testOverlaps(Placement& placement) {
    test("placing: things that are inside each other already are found, and stay until they are dragged");
    const SceneLayout layout =
        layoutOf({boxOf(1, kCube, 0, 0), boxOf(2, kCube, 0.03, 0), boxOf(3, kCube, 0.2, 0), boxOf(4, kCube, 0.35, 0),
                  partOf(5, PartShape::Ball, {0.01, 0.01, 0.01}, 0.35, 0, 0.01)});
    const std::vector<Placement::Pair> found = placement.insideEachOther(layout);
    CHECK_MSG(found.size() == 2, std::to_string(found.size()));
    if (found.size() == 2) {
        CHECK(found[0].partId == 1 && found[0].otherId == 2);
        CHECK(found[1].partId == 4 && found[1].otherId == 5);
    }

    test("placing: they can be dragged apart in any way that leads out, but not deeper in");
    CHECK_VEC(placement.levelWay(layout, layout.parts[1], {0.05, 0, 0}), Vec3({0.05, 0, 0}), 1e-9);
    CHECK_VEC(placement.levelWay(layout, layout.parts[1], {0.05, 0.03, 0}), Vec3({0.05, 0.03, 0}), 1e-9);
    const Vec3 deeper = placement.levelWay(layout, layout.parts[1], {-0.01, 0, 0});
    CHECK_MSG(std::fabs(deeper.x) < 1e-4, number(deeper.x));
    const SceneLayout apart = with(layout, movedBy(layout.parts[1], {0.02, 0, 0}));
    CHECK(placement.insideEachOther(apart).size() == 1);
    CHECK(!placement.hindrance(layout, apart));
    CHECK(placement.hindrance(layout, with(layout, movedBy(layout.parts[1], {-0.01, 0, 0}))).has_value());
    Part heavier = layout.parts[1];
    heavier.densityKgPerM3 *= 2;
    CHECK(!placement.hindrance(layout, with(layout, heavier)));
    CHECK(placement.straightWay(layout, layout.parts[1], {0, 0, 0.1}).done.z == 0.1);

    test("placing: a part that is dragged out of one still stops at the others");
    const Vec3 toThird = placement.levelWay(layout, layout.parts[1], {0.3, 0, 0});
    CHECK_NEAR(toThird.x, 0.13, kTouchingGapMetres);
}

void testFreedInSmallSteps(Placement& placement) {
    test("placing: a part drags free in many small steps, from every overlap");
    Random random(92);
    int freed = 0;
    for (int trial = 0; trial < 60; ++trial) {
        SceneLayout pair = layoutOf({partOf(1, trial % 2 ? PartShape::Box : PartShape::Cylinder, {0.06, 0.05, 0.04}, 0,
                                            0, 0, {0, 0, random.between(0, 90)}),
                                     partOf(2, trial % 3 ? PartShape::Box : PartShape::Ball, {0.05, 0.04, 0.04},
                                            random.between(-0.03, 0.03), random.between(-0.03, 0.03), 0)});
        if (placement.insideEachOther(pair).empty()) continue;
        const double angle = random.between(0, 2 * M_PI);
        const Vec3 step{0.002 * std::cos(angle), 0.002 * std::sin(angle), 0};
        Vec3 asked{pair.parts[1].xMetres, pair.parts[1].yMetres, 0};
        const Vec3 goal = asked + step * 100;
        for (int i = 0; i < 100; ++i) {
            asked = asked + step;
            const Part part = pair.parts[1];
            const Vec3 done = placement.levelWay(pair, part, asked - Vec3{part.xMetres, part.yMetres, 0});
            pair = with(pair, movedBy(part, done));
        }
        const bool isFree = placement.insideEachOther(pair).empty();
        CHECK_MSG(isFree, "trial " + std::to_string(trial));
        CHECK_NEAR(std::hypot(pair.parts[1].xMetres - goal.x, pair.parts[1].yMetres - goal.y), 0, 0.0005);
        freed += isFree;
    }
    CHECK_MSG(freed > 30, std::to_string(freed));
}

void testRobotBesideThings(Placement& placement, const TestArm& testArm) {
    placement.setArmJoints(testArm.folded);

    test("placing: a robot folded at rest is clear of the table it stands on");
    SceneLayout layout = startingLayout(testArm.robot);
    CHECK(placement.insideEachOther(layout).empty());
    CHECK(!placement.hangsInTheAir(layout, *layout.arm()));
    CHECK(placement.carriedBy(layout, 2, false) == std::vector<int>({1}));
    CHECK(placement.carriedBy(layout, 2, true) == std::vector<int>({1}));

    test("placing: the arm that is measured is only in the table if it is further in than the readings can be off");
    const auto pairsWithRobotLowerBy = [&](double metres, bool followsArm) {
        SceneLayout lower = layout;
        lower.find(1)->upMetres -= metres;
        lower.find(1)->followsArm = followsArm;
        if (!followsArm) lower.find(1)->joints = testArm.folded;
        return placement.insideEachOther(lower).size();
    };
    CHECK(pairsWithRobotLowerBy(0.004, true) == 0);
    CHECK(pairsWithRobotLowerBy(0.006, true) == 1);
    CHECK(pairsWithRobotLowerBy(0.004, false) == 1);

    test("placing: a second robot finds a place, and the two stop at each other");
    const int kSecondId = 3;
    Part second = *layout.arm();
    second.id = kSecondId;
    second.followsArm = false;
    second.joints = testArm.folded;
    const std::optional<Part> placed = placement.onFreePlace(layout, second, 0, -0.25);
    CHECK(placed.has_value());
    if (!placed) return;
    layout.parts.push_back(*placed);
    CHECK(placement.insideEachOther(layout).empty());
    const Vec3 toFirst{layout.arm()->xMetres - placed->xMetres, layout.arm()->yMetres - placed->yMetres, 0};
    SceneLayout alikeHigh = layout;
    alikeHigh.find(kSecondId)->upMetres = alikeHigh.arm()->upMetres;
    const Vec3 way = placement.levelWay(alikeHigh, *alikeHigh.find(kSecondId), toFirst);
    CHECK_MSG(length(way) < length(toFirst) - 0.03,
              "it went " + number(length(way)) + " of " + number(length(toFirst)));
    CHECK(placement.insideEachOther(with(alikeHigh, movedBy(*alikeHigh.find(kSecondId), way))).empty());
}

void testRaisedArm(Placement& placement, const TestArm& testArm) {
    test("placing: a small box goes under the raised arm but not into it");
    const int kBoxId = 5;
    Pose raised = kFoldedPose;
    raised[1] = raised[2] = raised[3] = 0;
    const std::vector<double> raisedJoints = modelJointsFor(testArm.arm, raised);
    placement.setArmJoints(raisedJoints);
    SceneLayout layout = startingLayout(testArm.robot);
    const Vec3 gripperTip = transformPoint(worldFromPart(*layout.arm(), 0),
                                           tipPosition(testArm.arm, testArm.robot->linkPoses(raisedJoints)));
    layout.parts.push_back(boxOf(kBoxId, {0.03, 0.03, 0.03}, gripperTip.x - 0.03, gripperTip.y + 0.2, 0.03));
    CHECK(placement.insideEachOther(layout).empty());
    CHECK_NEAR(placement.levelWay(layout, *layout.find(kBoxId), {0, -0.2, 0}).y, -0.2, 1e-9);
    layout.find(kBoxId)->upMetres = gripperTip.z - 0.015;
    const Vec3 atArm = placement.levelWay(layout, *layout.find(kBoxId), {0, -0.2, 0});
    CHECK_MSG(length(atArm) < 0.195 && atArm.y < -0.05, words(atArm));

    test("placing: when the arm moves into a part it is seen, and the part can be dragged out");
    placement.setArmJoints(testArm.folded);
    layout.find(kBoxId)->yMetres = gripperTip.y;
    const bool isClearWhenFolded = placement.insideEachOther(layout).empty();
    placement.setArmJoints(raisedJoints);
    const std::vector<Placement::Pair> found = placement.insideEachOther(layout);
    CHECK(isClearWhenFolded);
    CHECK(found.size() == 1 && found[0].partId == 1 && found[0].otherId == kBoxId);
    const Vec3 out = placement.levelWay(layout, *layout.find(kBoxId), {0, 0.2, 0});
    CHECK_NEAR(out.y, 0.2, 1e-9);

    test("placing: a robot's arm cannot reach into the floor");
    Part tilted = *layout.arm();
    tilted.upMetres = 0;
    tilted.turnDegrees = {0, 60, 0};
    SceneLayout leaning = with(layout, tilted);
    leaning.parts.resize(1);
    SceneLayout level = leaning;
    level.find(1)->turnDegrees = {};
    const std::optional<Placement::Pair> pair = placement.hindrance(level, leaning);
    CHECK(pair && pair->otherId == Placement::kFloor);
    CHECK(placement.insideEachOther(leaning).size() == 1);
}

void testClimbing(Placement& placement) {
    test("placing: a dragged thing stops at a low one, climbs onto it when it is dragged on, and comes down behind it");
    const Vec3 kStep{0.04, 0.04, 0.05}, kTooHigh{0.04, 0.04, 0.052};
    const auto draggedTo = [&](const SceneLayout& layout, double x, const Placement::Drag& drag) {
        const Part& part = layout.parts[0];
        const Part there = placement.dragged(layout, part, {x - part.xMetres, 0, 0}, drag);
        CHECK(placement.insideEachOther(with(layout, there)).empty());
        return there;
    };
    const SceneLayout two = layoutOf({boxOf(1, kCube, 0, 0), boxOf(2, kCube, 0.1, 0)});
    const Placement::Drag drag = placement.beginDrag(two, two.parts[0]);
    CHECK(drag.climbs);
    CHECK_NEAR(draggedTo(two, 0.079, drag).xMetres, 0.06, kTouchingGapMetres);
    CHECK_NEAR(draggedTo(two, 0.079, drag).upMetres, 0, 0);
    const Part onTop = draggedTo(two, 0.1, drag);
    CHECK_NEAR(onTop.xMetres, 0.1, 1e-9);
    CHECK_NEAR(onTop.upMetres, 0.04, kTouchingGapMetres);
    const Part behind = draggedTo(with(two, onTop), 0.2, drag);
    CHECK_NEAR(behind.xMetres, 0.2, 1e-9);
    CHECK_NEAR(behind.upMetres, 0, kTouchingGapMetres);
    const Part inOneGo = draggedTo(two, 0.2, drag);
    CHECK_NEAR(inOneGo.xMetres, 0.2, 1e-9);
    CHECK_NEAR(inOneGo.upMetres, 0, kTouchingGapMetres);

    test("placing: 5 cm are low, and what is higher stops it");
    CHECK_NEAR(draggedTo(layoutOf({boxOf(1, kCube, 0, 0), boxOf(2, kStep, 0.1, 0)}), 0.1, drag).upMetres, 0.05,
               kTouchingGapMetres);
    CHECK_NEAR(draggedTo(layoutOf({boxOf(1, kCube, 0, 0), boxOf(2, kTooHigh, 0.1, 0)}), 0.1, drag).xMetres, 0.06,
               kTouchingGapMetres);

    test("placing: a thing that hangs stays as high as it is, and a table climbs onto nothing");
    const SceneLayout hanging = layoutOf({boxOf(1, kCube, 0, 0, 0.02), boxOf(2, kCube, 0.1, 0)});
    const Placement::Drag hangs = placement.beginDrag(hanging, hanging.parts[0]);
    CHECK(!hangs.climbs);
    CHECK_NEAR(draggedTo(hanging, 0.1, hangs).xMetres, 0.06, kTouchingGapMetres);
    CHECK_NEAR(draggedTo(hanging, 0.1, hangs).upMetres, 0.02, 0);
    const SceneLayout table = layoutOf({partOf(1, PartShape::Table, {0.2, 0.2, 0.03}, 0, 0)});
    CHECK(!placement.beginDrag(table, table.parts[0]).climbs);
}

void testDraggedOffTable(Placement& placement) {
    test("placing: a thing that is dragged off a high table keeps the height of its top, however many steps it takes past the rounded edge");
    for (const double step : {0.0005, 0.001, 0.003, 0.02}) {
        SceneLayout edge =
            layoutOf({boxOf(1, kCube, 0, -0.3, 0.3), partOf(2, PartShape::Table, {0.9, 0.7, 0.3}, 0, 0)});
        const Placement::Drag offTheTable = placement.beginDrag(edge, edge.parts[0]);
        CHECK(offTheTable.climbs);
        const double kBeyondTheEdgeY = -0.42;
        while (edge.parts[0].yMetres > kBeyondTheEdgeY) {
            const double left = edge.parts[0].yMetres - kBeyondTheEdgeY;
            edge = with(edge, placement.dragged(edge, edge.parts[0], {0, -std::min(step, left), 0}, offTheTable));
            if (left < 1e-6) break;
        }
        CHECK_NEAR(edge.parts[0].yMetres, kBeyondTheEdgeY, 1e-5);
        CHECK_NEAR(edge.parts[0].upMetres, 0.3, kTouchingGapMetres);
    }
}

void testLandingWherePointed(Placement& placement) {
    test("placing: a new thing lands on what is pointed at, and in a cup or a bin also from its wall");
    const SceneLayout bench =
        layoutOf({partOf(2, PartShape::Table, {0.6, 0.4, 0.03}, 0, 0), boxOf(3, kCube, 0.1, 0, 0.03),
                  partOf(4, PartShape::Bin, {0.14, 0.12, 0.05}, -0.1, 0, 0.03)});
    const auto landed = [&](Vec3 at) { return placement.landingInside(bench, boxOf(1, kCube, at.x, at.y, at.z)); };
    CHECK_NEAR(landed({0, 0.1, 0.03}).part.upMetres, 0.03, 0);
    CHECK_NEAR(landed({0.1, 0, 0.07}).part.upMetres, 0.07, kTouchingGapMetres);
    CHECK_NEAR(landed({0.5, 0, 0}).part.upMetres, 0, 0);
    for (const Vec3 at : {Vec3{-0.1, 0, 0.033}, Vec3{-0.1, -0.06, 0.05}, Vec3{-0.031, 0, 0.08}}) {
        const Placement::Landing in = landed(at);
        CHECK_MSG(!in.inTheWay && in.part.upMetres > 0.03 && in.part.upMetres < 0.04,
                  words({in.part.xMetres, in.part.yMetres, in.part.upMetres}));
        SceneLayout withLanded = bench;
        withLanded.parts.push_back(in.part);
        CHECK(placement.insideEachOther(withLanded).empty());
    }
}
}

void testPlacement(const std::string& folder) {
    Placement dragging;
    testDragging(dragging);
    testManySmallDrags(dragging);

    Placement climbing;
    testClimbing(climbing);
    testDraggedOffTable(climbing);
    testLandingWherePointed(climbing);

    Placement puttingDown;
    testPuttingDown(puttingDown, folder);
    testBallInContainer(puttingDown);
    testWhatIsCarried(puttingDown);

    Placement refusing;
    testRefusals(refusing);
    testFreePlaces(refusing);

    Placement overlapping;
    testOverlaps(overlapping);
    testFreedInSmallSteps(overlapping);

    const TestArm testArm;
    Placement robots;
    testRobotBesideThings(robots, testArm);
    testRaisedArm(robots, testArm);
}
