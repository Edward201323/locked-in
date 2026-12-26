#include "scene_tests.h"

#include <atomic>
#include <filesystem>
#include <limits>
#include <utility>

#include "app/arm_collision.h"
#include "kinematics.h"
#include "mesh_list.h"
#include "part_file.h"
#include "scene_file.h"
#include "scene_layout.h"
#include "unit_testing.h"

namespace {

const std::atomic<bool> kNotCancelled{false};
const Footprint kArmBase{-0.05, 0.05, -0.055, 0.055};

Part partOf(PartShape shape, Vec3 sizeMetres) {
    Part part;
    part.name = "part";
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    return part;
}

Part partOf(const std::shared_ptr<const ReadyMesh>& stl) {
    Part part = partOf(PartShape::Stl, stl->mesh.high - stl->mesh.low);
    part.stl = stl;
    return part;
}

Mesh wedge(const std::string& folder) {
    const std::vector<Triangle> triangles = {
        {Vec3{-0.03, -0.02, -0.01}, Vec3{-0.03, 0.02, -0.01}, Vec3{0.03, 0, -0.01}},
        {Vec3{-0.03, -0.02, -0.01}, Vec3{0.03, 0, -0.01}, Vec3{0, 0.005, 0.01}},
        {Vec3{0.03, 0, -0.01}, Vec3{-0.03, 0.02, -0.01}, Vec3{0, 0.005, 0.01}},
        {Vec3{-0.03, 0.02, -0.01}, Vec3{-0.03, -0.02, -0.01}, Vec3{0, 0.005, 0.01}}};
    return meshOf(triangles, folder);
}

// Points all over a part, in its own axes. The corners of its hull are among them.
std::vector<Vec3> pointsOf(const Part& part) {
    std::vector<Vec3> points;
    const Vec3 half = part.sizeMetres * 0.5;
    const auto add = [&](double x, double y, double z) { points.push_back({x * half.x, y * half.y, z * half.z}); };
    if (part.shape == PartShape::Box) {
        for (int i = 0; i < 8; ++i) add(i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1);
    } else if (part.shape == PartShape::Cylinder) {
        for (int i = 0; i < 720; ++i) {
            for (const double z : {-1.0, 1.0}) add(std::cos(i * M_PI / 360), std::sin(i * M_PI / 360), z);
        }
    } else if (part.shape == PartShape::Ball) {
        for (int ring = 0; ring <= 180; ++ring) {
            const double z = std::cos(ring * M_PI / 180), radius = std::sin(ring * M_PI / 180);
            for (int i = 0; i < 360; ++i) add(radius * std::cos(i * M_PI / 180), radius * std::sin(i * M_PI / 180), z);
        }
    } else {
        const Vec3 stretch = stretchOf(part);
        for (const Vec3& p : allCorners(part.stl->mesh)) {
            points.push_back({p.x * stretch.x, p.y * stretch.y, p.z * stretch.z});
        }
    }
    return points;
}

double lowestOf(const Part& part, const Mat4& pose) {
    double lowest = 1e9;
    for (const Vec3& point : pointsOf(part)) lowest = std::min(lowest, transformPoint(pose, point).z);
    return lowest;
}

void testTable() {
    test("scene: how far a place is from the table, with its rounded corners");
    const Table table{0.6, 0.4, 0.1, 0.05, -0.02};
    CHECK_NEAR(table.distanceTo(0.05, -0.02), -0.2, 1e-12);
    CHECK_NEAR(table.distanceTo(0.05 + 0.3, -0.02), 0, 1e-12);
    CHECK_NEAR(table.distanceTo(0.05 + 0.5, -0.02), 0.2, 1e-12);
    CHECK_NEAR(table.distanceTo(0.05, -0.02 - 0.2 - 0.07), 0.07, 1e-12);
    const double toCorner = std::hypot(0.3, 0.2) - std::hypot(0.27, 0.17);
    CHECK(toCorner > 0);
    CHECK_NEAR(table.distanceTo(0.05 + 0.3, -0.02 + 0.2), std::hypot(0.03, 0.03) - 0.03, 1e-12);

    test("scene: the ground is the table's top over the table and the floor beside it");
    const Ground ground{table, -0.01};
    CHECK_NEAR(ground.floorZ(), -0.11, 1e-12);
    CHECK_NEAR(ground.heightAt(0.05 + 0.299, 0), -0.01, 0);
    CHECK_NEAR(ground.heightAt(0.05 + 0.301, 0), -0.11, 1e-12);
    CHECK_NEAR(ground.heightAt(0.05 + 0.299, -0.02 + 0.199), -0.11, 1e-12);
    CHECK_NEAR(ground.highestWithin(0.05 + 0.31, 0, 0.011), -0.01, 0);
    CHECK_NEAR(ground.highestWithin(0.05 + 0.31, 0, 0.009), -0.11, 1e-12);

    test("scene: a table within its limits is under the whole base of the arm");
    Random random(71);
    for (int trial = 0; trial < 300; ++trial) {
        Table moved;
        for (double Table::*const member : {&Table::widthMetres, &Table::centreXMetres, &Table::depthMetres,
                                            &Table::centreYMetres, &Table::heightMetres}) {
            const TableRanges ranges = tableRangesFor(moved, kArmBase);
            const Range range = member == &Table::widthMetres     ? ranges.width
                                : member == &Table::centreXMetres ? ranges.centreX
                                : member == &Table::depthMetres   ? ranges.depth
                                : member == &Table::centreYMetres ? ranges.centreY
                                                                  : ranges.height;
            CHECK(range.low <= range.high);
            moved.*member = random.next() < 0.3 ? range.low : random.between(range.low, range.high);
        }
        CHECK(tableRangesFor(moved, kArmBase).hold(moved));
        CHECK(moved.centreXMetres - moved.widthMetres / 2 <= kArmBase.lowX + 1e-9);
        CHECK(moved.centreXMetres + moved.widthMetres / 2 >= kArmBase.highX - 1e-9);
        CHECK(moved.centreYMetres - moved.depthMetres / 2 <= kArmBase.lowY + 1e-9);
        CHECK(moved.centreYMetres + moved.depthMetres / 2 >= kArmBase.highY - 1e-9);
        const PlaceRanges places = partPlacesAround(moved);
        CHECK(places.x.low <= moved.centreXMetres - moved.widthMetres / 2 + 1e-9);
        CHECK(places.y.high >= moved.centreYMetres + moved.depthMetres / 2 - 1e-9);
        CHECK(std::min(places.x.low, places.y.low) > -5 && std::max(places.x.high, places.y.high) < 5);
    }
    Table away;
    away.centreXMetres = 1;
    CHECK(!tableRangesFor(away, kArmBase).hold(away));
}

void testParts(const std::string& folder) {
    const Ground ground{{0.6, 0.5, 0.2, 0, 0}, -0.01};
    const std::vector<Part> parts = {partOf(PartShape::Box, {0.04, 0.06, 0.02}),
                                     partOf(PartShape::Ball, {0.05, 0.03, 0.08}),
                                     partOf(PartShape::Cylinder, {0.05, 0.03, 0.08}),
                                     partOf(makeReady(wedge(folder)))};

    test("scene: however a part is turned, its lowest point is its lift above the table");
    Random random(72);
    for (const Part& shape : parts) {
        for (int trial = 0; trial < 40; ++trial) {
            Part part = shape;
            part.sizeMetres = part.sizeMetres * random.between(0.5, 2);
            part.sizeMetres.x *= random.between(0.5, 2);
            part.xMetres = random.between(-0.1, 0.1);
            part.yMetres = random.between(-0.1, 0.1);
            part.liftMetres = trial % 2 ? 0 : random.between(0, 0.3);
            part.turnDegrees = {random.between(-360, 360), random.between(-360, 360), random.between(-360, 360)};
            const Mat4 pose = worldFromPart(part, ground);
            CHECK(isRigid(pose));
            CHECK_NEAR(positionOf(pose).x, part.xMetres, 0);
            CHECK_NEAR(positionOf(pose).y, part.yMetres, 0);
            CHECK_NEAR(lowestOf(part, pose), ground.tableTopZ + part.liftMetres, 2e-5);
        }
    }

    test("scene: turns go about the room's x axis first, then y, then z");
    Part box = parts[0];
    box.turnDegrees = {90, 0, 90};
    CHECK_VEC(turned(worldFromPart(box, ground), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    CHECK_VEC(turned(worldFromPart(box, ground), {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);

    test("scene: a part stands on the table if any of it is over the table, and else on the floor");
    int onTable = 0, onFloor = 0;
    for (const Part& shape : parts) {
        for (int trial = 0; trial < 150; ++trial) {
            Part part = shape;
            part.xMetres = random.between(-0.4, 0.4);
            part.yMetres = random.between(0.2, 0.35);
            part.turnDegrees = {random.between(-180, 180), random.between(-180, 180), random.between(-180, 180)};
            const Mat4 pose = worldFromPart(part, ground);
            double nearest = 1e9;
            const Vec3 middle = positionOf(pose);
            for (const Vec3& point : pointsOf(part)) {
                const Vec3 p = transformPoint(pose, point);
                for (int step = 0; step <= 20; ++step) {
                    const Vec3 between = middle + (p - middle) * (step / 20.0);
                    nearest = std::min(nearest, ground.table.distanceTo(between.x, between.y));
                }
            }
            const double kUnsure = 0.012;
            if (nearest <= 0) CHECK(standsOnTable(part, ground.table));
            if (nearest > kUnsure) CHECK(!standsOnTable(part, ground.table));
            const double standsAt = standsOnTable(part, ground.table) ? ground.tableTopZ : ground.floorZ();
            CHECK_NEAR(lowestOf(part, pose), standsAt, 2e-5);
            ++(standsOnTable(part, ground.table) ? onTable : onFloor);
        }
    }
    CHECK_MSG(onTable > 100 && onFloor > 100, std::to_string(onTable) + " and " + std::to_string(onFloor));

    test("scene: a flat part lies a hair above the table, so that it does not flicker");
    const std::vector<Triangle> sheet = {{Vec3{-0.02, -0.01, 0}, Vec3{0.02, -0.01, 0}, Vec3{0.02, 0.01, 0}},
                                         {Vec3{-0.02, -0.01, 0}, Vec3{0.02, 0.01, 0}, Vec3{-0.02, 0.01, 0}}};
    const Part flat = partOf(makeReady(meshOf(sheet, folder)));
    CHECK(isFlatAlong(flat, 2) && !isFlatAlong(flat, 0) && !isFlatAlong(flat, 1));
    const double above = lowestOf(flat, worldFromPart(flat, ground)) - ground.tableTopZ;
    CHECK_MSG(above > 1e-4 && above < 1e-3, number(above));

    test("scene: a part's colour on the screen");
    CHECK_VEC(screenRgbOf({0, 1, 1}), Vec3({1, 0, 0}), 1e-12);
    CHECK_VEC(screenRgbOf({1.0 / 6, 1, 1}), Vec3({1, 1, 0}), 1e-12);
    CHECK_VEC(screenRgbOf({1.0 / 3, 1, 1}), Vec3({0, 1, 0}), 1e-12);
    CHECK_VEC(screenRgbOf({2.0 / 3, 1, 0.5}), Vec3({0, 0, 0.5}), 1e-12);
    CHECK_VEC(screenRgbOf({0.4, 0, 0.7}), Vec3({0.7, 0.7, 0.7}), 1e-12);
    CHECK_VEC(screenRgbOf({1, 1, 1}), Vec3({1, 0, 0}), 1e-12);
    for (int trial = 0; trial < 100; ++trial) {
        const Vec3 light = reflectanceOf({random.next(), random.next(), random.next()});
        CHECK(std::min({light.x, light.y, light.z}) >= 0 && std::max({light.x, light.y, light.z}) <= 0.86);
    }
}

struct LinkSurface {
    int link;
    std::vector<Vec3> points;
};

double deepestOf(const std::vector<LinkSurface>& surfaces, const std::vector<Mat4>& linkPoses,
                 const std::function<double(double x, double y)>& heightAt) {
    double deepest = -1e9;
    for (const LinkSurface& surface : surfaces) {
        for (const Vec3& point : surface.points) {
            const Vec3 p = transformPoint(linkPoses[surface.link], point);
            deepest = std::max(deepest, heightAt(p.x, p.y) - p.z);
        }
    }
    return deepest;
}

void testProtection() {
    test("scene: the arm is kept out of the table as it is set, wherever that is");
    Arm arm;
    std::string error;
    CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, arm, error), error);
    const MeshFiles meshes = loadMeshesOf(arm.robot);
    Table table;
    const ArmCollision collision(arm, meshes, table);

    const double kSpacing = 0.003;
    std::vector<LinkSurface> surfaces;
    for (size_t i = 0; i < arm.robot.links.size(); ++i) {
        std::vector<Vec3> corners;
        for (const Visual& visual : arm.robot.links[i].visuals) {
            for (const Vec3& p : allCorners(meshes.at(visual.meshPath))) {
                corners.push_back(transformPoint(visual.linkFromMesh, p));
            }
        }
        const bool isBase = static_cast<int>(i) == arm.robot.root;
        if (!corners.empty() && !isBase) surfaces.push_back({static_cast<int>(i), surfacePoints(corners, kSpacing)});
    }

    Random random(73);
    int inTable = 0, clear = 0, besideAndBelow = 0, refusedTables = 0;
    for (int trial = 0; trial < 60; ++trial) {
        const TableRanges any = tableRangesFor(table, collision.baseFootprint());
        table.widthMetres = random.between(any.width.low, trial % 2 ? 0.4 : any.width.high);
        table.depthMetres = random.between(any.depth.low, trial % 3 ? 0.4 : any.depth.high);
        const TableRanges ranges = tableRangesFor(table, collision.baseFootprint());
        table.centreXMetres = random.between(ranges.centreX.low, ranges.centreX.high);
        table.centreYMetres = random.between(ranges.centreY.low, ranges.centreY.high);
        table.heightMetres = random.between(ranges.height.low, 0.4);
        CHECK(collision.ground().table == table);

        Pose pose{};
        const double lows[kJointCount] = {-1.9, -0.5, -1.0, -1.6, -1.5, 0};
        const double highs[kJointCount] = {1.9, 1.7, 1.5, 1.6, 1.5, 1.5};
        for (int joint = 0; joint < kJointCount; ++joint) pose[joint] = random.between(lows[joint], highs[joint]);
        const std::vector<double> modelJoints = modelJointsFor(arm, pose);
        const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, modelJoints);

        const Ground ground = collision.ground();
        const double got = collision.surfacePenetrationMetres(linkPoses);
        const auto tableMovedOutBy = [&](double metres) {
            return [&ground, metres](double x, double y) {
                return ground.table.distanceTo(x, y) <= metres ? ground.tableTopZ : ground.floorZ();
            };
        };
        const double most = deepestOf(surfaces, linkPoses, tableMovedOutBy(kSpacing)) + kSpacing;
        const double least = deepestOf(surfaces, linkPoses, tableMovedOutBy(-kSpacing)) - kSpacing;
        CHECK_MSG(got >= least && got <= most, "got " + number(got * 1000) + " mm, and it has to be from " +
                                                   number(least * 1000) + " to " + number(most * 1000));
        ++(got > 0 ? inTable : clear);

        const double lowest = -deepestOf(surfaces, linkPoses, [](double, double) { return 0; });
        const bool isBesideAndBelow = got <= 0 && lowest < ground.tableTopZ - 0.01;
        besideAndBelow += isBesideAndBelow;
        CHECK(!collision.wouldHitArm(table, modelJoints));
        Table everywhere = table;
        everywhere.widthMetres = everywhere.depthMetres = 2;
        everywhere.centreXMetres = everywhere.centreYMetres = 0;
        if (isBesideAndBelow) {
            CHECK(collision.wouldHitArm(everywhere, modelJoints));
            ++refusedTables;
        }
    }
    CHECK_MSG(inTable > 5 && clear > 5, std::to_string(inTable) + " in it, " + std::to_string(clear) + " clear");
    CHECK_MSG(besideAndBelow > 0 && refusedTables > 0, "no pose reached below the table's top beside it");
}

bool contains(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

void testPartFiles(const std::string& folder) {
    const std::string path = folder + "/part-file.stl";
    const std::vector<Triangle> box = boxTriangles({10, 20, 30}, {50, 40, 40});
    PartFile file;
    std::string error;

    test("part file: a file in millimetres comes out in metres, with its middle at the origin");
    writeFile(path, binaryStl(box));
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK_VEC(file.mesh->mesh.low, Vec3({-0.02, -0.01, -0.005}), 1e-8);
    CHECK_VEC(file.mesh->mesh.high, Vec3({0.02, 0.01, 0.005}), 1e-8);
    CHECK(file.remark.empty());
    CHECK(file.mesh->shape->triangleCount() == 12);

    test("part file: text files are read too, also untidy ones");
    std::string untidy = asciiStl(box);
    for (char& c : untidy) c = c == '\n' ? '\r' : static_cast<char>(std::toupper(c));
    for (const std::string& text : {asciiStl(box), untidy}) {
        writeFile(path, text);
        CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
        CHECK(file.mesh->mesh.triangleCount() == 12);
        CHECK_VEC(file.mesh->mesh.high, Vec3({0.02, 0.01, 0.005}), 1e-8);
    }

    test("part file: what a program wrote after the triangles of a binary file is passed over");
    writeFile(path, binaryStl(box) + "some notes of the program");
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK(file.mesh->mesh.triangleCount() == 12);

    test("part file: a file in metres is known by its size, and one of an impossible size is made to fit");
    writeFile(path, binaryStl(boxTriangles({0, 0, 0}, {0.3, 0.1, 0.2})));
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK_VEC(file.mesh->mesh.high, Vec3({0.15, 0.05, 0.1}), 1e-7);
    CHECK(file.remark.empty());
    writeFile(path, binaryStl(boxTriangles({0, 0, 0}, {30000, 10000, 20000})));
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK_VEC(file.mesh->mesh.high, Vec3({0.1, 0.1 / 3, 0.2 / 3}), 1e-7);
    CHECK_MSG(contains(file.remark, "3000 cm long") && contains(file.remark, "20 cm"), file.remark);

    test("part file: what is wrong with a file is said in words, with its name");
    const float notANumber = std::numeric_limits<float>::quiet_NaN();
    const float farAway = 1e30f;
    const std::string whole = binaryStl(box);
    const auto withCorner = [&](float value) {
        std::string data = whole;
        std::memcpy(&data[kBytesBeforeBinaryTriangles + 12], &value, sizeof value);
        return data;
    };
    const std::vector<std::pair<std::string, std::string>> broken = {
        {"", "is empty"},
        {"hello", "is not a valid STL file"},
        {std::string(500, 'x'), "is not an STL file, or it is damaged"},
        {whole.substr(0, 400), "is cut short: it should have 12 triangles, but only 6 are there"},
        {asciiStl(box).substr(0, 900), "is cut short: its end is missing"},
        {asciiStl(box).substr(0, asciiStl(box).find("endsolid")), "is cut short: its end is missing"},
        {asciiStl(box).replace(asciiStl(box).find("vertex") + 7, 2, "a "), "is not a valid STL file"},
        {binaryStl({}), "has no triangles"},
        {withCorner(notANumber), "some of its corners are not numbers"},
        {withCorner(farAway), "some of its corners are impossibly far away"},
        {binaryStl({{Vec3{1, 1, 1}, Vec3{1, 1, 1}, Vec3{1, 1, 1}}}), "has no size"},
        {binaryStl({{Vec3{1, 1, 1}, Vec3{5, 1, 1}, Vec3{9, 1, 1}}}), "has no surface"},
    };
    const std::shared_ptr<const ReadyMesh> before = file.mesh;
    for (const auto& [data, words] : broken) {
        writeFile(path, data);
        CHECK_MSG(!readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), "it took one that " + words);
        CHECK_MSG(contains(error, "part-file.stl " + words) || contains(error, words), error);
        CHECK_MSG(contains(error, "part-file.stl"), error);
        CHECK(file.mesh == before);
    }
    CHECK(!readPartFile(folder + "/nowhere.stl", StlUnits::Unknown, kNotCancelled, file, error));
    CHECK_MSG(contains(error, "nowhere.stl is not there"), error);
    CHECK(!readPartFile(folder, StlUnits::Unknown, kNotCancelled, file, error));
    CHECK_MSG(contains(error, "is not a file"), error);

    test("part file: a huge file is refused at once, without reading it");
    const auto started = std::chrono::steady_clock::now();
    std::string header(80, '\0');
    const uint32_t triangles = 60000000;
    header.append(reinterpret_cast<const char*>(&triangles), 4);
    writeFile(path, header);
    std::filesystem::resize_file(path, kBytesBeforeBinaryTriangles + size_t(50) * triangles);
    CHECK(!readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error));
    CHECK_MSG(contains(error, "is too big: it has 60,000,000 triangles"), error);
    writeFile(path, "solid huge\n" + std::string(100, ' '));
    std::filesystem::resize_file(path, 3000000000);
    CHECK(!readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error));
    CHECK_MSG(contains(error, "is too big: it has 3,000 MB") || contains(error, "is not an STL file"), error);
    CHECK_MSG(secondsSince(started) < 1, number(secondsSince(started)) + " s");
    std::filesystem::remove(path);

    test("part file: reading stops when it is not needed any more");
    writeFile(path, whole);
    const std::atomic<bool> cancelled{true};
    CHECK(!readPartFile(path, StlUnits::Unknown, cancelled, file, error));
}

std::shared_ptr<const ReadyMesh> read(const std::vector<Triangle>& triangles, const std::string& folder) {
    const std::string path = folder + "/for-a-scene.stl";
    writeFile(path, binaryStl(triangles));
    PartFile file;
    std::string error;
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    return file.mesh;
}

SavedScene sceneWithEverything(const std::string& folder) {
    SavedScene saved;
    saved.layout.table = {0.8123456789, 0.61, 0.123, 0.1, -0.07};
    saved.view = {{{0.1 + 0.2, -1.0 / 3, 0.4}, 2.123456789, -0.3}, true};
    Random random(74);
    std::vector<Part>& parts = saved.layout.parts;
    parts = {partOf(PartShape::Box, {0.04, 1.0 / 30, 0.02}), partOf(PartShape::Ball, {0.05, 0.03, 0.08}),
             partOf(PartShape::Cylinder, {0.05, 0.05, 0.08}), partOf(read(ballTriangles(17.3, 12, 24), folder)),
             partOf(read(boxTriangles({0.3, 7, 1}, {31, 27.7, 1.4}), folder)),
             partOf(read(boxTriangles({0.1, 0, 0}, {1000.1, 20, 30}), folder))};
    parts.push_back(parts[3]);
    for (size_t i = 0; i < parts.size(); ++i) {
        parts[i].id = static_cast<int>(i) + 1;
        parts[i].name = "part <" + std::to_string(i) + "> & \"more\"";
        parts[i].keepsProportions = i % 2;
        parts[i].xMetres = random.between(-0.5, 0.5);
        parts[i].yMetres = random.between(-0.5, 0.5);
        parts[i].liftMetres = random.next();
        parts[i].turnDegrees = {random.between(-360, 360), random.between(-360, 360), random.between(-360, 360)};
        parts[i].color = {random.next(), random.next(), random.next()};
    }
    return saved;
}

std::map<std::string, std::string> filesIn(const std::string& folder) {
    std::map<std::string, std::string> files;
    for (const auto& entry : std::filesystem::directory_iterator(folder)) {
        files[entry.path().filename().string()] = readFile(entry.path().string());
    }
    return files;
}

bool open(const std::string& folder, SavedScene& scene, std::string& error) {
    return openScene(folder, kArmBase, 100, kNotCancelled, scene, error);
}

void testSceneFiles(const std::string& folder) {
    test("scene file: a scene is the same when it is opened again, to the last digit");
    const std::string path = folder + "/scene";
    const SavedScene saved = sceneWithEverything(folder);
    std::string error;
    CHECK(!isScene(path));
    CHECK_MSG(saveScene(path, saved, error), error);
    CHECK(isScene(path));
    SavedScene opened;
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout.table == saved.layout.table);
    CHECK(length(opened.view.camera.eye - saved.view.camera.eye) == 0);
    CHECK_NEAR(opened.view.camera.headingRadians, saved.view.camera.headingRadians, 1e-14);
    CHECK_NEAR(opened.view.camera.pitchRadians, saved.view.camera.pitchRadians, 1e-14);
    CHECK(opened.view.tableGrid);
    CHECK(opened.layout.parts.size() == saved.layout.parts.size());
    for (size_t i = 0; i < std::min(opened.layout.parts.size(), saved.layout.parts.size()); ++i) {
        const Part& original = saved.layout.parts[i];
        Part again = opened.layout.parts[i];
        CHECK(again.id == 100 + static_cast<int>(i));
        CHECK((again.stl != nullptr) == (original.stl != nullptr));
        if (original.stl && again.stl) {
            CHECK(again.stl->mesh.vertices == original.stl->mesh.vertices);
            CHECK(again.stl->welded.vertices == original.stl->welded.vertices);
        }
        again.id = original.id;
        again.stl = original.stl;
        CHECK_MSG(again == original, "part " + std::to_string(i));
    }
    CHECK(opened.layout.parts[3].stl == opened.layout.parts[6].stl);

    test("scene file: saving what was opened writes the same files");
    const std::map<std::string, std::string> files = filesIn(path);
    CHECK_MSG(files.size() == 4, std::to_string(files.size()));
    CHECK_MSG(saveScene(path, opened, error), error);
    CHECK(filesIn(path) == files);

    test("scene file: saving again takes away the STL files that are not used any more, and no others");
    SavedScene smaller = saved;
    smaller.layout.parts.resize(4);
    writeFile(path + "/mine.stl", "somebody's");
    writeFile(path + "/part-of-something.stl", "somebody's");
    CHECK_MSG(saveScene(path, smaller, error), error);
    CHECK_MSG(filesIn(path).size() == 4, std::to_string(filesIn(path).size()));
    CHECK(filesIn(path).count("mine.stl") == 1 && filesIn(path).count("part-of-something.stl") == 1);
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout.parts.size() == 4);

    test("scene file: a scene that cannot be saved leaves the one that was there as it was");
    const std::map<std::string, std::string> before = filesIn(path);
    std::filesystem::permissions(path, std::filesystem::perms::owner_read | std::filesystem::perms::owner_exec);
    CHECK(!saveScene(path, saved, error));
    std::filesystem::permissions(path, std::filesystem::perms::owner_all);
    CHECK_MSG(contains(error, "Could not save scene"), error);
    CHECK(filesIn(path) == before);

    test("scene file: a scene with anything wrong is not opened, and the reason is given");
    const std::string good = readFile(path + "/scene.xml");
    std::string meshFile;
    for (const auto& [name, data] : before) {
        if (name.size() > 20 && contains(good, name)) meshFile = name;
    }
    CHECK(!meshFile.empty());
    const auto replaced = [&](const std::string& from, const std::string& to) {
        std::string text = good;
        const size_t at = text.find(from);
        CHECK_MSG(at != std::string::npos, from);
        return at == std::string::npos ? text : text.replace(at, from.size(), to);
    };
    const std::vector<std::pair<std::string, std::string>> broken = {
        {"", "damaged"},
        {"not xml", "damaged"},
        {good.substr(0, good.size() / 2), "damaged"},
        {"<other/>", "damaged"},
        {"<scene/>", "not a scene"},
        {std::string(2000000, ' '), "too big"},
        {replaced("version=\"1\"", "version=\"2\""), "newer version"},
        {replaced("depth=\"0.6", "depth=\"nan"), "the depth of the table is missing or wrong"},
        {replaced("depth=\"0.6", "depth=\"0.001"), "It has to be under the arm"},
        {replaced("depth=\"0.6", "deep=\"0.6"), "the depth of the table is missing or wrong"},
        {replaced("shape=\"ball\"", "shape=\"banana\""), "the shape of part <1> & \"more\" is missing or wrong"},
        {replaced("lift=\"0", "lift=\"-3"), "the lift of part <0> & \"more\" is missing or wrong"},
        {replaced("lift=\"0", "lift=\"1e400\" was=\"0"), "the lift of part <0> & \"more\" is missing or wrong"},
        {replaced("width=\"0.040", "width=\"7.040"), "the width of part <0> & \"more\" is missing or wrong"},
        {replaced(meshFile, "../" + meshFile), "the file of part <3> & \"more\" is missing or wrong"},
        {replaced(meshFile, "gone.stl"), "gone.stl is not there"},
        {replaced(meshFile, "mine.stl"), "mine.stl"},
    };
    for (const auto& [text, words] : broken) {
        writeFile(path + "/scene.xml", text);
        SavedScene untouched = saved;
        CHECK_MSG(!open(path, untouched, error), "it opened one with: " + words);
        CHECK_MSG(contains(error, "Could not open scene: ") && contains(error, words), error);
        CHECK(untouched.layout == saved.layout);
    }
    std::string crowd = "<scene version=\"1\">" + good.substr(good.find("<table"), good.find("<part") - good.find("<table"));
    const std::string part = good.substr(good.find("<part"), good.find("/>", good.find("<part")) + 2 - good.find("<part"));
    for (size_t i = 0; i <= kMostPartsInScene; ++i) crowd += part;
    writeFile(path + "/scene.xml", crowd + "</scene>");
    CHECK(!open(path, opened, error));
    CHECK_MSG(contains(error, "more than 100 parts"), error);
    std::filesystem::remove(path + "/scene.xml");
    CHECK(!open(path, opened, error));
    CHECK_MSG(contains(error, "its scene.xml is missing"), error);
}

void testMeshList(const std::string& folder) {
    test("mesh list: a mesh stays as long as somebody uses it, and no other gets its index");
    MeshList list;
    const Mesh mesh = wedge(folder);
    const int fixed = list.add(mesh);
    MeshHandle first = list.addWhileUsed(makeReady(mesh));
    const int firstIndex = *first;
    const MeshHandle second = list.addWhileUsed(mesh);
    CHECK(fixed != firstIndex && firstIndex != *second);
    CHECK(list[firstIndex].vertices == mesh.vertices);
    CHECK(list.readyIfAny(firstIndex) != nullptr);
    CHECK(list.readyIfAny(*second) == nullptr);
    MeshHandle copy = first;
    first.reset();
    CHECK(list[firstIndex].vertices == mesh.vertices);
    copy.reset();
    CHECK(list.readyIfAny(firstIndex) == nullptr);
    CHECK(*list.addWhileUsed(mesh) != firstIndex);
    CHECK(list[fixed].vertices == mesh.vertices);
}

}

void testScenes(const std::string& folder) {
    testTable();
    testParts(folder);
    testProtection();
    testPartFiles(folder);
    testSceneFiles(folder);
    testMeshList(folder);
}
