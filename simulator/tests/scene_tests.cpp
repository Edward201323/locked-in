#include "scene_tests.h"

#include <atomic>
#include <filesystem>
#include <limits>
#include <regex>
#include <utility>

#include "app/arm_collision.h"
#include "kinematics.h"
#include "mesh_list.h"
#include "part_file.h"
#include "part_looks.h"
#include "robot_model.h"
#include "scene_file.h"
#include "scene_layout.h"
#include "unit_testing.h"

namespace {

const std::atomic<bool> kNotCancelled{false};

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

struct Loaded {
    Loaded() {
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, TEST_CALIBRATION, arm, error), error);
        meshes = loadMeshesOf(arm.robot);
        robot = makeRobotModel(arm.robot, meshes, modelJointsFor(arm, kFoldedPose));
    }

    Arm arm;
    MeshFiles meshes;
    std::shared_ptr<const RobotModel> robot;
};
const Loaded& loaded() {
    static const Loaded once;
    return once;
}

Part tableOf(Vec3 sizeMetres, double x, double y, double up, Vec3 turnDegrees = {}) {
    Part table = partOf(PartShape::Table, sizeMetres);
    table.xMetres = x;
    table.yMetres = y;
    table.upMetres = up;
    table.turnDegrees = turnDegrees;
    return table;
}

Mesh wedge(const std::string& folder) {
    const std::vector<Triangle> triangles = {
        {Vec3{-0.03, -0.02, -0.01}, Vec3{-0.03, 0.02, -0.01}, Vec3{0.03, 0, -0.01}},
        {Vec3{-0.03, -0.02, -0.01}, Vec3{0.03, 0, -0.01}, Vec3{0, 0.005, 0.01}},
        {Vec3{0.03, 0, -0.01}, Vec3{-0.03, 0.02, -0.01}, Vec3{0, 0.005, 0.01}},
        {Vec3{-0.03, 0.02, -0.01}, Vec3{-0.03, -0.02, -0.01}, Vec3{0, 0.005, 0.01}}};
    return meshOf(triangles, folder);
}

std::vector<Vec3> hullPointsInPartAxes(const Part& part) {
    std::vector<Vec3> points;
    const Vec3 half = part.sizeMetres * 0.5;
    const auto add = [&](double x, double y, double z) { points.push_back({x * half.x, y * half.y, z * half.z}); };
    if (part.shape == PartShape::Box || part.shape == PartShape::Bin) {
        for (int i = 0; i < 8; ++i) add(i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1);
    } else if (part.shape == PartShape::Cylinder || part.shape == PartShape::Cup) {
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
    for (const Vec3& point : hullPointsInPartAxes(part)) lowest = std::min(lowest, transformPoint(pose, point).z);
    return lowest;
}

void testTable() {
    test("scene: how far a place is from a table's outline, with its rounded corners");
    const Vec3 size{0.6, 0.4, 0.1};
    CHECK_NEAR(distanceFromTableOutline(size, 0, 0), -0.2, 1e-12);
    CHECK_NEAR(distanceFromTableOutline(size, 0.3, 0), 0, 1e-12);
    CHECK_NEAR(distanceFromTableOutline(size, 0.5, 0), 0.2, 1e-12);
    CHECK_NEAR(distanceFromTableOutline(size, 0, -0.2 - 0.07), 0.07, 1e-12);
    CHECK_NEAR(distanceFromTableOutline(size, 0.3, 0.2), std::hypot(0.03, 0.03) - 0.03, 1e-12);

    test("scene: a thing is put down on the highest level table there, or else on the floor");
    SceneLayout layout;
    layout.parts = {tableOf(size, 0.05, -0.02, 0, {0, 0, 90}), tableOf({0.2, 0.2, 0.05}, 0.05, 0.1, 0.1),
                    tableOf({0.5, 0.5, 0.05}, 1, 0, 0.3, {10, 0, 0})};
    CHECK_NEAR(groundUpAt(layout, 0.05 + 0.199, -0.02), 0.1, 1e-12);
    CHECK_NEAR(groundUpAt(layout, 0.05 + 0.201, -0.02), 0, 0);
    CHECK_NEAR(groundUpAt(layout, 0.05, -0.02 - 0.299), 0.1, 1e-12);
    CHECK_NEAR(groundUpAt(layout, 0.05, 0.1), 0.15, 1e-12);
    CHECK_NEAR(groundUpAt(layout, 1, 0), 0, 0);

    test("scene: at the start the arm is where it always was, on its table");
    const SceneLayout start = startingLayout(loaded().robot);
    const Mat4 worldFromArm = worldFromPart(*start.arm(), start.floorZ);
    for (int i = 0; i < 16; ++i) CHECK_NEAR(worldFromArm.m[i], Mat4().m[i], 1e-12);
    CHECK(start.parts.size() == 2 && start.arm()->followsArm);
    CHECK(!start.arm()->isAnchored && start.parts[1].isAnchored);
    CHECK(haveSameSurroundings(start, surroundingsOfArm(start)));
    SceneLayout other = start;
    other.parts.push_back(partOf(PartShape::Box, {0.04, 0.04, 0.04}));
    CHECK(haveSameSurroundings(start, other));
    other.parts[1].color.hue = 0.5;
    other.parts[1].isPainted = true;
    CHECK(haveSameSurroundings(start, other));
    other.parts[1].turnDegrees.z = 1;
    CHECK(!haveSameSurroundings(start, other));
}

void testParts(const std::string& folder) {
    const double floorZ = -0.21;
    const std::vector<Part> parts = {partOf(PartShape::Box, {0.04, 0.06, 0.02}),
                                     partOf(PartShape::Ball, {0.05, 0.03, 0.08}),
                                     partOf(PartShape::Cylinder, {0.05, 0.03, 0.08}),
                                     partOf(PartShape::Cup, {0.05, 0.03, 0.08}),
                                     partOf(PartShape::Bin, {0.05, 0.03, 0.08}),
                                     partOf(makeReady(wedge(folder)))};

    test("scene: however a part is turned, its lowest point is as far up from the floor as it says");
    Random random(72);
    for (const Part& shape : parts) {
        for (int trial = 0; trial < 40; ++trial) {
            Part part = shape;
            part.sizeMetres = part.sizeMetres * random.between(0.5, 2);
            part.sizeMetres.x *= random.between(0.5, 2);
            part.xMetres = random.between(-0.1, 0.1);
            part.yMetres = random.between(-0.1, 0.1);
            part.upMetres = trial % 2 ? 0 : random.between(0, 0.3);
            part.turnDegrees = {random.between(-360, 360), random.between(-360, 360), random.between(-360, 360)};
            const Mat4 pose = worldFromPart(part, floorZ);
            CHECK(isRigid(pose));
            CHECK_NEAR(positionOf(pose).x, part.xMetres, 0);
            CHECK_NEAR(positionOf(pose).y, part.yMetres, 0);
            CHECK_NEAR(lowestOf(part, pose), floorZ + part.upMetres, 2e-5);
        }
    }

    test("scene: turns go about the room's x axis first, then y, then z");
    Part box = parts[0];
    box.turnDegrees = {90, 0, 90};
    CHECK_VEC(turned(worldFromPart(box, floorZ), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    CHECK_VEC(turned(worldFromPart(box, floorZ), {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);

    test("scene: a flat part lies a hair above what it is on, so that it does not flicker");
    const std::vector<Triangle> sheet = {{Vec3{-0.02, -0.01, 0}, Vec3{0.02, -0.01, 0}, Vec3{0.02, 0.01, 0}},
                                         {Vec3{-0.02, -0.01, 0}, Vec3{0.02, 0.01, 0}, Vec3{-0.02, 0.01, 0}}};
    const Part flat = partOf(makeReady(meshOf(sheet, folder)));
    CHECK(isFlatAlong(flat, 2) && !isFlatAlong(flat, 0) && !isFlatAlong(flat, 1));
    const double above = lowestOf(flat, worldFromPart(flat, floorZ)) - floorZ;
    CHECK_MSG(above > 1e-4 && above < 1e-3, number(above));

    test("scene: a part's colour on the screen");
    CHECK_VEC(screenRgbOf({0, 1, 1}), Vec3({1, 0, 0}), 1e-12);
    CHECK_VEC(screenRgbOf({1.0 / 6, 1, 1}), Vec3({1, 1, 0}), 1e-12);
    CHECK_VEC(screenRgbOf({1.0 / 3, 1, 1}), Vec3({0, 1, 0}), 1e-12);
    CHECK_VEC(screenRgbOf({2.0 / 3, 1, 0.5}), Vec3({0, 0, 0.5}), 1e-12);
    CHECK_VEC(screenRgbOf({0.4, 0, 0.7}), Vec3({0.7, 0.7, 0.7}), 1e-12);
    CHECK_VEC(screenRgbOf({1, 1, 1}), Vec3({1, 0, 0}), 1e-12);
    for (int trial = 0; trial < 100; ++trial) {
        const Vec3 rgb = screenRgbOf({random.next(), random.next(), random.next()});
        CHECK(std::min({rgb.x, rgb.y, rgb.z}) >= 0 && std::max({rgb.x, rgb.y, rgb.z}) <= 1);
    }
}

struct LinkSurface {
    int link;
    std::vector<Vec3> points;
};

double signedDepthInTable(const Part& table, double floorZ, Vec3 place, double movedOutBy) {
    const Vec3 p = transformPoint(inverse(worldFromPart(table, floorZ)), place);
    const double beside = distanceFromTableOutline(table.sizeMetres, p.x, p.y) - movedOutBy;
    const bool standsOnFloor = isTurnedOnlyAboutZ(table) && table.upMetres == 0;
    const double over = (standsOnFloor ? p.z : std::fabs(p.z)) - table.sizeMetres.z / 2 - movedOutBy;
    if (beside <= 0 && over <= 0) return std::min(-beside, -over);
    return -std::hypot(std::max(beside, 0.0), std::max(over, 0.0));
}

double deepestOf(const std::vector<LinkSurface>& surfaces, const std::vector<Mat4>& linkPoses,
                 const std::function<double(Vec3)>& depthAt) {
    double deepest = -1e9;
    for (const LinkSurface& surface : surfaces) {
        for (const Vec3& point : surface.points) {
            deepest = std::max(deepest, depthAt(transformPoint(linkPoses[surface.link], point)));
        }
    }
    return deepest;
}

std::vector<LinkSurface> surfacesOfMovingLinks(const Arm& arm, double spacing) {
    std::vector<LinkSurface> surfaces;
    for (size_t i = 0; i < arm.robot.links.size(); ++i) {
        std::vector<Vec3> corners;
        for (const Visual& visual : arm.robot.links[i].visuals) {
            for (const Vec3& p : allCorners(loaded().meshes.at(visual.meshPath))) {
                corners.push_back(transformPoint(visual.linkFromMesh, p));
            }
        }
        const bool isBase = static_cast<int>(i) == arm.robot.root;
        if (!corners.empty() && !isBase) surfaces.push_back({static_cast<int>(i), surfacePoints(corners, spacing)});
    }
    return surfaces;
}

void testArmIsKeptOutOfTables(SceneLayout& layout, const ArmCollision& collision, Random& random) {
    test("scene: the arm is kept out of every table, wherever they are and wherever it stands");
    const Arm& arm = loaded().arm;
    const double kSpacing = 0.003;
    const std::vector<LinkSurface> surfaces = surfacesOfMovingLinks(arm, kSpacing);
    const Part armAtStart = *layout.arm();
    int inTable = 0, clear = 0, inTiltedOrHanging = 0, refused = 0;
    for (int trial = 0; trial < 80; ++trial) {
        Part robot = armAtStart;
        robot.xMetres = random.between(-0.5, 0.5);
        robot.yMetres = random.between(-0.5, 0.5);
        robot.upMetres = random.between(0, 0.4);
        robot.turnDegrees.z = random.between(-180, 180);
        if (trial % 4 == 0) robot.turnDegrees.x = random.between(-30, 30);
        layout.parts = {robot};
        const int tables = trial % 4;
        for (int i = 0; i < tables; ++i) {
            const double nearRobot = 0.3;
            Part table = tableOf({random.between(0.1, 0.5), random.between(0.1, 0.5), random.between(0.01, 0.3)},
                                 robot.xMetres + random.between(-nearRobot, nearRobot),
                                 robot.yMetres + random.between(-nearRobot, nearRobot), 0,
                                 {0, 0, random.between(-180, 180)});
            if (i > 0) table.upMetres = random.between(0.05, 0.5);
            if (i > 1) table.turnDegrees = {random.between(-90, 90), random.between(-90, 90), 0};
            table.id = 10 + i;
            layout.parts.push_back(table);
        }

        Pose pose{};
        const double lows[kJointCount] = {-1.9, -0.5, -1.0, -1.6, -1.5, 0};
        const double highs[kJointCount] = {1.9, 1.7, 1.5, 1.6, 1.5, 1.5};
        for (int joint = 0; joint < kJointCount; ++joint) pose[joint] = random.between(lows[joint], highs[joint]);
        const std::vector<double> modelJoints = modelJointsFor(arm, pose);
        const std::vector<Mat4> linkPoses = forwardKinematics(arm.robot, modelJoints);
        const std::vector<Mat4> inRoom = inWorld(worldFromPart(robot, layout.floorZ), linkPoses);

        const double got = collision.surfacePenetrationMetres(linkPoses).value();
        const size_t kFirstTable = 1, kFirstLiftedTable = 2;
        const auto deepestWith = [&](double movedOutBy, size_t tablesFrom) {
            return deepestOf(surfaces, inRoom, [&](Vec3 place) {
                double depth = tablesFrom == kFirstTable ? layout.floorZ - place.z + movedOutBy : -1e9;
                for (size_t i = tablesFrom; i < layout.parts.size(); ++i) {
                    depth = std::max(depth, signedDepthInTable(layout.parts[i], layout.floorZ, place, movedOutBy));
                }
                return depth;
            });
        };
        const double least = deepestWith(-kSpacing, kFirstTable), most = deepestWith(kSpacing, kFirstTable);
        CHECK_MSG(got >= least && got <= most, "got " + number(got * 1000) + " mm, and it has to be from " +
                                                   number(least * 1000) + " to " + number(most * 1000));
        ++(got > 0 ? inTable : clear);
        if (tables > 1 && deepestWith(-kSpacing, kFirstLiftedTable) > 0) ++inTiltedOrHanging;
        CHECK(!collision.wouldHitArm(layout, modelJoints));

        if (got > 0) continue;
        const Vec3 tip = transformPoint(worldFromPart(robot, layout.floorZ), tipPosition(arm, linkPoses));
        SceneLayout withTableInArm = layout;
        const double up = std::max(tip.z - layout.floorZ - 0.03, 0.0);
        withTableInArm.parts.push_back(tableOf({0.2, 0.2, 0.05}, tip.x, tip.y, up));
        CHECK(collision.wouldHitArm(withTableInArm, modelJoints));
        ++refused;
    }
    CHECK_MSG(inTable > 10 && clear > 10, std::to_string(inTable) + " in one, " + std::to_string(clear) + " clear");
    CHECK_MSG(inTiltedOrHanging > 3 && refused > 10,
              std::to_string(inTiltedOrHanging) + " in one that hangs or leans, " +
                  std::to_string(refused) + " refused");
}

void testTargetIsPushedOutOfTables(SceneLayout& layout, const ArmCollision& collision, Random& random) {
    test("scene: the gripper's target is pushed out of tables and the floor");
    layout = startingLayout(loaded().robot);
    layout.parts.push_back(tableOf({0.3, 0.3, 0.04}, 0.2, 0.2, 0.2, {0, 0, 30}));
    layout.parts.push_back(tableOf({0.3, 0.3, 0.04}, -0.3, 0.1, 0.3, {40, 20, 0}));
    const double kClearance = 0.005;
    for (int trial = 0; trial < 300; ++trial) {
        const Vec3 place{random.between(-0.6, 0.6), random.between(-0.5, 0.5), random.between(-0.2, 0.5)};
        const auto depthAt = [&](Vec3 at) {
            double depth = layout.floorZ - at.z;
            for (const Part& part : layout.parts) {
                if (part.shape != PartShape::Table) continue;
                depth = std::max(depth, signedDepthInTable(part, layout.floorZ, at, 0));
            }
            return depth;
        };
        const Vec3 pushed = collision.pushedOutOfSurfaces(place, kClearance);
        CHECK_MSG(depthAt(pushed) <= -0.9 * kClearance, words(place) + " goes to " + words(pushed));
        if (depthAt(place) < -kClearance - 1e-6) CHECK_VEC(pushed, place, 1e-9);
    }
}

void testProtection() {
    SceneLayout layout = startingLayout(loaded().robot);
    const ArmCollision collision(loaded().arm, loaded().meshes, layout);
    Random random(73);
    testArmIsKeptOutOfTables(layout, collision, random);
    testTargetIsPushedOutOfTables(layout, collision, random);
}

void testPartFileInMillimetres(const std::vector<Triangle>& box, const std::string& path, PartFile& file) {
    test("part file: a file in millimetres comes out in metres, with its middle at the origin");
    std::string error;
    writeFile(path, binaryStl(box));
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK_VEC(file.mesh->mesh.low, Vec3({-0.02, -0.01, -0.005}), 1e-8);
    CHECK_VEC(file.mesh->mesh.high, Vec3({0.02, 0.01, 0.005}), 1e-8);
    CHECK(file.remark.empty());
    CHECK(file.mesh->shape->triangleCount() == 12);
}

void testPartFilesOfText(const std::vector<Triangle>& box, const std::string& path, PartFile& file) {
    test("part file: text files are read too, also untidy ones");
    std::string error;
    std::string untidy = asciiStl(box);
    for (char& c : untidy) c = c == '\n' ? '\r' : static_cast<char>(std::toupper(c));
    for (const std::string& text : {asciiStl(box), untidy}) {
        writeFile(path, text);
        CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
        CHECK(file.mesh->mesh.triangleCount() == 12);
        CHECK_VEC(file.mesh->mesh.high, Vec3({0.02, 0.01, 0.005}), 1e-8);
    }
}

void testNotesAfterTriangles(const std::vector<Triangle>& box, const std::string& path, PartFile& file) {
    test("part file: what a program wrote after the triangles of a binary file is passed over");
    std::string error;
    writeFile(path, binaryStl(box) + "some notes of the program");
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK(file.mesh->mesh.triangleCount() == 12);
}

void testUnitOfPartFile(const std::string& path, PartFile& file) {
    test("part file: a file in metres is known by its size, and one of an impossible size is made to fit");
    std::string error;
    writeFile(path, binaryStl(boxTriangles({0, 0, 0}, {0.3, 0.1, 0.2})));
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK_VEC(file.mesh->mesh.high, Vec3({0.15, 0.05, 0.1}), 1e-7);
    CHECK(file.remark.empty());
    writeFile(path, binaryStl(boxTriangles({0, 0, 0}, {30000, 10000, 20000})));
    CHECK_MSG(readPartFile(path, StlUnits::Unknown, kNotCancelled, file, error), error);
    CHECK_VEC(file.mesh->mesh.high, Vec3({0.1, 0.1 / 3, 0.2 / 3}), 1e-7);
    CHECK_MSG(contains(file.remark, "3000 cm long") && contains(file.remark, "20 cm"), file.remark);
}

void testBrokenPartFiles(const std::string& folder, const std::vector<Triangle>& box, const std::string& path,
                         PartFile& file) {
    test("part file: what is wrong with a file is said in words, with its name");
    std::string error;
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
}

void testHugePartFiles(const std::string& path, PartFile& file) {
    test("part file: a huge file is refused at once, without reading it");
    std::string error;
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
}

void testReadingIsCancelled(const std::vector<Triangle>& box, const std::string& path, PartFile& file) {
    test("part file: reading stops when it is not needed any more");
    std::string error;
    writeFile(path, binaryStl(box));
    const std::atomic<bool> cancelled{true};
    CHECK(!readPartFile(path, StlUnits::Unknown, cancelled, file, error));
}

void testPartFiles(const std::string& folder) {
    const std::string path = folder + "/part-file.stl";
    const std::vector<Triangle> box = boxTriangles({10, 20, 30}, {50, 40, 40});
    PartFile file;
    testPartFileInMillimetres(box, path, file);
    testPartFilesOfText(box, path, file);
    testNotesAfterTriangles(box, path, file);
    testUnitOfPartFile(path, file);
    testBrokenPartFiles(folder, box, path, file);
    testHugePartFiles(path, file);
    testReadingIsCancelled(box, path, file);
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
    saved.layout.floorZ = -0.123456789012;
    saved.view = {{{0.1 + 0.2, -1.0 / 3, 0.4}, 2.123456789, -0.3}};
    saved.layout.lampAt = Vec3{0.1 + 0.7, -1.0 / 7, 0.9};
    Random random(74);
    std::vector<Part>& parts = saved.layout.parts;
    parts = {partOf(PartShape::Box, {0.04, 1.0 / 30, 0.02}), partOf(PartShape::Ball, {0.05, 0.03, 0.08}),
             partOf(PartShape::Cylinder, {0.05, 0.05, 0.08}), partOf(read(ballTriangles(17.3, 12, 24), folder)),
             partOf(read(boxTriangles({0.3, 7, 1}, {31, 27.7, 1.4}), folder)),
             partOf(read(boxTriangles({0.1, 0, 0}, {1000.1, 20, 30}), folder))};
    parts.push_back(parts[3]);
    parts.push_back(tableOf({0.8123456789, 0.61, 0.123}, 0, 0, 0));
    parts.push_back(tableOf({0.3, 0.2, 0.05}, 0, 0, 0));
    parts[8].isPainted = false;
    parts[0].hasGrid = parts[5].hasGrid = parts[8].hasGrid = true;
    for (Part& part : parts) {
        part.densityKgPerM3 = random.between(kDensityKgPerM3.low, kDensityKgPerM3.high);
        part.friction = random.next();
        part.bounce = random.next();
        part.look = kPartMaterials[(&part - parts.data()) % std::size(kPartMaterials)].look;
        part.isAnchored = random.next() < 0.5;
    }
    saved.layout.gravityMetresPerSecond2 = 1.0 / 3;
    Part robot = partOf(PartShape::Robot, Part{}.sizeMetres);
    robot.robot = loaded().robot;
    robot.joints = loaded().robot->foldedJoints;
    robot.joints[2] = 1.0 / 3;
    robot.isAnchored = true;
    robot.job = {ArmJob::Kind::Recording, "my \"first\" <take>", false, true};
    parts.push_back(robot);
    robot.job = {ArmJob::Kind::Sliders, ""};
    robot.joints.clear();
    robot.isAnchored = false;
    robot.followsArm = true;
    parts.push_back(robot);
    parts.push_back(partOf(PartShape::Cup, {0.07, 1.0 / 15, 0.08}));
    parts.push_back(partOf(PartShape::Bin, {1.0 / 7, 0.09, 0.05}));
    for (size_t i = 0; i < parts.size(); ++i) {
        parts[i].id = static_cast<int>(i) + 1;
        parts[i].name = "part <" + std::to_string(i) + "> & \"more\"";
        parts[i].keepsProportions = i % 2 && !parts[i].robot;
        parts[i].xMetres = random.between(-0.5, 0.5);
        parts[i].yMetres = random.between(-0.5, 0.5);
        parts[i].upMetres = random.next();
        parts[i].turnDegrees = {random.between(-360, 360), random.between(-360, 360), random.between(-360, 360)};
        if (!parts[i].robot) parts[i].color = {random.next(), random.next(), random.next()};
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
    return openScene(folder, loaded().robot, 100, kNotCancelled, scene, error);
}

void checkCrowdedScenesAreRefused(const std::string& path, const std::string& good) {
    SavedScene opened;
    std::string error;
    std::string crowd = good.substr(0, good.find("<part"));
    const size_t partAt = good.find("<part");
    const std::string part = good.substr(partAt, good.find("/>", partAt) + 2 - partAt);
    for (size_t i = 0; i <= kMostPartsInScene; ++i) crowd += part;
    writeFile(path + "/scene.xml", crowd + "</scene>");
    CHECK(!open(path, opened, error));
    CHECK_MSG(contains(error, "more than " + std::to_string(kMostPartsInScene) + " parts"), error);
    std::string robots = good.substr(0, good.find("</scene>"));
    const size_t oneAt = robots.find("<part", robots.find("shape=\"so101\"") - 60);
    const std::string one = robots.substr(oneAt, robots.find("/>", oneAt) + 2 - oneAt);
    for (size_t i = 0; i < kMostRobotsInScene - 1; ++i) robots += one;
    writeFile(path + "/scene.xml", robots + "</scene>");
    CHECK(!open(path, opened, error));
    CHECK_MSG(contains(error, "more than " + std::to_string(kMostRobotsInScene) + " robots"), error);
}

struct SavedAndOpened {
    SavedScene saved, opened;
};

SavedAndOpened testOpenedSceneIsSame(const std::string& folder, const std::string& path) {
    test("scene file: a scene is the same when it is opened again, to the last digit");
    const SavedScene saved = sceneWithEverything(folder);
    std::string error;
    CHECK(!isScene(path));
    CHECK_MSG(saveScene(path, saved, error), error);
    CHECK(isScene(path));
    SavedScene opened;
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout.floorZ == saved.layout.floorZ);
    CHECK(opened.layout.gravityMetresPerSecond2 == saved.layout.gravityMetresPerSecond2);
    CHECK(length(opened.view.camera.eye - saved.view.camera.eye) == 0);
    CHECK_NEAR(opened.view.camera.headingRadians, saved.view.camera.headingRadians, 1e-14);
    CHECK_NEAR(opened.view.camera.pitchRadians, saved.view.camera.pitchRadians, 1e-14);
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
    return {saved, opened};
}

void testWhatWouldBeSavedAlike(const SavedScene& saved, const SavedScene& opened) {
    test("scene file: a scene that is opened again counts as the one that was saved, and one with a change does not");
    CHECK(wouldBeSavedAlike(opened.layout, saved.layout));
    SceneLayout changed = opened.layout;
    std::swap(changed.parts[3].stl, changed.parts[4].stl);
    CHECK(!wouldBeSavedAlike(changed, saved.layout));
    changed = opened.layout;
    changed.parts[0].xMetres = std::nextafter(changed.parts[0].xMetres, 1);
    CHECK(!wouldBeSavedAlike(changed, saved.layout));
    changed = opened.layout;
    changed.parts.pop_back();
    CHECK(!wouldBeSavedAlike(changed, saved.layout));
    changed = opened.layout;
    changed.parts[0].hasGrid = false;
    CHECK(!wouldBeSavedAlike(changed, saved.layout));
    changed = opened.layout;
    changed.lampAt->z = std::nextafter(changed.lampAt->z, 1);
    CHECK(!wouldBeSavedAlike(changed, saved.layout));
    changed.lampAt.reset();
    CHECK(!wouldBeSavedAlike(changed, saved.layout) && !wouldBeSavedAlike(saved.layout, changed));
}

void testSavingWhatWasOpened(const std::string& path, const SavedScene& opened) {
    test("scene file: saving what was opened writes the same files");
    std::string error;
    const std::map<std::string, std::string> files = filesIn(path);
    CHECK_MSG(files.size() == 4, std::to_string(files.size()));
    CHECK_MSG(saveScene(path, opened, error), error);
    CHECK(filesIn(path) == files);
}

void testSavingRemovesUnusedMeshes(const std::string& path, const SavedScene& saved) {
    test("scene file: saving again takes away the STL files that are not used any more, and no others");
    std::string error;
    SavedScene opened = saved;
    SavedScene smaller = saved;
    const size_t kCupAndBin = 2;
    smaller.layout.parts.resize(smaller.layout.parts.size() - kCupAndBin);
    smaller.layout.parts.erase(smaller.layout.parts.begin() + 4, smaller.layout.parts.end() - 4);
    writeFile(path + "/mine.stl", "somebody's");
    writeFile(path + "/part-of-something.stl", "somebody's");
    CHECK_MSG(saveScene(path, smaller, error), error);
    CHECK_MSG(filesIn(path).size() == 4, std::to_string(filesIn(path).size()));
    CHECK(filesIn(path).count("mine.stl") == 1 && filesIn(path).count("part-of-something.stl") == 1);
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout.parts.size() == 8);
}

void testFailedSaveKeepsScene(const std::string& path, const SavedScene& saved) {
    test("scene file: a scene that cannot be saved leaves the one that was there as it was");
    std::string error;
    const std::map<std::string, std::string> before = filesIn(path);
    std::filesystem::permissions(path, std::filesystem::perms::owner_read | std::filesystem::perms::owner_exec);
    CHECK(!saveScene(path, saved, error));
    std::filesystem::permissions(path, std::filesystem::perms::owner_all);
    CHECK_MSG(contains(error, "Could not save scene"), error);
    CHECK(filesIn(path) == before);
}

void testBrokenSceneFiles(const std::string& path, const SavedScene& saved) {
    test("scene file: a scene with anything wrong is not opened, and the reason is given");
    std::string error;
    const std::string good = readFile(path + "/scene.xml");
    std::string meshFile;
    for (const auto& [name, data] : filesIn(path)) {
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
        {"<scene/>", "not a world"},
        {std::string(2000000, ' '), "too big"},
        {replaced("version=\"3\"", "version=\"4\""), "newer version"},
        {replaced("version=\"3\"", "version=\"0\""), "not a world"},
        {replaced("gravity=\"0.3", "gravity=\"-0.3"), "the gravity of the world is missing or wrong"},
        {replaced("anchored=", "ankered="), "the anchored of part <0> & \"more\" is missing or wrong"},
        {replaced("density=\"", "density=\"-"), "the density of part <0> & \"more\" is missing or wrong"},
        {replaced("friction=\"0", "friction=\"3"), "the friction of part <0> & \"more\" is missing or wrong"},
        {replaced("bounce=\"0", "bounce=\"nan"), "the bounce of part <0> & \"more\" is missing or wrong"},
        {replaced("look=\"Plastic", "look=\"Marble"), "the look of part <0> & \"more\" is missing or wrong"},
        {replaced("floor=\"-0", "floor=\"nan"), "the floor of the world is missing or wrong"},
        {replaced("<lamp x=\"0", "<lamp x=\"nan"), "the x of the lamp is missing or wrong"},
        {replaced("depth=\"0.6", "depth=\"0.001"), "the depth of part <7> & \"more\" is missing or wrong"},
        {replaced("painted=\"false", "painted=\"maybe"), "the painted of part <8> & \"more\" is missing or wrong"},
        {replaced("follows_arm=\"true", "follows_arm=\"false\" joints=\"1 2"), "the joints of part <10>"},
        {replaced("follows_arm=\"false", "follows_arm=\"true"), "more than one of its robots follows the arm"},
        {replaced("shape=\"ball\"", "shape=\"banana\""), "the shape of part <1> & \"more\" is missing or wrong"},
        {replaced("up=\"0", "up=\"-3"), "the up of part <0> & \"more\" is missing or wrong"},
        {replaced("up=\"0", "up=\"1e400\" was=\"0"), "the up of part <0> & \"more\" is missing or wrong"},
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
    checkCrowdedScenesAreRefused(path, good);
    std::filesystem::remove(path + "/scene.xml");
    SavedScene opened;
    CHECK(!open(path, opened, error));
    CHECK_MSG(contains(error, "its scene.xml is missing"), error);
}

void testSceneFiles(const std::string& folder) {
    const std::string path = folder + "/scene";
    const auto [saved, opened] = testOpenedSceneIsSame(folder, path);
    testWhatWouldBeSavedAlike(saved, opened);
    testSavingWhatWasOpened(path, opened);
    testSavingRemovesUnusedMeshes(path, saved);
    testFailedSaveKeepsScene(path, saved);
    testBrokenSceneFiles(path, saved);
}

void checkUsualMaterials(const SceneLayout& layout, bool areRobotsAnchored, const std::string& ofTables = "Table top") {
    CHECK(layout.gravityMetresPerSecond2 == 9.8);
    for (const Part& part : layout.parts) {
        const bool isTable = part.shape == PartShape::Table;
        CHECK_MSG(part.isAnchored == (part.shape == PartShape::Robot ? areRobotsAnchored : isTable), part.name);
        if (part.shape == PartShape::Robot) continue;
        const PartMaterial* const material = materialOf(part);
        CHECK_MSG(material && std::string(material->name) == (isTable ? ofTables : "Plastic"), part.name);
    }
}

void testSceneFilesWithoutArm(const std::string& folder) {
    test("scene file: a scene without the robot that follows the arm opens as it was saved, "
         "and so does an empty floor");
    const std::string path = folder + "/scene-without-arm";
    SavedScene withoutArm = sceneWithEverything(folder);
    std::vector<Part>& parts = withoutArm.layout.parts;
    const auto followsArm = [](const Part& part) { return part.followsArm; };
    parts.erase(std::remove_if(parts.begin(), parts.end(), followsArm), parts.end());
    CHECK(std::count_if(parts.begin(), parts.end(), [](const Part& part) { return part.shape == PartShape::Robot; }) ==
          1);
    const SavedScene emptyFloor{{-0.0657, {}, 9.8}, withoutArm.view};
    for (const SavedScene& saved : {withoutArm, emptyFloor}) {
        SavedScene opened;
        std::string error;
        CHECK_MSG(saveScene(path, saved, error), error);
        CHECK_MSG(open(path, opened, error), error);
        CHECK(opened.layout.parts.size() == saved.layout.parts.size() &&
              wouldBeSavedAlike(opened.layout, saved.layout));
        CHECK(std::none_of(opened.layout.parts.begin(), opened.layout.parts.end(), followsArm));
    }
}

void testSceneFromBeforeTablesWereParts(const std::string& path, SavedScene& opened) {
    test("scene file: a scene saved before tables were parts looks the same");
    std::filesystem::create_directories(path);
    const auto part = [](const std::string& name, const std::string& place) {
        return "<part name=\"" + name + "\" shape=\"box\" width=\"0.04\" depth=\"0.04\" height=\"0.04\" "
               "keep_proportions=\"false\" " + place + " turn_x=\"0\" turn_y=\"0\" turn_z=\"0\" hue=\"0.01\" "
               "strength=\"0.75\" brightness=\"0.85\"/>";
    };
    writeFile(path + "/scene.xml",
              "<scene version=\"1\"><table width=\"0.6\" depth=\"0.5\" height=\"0.2\" x=\"0.05\" y=\"-0.02\"/>"
              "<view x=\"1\" y=\"2\" z=\"3\" heading=\"90\" pitch=\"-30\" table_grid=\"true\"/>" +
                  part("on-table", "x=\"0.2\" y=\"0.1\" lift=\"0.03\"") +
                  part("on-its-edge", "x=\"0.36\" y=\"0.1\" lift=\"0\"") +
                  part("on-floor", "x=\"0.5\" y=\"0.1\" lift=\"0\"") + "</scene>");
    std::string error;
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout.parts.size() == 5);
    if (opened.layout.parts.size() != 5) return;
    const SceneLayout start = startingLayout(loaded().robot);
    const double top = start.floorZ + start.arm()->upMetres;
    const Mat4 worldFromArm = worldFromPart(*opened.layout.arm(), opened.layout.floorZ);
    for (int i = 0; i < 16; ++i) CHECK_NEAR(worldFromArm.m[i], Mat4().m[i], 1e-12);
    CHECK_NEAR(opened.layout.floorZ, top - 0.2, 1e-12);
    const auto middleOf = [&](size_t i) {
        return positionOf(worldFromPart(opened.layout.parts[i], opened.layout.floorZ));
    };
    CHECK(opened.layout.parts[1].shape == PartShape::Table && !opened.layout.parts[1].isPainted);
    CHECK_VEC(middleOf(1), Vec3({0.05, -0.02, top - 0.1}), 1e-12);
    CHECK_VEC(middleOf(2), Vec3({0.2, 0.1, top + 0.03 + 0.02}), 1e-12);
    CHECK_VEC(middleOf(3), Vec3({0.36, 0.1, top + 0.02}), 1e-12);
    CHECK_VEC(middleOf(4), Vec3({0.5, 0.1, top - 0.2 + 0.02}), 1e-12);
    checkUsualMaterials(opened.layout, true);
}

void testGridFromBeforeEachPartHadOne(const std::string& folder, const std::string& path, SavedScene& opened) {
    test("scene file: a grid from before each thing had its own is on the tables, and only there");
    std::string error;
    const std::string onTables = readFile(path + "/scene.xml");
    const auto withGrid = [&](const std::string& text) {
        writeFile(path + "/scene.xml", text);
        CHECK_MSG(open(path, opened, error), error);
        std::string names;
        for (const Part& each : opened.layout.parts) names += each.hasGrid ? each.name + "|" : "";
        return names;
    };
    CHECK_MSG(withGrid(onTables) == "table|", withGrid(onTables));
    CHECK(withGrid(std::regex_replace(onTables, std::regex("table_grid=\"true\""), "table_grid=\"false\"")).empty());
    SavedScene two = sceneWithEverything(folder);
    for (Part& each : two.layout.parts) each.hasGrid = each.shape == PartShape::Ball;
    CHECK_MSG(saveScene(path, two, error), error);
    const std::string own = readFile(path + "/scene.xml");
    const std::string before = std::regex_replace(own, std::regex(" grid=\"[a-z]*\""), "");
    CHECK(before != own && contains(own, "table_grid=\"false\""));
    CHECK(withGrid(before).empty());
    std::string tables;
    for (const Part& each : two.layout.parts) tables += each.shape == PartShape::Table ? each.name + "|" : "";
    const std::regex noGrid("table_grid=\"false\"");
    const std::string on = withGrid(std::regex_replace(before, noGrid, "table_grid=\"true\""));
    CHECK_MSG(on == tables && !tables.empty(), on);
    const std::string kept = withGrid(std::regex_replace(own, noGrid, "table_grid=\"true\""));
    CHECK_MSG(!kept.empty() && kept != on, kept);
}

void testRobotsThatDoNotSayTheyAreAnchored(const std::string& folder, const std::string& path, SavedScene& opened) {
    test("scene file: an SO-101 of a scene that says nothing of it is anchored, and else as the scene says");
    std::string error;
    const SavedScene withRobots = sceneWithEverything(folder);
    const auto robotsOf = [](const SceneLayout& layout) {
        std::vector<Part> robots;
        for (const Part& part : layout.parts) {
            if (part.robot) robots.push_back(part);
        }
        return robots;
    };
    CHECK_MSG(saveScene(path, withRobots, error), error);
    CHECK_MSG(open(path, opened, error), error);
    CHECK(robotsOf(opened.layout).size() == 2 &&
          robotsOf(withRobots.layout)[0].isAnchored != robotsOf(withRobots.layout)[1].isAnchored);
    CHECK(wouldBeSavedAlike(opened.layout, withRobots.layout));
    const std::string asSaved = readFile(path + "/scene.xml");
    const std::regex anchoredOfRobot("(shape=\"so101\"[^>]*) anchored=\"[a-z]*\"");
    const std::string silent = std::regex_replace(asSaved, anchoredOfRobot, "$1");
    CHECK(silent != asSaved);
    writeFile(path + "/scene.xml", silent);
    CHECK_MSG(open(path, opened, error), error);
    for (const Part& robot : robotsOf(opened.layout)) CHECK_MSG(robot.isAnchored, robot.name);
    writeFile(path + "/scene.xml", std::regex_replace(asSaved, anchoredOfRobot, "$1 anchored=\"perhaps\""));
    CHECK(!open(path, opened, error));
    CHECK_MSG(contains(error, "the anchored of part <9> & \"more\" is missing or wrong"), error);
}

void testSceneFromBeforeMaterials(const std::string& folder, const std::string& path, SavedScene& opened) {
    test("scene file: a scene saved before parts had a material opens as it was, with the materials of new parts");
    std::string error;
    SavedScene everything = sceneWithEverything(folder);
    CHECK_MSG(saveScene(path, everything, error), error);
    std::string text = readFile(path + "/scene.xml");
    text = std::regex_replace(text, std::regex(" (gravity|anchored|density|friction|bounce|look)=\"[^\"]*\""), "");
    text.replace(text.find("version=\"3\""), 11, "version=\"2\"");
    writeFile(path + "/scene.xml", text);
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout.parts.size() == everything.layout.parts.size());
    checkUsualMaterials(opened.layout, true);
    for (size_t i = 0; i < std::min(opened.layout.parts.size(), everything.layout.parts.size()); ++i) {
        Part again = opened.layout.parts[i];
        const Part& original = everything.layout.parts[i];
        again.id = original.id;
        again.stl = original.stl;
        again.isAnchored = original.isAnchored;
        makeOf(again, {"", original.densityKgPerM3, original.friction, original.bounce, 0, original.look});
        CHECK_MSG(again == original, "part " + std::to_string(i));
    }
}

void testSceneFromBeforeLooks(const std::string& path, SavedScene& opened) {
    test("scene file: in a scene saved before materials had a look, a part looks like what it is made of");
    std::string error;
    SavedScene ofAll;
    for (const PartMaterial& material : kPartMaterials) {
        ofAll.layout.parts.push_back(material.name == std::string("Paper") ? partOf(PartShape::Pad, {0.148, 0.21, 0.01}) : tableOf({0.3, 0.2, 0.05}, 0, 0, 0));
        makeOf(ofAll.layout.parts.back(), material);
    }
    ofAll.layout.parts.push_back(ofAll.layout.parts[2]);
    ofAll.layout.parts.back().friction = 0.123;
    Part robot = partOf(PartShape::Robot, Part{}.sizeMetres);
    robot.robot = loaded().robot;
    robot.followsArm = robot.isAnchored = true;
    ofAll.layout.parts.push_back(robot);
    CHECK_MSG(saveScene(path, ofAll, error), error);
    const std::string text = readFile(path + "/scene.xml");
    const std::string withoutLooks = std::regex_replace(text, std::regex(" (look|print_lines)=\"[^\"]*\""), "");
    CHECK(withoutLooks != text);
    writeFile(path + "/scene.xml", withoutLooks);
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout.parts.size() == std::size(kPartMaterials) + 2);
    if (opened.layout.parts.size() != std::size(kPartMaterials) + 2) return;
    for (size_t i = 0; i < std::size(kPartMaterials); ++i) {
        CHECK_MSG(materialOf(opened.layout.parts[i]) == &kPartMaterials[i], kPartMaterials[i].name);
    }
    CHECK(opened.layout.parts[std::size(kPartMaterials)].look == kTableTop.look);
    for (const Part& part : opened.layout.parts) {
        if (part.shape == PartShape::Table) CHECK(looksOf(part)[0].material.pattern != Pattern::PrintLines);
    }
}

void testTablesFromBeforePrintLines(const std::string& path, SavedScene& opened) {
    test("scene file: a table that was saved as plastic before plastic had print lines keeps its surface, a box gets lines");
    std::string error;
    SavedScene fresh;
    Part table = tableOf({0.6, 0.4, 0.03}, 0, 0, 0), box = partOf(PartShape::Box, {0.04, 0.04, 0.04});
    makeOf(table, kTableTop);
    table.isPainted = false;
    Part ownDensity = table, printed = table;
    ownDensity.densityKgPerM3 = 650;
    makeOf(printed, kPlastic);
    makeOf(box, kPlastic);
    fresh.layout.parts = {table, ownDensity, printed, box};
    CHECK_MSG(saveScene(path, fresh, error) && open(path, opened, error), error);
    CHECK(wouldBeSavedAlike(fresh.layout, opened.layout));
    CHECK(opened.layout.parts.at(2).look == kPlastic.look);

    std::string old = std::regex_replace(readFile(path + "/scene.xml"), std::regex(" print_lines=\"[^\"]*\""), "");
    old = std::regex_replace(old, std::regex("look=\"Table top\""), "look=\"Plastic\"");
    for (const char* when : {"opened", "saved and opened again"}) {
        if (std::string(when) == "opened") writeFile(path + "/scene.xml", old);
        else CHECK_MSG(saveScene(path, opened, error), error);
        CHECK_MSG(open(path, opened, error), error);
        const std::vector<Part>& parts = opened.layout.parts;
        for (int i = 0; i < 3; ++i) CHECK_MSG(hasTableTopsOwnLook(parts.at(i)), std::string(when) + ": table " + std::to_string(i));
        CHECK_MSG(std::string(materialOf(parts.at(0))->name) == "Table top", when);
        CHECK_MSG(materialOf(parts.at(2)) == &kPartMaterials[0] && physicsOf(parts.at(2)).rollingResistance == 0.01, when);
        CHECK_MSG(physicsOf(parts.at(0)).rollingResistance == 0 && physicsOf(parts.at(1)).rollingResistance == 0, when);
        CHECK_MSG(looksOf(parts.at(3))[0].material.pattern == Pattern::PrintLines, when);
    }

    CHECK_MSG(saveScene(path, fresh, error), error);
    const std::string now = readFile(path + "/scene.xml");
    writeFile(path + "/scene.xml", std::regex_replace(now, std::regex("print_lines=\"true\""), "print_lines=\"false\""));
    CHECK_MSG(open(path, opened, error), error);
    CHECK(hasTableTopsOwnLook(opened.layout.parts.at(2)));
    writeFile(path + "/scene.xml", std::regex_replace(now, std::regex("print_lines=\"true\""), "print_lines=\"maybe\""));
    CHECK(!open(path, opened, error) && error.find("print_lines") != std::string::npos);
}

void testOlderSceneFiles(const std::string& folder) {
    const std::string path = folder + "/older-scene";
    // In a fresh one for each, nobody would notice what opening a scene leaves there of the one before.
    SavedScene alwaysOverwritten;
    testSceneFromBeforeTablesWereParts(path, alwaysOverwritten);
    testGridFromBeforeEachPartHadOne(folder, path, alwaysOverwritten);
    testRobotsThatDoNotSayTheyAreAnchored(folder, path, alwaysOverwritten);
    testSceneFromBeforeMaterials(folder, path, alwaysOverwritten);
    testSceneFromBeforeLooks(path, alwaysOverwritten);
    testTablesFromBeforePrintLines(path, alwaysOverwritten);
}

void testColorsOfRobots(const std::string& folder) {
    test("scene file: each robot keeps its color, and one without a color, or from before they had any, is plain");
    const std::string path = folder + "/scene-with-colored-robots";
    SavedScene saved{startingLayout(loaded().robot), sceneWithEverything(folder).view};
    std::vector<Part>& parts = saved.layout.parts;
    CHECK(!parts[0].isPainted && !paintOfPrintedPieces(parts[0]));
    Part other = parts[0];
    other.followsArm = false;
    other.joints = loaded().robot->foldedJoints;
    other.yMetres = 0.4;
    parts.push_back(other);
    parts.push_back(other);
    parts[0].isPainted = parts[2].isPainted = true;
    parts[0].color = {0.123456789, 0.7, 0.9};
    parts[2].color = {0.6, 0.5, 0.4};
    SavedScene opened;
    std::string error;
    CHECK_MSG(saveScene(path, saved, error), error);
    CHECK_MSG(open(path, opened, error), error);
    CHECK(wouldBeSavedAlike(opened.layout, saved.layout) && opened.layout.parts.size() == 4);
    if (opened.layout.parts.size() != 4) return;
    const auto paint = paintOfPrintedPieces(opened.layout.parts[0]);
    const auto otherPaint = paintOfPrintedPieces(opened.layout.parts[2]);
    CHECK(paint && otherPaint && !paintOfPrintedPieces(opened.layout.parts[3]));
    CHECK(length(*paint - *otherPaint) > 0.1);
    SceneLayout changed = opened.layout;
    changed.parts[2].color.hue = 0.7;
    CHECK(!wouldBeSavedAlike(changed, saved.layout) && haveSameSurroundings(changed, saved.layout));

    const std::regex colorOfRobot("(<part [^>]*shape=\"so101\"[^>]*) painted=\"[^>]*\" brightness=\"[^\"]*\"");
    const std::string withColors = readFile(path + "/scene.xml");
    const std::string without = std::regex_replace(withColors, colorOfRobot, "$1");
    CHECK(without.size() < withColors.size());
    writeFile(path + "/scene.xml", without);
    CHECK_MSG(open(path, opened, error), error);
    for (const Part& part : opened.layout.parts) CHECK_MSG(!part.isPainted, part.name);
}

double weigh(Part part, double density) {
    part.densityKgPerM3 = density;
    return massKg(part);
}

void testWeightOfShapes() {
    test("scene: a part weighs its volume times its density");
    CHECK_NEAR(weigh(partOf(PartShape::Box, {0.1, 0.2, 0.3}), 620), 3.72, 1e-12);
    CHECK_NEAR(weigh(partOf(PartShape::Ball, {0.1, 0.1, 0.1}), 1100), M_PI * 0.1 * 0.1 * 0.1 / 6 * 1100, 1e-12);
    CHECK_NEAR(weigh(partOf(PartShape::Cylinder, {0.1, 0.1, 0.2}), 7850), M_PI * 0.05 * 0.05 * 0.2 * 7850, 1e-12);
    const double kRoundedOffOneCorner = 0.03 * 0.03 - M_PI * 0.03 * 0.03 / 4;
    const Vec3 size{0.07, 0.06, 0.05};
    const double wall = wallMetres(partOf(PartShape::Cup, size)), whole = size.x * size.y * size.z;
    const double hollow = (size.x - 2 * wall) * (size.y - 2 * wall) * (size.z - wall);
    CHECK_NEAR(wall, 0.0025, 0);
    CHECK_NEAR(weigh(partOf(PartShape::Cup, size), 620), M_PI / 4 * (whole - hollow) * 620, 1e-12);
    CHECK_NEAR(weigh(partOf(PartShape::Bin, size), 620), (whole - hollow) * 620, 1e-12);
    CHECK_NEAR(weigh(partOf(PartShape::Table, {0.6, 0.4, 0.1}), 700), 70 * (0.24 - 4 * kRoundedOffOneCorner), 1e-12);
}

void testWeightOfFileParts(const std::string& folder) {
    test("scene: a part from a file weighs what its mesh holds, also stretched, turned or with its faces inside out");
    Part tetrahedron = partOf(makeReady(wedge(folder)));
    CHECK_NEAR(weigh(tetrahedron, 1000), 0.008, 1e-8);
    tetrahedron.sizeMetres.x *= 2;
    tetrahedron.turnDegrees = {30, 40, 50};
    CHECK_NEAR(weigh(tetrahedron, 1000), 0.016, 1e-8);
    std::vector<Triangle> insideOut = boxTriangles({5, 5, 5}, {25, 35, 45});
    for (Triangle& triangle : insideOut) std::swap(triangle[0], triangle[1]);
    CHECK_NEAR(weigh(partOf(read(insideOut, folder)), 1000), 0.024, 1e-7);
}

void testLookOfPlastic() {
    test("scene: plastic is printed, so it has print lines, and no two materials look the same");
    for (const PartMaterial& one : kPartMaterials) {
        const bool isPlastic = std::string(one.name) == "Plastic";
        CHECK_MSG((one.look.pattern == Pattern::PrintLines) == isPlastic, one.name);
        for (const PartMaterial& other : kPartMaterials) {
            CHECK_MSG((one.look == other.look) == (&one == &other), std::string(one.name) + " and " + other.name);
        }
    }
    CHECK(Part{}.look == kPlastic.look);
}

void testLinesComeFromTheMaterial() {
    test("scene: print lines come from the material and not from how rough it is, and run across a part's own up");
    Part box = partOf(PartShape::Box, {0.3, 0.05, 0.06});
    CHECK(looksOf(box)[0].material.pattern == Pattern::PrintLines);
    CHECK(length(looksOf(box)[0].material.patternAlong - Vec3{0, 0, 1}) == 0);
    box.look.roughness = 0.7;
    CHECK(looksOf(box)[0].material.pattern == Pattern::PrintLines);
    makeOf(box, kRubber);
    box.look.roughness = kPlastic.look.roughness;
    CHECK(looksOf(box)[0].material.pattern == Pattern::None);
}

std::vector<Part> testPlasticPartsHaveLines(const std::string& folder) {
    test("scene: a part of plastic has its own color and print lines, whatever its shape");
    std::vector<Part> plastic = {partOf(PartShape::Box, {0.04, 0.05, 0.06}),
                                 partOf(PartShape::Ball, {0.04, 0.05, 0.06}),
                                 partOf(PartShape::Cylinder, {0.04, 0.05, 0.06}), partOf(makeReady(wedge(folder))),
                                 partOf(PartShape::Cup, {0.04, 0.05, 0.06}), partOf(PartShape::Bin, {0.04, 0.05, 0.06}),
                                 tableOf({0.6, 0.4, 0.1}, 0, 0, 0)};
    for (size_t i = 0; i < plastic.size(); ++i) {
        plastic[i].color = {0.17 * i, 0.9 - 0.2 * i, 0.2 + 0.15 * i};
        const std::vector<PartLook> looks = looksOf(plastic[i]);
        CHECK(looks.size() == 1);
        const Material& drawn = looks[0].material;
        CHECK(length(drawn.color - screenRgbOf(plastic[i].color) * 0.93) == 0);
        CHECK(drawn.roughness == 0.45 && drawn.metallic == 0 && drawn.pattern == Pattern::PrintLines);
    }
    return plastic;
}

void testLooksOfMaterials(const std::vector<Part>& plastic) {
    test("scene: a part has the look of its material and its own color, and a table that is not painted a bare one");
    for (const PartMaterial& material : kPartMaterials) {
        for (Part part : plastic) {
            const Vec3 plasticColor = looksOf(part)[0].material.color;
            makeOf(part, material);
            const Material drawn = looksOf(part)[0].material;
            CHECK_MSG(drawn.roughness == material.look.roughness && drawn.metallic == material.look.metallic &&
                      drawn.pattern == material.look.pattern, material.name);
            CHECK_MSG((length(drawn.color - plasticColor) < 1e-12) == (material.look.paleness == 0), material.name);
            part.isPainted = false;
            const bool isLinoleumOnPlywood = material.look == kTableTop.look;
            CHECK_MSG(hasTableTopsOwnLook(part) == isLinoleumOnPlywood, material.name);
            CHECK_MSG(looksOf(part).size() == (isLinoleumOnPlywood ? 2 : 1), material.name);
        }
    }
    Part plank = plastic[0];
    makeOf(plank, kPartMaterials[1]);
    CHECK(length(looksOf(plank)[0].material.patternAlong - Vec3{0, 0, 1}) == 0);
    plank.sizeMetres.y = 0.2;
    CHECK(length(looksOf(plank)[0].material.patternAlong - Vec3{0, 1, 0}) == 0);
}

void testWhichMaterialPartHas() {
    test("scene: a material is known by its numbers and its look, and a number of one's own makes it none of them");
    Part box = partOf(PartShape::Box, {0.04, 0.04, 0.04});
    Part table = tableOf({0.6, 0.4, 0.1}, 0, 0, 0);
    Part pad = partOf(PartShape::Pad, {0.148, 0.21, 0.01});
    for (const PartMaterial& material : kPartMaterials) {
        const bool isPaper = material.name == std::string("Paper");
        CHECK_MSG(isOfferedFor(material, pad) == isPaper, material.name);
        if (isPaper) {
            makeOf(pad, material);
            CHECK_MSG(materialOf(pad) == &material, material.name);
            CHECK_MSG(!isOfferedFor(material, table) && !isOfferedFor(material, box), material.name);
            continue;
        }
        makeOf(box, material);
        makeOf(table, material);
        CHECK_MSG(materialOf(table) == &material, material.name);
        CHECK_MSG(materialOf(box) == (material.isOnlyForTables ? nullptr : &material), material.name);
        CHECK_MSG(isOfferedFor(material, table), material.name);
        CHECK_MSG(isOfferedFor(material, box) == !material.isOnlyForTables, material.name);
        table.bounce += 0.01;
        CHECK_MSG(!materialOf(table), material.name);
        CHECK_MSG(table.look == material.look, material.name);
    }
    makeOf(box, kPartMaterials[1]);
    box.look = kPlastic.look;
    CHECK(!materialOf(box));
}

void testMaterialIsChangeToSave() {
    test("scene: another material is a change to undo and to save, but nothing stands anywhere else for it");
    const SceneLayout start = startingLayout(loaded().robot);
    checkUsualMaterials(start, false, "Oak");
    SceneLayout rubber = start;
    makeOf(rubber.parts[1], kPartMaterials[3]);
    rubber.parts[1].isAnchored = false;
    CHECK(!(rubber == start) && haveSameSurroundings(rubber, start));
    SceneLayout onlyLooksLikeRubber = start;
    onlyLooksLikeRubber.parts[1].look = kPartMaterials[3].look;
    CHECK(!(onlyLooksLikeRubber == start) && !wouldBeSavedAlike(onlyLooksLikeRubber, start));
    SceneLayout onMoon = start;
    onMoon.gravityMetresPerSecond2 = 1.6;
    CHECK(!(onMoon == start) && haveSameSurroundings(onMoon, start));
}

void testMaterials(const std::string& folder) {
    testWeightOfShapes();
    testWeightOfFileParts(folder);
    testLookOfPlastic();
    testLinesComeFromTheMaterial();
    const std::vector<Part> plastic = testPlasticPartsHaveLines(folder);
    testLooksOfMaterials(plastic);
    testWhichMaterialPartHas();
    testMaterialIsChangeToSave();
}

void testSeveralFilesAsOnePart(const std::string& folder) {
    test("part file: several files become one part, and keep the places they have to each other");
    const std::string left = folder + "/left.stl", right = folder + "/right.stl", tiny = folder + "/tiny.stl";
    writeFile(left, binaryStl(boxTriangles({10, 20, 30}, {50, 40, 40})));
    writeFile(right, asciiStl(boxTriangles({70, 0, 30}, {90, 40, 80})));
    PartFile both;
    std::string error;
    CHECK_MSG(readPartFiles({left, right}, StlUnits::Unknown, kNotCancelled, both, error), error);
    CHECK_VEC(both.mesh->mesh.low, Vec3({-0.04, -0.02, -0.025}), 1e-7);
    CHECK_VEC(both.mesh->mesh.high, Vec3({0.04, 0.02, 0.025}), 1e-7);
    CHECK(both.mesh->mesh.triangleCount() == 24);
    CHECK(both.mesh->solid->triangleCount() == 24);
    Vec3 lowOfRight{1, 1, 1};
    for (const Vec3& corner : allCorners(both.mesh->mesh)) {
        if (corner.x > 0.01) lowOfRight = minPerAxis(lowOfRight, corner);
    }
    CHECK_VEC(lowOfRight, Vec3({0.02, -0.02, -0.025}), 1e-7);

    test("part file: files that belong together share one unit, also one that would be tiny by itself");
    writeFile(tiny, binaryStl(boxTriangles({60, 20, 30}, {60.4, 20.4, 30.4})));
    CHECK_MSG(readPartFiles({left, tiny}, StlUnits::Unknown, kNotCancelled, both, error), error);
    CHECK_NEAR(both.mesh->mesh.high.x - both.mesh->mesh.low.x, 0.0504, 1e-7);

    test("part file: if one of several files is bad, its name is said and nothing comes of it");
    writeFile(right, "hello");
    const std::shared_ptr<const ReadyMesh> before = both.mesh;
    CHECK(!readPartFiles({left, right, tiny}, StlUnits::Unknown, kNotCancelled, both, error));
    CHECK_MSG(contains(error, "right.stl is not a valid STL file"), error);
    CHECK(both.mesh == before);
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

std::shared_ptr<const RobotModel> robotOfTheProgram() {
    return loaded().robot;
}

void testScenes(const std::string& folder) {
    testTable();
    testParts(folder);
    testMaterials(folder);
    testColorsOfRobots(folder);
    testProtection();
    testPartFiles(folder);
    testSeveralFilesAsOnePart(folder);
    testSceneFiles(folder);
    testSceneFilesWithoutArm(folder);
    testOlderSceneFiles(folder);
    testMeshList(folder);
}
