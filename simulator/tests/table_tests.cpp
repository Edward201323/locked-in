#include "table_tests.h"

#include <atomic>
#include <filesystem>

#include "app/scene_physics.h"
#include "kinematics.h"
#include "part_looks.h"
#include "part_mesh.h"
#include "pathtracer/patterns.h"
#include "scene_file.h"
#include "scene_with_arm.h"
#include "solids/placement.h"
#include "table_form.h"

namespace {

const double kPicture = 1.0 / 60;
const std::atomic<bool> kNotCancelled{false};

Part partOf(int id, PartShape shape, Vec3 sizeMetres, double x, double y, double up) {
    Part part;
    part.id = id;
    part.name = "part " + std::to_string(id);
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    part.xMetres = x;
    part.yMetres = y;
    part.upMetres = up;
    giveUsualMaterial(part);
    return part;
}

Part newTable(int id = 1) { return partOf(id, PartShape::Table, kNewTableMetres, 0.2, 0, 0); }

void testForm() {
    test("table: a new one is 140 cm wide, 60 cm deep and 73 cm high, on four legs with a frame below the top");
    CHECK_VEC(kNewTableMetres, Vec3({0.60, 1.40, 0.73}), 0);
    const TableForm form = tableFormOf(kNewTableMetres);
    CHECK(form.isOpenBelow() && form.stand.size() == 8);
    CHECK_NEAR(form.top.size.z, 0.025, 1e-12);
    CHECK_NEAR(form.top.middle.z + form.top.size.z / 2, kNewTableMetres.z / 2, 1e-12);
    double lowest = 1;
    for (const TableForm::Block& block : form.stand) {
        lowest = std::min(lowest, block.middle.z - block.size.z / 2);
        CHECK(block.middle.z + block.size.z / 2 < form.undersideZ() + 1e-9);
        CHECK(std::fabs(block.middle.x) + block.size.x / 2 < kNewTableMetres.x / 2);
        CHECK(std::fabs(block.middle.y) + block.size.y / 2 < kNewTableMetres.y / 2);
    }
    CHECK_NEAR(lowest, -kNewTableMetres.z / 2, 1e-12);

    test("table: below 40 cm it is the slab it always was");
    for (const double height : {0.01, 0.03, 0.39, 0.3999}) {
        const Vec3 size{0.52, 0.40, height};
        const TableForm slab = tableFormOf(size);
        CHECK(!slab.isOpenBelow());
        CHECK_VEC(slab.top.size, size, 0);
        CHECK_VEC(slab.top.middle, Vec3(), 0);
    }
    CHECK(tableFormOf({0.52, 0.40, 0.40}).isOpenBelow());

    test("table: also a tiny or a huge one that is open below holds together");
    for (const Vec3 size : {Vec3{0.06, 0.06, 0.4}, Vec3{2, 2, 1}, Vec3{0.06, 2, 0.4}, Vec3{0.1, 0.1, 1}}) {
        const TableForm small = tableFormOf(size);
        for (const TableForm::Block& block : small.stand) {
            CHECK(std::min({block.size.x, block.size.y, block.size.z}) > 0);
        }
        CHECK(volumeOf(small) > 0 && volumeOf(small) < size.x * size.y * size.z);
    }

    test("table: its mesh has the measures of its form");
    const Part table = newTable();
    for (const PartLook& look : looksOf(table)) {
        const Mesh mesh = makeMeshFor(look.mesh);
        const Vec3 low = transformPoint(look.partFromMesh, mesh.low);
        const Vec3 high = transformPoint(look.partFromMesh, mesh.high);
        const bool isTop = look.mesh.piece != PieceOfPart::Stand;
        CHECK_NEAR(high.z, isTop ? kNewTableMetres.z / 2 : form.undersideZ(), 1e-6);
        CHECK_NEAR(low.z, isTop ? form.undersideZ() : -kNewTableMetres.z / 2, 1e-6);
        if (isTop) CHECK_NEAR(high.y - low.y, 1.40, 1e-6);
    }
    CHECK(looksOf(table).size() == 2);
}

void testTouching() {
    test("table: there is room under it, but not in its top, its legs and its frame");
    Placement placement;
    const TableForm form = tableFormOf(kNewTableMetres);
    const auto isInTable = [&](double x, double y, double up) {
        SceneLayout layout;
        layout.parts = {newTable(), partOf(2, PartShape::Box, {0.02, 0.02, 0.02}, x, y, up)};
        return !placement.insideEachOther(layout).empty();
    };
    CHECK(!isInTable(0.2, 0, 0));
    CHECK(!isInTable(0.2, 0.5, 0.60));
    CHECK(!isInTable(0.2, 0, 0.7301));
    CHECK(isInTable(0.2, 0, 0.72));
    const TableForm::Block &leg = form.stand[0], &rail = form.stand[4];
    CHECK(isInTable(0.2 + leg.middle.x, leg.middle.y, 0.2));
    CHECK(!isInTable(0.2 + leg.middle.x * 0.8, leg.middle.y * 0.9, 0.2));
    CHECK(isInTable(0.2 + rail.middle.x, rail.middle.y, kNewTableMetres.z / 2 + rail.middle.z - 0.01));

    test("table: a thing is put on it, and what falls beside it comes to lie on the floor, also under it");
    SceneLayout layout;
    CHECK_NEAR(groundUpAt({0, {newTable()}}, 0.2, 0.69), 0.73, 1e-12);
    layout.parts = {newTable(), partOf(2, PartShape::Box, {0.04, 0.04, 0.04}, 0.2, 0.1, 0.74),
                    partOf(3, PartShape::Box, {0.04, 0.04, 0.04}, 0.2, -0.3, 0.30),
                    partOf(4, PartShape::Box, {0.04, 0.04, 0.04}, 0.7, 0, 0.75)};
    ScenePhysics physics;
    physics.play(layout);
    for (int picture = 0; picture < 180; ++picture) physics.letTimePass(kPicture);
    const auto heightOf = [&](int id) { return transformPoint(physics.moved().at(id), {}).z; };
    CHECK_NEAR(heightOf(2), 0.75, 0.0005);
    CHECK_NEAR(heightOf(3), 0.02, 0.0005);
    CHECK_NEAR(heightOf(4), 0.02, 0.0005);
}

void testArmAtTable() {
    test("table: from above the arm meets a new table just as it meets a slab");
    const SceneWithArm program(true);
    SceneLayout onSlab = program.layout;
    onSlab.parts[1].sizeMetres.z = onSlab.parts[0].upMetres = 0.39;
    onSlab.floorZ += kNewTableMetres.z - 0.39;
    const ArmCollision open(program.arm, program.meshes, program.layout), slab(program.arm, program.meshes, onSlab);
    Random random(31);
    int inBoth = 0, underOpenTable = 0;
    for (int i = 0; i < 400; ++i) {
        const Pose degrees{random.between(-100, 100), random.between(-60, 95), random.between(-90, 90),
                           random.between(-90, 90), random.between(-90, 90), 0.3};
        const std::vector<Mat4> links = forwardKinematics(program.arm.robot, program.joints(degrees));
        const double inOpen = open.surfacePenetrationMetres(links).value();
        const double inSlab = slab.surfacePenetrationMetres(links).value();
        if (inOpen > 0) {
            CHECK_NEAR(inOpen, inSlab, 1e-9);
            ++inBoth;
        } else if (inSlab > 0) {
            ++underOpenTable;
        } else {
            CHECK_MSG(inOpen <= 1e-9 && inOpen < inSlab + 1e-9, number(inOpen) + " " + number(inSlab));
        }
    }
    CHECK_MSG(inBoth > 60 && underOpenTable < 40, std::to_string(inBoth) + " " + std::to_string(underOpenTable));

    test("table: the gripper's goal is kept over the table, and is free under the one that the arm stands beside");
    const Vec3 pushed = open.pushedOutOfSurfaces({0.25, 0.1, program.layout.floorZ + 0.5}, 0.01);
    CHECK_NEAR(pushed.z, program.layout.floorZ + 0.74, 1e-5);
    CHECK_NEAR(std::hypot(pushed.x - 0.25, pushed.y - 0.1), 0, 1e-9);
    SceneLayout onFloor = program.layout;
    onFloor.parts[0].upMetres = 0;
    onFloor.parts[0].xMetres = -0.4;
    const ArmCollision below(program.arm, program.meshes, onFloor);
    const Vec3 free = below.pushedOutOfSurfaces({0.0, 0.1, onFloor.floorZ + 0.3}, 0.01);
    CHECK_VEC(free, Vec3({0.0, 0.1, onFloor.floorZ + 0.3}), 1e-9);
}

void testOldTables(const std::string& folder) {
    test("table: one from an old file is the slab of linoleum on plywood that it was, and a new one is of oak");
    namespace fs = std::filesystem;
    const fs::path world = fs::path(folder) / "old-table";
    fs::create_directories(world);
    writeFile((world / "scene.xml").string(), R"(<scene version="2" floor="-0.0324">
    <view x="0.55" y="-0.69" z="0.39" heading="122" pitch="-17" table_grid="false"/>
    <part name="table" shape="table" x="0.09" y="0.07" up="0" turn_x="0" turn_y="0" turn_z="0" width="0.52" depth="0.4" height="0.03" keep_proportions="false" painted="false" hue="0" strength="0" brightness="1"/>
</scene>)");
    SavedScene opened;
    std::string error;
    CHECK_MSG(openScene(world, nullptr, 1, kNotCancelled, opened, error), error);
    const Part& table = opened.layout.parts.at(0);
    CHECK(materialOf(table) == &kPartMaterials[5] && std::string(materialOf(table)->name) == "Table top");
    CHECK(hasTableTopsOwnLook(table) && canBeDrawnAsGround(table));
    CHECK(materialOfGround(table).pattern == Pattern::Linoleum);
    CHECK_VEC(table.sizeMetres, Vec3({0.52, 0.40, 0.03}), 0);

    const Part fresh = newTable();
    CHECK(std::string(materialOf(fresh)->name) == "Oak" && fresh.isAnchored);
    CHECK(canBeDrawnAsGround(fresh) && materialOfGround(fresh).pattern == Pattern::Oak);
    SavedScene saved, again;
    saved.layout.parts = {fresh};
    const fs::path oak = fs::path(folder) / "oak";
    CHECK_MSG(saveScene(oak, saved, error) && openScene(oak, nullptr, 1, kNotCancelled, again, error), error);
    CHECK(wouldBeSavedAlike(saved.layout, again.layout));
}

void testOak() {
    test("table: the oak has the color that it is given on the whole, near and from afar");
    using pathtracer::float3;
    const float3 color = pathtracer::vec3(0.55f, 0.40f, 0.27f);
    for (const float pixelMetres : {0.0001f, 0.002f, 0.02f}) {
        double sum[3] = {};
        const int kAcross = 700, kAlong = 300;
        for (int i = 0; i < kAcross; ++i) {
            for (int k = 0; k < kAlong; ++k) {
                const float across = (i + 0.5f) / kAcross * 0.6f - 0.3f, along = (k + 0.5f) / kAlong * 1.4f - 0.7f;
                const float3 here = pathtracer::oakColor(color, pathtracer::vec3(0.0125f, across, along), pixelMetres);
                sum[0] += here.x;
                sum[1] += here.y;
                sum[2] += here.z;
            }
        }
        const double count = kAcross * kAlong;
        CHECK_NEAR(sum[0] / count / color.x, 1, 0.025);
        CHECK_NEAR(sum[1] / count / color.y, 1, 0.025);
        CHECK_NEAR(sum[2] / count / color.z, 1, 0.025);
    }
}

}

void testTables(const std::string& folder) {
    testForm();
    testTouching();
    testArmAtTable();
    testOldTables(folder);
    testOak();
}
