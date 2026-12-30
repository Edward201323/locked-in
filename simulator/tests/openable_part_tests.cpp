
#include "openable_part_tests.h"

#include <atomic>
#include <filesystem>

#include "app/scene_physics.h"
#include "moving_piece.h"
#include "openable_part.h"
#include "part_looks.h"
#include "part_mesh.h"
#include "physics/openable.h"
#include "scene_file.h"
#include "scene_layout.h"
#include "solids/placement.h"
#include "drawn_and_touching.h"
#include "unit_testing.h"

namespace {
const std::atomic<bool> kNotCancelled{false};
const PartShape kOpenables[] = {PartShape::BoxWithLid, PartShape::CabinetWithDoor, PartShape::CabinetWithDrawer};
const double kWallMetres = 0.004;
const double kWhitestPaint = 0.93;

Vec3 usualSizeOf(PartShape shape) { return {0.12, 0.12, shape == PartShape::BoxWithLid ? 0.08 : 0.10}; }

Part partOf(PartShape shape, Vec3 sizeMetres) {
    Part part;
    part.id = 1;
    part.name = "thing";
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    return part;
}

Part partOf(PartShape shape, double opened = 0) {
    Part part = partOf(shape, usualSizeOf(shape));
    part.opening.share = opened;
    return part;
}

std::string nameOf(PartShape shape) {
    return shape == PartShape::BoxWithLid ? "lid" : shape == PartShape::CabinetWithDoor ? "door" : "drawer";
}

physics::Openable bodiesOf(const Part& part) { return physics::openable(formOf(part), physicsOf(part)); }

double reachOfCollisionShapes(const Part& part, Vec3 direction) {
    double farthest = -1e300;
    const physics::Openable bodies = bodiesOf(part);
    const auto include = [&](const std::vector<physics::Piece>& pieces, const physics::Pose& at) {
        for (const physics::Piece& piece : pieces) {
            const physics::Pose pose = at * piece.pose;
            const physics::Mat3 turn = mat3Of(pose.turn);
            farthest = std::max(
                farthest, dot(pose.position + turn * piece.shape->farthest(intoAxesOf(turn, direction)), direction));
        }
    };
    include(bodies.frame.pieces, {});
    include(bodies.moving.pieces, movingPoseOf(part));
    return farthest;
}

Vec3 randomSizeOf(PartShape shape, Random& random) {
    const Part part = partOf(shape);
    const auto side = [&](int axis) { return random.between(sideRangeOf(part, axis).low, 0.3); };
    return {side(0), side(1), side(2)};
}

void checkRoomInside(const Part& part, const std::string& which) {
    const double kLeastRoomMetres = 0.02;
    const physics::OpenableForm form = formOf(part);
    for (const auto& bin : {std::optional(form.frame), form.drawer}) {
        if (!bin) continue;
        const Vec3 inside{bin->size.x - 2 * kWallMetres, bin->size.y - 2 * kWallMetres, bin->size.z - kWallMetres};
        CHECK_MSG(std::min({inside.x, inside.y, inside.z}) > kLeastRoomMetres - 1e-12,
                  which + ": inside " + words(inside));
    }
}

void checkThatHandleBarFitsOnFront(const Part& part, const std::string& which) {
    const double kHalfBarMetres = 0.025, kFreeBeyondBarMetres = 0.0025;
    const physics::OpenableForm form = formOf(part);
    const Vec3 alongBar = mat3Of(form.handle.turn).y;
    const Vec3 fromMiddleOfFront = form.handle.position - form.front.at.position;
    const double metresToEdge =
        std::fabs(dot(form.front.size, alongBar)) / 2 - std::fabs(dot(fromMiddleOfFront, alongBar));
    CHECK_MSG(metresToEdge > kHalfBarMetres + kFreeBeyondBarMetres,
              which + ": " + number(metresToEdge) + " along the bar");
}

void testSizes() {
    test("openable: the smallest has room for the fingers beside its handle and for something inside, the largest is as large as a bin");
    const Vec3 smallest[] = {{0.030, 0.060, 0.028}, {0.028, 0.030, 0.060}, {0.037, 0.060, 0.040}};
    for (int i = 0; i < 3; ++i) {
        Part part = partOf(kOpenables[i]);
        const Part bin = partOf(PartShape::Bin, usualSizeOf(kOpenables[i]));
        for (int axis = 0; axis < 3; ++axis) {
            CHECK_NEAR(sideRangeOf(part, axis).low, alongAxis(smallest[i], axis), 1e-12);
            CHECK(sideRangeOf(part, axis).high == sideRangeOf(bin, axis).high);
        }
        for (const Vec3 size : {smallest[i], Vec3{1, 1, 1}}) {
            part.sizeMetres = size;
            const std::string which = nameOf(part.shape) + " " + words(size);
            CHECK_MSG(wallMetres(part) == kWallMetres, which);
            checkRoomInside(part, which);
            checkThatHandleBarFitsOnFront(part, which);
        }
    }
}

void testWeightAndReach() {
    test("openable: a part weighs what its two bodies do");
    Random random(11);
    for (const PartShape shape : kOpenables) {
        for (int i = 0; i < 5; ++i) {
            Part part = partOf(shape, randomSizeOf(shape, random));
            makeOf(part, kPartMaterials[i]);
            const physics::Openable bodies = bodiesOf(part);
            const double kg = physics::massOf(bodies.frame.pieces).kg + physics::massOf(bodies.moving.pieces).kg;
            CHECK_NEAR(massKg(part) / kg, 1, 1e-9);
        }
    }

    test("openable: how far it goes in any direction counts its handle and what is open, and its lowest point stands where it was put");
    for (const PartShape shape : kOpenables) {
        for (int i = 0; i < 60; ++i) {
            Part part = partOf(shape, randomSizeOf(shape, random));
            part.opening.share = i % 5 == 0 ? 0 : i % 5 == 1 ? 1 : random.next();
            part.opening.hingeSide = i % 2 ? physics::HingeSide::Left : physics::HingeSide::Right;
            const Vec3 direction = normalize({random.between(-1, 1), random.between(-1, 1), random.between(-1, 1)});
            CHECK_NEAR(reachMetres(part, direction), reachOfCollisionShapes(part, direction), 1e-9);
            part.turnDegrees = {random.between(-180, 180), random.between(-90, 90), random.between(-180, 180)};
            part.upMetres = 0.2;
            const Mat4 place = worldFromPart(part, 0.1);
            const Vec3 middle = transformPoint(place, {});
            const Vec3 down{-place.at(2, 0), -place.at(2, 1), -place.at(2, 2)};
            CHECK_NEAR(middle.z - reachOfCollisionShapes(part, down), 0.3, 1e-9);
        }
    }
}

void testHingeSides() {
    test("openable: a door on the left is the one on the right in a mirror, as whoever stands before it sees them");
    Part door = partOf(PartShape::CabinetWithDoor, {0.12, 0.10, 0.14});
    for (const double share : {0.0, 0.3, 1.0}) {
        door.opening.share = share;
        door.opening.hingeSide = physics::HingeSide::Right;
        const std::vector<Vec3> right = cornersOf(door);
        const double handleToTheLeftOfViewer = formOf(door).handle.position.y;
        CHECK(handleToTheLeftOfViewer > 0.03);
        door.opening.hingeSide = physics::HingeSide::Left;
        const std::vector<Vec3> left = cornersOf(door);
        for (const Vec3 way :
             {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0.6, 0.8, 0}, Vec3{0, 0, 1}}) {
            CHECK_NEAR(reachOf(left, way), reachOf(right, {way.x, -way.y, way.z}), 1e-12);
        }
    }
}

SavedScene sceneWithAllThree() {
    Random random(5);
    SavedScene saved;
    for (const PartShape shape : kOpenables) {
        for (const physics::Moves moves : {physics::Moves::Light, physics::Moves::Normal, physics::Moves::Stiff}) {
            Part part = partOf(shape, randomSizeOf(shape, random));
            part.id = static_cast<int>(saved.layout.parts.size()) + 1;
            part.name = nameOf(shape) + "-" + std::to_string(part.id);
            part.upMetres = random.next();
            part.color = {random.next(), random.next(), random.next()};
            part.opening = {
                random.next(), moves, physics::HingeSide::Right, {random.next(), random.next(), random.next()}};
            if (shape == PartShape::CabinetWithDoor && moves != physics::Moves::Normal) {
                part.opening.hingeSide = physics::HingeSide::Left;
            }
            saved.layout.parts.push_back(part);
        }
    }
    saved.layout.parts[0].opening.share = 0;
    saved.layout.parts[1].opening.share = 1;
    return saved;
}

bool open(const std::string& folder, SavedScene& scene, std::string& error) {
    return openScene(folder, nullptr, 1, kNotCancelled, scene, error);
}

std::string withFirstReplaced(std::string text, const std::string& from, const std::string& to) {
    const size_t at = text.find(from);
    CHECK_MSG(at != std::string::npos, from);
    return at == std::string::npos ? text : text.replace(at, from.size(), to);
}

int timesIn(const std::string& text, const std::string& word) {
    int times = 0;
    for (size_t at = text.find(word); at != std::string::npos; at = text.find(word, at + 1)) ++times;
    return times;
}

void testFileWithNonsense(const std::string& path, const std::string& text) {
    test("openable: a file with nonsense about what opens is not opened, and says why in plain words");
    const auto replaced = [&](const std::string& from, const std::string& to) {
        return withFirstReplaced(text, from, to);
    };
    struct Wrong {
        std::string text, why;
    };
    const std::vector<Wrong> wrongs = {
        {replaced("opening=\"1\"", "opening=\"1.01\""), "the opening of lid-2 is missing or wrong"},
        {replaced("opening=\"0\"", "opening=\"-0.1\""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening=\"0\"", "opening=\"wide\""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening=\"0\"", "opening=\"nan\""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening=\"0\" ", ""), "the opening of lid-1 is missing or wrong"},
        {replaced("opening_hue=\"0", "opening_hue=\"7"), "the opening_hue of lid-1 is missing or wrong"},
        {replaced("opening_strength=\"0", "opening_strength=\"-0"),
         "the opening_strength of lid-1 is missing or wrong"},
        {replaced("opening_brightness=\"0", "bright=\"0"), "the opening_brightness of lid-1 is missing or wrong"},
        {replaced("moves=\"stiff\"", "moves=\"stuck\""), "the moves of lid-3 is missing or wrong"},
        {replaced("moves=\"light\"", "moves=\"0\""), "the moves of lid-1 is missing or wrong"},
        {replaced("hinge=\"left\"", "hinge=\"top\""), "the hinge of door-4 is missing or wrong"},
        {replaced(" hinge=\"right\"", ""), "the hinge of door-5 is missing or wrong"},
        {replaced("width=\"0.", "width=\"0.02\" was=\"0."), "the width of lid-1 is missing or wrong"},
        {replaced("depth=\"0.", "depth=\"0.059\" was=\"0."), "the depth of lid-1 is missing or wrong"},
        {replaced("height=\"0.", "height=\"1.1\" was=\"0."), "the height of lid-1 is missing or wrong"},
        {replaced("shape=\"cabinet_with_door\"", "shape=\"cabinet\""), "the shape of door-4 is missing or wrong"},
    };
    for (const Wrong& wrong : wrongs) {
        writeFile(path + "/" + kSceneFile, wrong.text);
        SavedScene untouched;
        std::string error;
        CHECK_MSG(!open(path, untouched, error), wrong.why);
        CHECK_MSG(contains(error, wrong.why), error + " | not: " + wrong.why);
    }
}

void testSaving(const std::string& folder) {
    test("openable: what is saved is there again when it is opened, to the last digit, and is saved to the same bytes");
    const std::string path = folder + "/openables";
    const SavedScene saved = sceneWithAllThree();
    std::string error;
    CHECK_MSG(saveScene(path, saved, error), error);
    const std::string file = path + "/" + kSceneFile, text = readFile(file);
    SavedScene opened;
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout == saved.layout);
    CHECK_MSG(saveScene(path, opened, error), error);
    CHECK(readFile(file) == text);

    test("openable: each thing that can be set is a change to undo and to save");
    const auto isChange = [&](const char* what, const std::function<void(Part&)>& change) {
        SceneLayout changed = saved.layout;
        change(changed.parts[4]);
        CHECK_MSG(!(changed == saved.layout) && !wouldBeSavedAlike(changed, saved.layout), what);
    };
    isChange("opened", [](Part& part) { part.opening.share = std::nextafter(part.opening.share, 1); });
    isChange("moves", [](Part& part) { part.opening.moves = physics::Moves::Light; });
    isChange("hinge", [](Part& part) { part.opening.hingeSide = physics::HingeSide::Left; });
    isChange("hue", [](Part& part) { part.opening.color.hue += 0.001; });
    isChange("strength", [](Part& part) { part.opening.color.strength += 0.001; });
    isChange("brightness", [](Part& part) { part.opening.color.brightness += 0.001; });

    test("openable: a file says nothing of opening where nothing opens, and of a hinge only for a door");
    SavedScene others;
    for (const PartShape shape :
         {PartShape::Box, PartShape::Ball, PartShape::Cylinder, PartShape::Cup, PartShape::Bin, PartShape::Table}) {
        others.layout.parts.push_back(partOf(shape, {0.1, 0.1, 0.1}));
    }
    const std::string plain = folder + "/nothing-opens";
    CHECK_MSG(saveScene(plain, others, error), error);
    const std::string plainText = readFile(plain + "/" + kSceneFile);
    for (const char* const word : {"opening", "moves", "hinge"}) CHECK_MSG(!contains(plainText, word), word);
    CHECK_MSG(timesIn(text, "moves=") == 9 && timesIn(text, "hinge=") == 3, std::to_string(timesIn(text, "hinge=")));
    testFileWithNonsense(path, text);
}

void checkDrawnWhereItTouches(const Part& part) {
    const double kMostApartMetres = 0.0005, kRoundEdgesTakeAwayMetres = 0.0003;
    const physics::Openable bodies = bodiesOf(part);
    for (const PieceOfPart which : {PieceOfPart::Main, PieceOfPart::Moving}) {
        const bool isFrame = which == PieceOfPart::Main;
        const auto [drawnOutsideShapesMetres, shapesFromDrawnMetres] =
            mismatchBetween((isFrame ? bodies.frame : bodies.moving).pieces, makeMeshFor(meshKeyOf(part, which)));
        const std::string piece =
            nameOf(part.shape) + " " + words(part.sizeMetres) + (isFrame ? " frame: " : " what opens: ");
        CHECK_MSG(drawnOutsideShapesMetres < kMostApartMetres,
                  piece + "drawn " + number(drawnOutsideShapesMetres * 1000) + " mm outside of what touches");
        CHECK_MSG(shapesFromDrawnMetres < kMostApartMetres,
                  piece + "touches " + number(shapesFromDrawnMetres * 1000) + " mm away from what is drawn");
        CHECK_MSG(shapesFromDrawnMetres > kRoundEdgesTakeAwayMetres, piece + "its edges are sharp");
    }
}

void testDrawing() {
    test("openable: what is drawn and what touches are nowhere more than 0.5 mm apart, also of the smallest and a large one");
    for (const PartShape shape : kOpenables) {
        const Part usual = partOf(shape);
        for (const Vec3 size : {usual.sizeMetres, smallestSizeOf(usual), Vec3{0.3, 0.25, 0.2}}) {
            Part part = partOf(shape, size);
            checkDrawnWhereItTouches(part);
            if (shape != PartShape::CabinetWithDoor) continue;
            part.opening.hingeSide = physics::HingeSide::Left;
            checkDrawnWhereItTouches(part);
        }
    }

    test("openable: its meshes have no holes, and their faces and normals look outwards");
    for (const PartShape shape : kOpenables) {
        for (const PieceOfPart which : {PieceOfPart::Main, PieceOfPart::Moving}) {
            const Part part = partOf(shape);
            const Mesh mesh = makeMeshFor(meshKeyOf(part, which));
            const auto [openEdges, wrongNormals] = meshFaultsOf(mesh);
            CHECK_MSG(openEdges == 0 && wrongNormals == 0,
                      nameOf(shape) + ": " + std::to_string(openEdges) + " " + std::to_string(wrongNormals));
        }
    }

    test("openable: it is drawn as two things of its material, each in its own color, and what opens stands as far open as it is placed");
    for (const PartShape shape : kOpenables) {
        for (const PartMaterial& material : {kPlastic, kWood, kMetal}) {
            Part part = partOf(shape, 0.4);
            makeOf(part, material);
            part.color = {0.1, 0.5, 0.9};
            part.opening.color = {0.6, 0.7, 0.8};
            const std::vector<PartLook> looks = looksOf(part);
            CHECK(looks.size() == 2);
            if (looks.size() != 2) continue;
            CHECK(length(looks[0].material.color - screenRgbOf(part.color) * kWhitestPaint) < 1e-12);
            CHECK(length(looks[1].material.color - screenRgbOf(part.opening.color) * kWhitestPaint) < 1e-12);
            for (const PartLook& look : looks) {
                CHECK(look.material.pattern == material.look.pattern &&
                      look.material.metallic == material.look.metallic);
            }
            std::vector<Vec3> all;
            for (const PartLook& look : looks) {
                for (const Vec3 corner : allCorners(makeMeshFor(look.mesh))) {
                    all.push_back(transformPoint(look.partFromMesh, corner));
                }
            }
            for (const Vec3 way :
                 {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0, 0, 1}, Vec3{0, 0, -1}}) {
                CHECK_NEAR(reachOf(all, way), reachOfCollisionShapes(part, way), 0.0005);
            }
        }
    }
}

const double kTouchingGapMetres = 0.00003;
const double kRoundedEdgeMetres = 0.0008;

SceneLayout layoutOf(std::vector<Part> parts) {
    SceneLayout layout;
    for (size_t i = 0; i < parts.size(); ++i) parts[i].id = static_cast<int>(i) + 1;
    layout.parts = std::move(parts);
    return layout;
}

Part withMiddleAt(Part part, Vec3 middle) {
    part.xMetres = middle.x;
    part.yMetres = middle.y;
    part.upMetres = middle.z - reachMetres(part, {0, 0, -1});
    return part;
}

Part ballOf(double across, Vec3 middle) {
    return withMiddleAt(partOf(PartShape::Ball, {across, across, across}), middle);
}

Part boxOf(Vec3 size, Vec3 middle) { return withMiddleAt(partOf(PartShape::Box, size), middle); }
Part turned(Part part, Vec3 degrees) {
    part.turnDegrees = degrees;
    return part;
}

Part openedTo(Part part, double share) {
    part.opening.share = share;
    return part;
}

Vec3 middleOfHollowInRoom(const Part& part) {
    const physics::OpenableForm form = formOf(part);
    const Vec3 inPart = form.drawer ? (movingPoseOf(part) * form.drawer->at).position : form.frame.at.position;
    return transformPoint(worldFromPart(part, 0), inPart);
}

Vec3 middleOfHandleBarInRoom(const Part& part) {
    const physics::Pose bar =
        movingPoseOf(part) * formOf(part).handle * physics::Pose{{0, 0, physics::kBarHandle.height - 0.005}, {}};
    return transformPoint(worldFromPart(part, 0), bar.position);
}

const physics::OpenableForm::Block& binOf(const physics::OpenableForm& form) {
    return form.drawer ? *form.drawer : form.frame;
}

void testThingsInside(Placement& placement) {
    test("openable: what lies in one, shut or open, is not inside it, and what is in a wall, in the lid or in the handle is");
    for (const PartShape shape : kOpenables) {
        for (const double share : {0.0, 0.5, 1.0}) {
            for (const Vec3 turn : {Vec3{}, Vec3{0, 0, 35}, Vec3{20, -30, 70}}) {
                const Part part = withMiddleAt(turned(partOf(shape, share), turn), {0.3, 0.1, 0.4});
                const std::string which = nameOf(shape) + " " + number(share);
                const auto insideEachOtherWithBall = [&](double across, Vec3 middle) {
                    return placement.insideEachOther(layoutOf({part, ballOf(across, middle)}));
                };
                CHECK_MSG(insideEachOtherWithBall(0.03, middleOfHollowInRoom(part)).empty(), which);
                CHECK_MSG(insideEachOtherWithBall(0.03, middleOfHandleBarInRoom(part)).size() == 1, which + ", handle");
                const Vec3 inFront =
                    transformPoint(worldFromPart(part, 0), (movingPoseOf(part) * formOf(part).front.at).position);
                CHECK_MSG(insideEachOtherWithBall(0.02, inFront).size() == 1, which + ", front");
            }
        }
    }

    test("openable: a thing that is let down into an open box or drawer lands on its floor");
    for (const PartShape shape : {PartShape::BoxWithLid, PartShape::CabinetWithDrawer}) {
        const Part part = withMiddleAt(openedTo(turned(partOf(shape), {0, 0, 25}), 1), {0.3, 0, 0.1});
        const Vec3 hollow = middleOfHollowInRoom(part);
        const SceneLayout layout = layoutOf({part, boxOf({0.03, 0.03, 0.03}, {hollow.x, hollow.y, 0.4})});
        const Placement::StraightWay way = placement.straightWay(layout, layout.parts[1], {0, 0, -0.4});
        const physics::OpenableForm form = formOf(part);
        CHECK(way.stoppedBy == 1);
        CHECK_NEAR(0.4 + way.done.z - 0.015, hollow.z - binOf(form).size.z / 2 + form.wall, kTouchingGapMetres);
        SceneLayout landed = layout;
        landed.parts[1].upMetres += way.done.z;
        CHECK(placement.insideEachOther(landed).empty());
    }
}

void testDragging(Placement& placement) {
    test("openable: when it is dragged, its handle and its open door stop at what is in their way, and so does what is dragged there");
    const double kShareOpenedBy90Degrees = 90.0 / 110;
    for (const PartShape shape : {PartShape::CabinetWithDoor, PartShape::CabinetWithDrawer}) {
        for (const double share : {0.0, 0.6}) {
            const bool isOpenDoor = shape == PartShape::CabinetWithDoor && share > 0;
            Part part = withMiddleAt(openedTo(partOf(shape), share), {0, 0, 0.2});
            if (isOpenDoor) part.opening.share = kShareOpenedBy90Degrees;
            const double front = -reachMetres(part, {-1, 0, 0});
            Vec3 farthestReachingPoint = middleOfHandleBarInRoom(part);
            if (isOpenDoor) {
                farthestReachingPoint.y = -0.0575;
                farthestReachingPoint.z = 0.17;
            }
            const SceneLayout layout =
                layoutOf({part, boxOf({0.02, 0.02, 0.02}, {-0.4, farthestReachingPoint.y, farthestReachingPoint.z})});
            const double free = front - (-0.4 + 0.01);
            const std::string which = nameOf(shape) + " " + number(share);
            const Vec3 done = placement.levelWay(layout, layout.parts[0], {-0.3, 0, 0});
            CHECK_MSG(std::fabs(-done.x - free) < kRoundedEdgeMetres,
                      which + ": " + number(-done.x) + " of " + number(free));
            const Vec3 doneByBox = placement.levelWay(layout, layout.parts[1], {0.3, 0, 0});
            CHECK_MSG(std::fabs(doneByBox.x - free) < kRoundedEdgeMetres,
                      which + ": " + number(doneByBox.x) + " of " + number(free));
        }
    }
}

void testOpeningUntilStopped(Placement& placement) {
    test("openable: a lid, a door and a drawer open as far as nothing is in the way, and it says what is");
    for (const PartShape shape : kOpenables) {
        const Part shut = withMiddleAt(partOf(shape), {0, 0, 0.2});
        const Vec3 inTheWay = shape == PartShape::BoxWithLid        ? Vec3{0.03, 0, 0.35}
                              : shape == PartShape::CabinetWithDoor ? Vec3{-0.107, -0.024, 0.2}
                                                                    : Vec3{-0.13, 0.03, 0.2};
        const SceneLayout layout = layoutOf({shut, boxOf({0.03, 0.03, 0.03}, inTheWay)});
        const SceneLayout halfOpen = placement.withChanged(layout, openedTo(layout.parts[0], 0.5));
        const SceneLayout fullyOpen = placement.withChanged(layout, openedTo(layout.parts[0], 1));
        const std::optional<Placement::Pair> pair = placement.hindrance(layout, halfOpen);
        CHECK_MSG(pair && pair->partId == 1 && pair->otherId == 2, nameOf(shape));
        if (shape == PartShape::CabinetWithDrawer) CHECK(placement.hindrance(layout, fullyOpen).has_value());
        CHECK_MSG(!placement.hindrance(layoutOf({shut}), layoutOf({openedTo(shut, 1)})), nameOf(shape));
    }
}

void testDrawerTakesThingsAlong(Placement& placement) {
    test("openable: a drawer takes along what lies in it, and what lies on that, and nothing else");
    for (const double degrees : {0.0, 35.0}) {
        const Part cabinet =
            withMiddleAt(turned(openedTo(partOf(PartShape::CabinetWithDrawer), 1), {0, 0, degrees}), {0.2, 0.1, 0.05});
        const physics::OpenableForm form = formOf(cabinet);
        const Vec3 hollow = middleOfHollowInRoom(cabinet);
        const double floor = hollow.z - form.drawer->size.z / 2 + form.wall;
        const Part inDrawer = boxOf({0.03, 0.03, 0.03}, {hollow.x, hollow.y, floor + 0.015 + 0.00001});
        const Part onThat = boxOf({0.02, 0.02, 0.02}, {hollow.x, hollow.y, floor + 0.04 + 0.00002});
        const Part onCabinet = boxOf({0.03, 0.03, 0.03}, {0.2, 0.1, 0.115 + 0.00001});
        const Part elsewhere = boxOf({0.03, 0.03, 0.03}, {-0.2, 0, 0.015});
        const SceneLayout layout = layoutOf({cabinet, inDrawer, onThat, onCabinet, elsewhere});
        const SceneLayout shut = placement.withChanged(layout, openedTo(cabinet, 0));
        CHECK(!placement.hindrance(layout, shut));
        const double slidOutMetres = form.highest;
        const Vec3 wayShut{slidOutMetres * std::cos(degrees * kRadiansPerDegree),
                           slidOutMetres * std::sin(degrees * kRadiansPerDegree), 0};
        for (size_t i = 0; i < layout.parts.size(); ++i) {
            const Part &before = layout.parts[i], &after = shut.parts[i];
            const Vec3 done{after.xMetres - before.xMetres, after.yMetres - before.yMetres,
                            after.upMetres - before.upMetres};
            const bool goesAlong = i == 1 || i == 2;
            CHECK_MSG(length(done - (goesAlong ? wayShut : Vec3{})) < 1e-12,
                      "part " + std::to_string(i + 1) + ": " + words(done));
        }
        const SceneLayout again = placement.withChanged(shut, openedTo(shut.parts[0], 1));
        for (size_t i = 0; i < layout.parts.size(); ++i) {
            const Part &before = layout.parts[i], &after = again.parts[i];
            CHECK(std::hypot(after.xMetres - before.xMetres, after.yMetres - before.yMetres) < 1e-12);
        }
    }
}

void testMadeHigher(Placement& placement) {
    test("openable: made higher, it lifts what stands on it, and not what lies in it, whether it is open or not");
    for (const PartShape shape : kOpenables) {
        for (const double share : {0.0, 0.7}) {
            const Part part = withMiddleAt(openedTo(partOf(shape), share), {0, 0, usualSizeOf(shape).z / 2});
            const Vec3 hollow = middleOfHollowInRoom(part);
            const physics::OpenableForm form = formOf(part);
            const double floor = form.drawer ? hollow.z - form.drawer->size.z / 2 + form.wall : form.wall;
            std::vector<Part> parts = {part, boxOf({0.02, 0.02, 0.02}, {hollow.x, hollow.y, floor + 0.01 + 0.00001})};
            const bool hasTop = shape != PartShape::BoxWithLid || share == 0;
            if (hasTop) parts.push_back(boxOf({0.03, 0.03, 0.03}, {0.03, 0, part.sizeMetres.z + 0.015 + 0.00001}));
            const SceneLayout layout = layoutOf(parts);
            for (const double more : {0.05, -0.02}) {
                Part changed = layout.parts[0];
                changed.sizeMetres.z += more;
                const SceneLayout after = placement.withChanged(layout, changed);
                CHECK_NEAR(after.parts[1].upMetres, layout.parts[1].upMetres, 1e-12);
                if (hasTop) CHECK_NEAR(after.parts[2].upMetres, layout.parts[2].upMetres + more, 1e-12);
                CHECK_MSG(!placement.hindrance(layout, after), nameOf(shape) + " " + number(share));
            }
        }
    }
}

void testOpeningOnItsSide(Placement& placement) {
    test("openable: while it opens its frame stays where it is, also when it lies on its side, and the floor is in the way as a table is");
    const Vec3 kFrontLooksDown{0, -90, 0};
    const Part lying = withMiddleAt(turned(partOf(PartShape::CabinetWithDoor), kFrontLooksDown), {0, 0, 0.3});
    const auto middleOf = [](const Part& part) { return transformPoint(worldFromPart(part, 0), {}); };
    const SceneLayout layout = layoutOf({lying});
    const SceneLayout open = placement.withChanged(layout, openedTo(layout.parts[0], 0.8));
    CHECK(length(middleOf(open.parts[0]) - middleOf(lying)) < 1e-12);
    CHECK(open.parts[0].upMetres < lying.upMetres - 0.05);
    CHECK(!placement.hindrance(layout, open));
    const SceneLayout openedFurtherInSameEdit = placement.withChanged(layout, openedTo(open.parts[0], 1));
    CHECK(length(middleOf(openedFurtherInSameEdit.parts[0]) - middleOf(lying)) < 1e-12);
    Part onFloor = layout.parts[0];
    onFloor.upMetres = 0;
    const SceneLayout layoutOnFloor = layoutOf({onFloor});
    const SceneLayout intoFloor = placement.withChanged(layoutOnFloor, openedTo(onFloor, 0.8));
    const std::optional<Placement::Pair> pair = placement.hindrance(layoutOnFloor, intoFloor);
    CHECK(pair && pair->otherId == Placement::kFloor);
}

void testFreePlace(Placement& placement) {
    test("openable: a new one, open or not, finds a place where it is in nothing and can open");
    for (const PartShape shape : kOpenables) {
        const Part table = withMiddleAt(partOf(PartShape::Table, {0.52, 0.4, 0.03}), {0.09, 0, 0.015});
        SceneLayout scene = layoutOf({table, boxOf({0.05, 0.05, 0.05}, {0.2, -0.05, 0.055})});
        for (int i = 0; i < 4; ++i) {
            Part part = turned(partOf(shape, i % 2), {0, 0, i * 40.0});
            part.id = 10 + i;
            const std::optional<Part> placed = placement.onFreePlace(scene, part, 0.25, -0.12);
            CHECK(placed.has_value());
            if (!placed) continue;
            scene.parts.push_back(*placed);
            for (const double share : {0.0, 0.2, 0.5, 0.8, 1.0}) {
                CHECK(!placement.hindrance(scene, placement.withChanged(scene, openedTo(*placed, share))));
            }
        }
        CHECK(placement.insideEachOther(scene).empty());
    }
}

Part anchored(Part part) {
    part.isAnchored = true;
    return part;
}

struct Played {
    ScenePhysics physics;

    Played(const SceneLayout& layout, double seconds) {
        const double kPictureSeconds = 1.0 / 60;
        physics.play(layout);
        for (double time = 0; time < seconds; time += kPictureSeconds) physics.letTimePass(kPictureSeconds);
    }
    Vec3 middleOf(int id) const { return transformPoint(physics.moved().at(id), {}); }
};

void testPlayAndReset() {
    test("openable: the physics begins with it as far open as it was placed, and Reset leaves nothing of the run");
    for (const PartShape shape : kOpenables) {
        for (const physics::HingeSide side : {physics::HingeSide::Right, physics::HingeSide::Left}) {
            Part part = withMiddleAt(turned(partOf(shape, 0.7), {5, 10, 40}), {0.1, 0.2, 0.4});
            part.opening.hingeSide = side;
            for (const bool isAnchored : {false, true}) {
                part.isAnchored = isAnchored;
                const SceneLayout layout = layoutOf({part});
                const SceneBodies bodies = bodiesOf(layout);
                const Mat4 placed = worldFromPart(part, layout.floorZ);
                const SceneMovingPiece& openable = bodies.movingPieces.at(1);
                CHECK_NEAR(bodies.world.angle(openable.hinge), 0.7 * formOf(part).highest, 1e-12);
                CHECK(apart(physics::matrixOf(bodies.world.pose(openable.base)), placed) < 1e-9);
                CHECK(apart(physics::matrixOf(bodies.world.pose(openable.body)),
                            placed * physics::matrixOf(movingPoseOf(part))) < 1e-9);
                CHECK(bodies.bodyOfPart.count(1) == (isAnchored ? 0 : 1));

                ScenePhysics physics;
                physics.play(layout);
                CHECK(physics.moved().size() == (isAnchored ? 0 : 1) && physics.opened().size() == 1);
                CHECK_NEAR(physics.opened().at(1).share, 0.7, 1e-12);
                physics.letTimePass(0.1);
                physics.reset();
                CHECK(physics.moved().empty() && physics.opened().empty() && layout == layoutOf({part}));
            }
        }
    }
}

void checkStaysAsFarOpen(const Part& part) {
    const SceneLayout layout = layoutOf({part});
    const Played played(layout, 2);
    const double shareAfterwards = played.physics.opened().at(1).share;
    CHECK_MSG(std::fabs(shareAfterwards - part.opening.share) < 0.002,
              nameOf(part.shape) + ": " + number(shareAfterwards));
    if (!part.isAnchored) {
        CHECK(apart(played.physics.moved().at(1), worldFromPart(part, layout.floorZ)) < 0.0005);
    }
}

void testLeftAlone() {
    test("openable: left alone on a table, anchored or not, it stays as far open as it was placed");
    for (const PartShape shape : kOpenables) {
        for (const double share : {0.0, 0.3, 0.6}) {
            for (const physics::Moves moves : {physics::Moves::Normal, physics::Moves::Stiff}) {
                Part part = withMiddleAt(partOf(shape, share), {0, 0, usualSizeOf(shape).z / 2});
                part.opening.moves = moves;
                checkStaysAsFarOpen(part);
                checkStaysAsFarOpen(anchored(part));
            }
        }
    }

    test("openable: a light lid that is placed low falls shut, and a normal one stays");
    for (const physics::Moves moves : {physics::Moves::Light, physics::Moves::Normal}) {
        Part part = withMiddleAt(partOf(PartShape::BoxWithLid, 0.35), {0, 0, 0.04});
        part.opening.moves = moves;
        const double shareAfterwards = Played(layoutOf({part}), 2).physics.opened().at(1).share;
        CHECK_MSG(moves == physics::Moves::Light ? shareAfterwards < 0.01 : std::fabs(shareAfterwards - 0.35) < 0.002,
                  number(shareAfterwards));
    }
}

void testThingsStayInside() {
    test("openable: what was put into an open box or drawer lies in it, and what one was shut over stays in it, also when it is dropped");
    const int kContainerId = 1, kBallId = 2, kBoxId = 3;
    for (const PartShape shape : {PartShape::BoxWithLid, PartShape::CabinetWithDrawer}) {
        for (const double share : {1.0, 0.0}) {
            const bool isDroppedOntoEdge = share == 0;
            const Vec3 turn{isDroppedOntoEdge ? 25.0 : 0, 0, 20};
            const Part part = withMiddleAt(turned(partOf(shape, share), turn),
                                           {0, 0, isDroppedOntoEdge ? 0.3 : usualSizeOf(shape).z / 2});
            const physics::OpenableForm form = formOf(part);
            const physics::OpenableForm::Block& bin = binOf(form);
            const Vec3 hollow = middleOfHollowInRoom(part);
            const Part ball = ballOf(0.03, hollow + Vec3{0.02, 0.02, 0});
            const Part box = boxOf({0.02, 0.02, 0.02}, hollow + Vec3{-0.02, -0.02, 0});
            const Played played(layoutOf({part, ball, box}), 3);
            for (const int id : {kBallId, kBoxId}) {
                const Mat4 bodyWithHollow = form.drawer ? played.physics.opened().at(kContainerId).place
                                                        : played.physics.moved().at(kContainerId);
                const Vec3 inside =
                    transformPoint(inverse(bodyWithHollow * physics::matrixOf(bin.at)), played.middleOf(id));
                const bool isIn = std::fabs(inside.x) < bin.size.x / 2 && std::fabs(inside.y) < bin.size.y / 2 &&
                                  std::fabs(inside.z) < bin.size.z / 2;
                CHECK_MSG(isIn, nameOf(shape) + " " + number(share) + ": " + words(inside));
                const double halfThing = id == kBallId ? 0.015 : 0.01;
                if (!isDroppedOntoEdge) CHECK_NEAR(inside.z, -bin.size.z / 2 + kWallMetres + halfThing, 0.0005);
            }
        }
    }
}

}

void testOpenableParts(const std::string& folder) {
    testSizes();
    testWeightAndReach();
    testHingeSides();
    testSaving(folder);
    testDrawing();
    Placement placement;
    testThingsInside(placement);
    testDragging(placement);
    testOpeningUntilStopped(placement);
    testDrawerTakesThingsAlong(placement);
    testMadeHigher(placement);
    testOpeningOnItsSide(placement);
    testFreePlace(placement);
    testPlayAndReset();
    testLeftAlone();
    testThingsStayInside();
}
