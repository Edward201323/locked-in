#include "control_part_tests.h"

#include <atomic>
#include <filesystem>

#include "app/recorded_world.h"
#include "app/scene_physics.h"
#include "control_part.h"
#include "drawn_and_touching.h"
#include "moving_piece.h"
#include "openable_part.h"
#include "part_looks.h"
#include "part_mesh.h"
#include "physics/control.h"
#include "scene_file.h"
#include "scene_layout.h"
#include "scene_with_arm.h"
#include "solids/placement.h"
#include "unit_testing.h"

namespace {
using physics::ControlKind;

const std::atomic<bool> kNotCancelled{false};
const double kWhitestPaint = 0.93;
const PartShape kControls[] = {PartShape::Button, PartShape::Switch, PartShape::Knob};

ControlKind kindOf(PartShape shape) { return *controlKindOf(shape); }

std::string nameOf(PartShape shape) {
    return shape == PartShape::Button ? "button" : shape == PartShape::Switch ? "switch" : "knob";
}

double heightOf(const Part& part) { return reachMetres(part, {0, 0, 1}) + reachMetres(part, {0, 0, -1}); }

std::vector<double> sizesOf(PartShape shape) {
    const physics::ControlRange sizes = physics::sizesOf(kindOf(shape));
    return {sizes.least, sizes.common, sizes.most};
}

Part partOf(PartShape shape, double sizeMetres, double share = 0) {
    Part part;
    part.id = 1;
    part.name = nameOf(shape);
    part.shape = shape;
    giveUsualMaterial(part);
    giveControlSize(part, sizeMetres);
    part.opening.share = share;
    return part;
}

Part partOf(PartShape shape) { return partOf(shape, physics::sizesOf(kindOf(shape)).common); }

Part boxOf(Vec3 size, double x, double y, double up) {
    Part box;
    box.name = "box";
    box.sizeMetres = size;
    box.xMetres = x;
    box.yMetres = y;
    box.upMetres = up;
    return box;
}

SceneLayout layoutOf(std::vector<Part> parts) {
    SceneLayout layout;
    for (size_t i = 0; i < parts.size(); ++i) parts[i].id = static_cast<int>(i) + 1;
    layout.parts = std::move(parts);
    return layout;
}

physics::Control bodiesOf(const Part& part) {
    return physics::control(controlFormOf(part), physicsOf(part), part.resistance);
}

double reachOfCollisionShapes(const Part& part, Vec3 direction) {
    double farthest = -1e300;
    const physics::Control bodies = bodiesOf(part);
    const auto include = [&](const std::vector<physics::Piece>& pieces, const physics::Pose& at) {
        for (const physics::Piece& piece : pieces) {
            const physics::Pose pose = at * piece.pose;
            const physics::Mat3 turn = mat3Of(pose.turn);
            farthest = std::max(
                farthest, dot(pose.position + turn * piece.shape->farthest(intoAxesOf(turn, direction)), direction));
        }
    };
    include(bodies.base.pieces, {});
    include(bodies.moving.pieces, movingPoseOf(part));
    return farthest;
}

void testMeasures() {
    test("control part: a new one is of plastic, anchored and of the common resistance, and its sizes are those of the physics");
    for (const PartShape shape : kControls) {
        const Part part = partOf(shape);
        CHECK(isControl(part) && hasMovingPiece(part) && !isOpenable(part));
        CHECK(part.isAnchored && materialOf(part) == materialOf(boxOf({0.1, 0.1, 0.1}, 0, 0, 0)));
        const physics::ControlRange resistances = physics::resistancesOf(kindOf(shape));
        CHECK(part.resistance == resistances.common);
        CHECK(resistanceRangeOf(part).low == resistances.least && resistanceRangeOf(part).high == resistances.most);
        for (const double size : sizesOf(shape)) {
            const Part sized = partOf(shape, size);
            CHECK_NEAR(controlSizeOf(sized), size, 1e-15);
            CHECK_VEC(controlFormOf(sized).base.size, sized.sizeMetres, 1e-15);
            for (int axis = 0; axis < 3; ++axis) {
                CHECK_MSG(sideRangeOf(sized, axis).holds(alongAxis(sized.sizeMetres, axis)),
                          nameOf(shape) + number(size));
            }
        }
    }

    test("control part: made wider or deeper it stays square, and as high as it was");
    for (const PartShape shape : kControls) {
        const Part part = partOf(shape);
        for (const int axis : {0, 1}) {
            CHECK_VEC(sizeWithSide(part, axis, 0.05), (Vec3{0.05, 0.05, part.sizeMetres.z}), 0);
        }
        CHECK_VEC(sizeWithSide(part, 2, 0.05), part.sizeMetres, 0);
        CHECK(allowedSideOf(part, 2).low == part.sizeMetres.z && allowedSideOf(part, 2).high == part.sizeMetres.z);
    }

    test("control part: it weighs what its two bodies do");
    for (const PartShape shape : kControls) {
        for (const double size : sizesOf(shape)) {
            Part part = partOf(shape, size);
            makeOf(part, kMetal);
            const physics::Control bodies = bodiesOf(part);
            CHECK_NEAR(
                massKg(part) / (physics::massOf(bodies.base.pieces).kg + physics::massOf(bodies.moving.pieces).kg), 1,
                1e-9);
        }
    }

    test("control part: how far it goes in any direction counts what moves as it is set, and its lowest point stands where it was put");
    Random random(12);
    for (const PartShape shape : kControls) {
        for (int i = 0; i < 60; ++i) {
            Part part = partOf(shape, sizesOf(shape)[i % 3], i % 4 == 0 ? 0 : i % 4 == 1 ? 1 : random.next());
            const Vec3 direction = normalize({random.between(-1, 1), random.between(-1, 1), random.between(-1, 1)});
            CHECK_NEAR(reachMetres(part, direction), reachOfCollisionShapes(part, direction), 1e-9);
            part.turnDegrees = {random.between(-180, 180), random.between(-90, 90), random.between(-180, 180)};
            part.upMetres = 0.2;
            const Mat4 place = worldFromPart(part, 0.1);
            const Vec3 down{-place.at(2, 0), -place.at(2, 1), -place.at(2, 2)};
            CHECK_NEAR(transformPoint(place, {}).z - reachOfCollisionShapes(part, down), 0.3, 1e-9);
        }
    }
}

SavedScene sceneWithAllThree() {
    Random random(6);
    SavedScene saved;
    for (const PartShape shape : kControls) {
        const Range resistances = resistanceRangeOf(partOf(shape));
        for (const double size : sizesOf(shape)) {
            Part part = partOf(shape, size, random.next());
            part.id = static_cast<int>(saved.layout.parts.size()) + 1;
            part.name += "-" + std::to_string(part.id);
            part.isAnchored = part.id % 2;
            part.resistance = part.id % 3 == 0   ? resistances.low
                              : part.id % 3 == 1 ? resistances.high
                                                 : random.between(resistances.low, resistances.high);
            part.color = {random.next(), random.next(), random.next()};
            part.opening.color = {random.next(), random.next(), random.next()};
            saved.layout.parts.push_back(part);
        }
    }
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

void testSaving(const std::string& folder) {
    test("control part: what is saved is there again when it is opened, to the last digit, and is saved to the same bytes");
    const std::string path = folder + "/controls";
    const SavedScene saved = sceneWithAllThree();
    std::string error;
    CHECK_MSG(saveScene(path, saved, error), error);
    const std::string file = path + "/" + kSceneFile, text = readFile(file);
    SavedScene opened;
    CHECK_MSG(open(path, opened, error), error);
    CHECK(opened.layout == saved.layout);
    CHECK_MSG(saveScene(path, opened, error), error);
    CHECK(readFile(file) == text);

    test("control part: each thing that can be set is a change to undo and to save");
    const auto isChange = [&](const char* what, const std::function<void(Part&)>& change) {
        SceneLayout changed = saved.layout;
        change(changed.parts[4]);
        CHECK_MSG(!(changed == saved.layout) && !wouldBeSavedAlike(changed, saved.layout), what);
    };
    isChange("set to", [](Part& part) { part.opening.share = std::nextafter(part.opening.share, 1); });
    isChange("resistance", [](Part& part) { part.resistance = std::nextafter(part.resistance, 100); });
    isChange("size", [](Part& part) { giveControlSize(part, controlSizeOf(part) + 0.0005); });
    isChange("color", [](Part& part) { part.opening.color.hue += 0.001; });
    isChange("anchored", [](Part& part) { part.isAnchored = !part.isAnchored; });

    test("control part: a file says nothing of a resistance where nothing resists, and one with nonsense is not opened");
    SavedScene others;
    others.layout.parts.push_back(boxOf({0.1, 0.1, 0.1}, 0, 0, 0));
    const std::string plain = folder + "/no-controls";
    CHECK_MSG(saveScene(plain, others, error), error);
    for (const char* const word : {"set_to", "resistance", "moving_"}) {
        CHECK_MSG(!contains(readFile(plain + "/" + kSceneFile), word), word);
    }
    const auto replaced = [&](const std::string& from, const std::string& to) {
        return withFirstReplaced(text, from, to);
    };
    const std::vector<std::pair<std::string, std::string>> wrongs = {
        {replaced("set_to=\"0", "set_to=\"7"), "the set_to of button-1 is missing or wrong"},
        {replaced("set_to=\"0", "set=\"0"), "the set_to of button-1 is missing or wrong"},
        {replaced("resistance=\"", "resistance=\"1"), "the resistance of button-1 is missing or wrong"},
        {replaced("resistance=\"", "resistance=\"nan"), "the resistance of button-1 is missing or wrong"},
        {replaced("moving_hue=\"0", "moving_hue=\"3"), "the moving_hue of button-1 is missing or wrong"},
        {replaced("width=\"0.", "width=\"0.9"), "the width of button-1 is missing or wrong"},
        {replaced("depth=\"0.02", "depth=\"0.03"), "the depth of button-1 is missing or wrong"},
        {replaced("height=\"0.0", "height=\"0.1"), "the height of button-1 is missing or wrong"},
        {replaced("shape=\"button\"", "shape=\"bell\""), "the shape of button-1 is missing or wrong"},
    };
    for (const auto& [wrong, why] : wrongs) {
        writeFile(file, wrong);
        SavedScene untouched;
        CHECK_MSG(!open(path, untouched, error), why);
        CHECK_MSG(contains(error, why), error + " | not: " + why);
    }
}

void checkDrawnWhereItTouches(const Part& part, const physics::Control& bodies, PieceOfPart which) {
    const double kMostApartMetres = 0.0005;
    const bool isBase = which == PieceOfPart::Main;
    const Mesh mesh = makeMeshFor(meshKeyOf(part, which));
    const auto [drawnOutsideShapesMetres, shapesFromDrawnMetres] =
        mismatchBetween((isBase ? bodies.base : bodies.moving).pieces, mesh);
    const auto [openEdges, wrongNormals] = meshFaultsOf(mesh);
    const std::string piece =
        nameOf(part.shape) + " " + number(controlSizeOf(part)) + (isBase ? " base: " : " what moves: ");
    CHECK_MSG(drawnOutsideShapesMetres < kMostApartMetres && shapesFromDrawnMetres < kMostApartMetres,
              piece + number(drawnOutsideShapesMetres * 1000) + " and " + number(shapesFromDrawnMetres * 1000) + " mm");
    CHECK_MSG(openEdges == 0 && wrongNormals == 0,
              piece + std::to_string(openEdges) + " " + std::to_string(wrongNormals));
}

void checkThatItLiesOnBody(const Part& part, PieceOfPart piece, const physics::BodyPlan& body,
                           const Mat4& bodyFromPiece) {
    double metresAbove = 0;
    for (const Vec3 corner : allCorners(makeMeshFor(meshKeyOf(part, piece)))) {
        metresAbove =
            std::max(metresAbove, metresOutside(placedShapesOf(body.pieces), transformPoint(bodyFromPiece, corner)));
    }
    CHECK_MSG(metresAbove > 0.0001 && metresAbove < 0.0005, nameOf(part.shape) + number(metresAbove * 1000) + " mm");
}

void checkDrawnAsFarAsItIsSet(const Part& part) {
    const std::vector<PartLook> looks = looksOf(part);
    std::vector<Vec3> drawn;
    for (int i = 0; i < 2; ++i) {
        for (const Vec3 corner : allCorners(makeMeshFor(looks[i].mesh))) {
            drawn.push_back(transformPoint(looks[i].partFromMesh, corner));
        }
    }
    for (const Vec3 way : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0}, Vec3{0, 0, 1},
                           Vec3{0, 0, -1}, normalize(Vec3{1, 0, 2}), normalize(Vec3{-1, 0, 2})}) {
        const double drawnReach = reachOf(drawn, way), collisionReach = reachOfCollisionShapes(part, way);
        CHECK_MSG(std::fabs(drawnReach - collisionReach) < 0.0005,
                  nameOf(part.shape) + " " + number(controlSizeOf(part)) + " set to " + number(part.opening.share) +
                      ", " + words(way) + ": " + number((drawnReach - collisionReach) * 1000) + " mm");
    }
}

void testDrawnWhereItTouches() {
    test("control part: what is drawn and what touches are nowhere more than 0.5 mm apart, and its meshes have no holes");
    for (const PartShape shape : kControls) {
        for (const double size : sizesOf(shape)) {
            const Part part = partOf(shape, size);
            const physics::Control bodies = bodiesOf(part);
            for (const PieceOfPart which : {PieceOfPart::Main, PieceOfPart::Moving}) {
                checkDrawnWhereItTouches(part, bodies, which);
            }
            for (const PartLook& look : looksOf(part)) {
                if (look.mesh.piece == PieceOfPart::Light) {
                    checkThatItLiesOnBody(part, PieceOfPart::Light, bodies.base, look.partFromMesh);
                }
            }
            if (shape == PartShape::Knob) checkThatItLiesOnBody(part, PieceOfPart::Pointer, bodies.moving, {});
        }
    }

    test("control part: its base and what moves are drawn where they touch, as far as it is set");
    for (const PartShape shape : kControls) {
        for (const double size : sizesOf(shape)) {
            for (const double share : {0.0, 0.5, 1.0}) {
                checkDrawnAsFarAsItIsSet(partOf(shape, size, share));
            }
        }
    }
}

std::vector<bool> litLightsOf(const Part& part) {
    std::vector<bool> isLit;
    for (const PartLook& look : looksOf(part)) {
        if (look.mesh.piece == PieceOfPart::Light) isLit.push_back(look.material.color.y > 0.5);
    }
    return isLit;
}

const int kLightsOfKnob = 11, kFirstLightOfKnob = 3;

double angleAroundAxis(Vec3 point) { return std::atan2(point.y, point.x); }

void testLightsAndColors() {
    test("control part: its lights say if it is on, those of a knob how far it is turned, and its pointer goes to them");

    for (const PartShape shape : kControls) {
        for (int i = 0; i <= 300; ++i) {
            const Part part = partOf(shape, sizesOf(shape)[i % 3], i / 300.0);
            const std::vector<bool> lit = litLightsOf(part);
            const size_t litCount = std::count(lit.begin(), lit.end(), true);
            CHECK(lit.size() == (shape == PartShape::Knob ? kLightsOfKnob : 1) &&
                  lit[0] == isOnAt(part, part.opening.share));
            CHECK_MSG(std::is_partitioned(lit.begin(), lit.end(), [](bool isLit) { return isLit; }), std::to_string(i));
            if (shape == PartShape::Knob && i % 30 == 15) {
                CHECK_MSG(litCount == static_cast<size_t>(i / 30 + 1), std::to_string(i));
            }
        }
        CHECK(!isOnAt(partOf(shape), 0) && isOnAt(partOf(shape), 1));
    }
    for (int i = 0; i < kLightsOfKnob; ++i) {
        const Part knob = partOf(PartShape::Knob, 0.019, i / 10.0);
        const std::vector<PartLook> looks = looksOf(knob);
        const auto pointer = std::find_if(looks.begin(), looks.end(),
                                          [](const PartLook& look) { return look.mesh.piece == PieceOfPart::Pointer; });
        Vec3 sumOfPointerCorners;
        for (const Vec3 corner : allCorners(makeMeshFor(pointer->mesh))) {
            sumOfPointerCorners = sumOfPointerCorners + transformPoint(pointer->partFromMesh, corner);
        }
        const Vec3 light = transformPoint(looks[kFirstLightOfKnob + i].partFromMesh, {});
        CHECK_NEAR(std::remainder(angleAroundAxis(sumOfPointerCorners) - angleAroundAxis(light), 2 * M_PI), 0, 1e-3);
    }

    test("control part: the base and what moves have a color each");
    for (const PartShape shape : kControls) {
        Part part = partOf(shape);
        part.color = {0.1, 0.5, 0.9};
        part.opening.color = {0.6, 0.7, 0.8};
        const std::vector<PartLook> looks = looksOf(part);
        CHECK(length(looks[0].material.color - screenRgbOf(part.color) * kWhitestPaint) < 1e-12 &&
              length(looks[1].material.color - screenRgbOf(part.opening.color) * kWhitestPaint) < 1e-12);
    }
}

void testMadeLarger() {
    const auto resized = [](Placement& placement, const SceneLayout& before, double size) {
        Part changed = before.parts[0];
        giveControlSize(changed, size);
        return placement.withChanged(before, changed);
    };

    test("control part: where it hangs its base stays when it is made larger or smaller, however it is turned, and under a shelf it does not go into it");
    for (const PartShape shape : kControls) {
        Placement placement;
        for (const Vec3 turn : {Vec3{0, 0, 30}, Vec3{0, 180, 0}, Vec3{70, 20, 0}}) {
            Part part = partOf(shape);
            part.turnDegrees = turn;
            part.upMetres = 0.1;
            for (const double size : sizesOf(shape)) {
                const SceneLayout before = layoutOf({part}), after = resized(placement, before, size);
                CHECK_NEAR(controlSizeOf(after.parts[0]), size, 1e-9);
                const double moved = apart(worldFromPart(after.parts[0], 0), worldFromPart(before.parts[0], 0));
                CHECK_MSG(moved < 2e-5, nameOf(shape) + " " + number(size) + ": " + number(moved * 1000) + " mm");
            }
        }
        Part under = partOf(shape);
        under.turnDegrees = {0, 180, 0};
        under.upMetres = 0.1;
        const double top = under.upMetres + reachMetres(under, {0, 0, -1}) + reachMetres(under, {0, 0, 1});
        const SceneLayout shelf = layoutOf({under, boxOf({0.4, 0.4, 0.02}, 0, 0, top + 0.0001)});
        const SceneLayout larger = resized(placement, shelf, sizesOf(shape)[2]);
        CHECK_MSG(placement.insideEachOther(shelf).empty() && !placement.hindrance(shelf, larger), nameOf(shape));
    }

    test("control part: one that stands on its head goes on standing there when it is made larger, and what lies on an upright one goes up with it");
    for (const PartShape shape : {PartShape::Button, PartShape::Knob}) {
        Placement placement;
        Part onItsHead = partOf(shape);
        onItsHead.turnDegrees = {0, 180, 0};
        onItsHead.upMetres = 0.05;
        const SceneLayout stands = layoutOf({onItsHead, boxOf({0.2, 0.2, 0.05}, 0, 0, 0)});
        CHECK_NEAR(resized(placement, stands, sizesOf(shape)[2]).parts[0].upMetres, 0.05, 1e-9);

        const Part part = partOf(shape);
        const double height = heightOf(part);
        const SceneLayout loaded = layoutOf({part, boxOf({0.04, 0.04, 0.04}, 0, 0, height)});
        const SceneLayout larger = resized(placement, loaded, sizesOf(shape)[2]);
        const Part& grown = larger.parts[0];
        const double grewBy = heightOf(grown) - height;
        CHECK_MSG(grewBy > 0.001, number(grewBy));
        CHECK_NEAR(larger.parts[1].upMetres, height + grewBy, 1e-9);
    }
}

void testPlacing() {
    test("control part: flipped or turned its base stays where it is, and upright also when it is made larger or smaller");
    Placement placement;
    const auto movesBy = [&](const Part& part, const std::function<void(Part&)>& change) {
        const SceneLayout before = layoutOf({part});
        Part changed = before.parts[0];
        change(changed);
        return apart(worldFromPart(placement.withChanged(before, changed).parts[0], 0),
                     worldFromPart(before.parts[0], 0));
    };
    for (const PartShape shape : kControls) {
        for (const Vec3 turn : {Vec3{0, 0, 30}, Vec3{0, 180, 0}, Vec3{70, 20, 0}}) {
            Part part = partOf(shape);
            part.turnDegrees = turn;
            part.upMetres = 0.1;
            CHECK(movesBy(part, [](Part& changed) { changed.opening.share = 1; }) < 2e-5);
            const bool isUpright = turn.x == 0 && turn.y == 0;
            if (!isUpright) continue;
            for (const double share : {0.0, 1.0}) {
                part.opening.share = share;
                for (const double size : sizesOf(shape)) {
                    const double moved = movesBy(part, [&](Part& changed) { giveControlSize(changed, size); });
                    CHECK_MSG(moved < 2e-5, nameOf(shape) + " " + number(size) + ": " + number(moved * 1000) + " mm");
                }
            }
        }
    }

    test("control part: what is beside it is in the way of the base alone, and what lands on it stands on what moves");
    for (const PartShape shape : kControls) {
        const Part part = partOf(shape);
        const double half = part.sizeMetres.x / 2;
        const SceneLayout beside = layoutOf({part, boxOf({0.04, 0.04, 0.04}, half + 0.0205, 0, 0)});
        const SceneLayout inside = layoutOf({part, boxOf({0.04, 0.04, 0.04}, half + 0.0195, 0, 0)});
        CHECK(placement.insideEachOther(beside).empty() && placement.insideEachOther(inside).size() == 1);
        const Part high = boxOf({0.04, 0.04, 0.04}, 0, 0, 0.15);
        const Placement::Landing landed = placement.landing(layoutOf({part, high}), layoutOf({part, high}).parts[1]);
        CHECK_MSG(landed.on == 1 && !landed.inTheWay, nameOf(shape));
        const double kRimRadius = 0.0008;
        const double tilt = shape == PartShape::Switch ? std::fabs(angleOf(part, part.opening.share)) : 0;
        const double rimIsRoundedBy = kRimRadius * (std::cos(tilt) + std::sin(tilt) - 1);
        CHECK_NEAR(landed.part.upMetres, heightOf(part) - rimIsRoundedBy, 5e-5);
    }
}

const double kPictureSeconds = 1.0 / 60;

void letTimePass(ScenePhysics& physics, double seconds) {
    for (int i = 0; i < std::lround(seconds * 60); ++i) physics.letTimePass(kPictureSeconds);
}

void testPlayAndReset() {
    test("control part: the physics begins with it as it is set, only a button springs back, an anchored one hangs in the air, and Reset leaves nothing of the run");
    for (const PartShape shape : kControls) {
        for (const double share : {0.0, 1.0}) {
            for (const bool isAnchored : {true, false}) {
                Part part = partOf(shape);
                part.opening.share = share;
                part.isAnchored = isAnchored;
                part.xMetres = 0.1;
                part.upMetres = isAnchored ? 0.3 : 0;
                part.turnDegrees = {0, 0, 40};
                const SceneLayout layout = layoutOf({part});
                ScenePhysics physics;
                physics.play(layout);
                CHECK(physics.moved().size() == (isAnchored ? 0 : 1) && physics.opened().size() == 1);
                letTimePass(physics, 1);
                const Opened now = physics.opened().at(1);
                Part later = part;
                if (shape == PartShape::Button) later.opening.share = 0;
                CHECK_NEAR(now.share, later.opening.share, 1e-3);
                CHECK(isOnAt(part, now.share) == (later.opening.share == 1));
                const double moved =
                    apart(now.place, worldFromPart(part, layout.floorZ) * physics::matrixOf(movingPoseOf(later)));
                CHECK_MSG(moved < 2e-4,
                          nameOf(shape) + (isAnchored ? ", anchored: " : ", loose: ") + number(moved * 1000) + " mm");
                physics.reset();
                CHECK(physics.moved().empty() && physics.opened().empty());
            }
        }
    }
}

struct RecordedPress {
    std::string file;
    std::vector<OpenedPlaces> openedInPictures;
};

Part steelCubeOver(const Part& button, double side, double gap) {
    Part steel = boxOf({side, side, side}, 0, 0, heightOf(button) + gap);
    makeOf(steel, kMetal);
    return steel;
}

RecordedPress testPressedButton(const std::string& folder) {
    test("control part: a button that is pressed when it begins springs back, and one under 670 g of steel stays on");
    ScenePhysics alone;
    alone.play(layoutOf({partOf(PartShape::Button, 0.022, 1)}));
    CHECK_NEAR(alone.opened().at(1).share, 1, 1e-9);
    letTimePass(alone, 0.5);
    CHECK_NEAR(alone.opened().at(1).share, 0, 1e-6);

    const int kButtonId = 1, kSwitchId = 3;
    const Part button = partOf(PartShape::Button);
    Part switchedOn = partOf(PartShape::Switch), knob = partOf(PartShape::Knob, 0.019, 0.4);
    switchedOn.xMetres = 0.2;
    switchedOn.opening.share = 1;
    knob.xMetres = 0.3;
    const SceneLayout layout = layoutOf({button, steelCubeOver(button, 0.044, 0.02), switchedOn, knob});
    RecordedPress press{folder + "/pressed.txt", {}};
    std::string error;
    ScenePhysics physics;
    CHECK_MSG(physics.record(press.file, layout, {}, error), error);
    physics.play(layout);
    for (int i = 0; i < 90; ++i) {
        physics.letTimePass(kPictureSeconds);
        press.openedInPictures.push_back(physics.opened());
    }
    const OpenedPlaces &first = press.openedInPictures.front(), &last = press.openedInPictures.back();
    CHECK_MSG(isOnAt(button, last.at(kButtonId).share), number(last.at(kButtonId).share));
    CHECK(!isOnAt(button, first.at(kButtonId).share) && isOnAt(switchedOn, last.at(kSwitchId).share));
    physics.finishRecording();
    return press;
}

void testResistance() {
    test("control part: 310 g of steel press a button that resists with 1 N, and not one that resists with 6 N");
    const auto isPressedAt = [](double newtons) {
        Part button = partOf(PartShape::Button);
        button.resistance = newtons;
        const Part steel = steelCubeOver(button, 0.034, 0.001);
        CHECK_NEAR(massKg(steel), 0.31, 0.005);
        ScenePhysics physics;
        physics.play(layoutOf({button, steel}));
        letTimePass(physics, 1.5);
        return isOnAt(button, physics.opened().at(1).share);
    };
    CHECK(isPressedAt(1));
    CHECK(!isPressedAt(6));
}

void testReplay(const RecordedPress& press) {
    test("control part: a replay shows the button, the switch and the knob as they were, and run again is the same to the last digit");
    std::string error;
    const auto recorded = RecordedWorld::from(press.file, SceneWithArm(true).layout.arm()->robot, 1, error);
    CHECK_MSG(recorded != nullptr, error);
    if (!recorded) return;
    const std::vector<OpenedPlaces>& seen = press.openedInPictures;
    ScenePhysics replayed;
    replayed.replay(recorded);
    replayed.pause();
    double mostMoved = 0, mostShareOff = 0;
    for (size_t i = 0; i < seen.size(); ++i) {
        replayed.goTo((i + 1) / 60.0);
        for (const auto& [part, was] : seen[i]) {
            const Opened& now = replayed.opened().at(part);
            mostMoved = std::max(mostMoved, apart(now.place, was.place));
            mostShareOff = std::max(mostShareOff, std::fabs(now.share - was.share));
        }
    }
    CHECK_MSG(mostMoved < 2e-4 && mostShareOff < 5e-4, number(mostMoved * 1000) + " mm, " + number(mostShareOff));

    ScenePhysics again;
    again.runAgain(recorded, ScenePhysics::startOf(*recorded));
    size_t same = 0;
    for (const OpenedPlaces& before : seen) {
        if (again.isPlaying()) again.letTimePass(kPictureSeconds);
        same += std::all_of(before.begin(), before.end(), [&](const auto& partAndOpened) {
            const auto& [part, was] = partAndOpened;
            const Opened& now = again.opened().at(part);
            return now.share == was.share && apart(now.place, was.place) == 0;
        });
    }
    CHECK_MSG(same + 1 >= seen.size(), std::to_string(same) + " of " + std::to_string(seen.size()));
}

}

void testControlParts(const std::string& folder) {
    testMeasures();
    testSaving(folder);
    testDrawnWhereItTouches();
    testLightsAndColors();
    testMadeLarger();
    testPlacing();
    testPlayAndReset();
    const RecordedPress press = testPressedButton(folder);
    testResistance();
    testReplay(press);
}
