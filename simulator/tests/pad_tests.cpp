#include "pad_tests.h"

#include <future>
#include <numeric>
#include <random>

#include "drawing/pad_picture.h"
#include "mesh_list.h"
#include "pad_scene.h"
#include "part_looks.h"
#include "part_mesh.h"
#include "pathtracer/studio_set.h"
#include "pathtracer/surfaces.h"
#include "unit_testing.h"

namespace {

const double kCellMm = 0.05;
const double kStep = 1.0 / 240;
const drawing::PicturePlace kCells = drawing::placeOfLevel(0);

struct MmPoint {
    double x = 0, y = 0;
};
double apart(MmPoint a, MmPoint b) { return std::hypot(a.x - b.x, a.y - b.y); }

std::string said(MmPoint at) { return number(at.x) + " " + number(at.y); }

std::vector<MmPoint> markedCells(const ScenePhysics& physics) {
    const auto before = drawing::blankPad(), now = physics.pictureOf(PadScene::kPad);
    std::vector<MmPoint> marked;
    if (!now) return marked;
    for (int tile = 0; tile < kCells.tilesAcross * kCells.tilesDown; ++tile) {
        if (*before->tiles[tile] == *now->tiles[tile]) continue;
        for (int cell = 0; cell < drawing::kTileSide * drawing::kTileSide; ++cell) {
            if ((*before->tiles[tile])[cell] == (*now->tiles[tile])[cell]) continue;
            const int x = tile % kCells.tilesAcross * drawing::kTileSide + cell % drawing::kTileSide, y = tile / kCells.tilesAcross * drawing::kTileSide + cell / drawing::kTileSide;
            marked.push_back({(x + 0.5) * kCellMm, (y + 0.5) * kCellMm});
        }
    }
    return marked;
}

bool isBlank(const ScenePhysics& physics) {
    return physics.pictureOf(PadScene::kPad) && markedCells(physics).empty();
}

double awayFrom(MmPoint from, MmPoint to, MmPoint at) {
    const double x = to.x - from.x, y = to.y - from.y, along = x * x + y * y;
    const double share = along > 0 ? std::clamp(((at.x - from.x) * x + (at.y - from.y) * y) / along, 0.0, 1.0) : 0;
    return apart(at, {from.x + share * x, from.y + share * y});
}

double farthestFrom(const std::vector<MmPoint>& way, const std::vector<MmPoint>& cells) {
    const double kLongestInOnePictureMm = 2;
    double farthest = 0;
    for (const MmPoint cell : cells) {
        double nearest = 1e9;
        for (size_t i = 0; i < way.size(); ++i) {
            const MmPoint before = i > 0 && apart(way[i - 1], way[i]) < kLongestInOnePictureMm ? way[i - 1] : way[i];
            nearest = std::min(nearest, awayFrom(before, way[i], cell));
        }
        farthest = std::max(farthest, nearest);
    }
    return farthest;
}

template <class Result>
std::vector<Result> sideBySide(int count, const std::function<Result(int)>& work) {
    PadScene::scene(), drawing::blankPad();
    std::vector<std::future<Result>> running;
    for (int i = 0; i < count; ++i) running.push_back(std::async(std::launch::async, work, i));
    std::vector<Result> results;
    for (auto& each : running) results.push_back(each.get());
    return results;
}

struct Drawn {
    std::string why;
    bool isHeld = false;
    std::vector<MmPoint> wayOfPoint, touching, cells;
    std::vector<size_t> strokes;
    size_t cellsWhileHigh = 0;
    double longestGapMm = 0;
};

struct Line {
    MmPoint from, to;
};

std::string begin(PadScene& scene) {
    scene.physics.play(scene.layout());
    scene.pass(0.3);
    return scene.takePencil();
}

Drawn draw(const PadPlace& place, const std::vector<Line>& lines, double newtons) {
    PadScene scene(place);
    Drawn drawn;
    drawn.why = begin(scene);
    if (!drawn.why.empty()) return drawn;
    scene.afterEachPicture = [&] {
        const Vec3 at = scene.pointOnPaperMm();
        const double kMayTouchBelowMm = 0.15, kSurelyTouchesBelowMm = 0.03;
        if (at.z < kMayTouchBelowMm) drawn.wayOfPoint.push_back({at.x, at.y});
        if (at.z < kSurelyTouchesBelowMm) drawn.touching.push_back({at.x, at.y});
    };
    for (const Line& line : lines) {
        scene.goOver(line.from.x, line.from.y, 8);
        drawn.cellsWhileHigh = markedCells(scene.physics).size();
        drawn.strokes.push_back(scene.strokes().size());
        if (!scene.press(newtons)) return drawn.why = "the point never reached the paper", drawn;
        scene.drawTo(line.to.x, line.to.y);
        scene.liftBy(0.01);
    }
    drawn.strokes.push_back(scene.strokes().size());
    drawn.isHeld = scene.holds();
    drawn.cells = markedCells(scene.physics);
    for (const MmPoint at : drawn.touching) {
        double nearest = 1e9;
        for (const MmPoint cell : drawn.cells) nearest = std::min(nearest, apart(at, cell));
        drawn.longestGapMm = std::max(drawn.longestGapMm, nearest);
    }
    return drawn;
}

const double kHalfLineAndLeanOfLeadMm = 0.6;

void testLinesAreWhereThePointIs() {
    test("pad: wherever it lies, the held pencil leaves a line where its point touched, and nowhere else");
    const int kPads = 6;
    std::mt19937 random(37);
    const auto between = [&](double low, double high) { return std::uniform_real_distribution<>(low, high)(random); };
    std::vector<PadPlace> places;
    std::vector<Line> lines;
    for (int i = 0; i < kPads; ++i) {
        const double pan = between(-60, 20);
        places.push_back({between(0.18, 0.20), pan, between(-180, 180), pan + between(52, 65)});
        const double way = between(-M_PI, M_PI);
        lines.push_back({{74 - 20 * std::cos(way), 105 - 20 * std::sin(way)}, {74 + 20 * std::cos(way), 105 + 20 * std::sin(way)}});
    }
    const auto results = sideBySide<Drawn>(kPads, [&](int i) { return draw(places[i], {lines[i]}, 1.0); });
    for (int i = 0; i < kPads; ++i) {
        const Drawn& drawn = results[i];
        const std::string which = "pad " + std::to_string(i) + ": " + drawn.why;
        CHECK_MSG(drawn.why.empty() && drawn.isHeld, which);
        CHECK_MSG(drawn.cellsWhileHigh == 0, which + number(static_cast<double>(drawn.cellsWhileHigh)));
        CHECK_MSG(drawn.cells.size() > 2000, which + number(static_cast<double>(drawn.cells.size())));
        const double off = farthestFrom(drawn.wayOfPoint, drawn.cells);
        CHECK_MSG(off < kHalfLineAndLeanOfLeadMm, which + number(off));
        CHECK_MSG(drawn.touching.size() > 8 && drawn.longestGapMm < 0.3, which + number(drawn.longestGapMm) + " " + number(static_cast<double>(drawn.touching.size())));
    }
}

void testLiftingLeavesNoLine() {
    test("pad: lifted and put down elsewhere, the pencil leaves two lines and nothing between them");
    const std::vector<Line> lines{{{50, 70}, {90, 70}}, {{50, 120}, {90, 120}}};
    const Drawn drawn = draw({}, lines, 1.0);
    CHECK_MSG(drawn.why.empty(), drawn.why);
    int upper = 0, between = 0, lower = 0;
    for (const MmPoint cell : drawn.cells) ++(cell.y < 80 ? upper : cell.y < 110 ? between : lower);
    CHECK_MSG(upper > 2000 && lower > 2000, number(upper) + " " + number(lower));
    CHECK_MSG(between == 0, number(between));
}

struct Strength {
    double newtons = 0, widthMm = 0, darkness = 0;
};

Strength strengthOfLine(double asked) {
    PadScene scene;
    Strength strength;
    if (!begin(scene).empty()) return strength;
    scene.goOver(45, 105, 8);
    scene.press(asked);
    scene.drawTo(105, 105);
    std::vector<double> newtons;
    for (const drawing::Stroke& stroke : scene.strokes()) for (const drawing::Touch& touch : stroke.touches) newtons.push_back(touch.newtons);
    strength.newtons = std::accumulate(newtons.begin(), newtons.end(), 0.0) / std::max<size_t>(1, newtons.size());
    const auto before = drawing::blankPad(), now = scene.physics.pictureOf(PadScene::kPad);
    const int kFromCell = 1100, kToCell = 1900, kHalfOfBand = 2;
    for (int x = kFromCell; x < kToCell; ++x) {
        long darker = 0, weighted = 0;
        for (int y = 0; y < kCells.height; ++y) {
            const int by = before->grey(0, x, y) - now->grey(0, x, y);
            strength.widthMm += by > 0 ? kCellMm / (kToCell - kFromCell) : 0;
            darker += by, weighted += by * y;
        }
        if (darker <= 0) continue;
        for (int y = weighted / darker - kHalfOfBand; y <= weighted / darker + kHalfOfBand; ++y) strength.darkness += (before->grey(0, x, y) - now->grey(0, x, y)) / (2.0 * kHalfOfBand + 1) / (kToCell - kFromCell);
    }
    return strength;
}

void testPressingHarder() {
    test("pad: pressed harder, the pencil leaves a wider and a darker line");
    const auto results = sideBySide<Strength>(2, [](int i) { return strengthOfLine(i ? 3.0 : 0.3); });
    const std::string both = number(results[0].newtons) + " N: " + number(results[0].widthMm) + " mm, " + number(results[0].darkness) + "; " +
                             number(results[1].newtons) + " N: " + number(results[1].widthMm) + " mm, " + number(results[1].darkness);
    CHECK_MSG(results[0].newtons > 0.1 && results[1].newtons > 2 * results[0].newtons, both);
    CHECK_MSG(results[1].widthMm > 1.15 * results[0].widthMm, both);
    CHECK_MSG(results[1].darkness > 1.15 * results[0].darkness, both);
}

void testHoverAndBeside() {
    test("pad: a pencil that hovers over the pad, or draws on the table beside it, leaves nothing");
    PadScene scene;
    const std::string why = begin(scene);
    CHECK_MSG(why.empty(), why);
    scene.goOver(50, 105, 2.5);
    scene.moveBallTo(scene.ball.position + Vec3{0.02, 0.02, 0}, 0.04);
    const double height = scene.pointOnPaperMm().z;
    CHECK_MSG(height > 0.3 && height < 4, number(height));
    CHECK(scene.strokes().empty() && isBlank(scene.physics));
    scene.goOver(-15, 105, 15);
    for (int i = 0; i < 400 && scene.pointOnPaperMm().z > -kPadMetres.z * 1000 + 0.1; ++i) scene.moveBallTo(scene.ball.position - Vec3{0, 0, 0.0001}), scene.lead();
    const Vec3 down = scene.pointOnPaperMm();
    CHECK_MSG(down.x < -3 && std::fabs(down.z + kPadMetres.z * 1000) < 0.3, number(down.x) + " " + number(down.z));
    scene.moveBallTo(scene.ball.position + Vec3{0, 0.02, 0}, 0.04);
    CHECK(scene.strokes().empty() && isBlank(scene.physics));
}

struct Fall {
    bool rested = false, touchedWithPoint = false, touchedWithHolder = false;
    size_t touches = 0;
    double farthestOffMm = 0, highestMm = 0, cellsOffMm = 0;
};

Fall letFall(Vec3 turnDegrees, double xMm, double yMm, double upMetres, double padTurned) {
    SceneLayout layout = PadScene::layoutWith({0.19, 0, padTurned});
    Part pencil = *layout.find(PadScene::kPencil);
    const Mat4 paper = worldFromPart(*layout.find(PadScene::kPad), layout.floorZ);
    const Vec3 above = transformPoint(paper, {xMm / 1000 - kPadMetres.x / 2, kPadMetres.y / 2 - yMm / 1000, 0});
    pencil.turnDegrees = turnDegrees;
    pencil.xMetres = above.x, pencil.yMetres = above.y;
    pencil.upMetres = layout.find(PadScene::kPad)->upMetres + kPadMetres.z + upMetres;
    layout.parts = {*layout.arm(), *layout.find(PadScene::kPad), pencil, layout.parts[1]};
    PadScene scene;
    ScenePhysics physics;
    physics.leadArm({modelJointsFor(PadScene::scene().arm, kFoldedPose), false});
    physics.play(layout);
    Fall fall;
    std::vector<MmPoint> way;
    const Part& pad = *layout.find(PadScene::kPad);
    const Mat4 top = worldFromPart(pad, layout.floorZ) * translation({0, 0, kPadMetres.z / 2});
    const Vec3 middle = transformPoint(top, {}), x = transformPoint(top, {1, 0, 0}) - middle, y = transformPoint(top, {0, 1, 0}) - middle;
    const PencilForm& form = pencilForm();
    for (int step = 0; step < 2 * 240; ++step) {
        const drawing::Drawing* drawn = physics.drawingOn(PadScene::kPad);
        const auto count = [&] { size_t all = 0; if (drawn) for (const drawing::Stroke& stroke : drawn->strokes()) all += stroke.touches.size(); return all; };
        const size_t before = count();
        physics.letTimePass(kStep);
        drawn = physics.drawingOn(PadScene::kPad);
        const auto moved = physics.moved().find(PadScene::kPencil);
        if (moved == physics.moved().end()) continue;
        const auto onPaper = [&](Vec3 ofPencil) { const Vec3 at = transformPoint(moved->second, ofPencil) - middle; return Vec3{dot(at, x) + kPadMetres.x / 2, kPadMetres.y / 2 - dot(at, y), at.z} * 1000; };
        const Vec3 point = onPaper(form.point());
        way.push_back({point.x, point.y});
        for (const double sx : {-1, 1}) for (const double sy : {-1, 1}) for (const double sz : {-1, 1}) {
            const Vec3 corner = onPaper(form.holderMiddle + Vec3{form.holder.x * sx, form.holder.y * sy, form.holder.z * sz} * 0.5);
            if (corner.z < 0.3 && corner.x > 0 && corner.y > 0 && corner.x < 148 && corner.y < 210) fall.touchedWithHolder = true;
        }
        if (point.z < 0.1 && point.x > 0 && point.y > 0 && point.x < 148 && point.y < 210) fall.touchedWithPoint = true;
        if (count() == before) continue;
        const drawing::Touch& last = drawn->strokes().back().touches.back();
        fall.farthestOffMm = std::max(fall.farthestOffMm, apart({last.xMm, last.yMm}, {point.x, point.y}));
        fall.highestMm = std::max(fall.highestMm, point.z);
        fall.touches = count();
    }
    fall.cellsOffMm = farthestFrom(way, markedCells(physics));
    return fall;
}

void testFalls() {
    test("pad: a pencil that falls on the pad any way round marks at most where its point touched");
    const int kFalls = 24;
    std::mt19937 random(5);
    const auto between = [&](double low, double high) { return std::uniform_real_distribution<>(low, high)(random); };
    struct Start { Vec3 turn; double x, y, up, padTurned; };
    std::vector<Start> starts;
    for (int i = 0; i < kFalls; ++i) {
        const bool pointFirst = i % 3 == 0;
        const Vec3 turn = pointFirst ? Vec3{between(-15, 15), between(-15, 15), between(-180, 180)} : Vec3{between(-180, 180), between(-80, 80), between(-180, 180)};
        starts.push_back({turn, between(40, 108), between(50, 160), between(0.002, 0.08), between(-180, 180)});
    }
    const auto falls = sideBySide<Fall>(kFalls, [&](int i) { const Start& s = starts[i]; return letFall(s.turn, s.x, s.y, s.up, s.padTurned); });
    int withPoint = 0, onlyHolder = 0;
    for (int i = 0; i < kFalls; ++i) {
        const Fall& fall = falls[i];
        const std::string which = "fall " + std::to_string(i) + ": " + number(fall.farthestOffMm) + " " + number(fall.highestMm) + " " + number(fall.cellsOffMm);
        CHECK_MSG(fall.farthestOffMm < 1.2, which);
        CHECK_MSG(fall.highestMm < 1.2, which);
        CHECK_MSG(fall.cellsOffMm < 1.5, which);
        withPoint += fall.touches > 0;
        onlyHolder += fall.touchedWithHolder && !fall.touchedWithPoint && fall.touches == 0;
    }
    CHECK_MSG(withPoint >= 5, number(withPoint));
    CHECK_MSG(onlyHolder >= 3, number(onlyHolder));
}

void testResetAndAgain() {
    test("pad: Reset gives the empty pad, and the same moves give the same drawing again");
    const auto moves = [](PadScene& scene) {
        if (const std::string why = begin(scene); !why.empty()) return why;
        scene.goOver(50, 90, 8);
        scene.press(1.0);
        scene.drawTo(90, 110);
        return std::string();
    };
    PadScene scene, other;
    std::string why = moves(scene);
    CHECK_MSG(why.empty(), why);
    const auto first = scene.physics.pictureOf(PadScene::kPad);
    const size_t touches = scene.strokes().empty() ? 0 : scene.strokes().back().touches.size();
    CHECK(!isBlank(scene.physics) && touches > 0);
    scene.physics.reset();
    CHECK(scene.strokes().empty() && isBlank(scene.physics));
    scene.physics.play(scene.layout());
    scene.pass(0.2);
    CHECK(scene.strokes().empty() && isBlank(scene.physics));
    why = moves(other);
    CHECK_MSG(why.empty(), why);
    const auto second = other.physics.pictureOf(PadScene::kPad);
    bool isSame = first && second && first->tiles.size() == second->tiles.size();
    for (size_t i = 0; isSame && i < first->tiles.size(); ++i) isSame = *first->tiles[i] == *second->tiles[i];
    CHECK(isSame);
}

void testTracedShowsItInPlace() {
    test("pad: wherever the pad lies, the traced view shows a mark where the point was, and bare paper beside it");
    const MmPoint marked[]{{20, 30}, {120, 40}, {60, 180}};
    drawing::DrawnPad drawn;
    for (const MmPoint at : marked) {
        for (int i = 0; i <= 200; ++i) drawn.drawing.touch(PadScene::kPencil, {at.x - 1 + 0.01 * i, at.y, 3});
        drawn.drawing.lift(PadScene::kPencil);
    }
    for (const PadPlace& place : {PadPlace{0.19, -60, 0, 0}, PadPlace{0.18, -20, 130, 40}, PadPlace{0.2, 10, -75, 70}}) {
        const PadScene scene(place);
        const SceneLayout layout = scene.layout();
        const Part& pad = *layout.find(PadScene::kPad);
        MeshList meshes;
        std::vector<DrawItem> items;
        for (const PartLook& look : looksOf(pad)) {
            DrawItem item;
            item.handleIfAny = meshes.addWhileUsed(makeMeshFor(look.mesh));
            item.meshIndex = *item.handleIfAny;
            item.model = worldFromPart(pad, layout.floorZ) * look.partFromMesh;
            item.material = look.material;
            if (look.mesh.piece == PieceOfPart::Sheets) item.material.drawn = drawn.picture();
            item.role = Role::Object;
            items.push_back(item);
        }
        DrawItem room = items.front();
        room.role = Role::Platform;
        items.push_back(room);
        pathtracer::StudioSet set;
        const auto world = set.arrange(items, meshes, 0);
        const auto brightnessAt = [&](double x, double y) {
            const Vec3 from = scene.onPaper(x, y, 100);
            pathtracer::Ray ray;
            ray.origin = pathtracer::vec3(from.x, from.y, from.z), ray.direction = pathtracer::vec3(0, 0, -1);
            pathtracer::Found found;
            const pathtracer::Placement* placement = nullptr;
            if (!world->nearestPoint(ray, found, placement)) return -1.0f;
            return pathtracer::surfaceOf(found, *placement, world->room, pathtracer::vec3(0, 0, 1), true, 0.0004f).matte.y;
        };
        for (const MmPoint at : marked) {
            const double onMark = brightnessAt(at.x, at.y);
            const double beside = std::min({brightnessAt(at.x, at.y + 2), brightnessAt(at.x, at.y - 2), brightnessAt(at.x + 3, at.y), brightnessAt(at.x - 3, at.y)});
            CHECK_MSG(beside > 0.7 && onMark < 0.7 * beside && onMark > 0, said(at) + ": " + number(onMark) + ", beside it " + number(beside));
        }
    }
}

void testChecksNeverDraw() {
    test("pad: what is tried out in a copy of the world never draws on the pad");
    PadScene scene;
    const std::string why = begin(scene);
    CHECK_MSG(why.empty(), why);
    scene.goOver(74, 105, 3);
    const auto depth = [&](const std::vector<Mat4>& links) { return scene.collision.selfPenetrationWithMarginMetres(links); };
    const std::function<GrabPlace()> tryIt = scene.physics.checkRightBelow(PadScene::kArm, depth);
    CHECK(static_cast<bool>(tryIt));
    if (tryIt) tryIt();
    CHECK(scene.strokes().empty() && isBlank(scene.physics));
    scene.press(1.0);
    scene.drawTo(80, 105);
    const auto before = scene.physics.pictureOf(PadScene::kPad);
    const std::function<GrabPlace()> tryAgain = scene.physics.checkRightBelow(PadScene::kArm, depth);
    if (tryAgain) tryAgain();
    CHECK(scene.physics.pictureOf(PadScene::kPad) == before && !isBlank(scene.physics));
}

enum class Action { Draw, PauseOrPlay, LetGo, Reset };
const char* const kActions[] = {"draw", "pause or play", "let go", "reset"};

std::string whatGoesWrongAfter(const std::vector<Action>& order) {
    PadScene scene;
    if (const std::string why = begin(scene); !why.empty()) return why;
    scene.goOver(60, 95, 8);
    if (!scene.press(1.0)) return "never touched";
    const auto touches = [&] {
        size_t count = 0;
        for (const drawing::Stroke& stroke : scene.strokes()) count += stroke.touches.size();
        return count;
    };
    std::string said;
    bool wasReset = false;
    for (const Action action : order) {
        said += std::string(said.empty() ? "" : ", ") + kActions[static_cast<int>(action)];
        const size_t before = touches();
        if (action == Action::PauseOrPlay) scene.physics.isPlaying() ? scene.physics.pause() : scene.physics.play(scene.layout());
        if (action == Action::LetGo) scene.physics.letGo(PadScene::kArm);
        if (action == Action::Reset) scene.physics.reset(), wasReset = true;
        const bool goesOn = scene.physics.isPlaying();
        for (int i = 0; i < 30; ++i) {
            if (action == Action::Draw) scene.ball.position.y += 0.0004, scene.lead();
            else scene.pictures(1);
        }
        const size_t now = touches();
        if (wasReset && (now > 0 || !isBlank(scene.physics))) return said + ": Reset left or brought marks";
        if (!goesOn && now > before) return said + ": something was drawn while nothing moved";
        if (now < before && !wasReset) return said + ": marks went away";
        if (action == Action::Draw && goesOn && !wasReset && scene.holds() && now == before) return said + ": the held pencil stopped drawing";
    }
    return "";
}

void testOrdersOfActions() {
    test("pad: in every order of drawing, pausing, letting go and Reset, only a pencil that moves draws and only Reset clears");
    const int kActionCount = 4, kOrders = kActionCount * kActionCount * kActionCount;
    const auto wrong = sideBySide<std::string>(kOrders, [&](int i) {
        return whatGoesWrongAfter({static_cast<Action>(i / 16), static_cast<Action>(i / 4 % 4), static_cast<Action>(i % 4)});
    });
    for (const std::string& each : wrong) CHECK_MSG(each.empty(), each);
}

}

void testPads() {
    testLinesAreWhereThePointIs();
    testLiftingLeavesNoLine();
    testPressingHarder();
    testHoverAndBeside();
    testFalls();
    testResetAndAgain();
    testTracedShowsItInPlace();
    testChecksNeverDraw();
    testOrdersOfActions();
}
