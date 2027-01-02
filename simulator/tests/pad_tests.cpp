#include "pad_tests.h"

#include <atomic>
#include <future>
#include <numeric>
#include <random>
#include <thread>

#include "drawing/pad_picture.h"
#include "mesh_list.h"
#include "app/tried_move.h"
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
    PadScene::scene();
    std::vector<Result> results(count);
    std::atomic<int> next{0};
    std::vector<std::future<void>> workers;
    for (unsigned worker = 0; worker < std::max(1u, std::thread::hardware_concurrency()); ++worker) {
        workers.push_back(std::async(std::launch::async, [&] {
            for (int i; (i = next++) < count;) results[i] = work(i);
        }));
    }
    for (auto& worker : workers) worker.get();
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
    double newtons = 0, widthMm = 0, darkness = 0, ballBelowTouchMm = 0, longestGapMm = 0;
};

Strength strengthOfLine(double asked) {
    PadScene scene;
    Strength strength;
    if (!begin(scene).empty()) return strength;
    scene.goOver(45, 105, 8);
    scene.press(0.001);
    const double touchedAt = scene.ball.position.z;
    if (scene.newtons() < asked) scene.press(asked, false);
    strength.ballBelowTouchMm = (touchedAt - scene.ball.position.z) * 1000;
    scene.drawTo(105, 105);
    std::vector<double> newtons;
    for (const drawing::Stroke& stroke : scene.strokes()) for (const drawing::Touch& touch : stroke.touches) newtons.push_back(touch.newtons);
    strength.newtons = std::accumulate(newtons.begin(), newtons.end(), 0.0) / std::max<size_t>(1, newtons.size());
    const auto before = drawing::blankPad(), now = scene.physics.pictureOf(PadScene::kPad);
    const int kFromCell = 1100, kToCell = 1900, kHalfOfBand = 2, kEasilySeenGreys = 25;
    double gapMm = 0;
    for (int x = kFromCell; x < kToCell; ++x) {
        long darker = 0, weighted = 0, darkest = 0;
        for (int y = 0; y < kCells.height; ++y) {
            const int by = before->grey(0, x, y) - now->grey(0, x, y);
            strength.widthMm += by > 0 ? kCellMm / (kToCell - kFromCell) : 0;
            darker += by, weighted += by * y, darkest = std::max<long>(darkest, by);
        }
        gapMm = darkest >= kEasilySeenGreys ? 0 : gapMm + kCellMm;
        strength.longestGapMm = std::max(strength.longestGapMm, gapMm);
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
    for (const Strength& each : results) CHECK_MSG(each.longestGapMm < 1 && each.widthMm > 0.1, both + ", gap " + number(each.longestGapMm) + " mm");
    CHECK_MSG(results[1].ballBelowTouchMm > results[0].ballBelowTouchMm + 1, number(results[0].ballBelowTouchMm) + " " + number(results[1].ballBelowTouchMm));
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

const double kMayTouchMm = 0.15;

struct Fall {
    bool leadWasDown = false, touchedWithHolder = false;
    size_t touches = 0;
    double farthestOffMm = 0, highestMm = 0, cellsOffMm = 0;
};

Vec3 lowestOfLead(const std::function<Vec3(Vec3)>& onPaper) {
    const PencilForm& form = pencilForm();
    Vec3 lowest{0, 0, 1e9};
    for (int i = 0; i < 72; ++i) {
        const double turn = i * M_PI / 36;
        for (const auto& [radius, height] : {std::pair{form.flatOfPointMetres, 0.0}, std::pair{form.leadRadiusMetres, form.leadEndsAt() - form.flatAt()}}) {
            const Vec3 at = onPaper(transformPoint(physics::matrixOf(form.stick), {radius * std::cos(turn), radius * std::sin(turn), height}));
            if (at.z < lowest.z) lowest = at;
        }
    }
    return lowest;
}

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
        const Vec3 lead = lowestOfLead(onPaper);
        const bool isOverPad = lead.x > 0 && lead.y > 0 && lead.x < 148 && lead.y < 210;
        if (isOverPad && lead.z < kMayTouchMm) way.push_back({lead.x, lead.y}), fall.leadWasDown = true;
        for (const double sx : {-1, 1}) for (const double sy : {-1, 1}) for (const double sz : {-1, 1}) {
            const Vec3 corner = onPaper(form.holderMiddle + Vec3{form.holder.x * sx, form.holder.y * sy, form.holder.z * sz} * 0.5);
            if (corner.z < 0.3 && corner.x > 0 && corner.y > 0 && corner.x < 148 && corner.y < 210) fall.touchedWithHolder = true;
        }
        if (count() == before) continue;
        const drawing::Touch& last = drawn->strokes().back().touches.back();
        fall.farthestOffMm = std::max(fall.farthestOffMm, apart({last.xMm, last.yMm}, {lead.x, lead.y}));
        fall.highestMm = std::max(fall.highestMm, lead.z);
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
        CHECK_MSG(fall.farthestOffMm < kHalfLineAndLeanOfLeadMm, which);
        CHECK_MSG(fall.highestMm < kMayTouchMm, which);
        CHECK_MSG(fall.touches > 0 ? fall.cellsOffMm < kHalfLineAndLeanOfLeadMm : fall.cellsOffMm == 0, which);
        CHECK_MSG(fall.leadWasDown || fall.touches == 0, which);
        withPoint += fall.touches > 0;
        onlyHolder += fall.touchedWithHolder && !fall.leadWasDown;
    }
    CHECK_MSG(withPoint >= 5, number(withPoint));
    CHECK_MSG(onlyHolder >= 3, number(onlyHolder));
}

bool isSamePicture(const drawing::PadPicture& one, const drawing::PadPicture& other) {
    bool isSame = one.tiles.size() == other.tiles.size();
    for (size_t i = 0; isSame && i < one.tiles.size(); ++i) isSame = *one.tiles[i] == *other.tiles[i];
    return isSame;
}

bool isFromItsStrokesWithAFreshPoint(const PadScene& scene) {
    drawing::DrawnPad again;
    again.drawing.drawAgain(scene.strokes());
    const auto shown = scene.physics.pictureOf(PadScene::kPad);
    return shown && !scene.strokes().empty() && isSamePicture(*shown, *again.picture());
}

void testResetAndAgain() {
    test("pad: Reset gives the empty pad and a fresh point, and the same moves give the same drawing again");
    const auto moves = [](PadScene& scene) {
        scene.physics.leadArm({modelJointsFor(PadScene::scene().arm, kFoldedPose), false});
        if (const std::string why = begin(scene); !why.empty()) return why;
        for (const double y : {80, 95, 110}) {
            scene.goOver(45, y, 8);
            scene.press(2.0);
            scene.drawTo(105, y);
            scene.liftBy(0.01);
        }
        return std::string();
    };
    PadScene scene, other;
    std::string why = moves(scene);
    CHECK_MSG(why.empty(), why);
    const auto first = scene.physics.pictureOf(PadScene::kPad);
    CHECK(isFromItsStrokesWithAFreshPoint(scene));
    scene.physics.reset();
    CHECK(scene.strokes().empty() && isBlank(scene.physics));
    why = moves(scene);
    CHECK_MSG(why.empty(), why);
    CHECK(isFromItsStrokesWithAFreshPoint(scene));
    CHECK(isSamePicture(*first, *scene.physics.pictureOf(PadScene::kPad)));
    why = moves(other);
    CHECK_MSG(why.empty(), why);
    CHECK(isSamePicture(*first, *other.physics.pictureOf(PadScene::kPad)));
}

void testHeldByTheFingersAlone() {
    test("pad: the pencil is held by the fingers alone: opened while they hold it over the pad, they let it fall");
    PadScene scene;
    const std::string why = begin(scene);
    CHECK_MSG(why.empty(), why);
    scene.goOver(74, 105, 30);
    const double held = scene.pointOnPaperMm().z;
    scene.openFingers();
    scene.pass(1);
    const double fallen = scene.pointOnPaperMm().z;
    CHECK_MSG(held > 20 && fallen < held - 10, number(held) + " " + number(fallen));
}

void testGripsPlasticNotGraphite() {
    test("pad: the fingers touch the holder and not the lead, so a metal pencil on Jupiter is too heavy for Grab and not too slippery");
    PadScene scene;
    SceneLayout layout = scene.layout();
    makeOf(*layout.find(PadScene::kPencil), kMetal);
    layout.gravityMetresPerSecond2 = 24.8;
    scene.physics.play(layout);
    scene.pass(0.3);
    const std::string why = scene.takePencil();
    CHECK_MSG(why.find("too heavy") != std::string::npos, why);
}

void testTriesTakeItAsGrabDoes() {
    test("pad: the 100 slightly wrong worlds can take the pencil, by its holder as Grab does, and never draw on the pad");
    PadScene scene;
    const std::string why = begin(scene);
    CHECK_MSG(why.empty(), why);
    scene.goOver(74, 105, 3);
    scene.press(1.0);
    scene.drawTo(80, 105);
    const std::vector<drawing::Stroke> drawn = scene.strokes();
    const Arm& arm = PadScene::scene().arm;
    const auto selfDepth = [&](const std::vector<Mat4>& links) { return scene.collision.selfPenetrationWithMarginMetres(links); };
    const std::atomic<bool> cancelled{false};
    const PlannedMove plan = planned(arm, GrabToTry{scene.layout(), modelJointsFor(arm, kFoldedPose), PadScene::kArm, PadScene::kPencil, std::nullopt, selfDepth}, cancelled);
    CHECK_MSG(plan.move.has_value(), plan.whyNot);
    if (!plan.move) return;
    const PlayedMove played_ = played(*plan.move, WorldErrors{}, arm, Keep::Ends, cancelled);
    TriedMove falls = *plan.move;
    Part& above = *falls.start.find(PadScene::kPencil);
    const Vec3 middle = transformPoint(scene.roomFromPaper(), {});
    above.xMetres = middle.x, above.yMetres = middle.y, above.upMetres = middle.z - scene.layout().floorZ + 0.005;
    PadScene onScreen;
    onScreen.physics.play(falls.start);
    onScreen.pass(1);
    CHECK_MSG(!onScreen.strokes().empty(), "the pencil that falls in the tried world never touches the pad");
    played(falls, WorldErrors{}, arm, Keep::WholeWay, cancelled);
    CHECK(scene.strokes() == drawn && !drawn.empty());
    CHECK_MSG(played_.isInGripper && played_.liftedMetres > 0.02, played_.trouble + " " + number(played_.liftedMetres));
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
    CHECK(static_cast<bool>(tryAgain));
    const std::vector<drawing::Stroke> strokesBefore = scene.strokes();
    if (tryAgain) tryAgain();
    CHECK(scene.strokes() == strokesBefore && !strokesBefore.empty());
    CHECK(isSamePicture(*before, *scene.physics.pictureOf(PadScene::kPad)) && !isBlank(scene.physics));
}

enum class Action { Draw, PauseOrPlay, OpenFingers, Reset };
const char* const kActions[] = {"draw", "pause or play", "open the fingers", "reset"};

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
        if (action == Action::OpenFingers) scene.openFingers();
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
    test("pad: in every order of three of these, drawing, pausing, opening the fingers and Reset, only a pencil that moves draws and only Reset clears");
    const int kActionCount = 4, kOrders = kActionCount * kActionCount * kActionCount;
    const auto wrong = sideBySide<std::string>(kOrders, [&](int i) {
        return whatGoesWrongAfter({static_cast<Action>(i / 16), static_cast<Action>(i / 4 % 4), static_cast<Action>(i % 4)});
    });
    for (const std::string& each : wrong) CHECK_MSG(each.empty(), each);
}

}

void testPads() {
    while (!drawing::blankPadOnceReady()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    testLinesAreWhereThePointIs();
    testLiftingLeavesNoLine();
    testPressingHarder();
    testHoverAndBeside();
    testFalls();
    testResetAndAgain();
    testHeldByTheFingersAlone();
    testGripsPlasticNotGraphite();
    testTriesTakeItAsGrabDoes();
    testTracedShowsItInPlace();
    testChecksNeverDraw();
    testOrdersOfActions();
}
