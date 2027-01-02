#include "scene_editor.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <set>

#include "../control_part.h"
#include "../moving_piece.h"
#include "../openable_part.h"
#include "../pad_and_pencil.h"
#include "../styles/studio/light_rig.h"

const std::string kSavesOnceStill = "The world is saved as soon as its arm stands still.";

const std::vector<NamedColor> kPartColors = {
    {"Red", {0.01, 0.75, 0.85}},   {"Orange", {0.08, 0.80, 0.95}}, {"Yellow", {0.13, 0.75, 0.95}},
    {"Green", {0.38, 0.55, 0.65}}, {"Blue", {0.58, 0.65, 0.80}},   {"Purple", {0.76, 0.40, 0.70}},
    {"White", {0.10, 0.03, 0.95}}, {"Black", {0.60, 0.10, 0.22}},
};

namespace {

const size_t kMostUndoSteps = 100;
const size_t kMostTrianglesWithUndoSteps = 2 * kMostTrianglesInScene;
const size_t kLongestBaseName = 18;
const char* const kLockedWords = "The tables and the robot stay as they are while the arm is at work.";
struct Place {
    double x, y;
};
const Place kNearFrontCorner{0.25, -0.12};
const Place kBesideArm{0, -0.25};
const PartColor kWhiteFrame{0.10, 0.03, 0.95};

bool jointsAreNear(const std::vector<double>& a, const std::vector<double>& b, double radians) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [&](double x, double y) { return std::fabs(x - y) < radians; });
}

bool isSameColor(const PartColor& a, const PartColor& b) {
    return a.hue == b.hue && a.strength == b.strength && a.brightness == b.brightness;
}

bool isInName(char c) {
    const bool isLetter = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
    return isLetter || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == ' ';
}

std::string baseNameOf(const std::filesystem::path& path) {
    std::string name;
    for (const char c : path.stem().string()) {
        if (isInName(c) && name.size() < kLongestBaseName) name += c;
    }
    return name.empty() ? "part" : name;
}

bool isMoved(const Part& before, const Part& after) {
    const auto differ = [](Vec3 a, Vec3 b) { return a.x != b.x || a.y != b.y || a.z != b.z; };
    return before.xMetres != after.xMetres || before.yMetres != after.yMetres || before.upMetres != after.upMetres ||
           differ(before.turnDegrees, after.turnDegrees) || differ(before.sizeMetres, after.sizeMetres) ||
           before.opening.share != after.opening.share;
}

std::string withoutNumber(const std::string& name) {
    const size_t dash = name.find_last_not_of("0123456789");
    const bool endsInNumber = dash != std::string::npos && dash > 0 && dash + 1 < name.size() && name[dash] == '-';
    return endsInNumber ? name.substr(0, dash) : name.substr(0, kLongestBaseName);
}

std::string tooBigTogether(const std::string& name) {
    return name + " does not fit: the STL parts in this world are too big together.";
}

struct ShapeStart {
    const char* name;
    Vec3 sizeMetres;
};

ShapeStart startOf(PartShape shape) {
    switch (shape) {
        case PartShape::Box:
            return {"box", {0.04, 0.04, 0.04}};
        case PartShape::Ball:
            return {"ball", {0.04, 0.04, 0.04}};
        case PartShape::Cylinder:
            return {"cylinder", {0.04, 0.04, 0.06}};
        case PartShape::Cup:
            return {"cup", {0.07, 0.07, 0.07}};
        case PartShape::Bin:
            return {"bin", {0.12, 0.09, 0.05}};
        case PartShape::BoxWithLid:
            return {"box-with-lid", {0.12, 0.12, 0.08}};
        case PartShape::CabinetWithDoor:
            return {"door-cabinet", {0.12, 0.12, 0.10}};
        case PartShape::CabinetWithDrawer:
            return {"drawer-cabinet", {0.12, 0.12, 0.10}};
        case PartShape::Button:
        case PartShape::Switch:
        case PartShape::Knob: {
            const physics::ControlKind kind = *controlKindOf(shape);
            const char* const name = shape == PartShape::Button ? "button" : shape == PartShape::Switch ? "switch" : "knob";
            return {name, baseOfControl(kind, physics::sizesOf(kind).common)};
        }
        case PartShape::Pad:
            return {"pad", kPadMetres};
        case PartShape::Pencil:
            return {"pencil", sizeOfPencil()};
        case PartShape::Table:
            return {"table", kNewTableMetres};
        case PartShape::Robot:
            return {"SO-101", Part().sizeMetres};
        case PartShape::Stl:
            return {"part", {}};
    }
}

Part between(const Part& from, const Part& to, double share) {
    const auto mix = [&](Vec3 a, Vec3 b) { return a + (b - a) * share; };
    Part part = to;
    part.sizeMetres = mix(from.sizeMetres, to.sizeMetres);
    part.turnDegrees = mix(from.turnDegrees, to.turnDegrees);
    part.xMetres = from.xMetres + (to.xMetres - from.xMetres) * share;
    part.yMetres = from.yMetres + (to.yMetres - from.yMetres) * share;
    part.upMetres = from.upMetres + (to.upMetres - from.upMetres) * share;
    part.opening.share = from.opening.share + (to.opening.share - from.opening.share) * share;
    return part;
}

std::string commonNameOf(const std::vector<std::filesystem::path>& paths) {
    const size_t kShortestShared = 3;
    std::string shared = paths[0].stem().string();
    for (const std::filesystem::path& path : paths) {
        const std::string other = path.stem().string();
        size_t same = 0;
        while (same < shared.size() && same < other.size() && shared[same] == other[same]) ++same;
        shared.resize(same);
    }
    while (!shared.empty() && (shared.back() == '-' || shared.back() == '_' || shared.back() == ' ')) shared.pop_back();
    return baseNameOf(shared.size() >= kShortestShared ? std::filesystem::path(shared + ".stl") : paths[0]);
}

}

SceneEditor::SceneEditor(const ArmSession& session, const ArmCollision& collision, const ArmOnScreen& armOnScreen,
                         ScenePhysics& physics, const SceneList& saved, SceneLayout& layout)
    : scenes(saved),
      session_(session),
      collision_(collision),
      armOnScreen_(armOnScreen),
      physics_(physics),
      layout_(layout),
      emptyScene_(layout),
      robot_(layout.arm()->robot),
      nextId_(static_cast<int>(layout.parts.size()) + 1) {
    placement_.setArmJoints(armOnScreen.modelJoints);
}

const SceneLayout& SceneEditor::layoutBefore(EditId edit) const {
    const bool isGoingOn = edit != kWholeEdit && edit == openEdit_ && !undoSteps_.empty();
    return isGoingOn ? undoSteps_.back().layout : layout_;
}

const Part& SceneEditor::selectedBefore(EditId edit) const {
    const Part* const before = layoutBefore(edit).find(selectedId_);
    return before ? *before : *selected();
}

bool SceneEditor::surroundingsAreLocked() const {
    return session_.motorsOn() || session_.returningToRest();
}

bool SceneEditor::isLocked(const Part& part) const {
    return cannotChange() || (surroundingsAreLocked() && (part.followsArm || part.shape == PartShape::Table));
}

void SceneEditor::borrow(const SceneLayout& shown) {
    if (!own_) own_ = Own{layout_, selectedId_};
    layout_ = shown;
    hitPart_.reset();
    ++worldsShown_;
    selectNothing();
}

void SceneEditor::giveBack() {
    if (!own_) return;
    layout_ = own_->layout;
    selectedId_ = own_->selectedId;
    own_.reset();
    hitPart_.reset();
    ++worldsShown_;
}

int SceneEditor::takeIdsForWorld() {
    const int first = nextId_;
    nextId_ += static_cast<int>(kMostPartsInScene);
    return first;
}

bool SceneEditor::refusesToChange() {
    if (refusesAsWorldIsLocked()) return true;
    if (physicsIsInUse()) physics_.reset();
    return false;
}

void SceneEditor::sayNothingIsMovedByHand() {
    notice = {"While physics is on, nothing is moved by hand. Press Reset to move things, or Keep to go on from here.", true};
}

bool SceneEditor::refusesToMove() {
    if (!physicsMovesThings()) return refusesToChange();
    if (!refusesAsWorldIsLocked()) sayNothingIsMovedByHand();
    return true;
}

bool SceneEditor::refusesAsWorldIsLocked() {
    if (waitingToSave()) return true;
    if (!cannotChange()) return false;
    const std::string howToFreeArm = session_.howToFreeArm();
    const std::string howToEndRecording = howToFreeArm.empty() ? "Press \"Stop and save\" first." : howToFreeArm;
    notice = {isBorrowed() ? "This is the world of a recording. Press \"Reset\" to have yours back."
                           : "While a recording is made, the world cannot be changed. " + howToEndRecording,
              true};
    return true;
}

std::vector<double> SceneEditor::followerJoints() const {
    const std::vector<double>& withoutPhysics = physics_.armJointsWithoutPhysics();
    return withoutPhysics.empty() ? armOnScreen_.modelJoints : withoutPhysics;
}

bool SceneEditor::refusesAsRecordedArmHasToStay(const SceneLayout& after) {
    return physics_.isRecording() && layout_.arm() && !after.arm() && armForbids(after);
}

std::string SceneEditor::nameOf(int partId) const {
    const Part* const part = layout_.find(partId);
    return part ? part->name : "the floor";
}

std::string SceneEditor::whyArmForbids(const SceneLayout& after) const {
    if (haveSameSurroundings(after, layout_)) return "";
    const Part* const arm = layout_.arm();
    const std::string howToFreeArm = arm && !after.arm() ? session_.howToFreeArm() : "";
    if (!howToFreeArm.empty()) return arm->name + " is in use, so it has to stay. " + howToFreeArm;
    if (surroundingsAreLocked()) return kLockedWords;
    const bool isInTheWay = collision_.wouldHitArm(after, followerJoints()) ||
                            (jointsOfSliders_ && collision_.wouldHitArm(after, *jointsOfSliders_));
    return isInTheWay ? "The arm would be in a table then. Move the arm first." : "";
}

bool SceneEditor::armForbids(const SceneLayout& after) {
    const std::string why = whyArmForbids(after);
    if (!why.empty()) notice = {why, true};
    return !why.empty();
}

std::string SceneEditor::whyNot(const SceneLayout& before, const SceneLayout& after) {
    const std::optional<Placement::Pair> pair = placement_.hindrance(before, after);
    if (pair) {
        const Part *const from = before.find(pair->partId), *const to = after.find(pair->partId);
        const bool opens = from && to && from->opening.share != to->opening.share;
        return nameOf(pair->partId) + (opens ? " goes no further: " : " does not fit there: ") + nameOf(pair->otherId) + " is in the way.";
    }
    return whyArmForbids(after);
}

bool SceneEditor::isBusyWithSomethingElse() {
    if (isBusy()) notice = {"Wait a moment: " + busyWith(), true};
    return isBusy();
}

bool SceneEditor::refusesAsRecordingIsGoingOn() {
    if (recordingIsGoingOn()) notice = {"Stop the recording first. It belongs to this world.", true};
    return recordingIsGoingOn();
}

void SceneEditor::rememberForUndo(EditId edit) {
    notice = {};
    if (edit != kWholeEdit && edit == openEdit_) return;
    editsEnded();
    openEdit_ = edit;
    undoSteps_.push_back({layout_, selectedId_, std::nullopt, std::nullopt});
    while (undoSteps_.size() > kMostUndoSteps || trianglesHeld() > kMostTrianglesWithUndoSteps) {
        undoSteps_.erase(undoSteps_.begin());
    }
    forgetScenesNoLongerReachable();
}

void SceneEditor::rememberSceneForUndo() {
    rememberForUndo(kWholeEdit);
    undoSteps_.back().sceneLeft = WhichWorld{sceneName_, copyOf_};
}

size_t SceneEditor::trianglesHeld() const {
    std::set<const ReadyMesh*> counted;
    size_t triangles = 0;
    const auto count = [&](const SceneLayout& layout) {
        for (const Part& part : layout.parts) {
            if (part.stl && counted.insert(part.stl.get()).second) triangles += part.stl->mesh.triangleCount();
        }
    };
    count(layout_);
    for (const UndoStep& step : undoSteps_) count(step.layout);
    return triangles;
}

void SceneEditor::forgetScenesNoLongerReachable() {
    for (auto saved = savedLayouts_.begin(); saved != savedLayouts_.end();) {
        const std::string& name = saved->first;
        const bool canComeBack =
            name == sceneName_ || std::any_of(undoSteps_.begin(), undoSteps_.end(),
                                              [&](const UndoStep& step) { return step.sceneLeft && step.sceneLeft->name == name; });
        saved = canComeBack ? std::next(saved) : savedLayouts_.erase(saved);
    }
}

void SceneEditor::undo() {
    if (undoSteps_.empty() || refusesAsRecordedArmHasToStay(undoSteps_.back().layout) || refusesToChange()) return;
    editsEnded();
    takeLastStepBack();
}

void SceneEditor::takeLastStepBack() {
    if (undoSteps_.empty() || isBusyWithSomethingElse() || armForbids(undoSteps_.back().layout)) return;
    if (undoSteps_.back().sceneLeft && refusesAsRecordingIsGoingOn()) return;
    letGoOfPartToPlace();
    const UndoStep step = std::move(undoSteps_.back());
    undoSteps_.pop_back();
    layout_ = step.layout;
    if (step.sceneLeft) {
        sceneName_ = step.sceneLeft->name;
        copyOf_ = step.sceneLeft->copyOf;
    }
    selectedId_ = step.selectedId;
    openEdit_ = kWholeEdit;
    notice = {};
}

bool SceneEditor::recordingWasRenamed(const std::string& from, const std::string& to, std::string& error) {
    const auto renameIn = [&](SceneLayout& layout) {
        for (Part& part : layout.parts) part.job.recording = movesAfterRenaming(part.job.recording, from, to);
    };
    renameIn(own_ ? own_->layout : layout_);
    WhichWorld ofStep{sceneName_, copyOf_};
    for (auto step = undoSteps_.rbegin(); step != undoSteps_.rend(); ++step) {
        ofStep = step->sceneLeft.value_or(ofStep);
        if (ofStep.name == sceneName_ && ofStep.copyOf == copyOf_) renameIn(step->layout);
    }
    const auto saved = savedLayouts_.find(sceneName_);
    if (sceneName_.empty() || saved == savedLayouts_.end()) return true;
    const auto nameAfter = [&](const std::string& moves) { return movesAfterRenaming(moves, from, to); };
    if (!renameRecordingsInScene(scenes.pathOf(sceneName_), nameAfter, error)) return false;
    renameIn(saved->second);
    return true;
}

void SceneEditor::editsEnded() {
    const bool changedNothing = openEdit_ != kWholeEdit && !undoSteps_.empty() && undoSteps_.back().layout == layout_;
    if (changedNothing) undoSteps_.pop_back();
    openEdit_ = kWholeEdit;
    levelDrag_.reset();
}

void SceneEditor::giveUpEdit() {
    if (openEdit_ != kWholeEdit) takeLastStepBack();
}

Vec3 SceneEditor::floorRisePerMetreLongerOfSelected() {
    const double kShareLonger = 0.01;
    Vec3 rise;
    const Part* const arm = layout_.arm();
    const bool canBeUnderArm = arm && selected() && selected()->upMetres < arm->upMetres;
    if (!canBeUnderArm) return rise;
    for (int axis = 0; axis < 3; ++axis) {
        Part longer = *selected();
        const double metres = alongAxis(longer.sizeMetres, axis);
        if (metres <= 0) continue;
        longer.sizeMetres = sizeWithSide(longer, axis, metres * (1 + kShareLonger));
        alongAxis(rise, axis) = (placement_.withChanged(layout_, longer).floorZ - layout_.floorZ) / (metres * kShareLonger);
    }
    return rise;
}

SceneLayout SceneEditor::layoutAsFarAsItFits(const SceneLayout& before, const Part& changed) {
    const double kStepMetres = 0.002;
    const double kStepDegrees = 1;
    const int kMostSteps = 40;
    const int kHalvings = 7;
    const Part from = *selected();
    const double resized = length(changed.sizeMetres - from.sizeMetres);
    const double turned = length(changed.turnDegrees - from.turnDegrees);
    const double kStepOpenedShare = 0.02;
    const double opened = std::fabs(changed.opening.share - from.opening.share);
    const double stepsNeeded = std::max({resized / kStepMetres, turned / kStepDegrees, opened / kStepOpenedShare});
    const int steps = std::clamp(static_cast<int>(std::ceil(stepsNeeded)), 1, kMostSteps);
    const auto fits = [&](double share) { return whyNot(before, placement_.withChanged(before, between(from, changed, share))).empty(); };
    double fitting = 0;
    double tooFar = 1;
    for (int step = 1; step <= steps; ++step) {
        const double share = static_cast<double>(step) / steps;
        if (!fits(share)) {
            tooFar = share;
            break;
        }
        fitting = share;
    }
    for (int i = 0; i < kHalvings && fitting < 1; ++i) {
        const double middle = (fitting + tooFar) / 2;
        (fits(middle) ? fitting : tooFar) = middle;
    }
    return fitting > 0 ? placement_.withChanged(before, between(from, changed, fitting)) : layout_;
}

void SceneEditor::changeSelected(const Part& changed, EditId edit, HowFar howFar) {
    const Part* const part = selected();
    if (!part || *part == changed || (isMoved(*part, changed) ? refusesToMove() : refusesToChange())) return;
    const Vec3 way{changed.xMetres - part->xMetres, changed.yMetres - part->yMetres, changed.upMetres - part->upMetres};
    if (howFar == HowFar::AsFarAsItFits && length(way) > 0) {
        const std::optional<int> stoppedBy = moveSelectedUntilBlocked(way, edit);
        if (stoppedBy) notice = {nameOf(*stoppedBy) + " is in the way.", true};
        return;
    }
    const SceneLayout before = layoutBefore(edit);
    SceneLayout after = placement_.withChanged(before, changed);
    const std::string why = whyNot(before, after);
    if (!why.empty()) after = howFar == HowFar::AsFarAsItFits ? layoutAsFarAsItFits(before, changed) : before;
    if (!(after == layout_)) {
        rememberForUndo(edit);
        layout_ = after;
    }
    notice = why.empty() ? Notice{} : Notice{why, true};
}

std::optional<int> SceneEditor::moveSelectedUntilBlocked(Vec3 way, EditId edit) {
    const Placement::StraightWay possible = placement_.straightWay(layout_, *selected(), way);
    SceneLayout after = layout_;
    Part& moved = *after.find(selectedId_);
    moved.xMetres += possible.done.x;
    moved.yMetres += possible.done.y;
    moved.upMetres = std::max(moved.upMetres + possible.done.z, 0.0);
    const double kSmallestMoveMetres = 1e-6;
    if (length(possible.done) < kSmallestMoveMetres) return possible.stoppedBy;
    const std::string why = whyNot(layout_, after);
    if (!why.empty()) {
        notice = {why, true};
        return std::nullopt;
    }
    rememberForUndo(edit);
    layout_ = after;
    return possible.stoppedBy;
}

void SceneEditor::loopRecordingOfSelected(bool loops) {
    if (!selected() || cannotChange()) return;
    rememberForUndo(kWholeEdit);
    layout_.find(selectedId_)->job.loops = loops;
}

void SceneEditor::dragSelectedTo(double xMetres, double yMetres, EditId edit) {
    const double kSmallestMoveMetres = 0.0001;
    const Part* const part = selected();
    if (!part) return;
    const Vec3 way{kPartXMetres.nearestTo(xMetres) - part->xMetres, kPartYMetres.nearestTo(yMetres) - part->yMetres, 0};
    if (length(way) < kSmallestMoveMetres || refusesToMove()) return;
    if (isLocked(*part)) {
        notice = {kLockedWords, true};
        return;
    }
    if (edit != openEdit_) editsEnded();
    if (!levelDrag_) levelDrag_ = placement_.beginDrag(layout_, *part);
    const Placement::Drag drag = *levelDrag_;
    const Part there = placement_.dragged(layout_, *part, way, drag);
    const Vec3 done{there.xMetres - part->xMetres, there.yMetres - part->yMetres, there.upMetres - part->upMetres};
    if (length(done) < kSmallestMoveMetres / 10) return;
    SceneLayout after = layout_;
    *after.find(selectedId_) = there;
    if (armForbids(after)) return;
    rememberForUndo(edit);
    levelDrag_ = drag;
    layout_ = after;
}

void SceneEditor::slideSelected(Vec3 from, Vec3 along, double metres, EditId edit) {
    const double kSmallestMoveMetres = 0.0001;
    const Part* const part = selected();
    if (!part) return;
    const Range allowed[] = {kPartXMetres, kPartYMetres, kPartUpMetres};
    const Vec3 now{part->xMetres, part->yMetres, part->upMetres};
    Range wayThere{-1e9, 1e9};
    for (int axis = 0; axis < 3; ++axis) {
        const double share = alongAxis(along, axis);
        if (share == 0) continue;
        const double toLow = (allowed[axis].low - alongAxis(now, axis)) / share, toHigh = (allowed[axis].high - alongAxis(now, axis)) / share;
        wayThere.low = std::max(wayThere.low, std::min(toLow, toHigh));
        wayThere.high = std::min(wayThere.high, std::max(toLow, toHigh));
    }
    const double wanted = std::clamp(metres - dot(now - from, along), std::min(wayThere.low, 0.0), std::max(wayThere.high, 0.0));
    if (std::fabs(wanted) < kSmallestMoveMetres || refusesToMove()) return;
    if (isLocked(*part)) {
        notice = {kLockedWords, true};
        return;
    }
    moveSelectedUntilBlocked(along * wanted, edit);
}

void SceneEditor::putSelectedDown() {
    if (selected() && !refusesToMove()) moveSelectedUntilBlocked({0, 0, -selected()->upMetres}, kWholeEdit);
}

bool SceneEditor::poseArm(int id, const std::vector<double>& modelJoints, EditId edit) {
    if (!isAsPlaced() || !layout_.find(id)) return false;
    Part& placed = *layout_.find(id);
    const auto begun = armsUnderWay_.count(id) ? stepOfPosing(id) : undoSteps_.end();
    const bool isUnderWay = begun != undoSteps_.end();
    if (placed.followsArm && !isUnderWay && whereItStands(placed) != followerJoints()) {
        placed.joints = followerJoints();
        placed.motorGoals.clear();
        placed.jointsMadeBy = physics_.makerOfPose(placed);
    }
    SceneLayout after = layout_;
    std::vector<double>& joints = after.find(id)->joints;
    joints = modelJoints;
    if (placed.followsArm && joints == robot_->foldedJoints) joints.clear();
    if (after == layout_) return true;
    after.find(id)->motorGoals.clear();
    after.find(id)->jointsMadeBy = MadeBy::Sliders;
    const auto ledByNothing = [&](SceneLayout layout) {
        for (Part& part : layout.parts) {
            if (part.followsArm) part.joints = part.id == id ? whereItStands(part) : followerJoints();
            part.followsArm = false;
        }
        return layout;
    };
    if (const std::optional<Placement::Pair> pair = placement_.hindrance(ledByNothing(layout_), ledByNothing(after))) {
        notice = {nameOf(pair->partId) + " does not fit there: " + nameOf(pair->otherId) + " is in the way.", true};
        return false;
    }
    if (isUnderWay) {
        for (auto later = std::next(begun); later != undoSteps_.end(); ++later) {
            Part* const sameArm = later->layout.find(id);
            if (!sameArm) continue;
            sameArm->joints = joints;
            sameArm->jointsMadeBy = MadeBy::Sliders;
        }
    } else {
        editsEnded();
        rememberForUndo(edit);
        undoSteps_.back().armPosed = id;
        armsUnderWay_.insert(id);
    }
    layout_ = after;
    return true;
}

std::vector<SceneEditor::UndoStep>::iterator SceneEditor::stepOfPosing(int id) {
    for (auto step = undoSteps_.end(); step != undoSteps_.begin();) {
        --step;
        if (step->armPosed == id) return step;
        if (step->sceneLeft) break;
    }
    return undoSteps_.end();
}

std::vector<double> SceneEditor::whereItStands(const Part& robot) const { return robot.joints.empty() ? robot_->foldedJoints : robot.joints; }

bool SceneEditor::canUseFoldedPose(const std::vector<double>& joints) const {
    const double kAsGoodAsRestRadians = 3 * kRadiansPerDegree;
    const auto& folded = robot_->foldedJoints;
    return layout_.arm() && jointsAreNear(joints, folded, kAsGoodAsRestRadians) &&
           collision_.surfacePenetrationWithMarginMetres(robot_->linkPoses(folded)) <= 0;
}

void SceneEditor::placeArmAsShown() {
    const double kSameRadians = 1e-4;
    if (!isAsPlaced() || !layout_.arm()) return;
    Part& arm = *layout_.find(layout_.arm()->id);
    const std::vector<double> shown = followerJoints();
    if (jointsAreNear(shown, whereItStands(arm), kSameRadians)) return;
    arm.joints = shown;
    arm.motorGoals.clear();
    arm.jointsMadeBy = physics_.makerOfPose(arm);
}

void SceneEditor::keepAsItIsNow() {
    if (!physicsIsInUse() || cannotChange()) return;
    editsEnded();
    SceneLayout now = physics_.asItIsNow(layout_);
    if (surroundingsAreLocked() && !haveSameSurroundings(now, layout_)) {
        notice = {kLockedWords, true};
        return;
    }
    physics_.reset();
    if (now == layout_) {
        notice = {"Nothing has moved, so there is nothing to keep.", false};
        return;
    }
    rememberForUndo(kWholeEdit);
    layout_ = now;
    notice = {"Kept. All starts from here now. Undo takes it back.", false};
}

void SceneEditor::changeGravity(double metresPerSecond2, EditId edit) {
    const double wanted = kGravityMetresPerSecond2.nearestTo(metresPerSecond2);
    if (wanted == layout_.gravityMetresPerSecond2 || refusesToChange()) return;
    rememberForUndo(edit);
    layout_.gravityMetresPerSecond2 = wanted;
}

bool SceneEditor::isInsideAnother(int partId) const {
    return std::any_of(seen_.insideEachOther.begin(), seen_.insideEachOther.end(), [&](const Placement::Pair& pair) {
        return pair.partId == partId || pair.otherId == partId;
    });
}

void SceneEditor::lookAtScene(double now) {
    const double kSecondsBetweenLooksAtMovingArm = 0.1;
    if (!isAsPlaced()) {
        seen_ = {};
        return;
    }
    placement_.setArmJoints(followerJoints());
    const bool sameLayout = seen_.at >= 0 && seen_.layout == layout_;
    const bool sameArm = seen_.armJoints == armOnScreen_.modelJoints;
    const bool sameSelection = seen_.selectedId == selectedId_;
    if (sameLayout && sameArm && sameSelection) return;
    if (sameLayout && sameSelection && now - seen_.at < kSecondsBetweenLooksAtMovingArm) return;
    if (!robot_->solidsAreReady()) return;
    if (!sameLayout || !sameArm) seen_.insideEachOther = placement_.insideEachOther(layout_, Placement::kDeepestAtRestMetres);
    seen_.selectedHangs = selected() && placement_.hangsInTheAir(layout_, *selected());
    seen_.floorRisePerMetreLonger = floorRisePerMetreLongerOfSelected();
    seen_.layout = layout_;
    seen_.armJoints = armOnScreen_.modelJoints;
    seen_.selectedId = selectedId_;
    seen_.at = now;
}

bool SceneEditor::isTaken(const std::string& name) const {
    return std::any_of(layout_.parts.begin(), layout_.parts.end(), [&](const Part& part) { return part.name == name; });
}

bool SceneEditor::isNameOfAnotherArm(const Part& arm, const std::string& name) const {
    return arm.robot && std::any_of(layout_.parts.begin(), layout_.parts.end(),
                                    [&](const Part& other) { return other.robot && other.id != arm.id && other.name == name; });
}

std::string SceneEditor::nameFor(const std::string& base) const {
    for (int number = isTaken(base) ? 2 : 1;; ++number) {
        const std::string name = base + "-" + std::to_string(number);
        if (!isTaken(name)) return name;
    }
}

std::optional<Part> SceneEditor::armWhereItStandsAtStart(Part arm) {
    arm.xMetres = emptyScene_.arm()->xMetres;
    arm.yMetres = emptyScene_.arm()->yMetres;
    arm.upMetres = groundUpAt(layout_, arm.xMetres, arm.yMetres);
    SceneLayout with = layout_;
    with.parts.push_back(arm);
    if (placement_.hindrance(layout_, with)) return std::nullopt;
    return arm;
}

bool SceneEditor::addPart(Part part, double nearX, double nearY) {
    part.id = nextId_;
    std::optional<Part> placed = part.followsArm ? armWhereItStandsAtStart(part) : std::nullopt;
    if (!placed) placed = placement_.onFreePlace(layout_, part, nearX, nearY);
    return addPlaced(part.name, placed);
}

bool SceneEditor::addPlaced(const std::string& name, const std::optional<Part>& placed, const std::optional<Part>& stand) {
    if (!placed) {
        notice = {"There is no free place for " + name + ". Move or delete something first.", true};
        return false;
    }
    SceneLayout after = layout_;
    if (stand) after.parts.push_back(*stand);
    after.parts.push_back(*placed);
    if (armForbids(after)) return false;
    rememberForUndo(kWholeEdit);
    layout_ = after;
    selectedId_ = placed->id;
    nextId_ += stand ? 2 : 1;
    return true;
}

std::optional<Part> SceneEditor::placedInReachOf(const Part& arm, Part part) {
    const Range fromArmToMiddleMetres = isControl(part) ? Range{0.19, 0.24} : part.shape == PartShape::BoxWithLid ? Range{0.33, 0.37} : Range{0.42, 0.47};
    const Range kEasyPanDegrees{-95, 95};
    const double kApartAroundArmDegrees = 45, kControlsApartAroundArmDegrees = 20;
    const auto degreesAt = [&](double x, double y) { return std::round(std::atan2(y - arm.yMetres, x - arm.xMetres) / kRadiansPerDegree); };
    const auto isBesideOthers = [&](double degrees) {
        return std::none_of(layout_.parts.begin(), layout_.parts.end(), [&](const Part& other) {
            const double apart = isControl(part) && isControl(other) ? kControlsApartAroundArmDegrees : kApartAroundArmDegrees;
            return hasMovingPiece(other) && std::fabs(std::remainder(degreesAt(other.xMetres, other.yMetres) - degrees, 360)) < apart;
        });
    };
    Placement::Wishes wishes;
    wishes.isGood = [&](double x, double y) {
        return fromArmToMiddleMetres.holds(std::hypot(x - arm.xMetres, y - arm.yMetres)) &&
               kEasyPanDegrees.holds(std::remainder(degreesAt(x, y) - arm.turnDegrees.z, 360)) && isBesideOthers(degreesAt(x, y));
    };
    wishes.turnAt = degreesAt;
    part.id = nextId_;
    return placement_.onFreePlace(layout_, part, kNearFrontCorner.x, kNearFrontCorner.y, wishes);
}

std::optional<Part> SceneEditor::standOf(const Part& part) const {
    if (part.shape != PartShape::Pencil) return std::nullopt;
    Part stand;
    stand.id = nextId_ + 1;
    stand.shape = PartShape::Bin;
    stand.sizeMetres = kStandOfPencilMetres;
    stand.name = nameFor("pencil-stand");
    giveUsualMaterial(stand);
    stand.color = kWhiteFrame;
    stand.isAnchored = true;
    return stand;
}

std::optional<Part> SceneEditor::placedForDrawing(const Part& arm, Part padOrStand) {
    const Range kFromShoulderMetres{0.18, 0.20}, kEasyPanDegrees{-95, 95};
    const double kApartDegrees = 50;
    const std::vector<Joint>& joints = arm.robot->robot->joints;
    const auto shoulder = std::find_if(joints.begin(), joints.end(), [](const Joint& joint) { return joint.name == "shoulder_pan"; });
    const Vec3 middle = transformPoint(worldFromPart(arm, layout_.floorZ) * shoulder->origin, {});
    const auto degreesAt = [&](double x, double y) { return std::round(std::atan2(y - middle.y, x - middle.x) / kRadiansPerDegree); };
    const auto isForDrawing = [&](const Part& other) { return (other.shape == PartShape::Pad || other.shape == PartShape::Pencil) && (other.shape == PartShape::Pad) != (padOrStand.shape == PartShape::Pad); };
    const auto isApart = [&](double degrees) {
        return std::none_of(layout_.parts.begin(), layout_.parts.end(), [&](const Part& other) {
            return isForDrawing(other) && std::fabs(std::remainder(degreesAt(other.xMetres, other.yMetres) - degrees, 360)) < kApartDegrees;
        });
    };
    Placement::Wishes wishes;
    wishes.isGood = [&](double x, double y) {
        return kFromShoulderMetres.holds(std::hypot(x - middle.x, y - middle.y)) &&
               kEasyPanDegrees.holds(std::remainder(degreesAt(x, y) - arm.turnDegrees.z, 360)) && isApart(degreesAt(x, y));
    };
    wishes.turnAt = degreesAt;
    const double ahead = arm.turnDegrees.z * kRadiansPerDegree, reach = (kFromShoulderMetres.low + kFromShoulderMetres.high) / 2;
    return placement_.onFreePlace(layout_, padOrStand, middle.x + reach * std::cos(ahead), middle.y + reach * std::sin(ahead), wishes);
}

bool SceneEditor::addForDrawing(const Part& part) {
    const Part& arm = layout_.arm() ? *layout_.arm() : *emptyScene_.arm();
    std::optional<Part> stand = standOf(part);
    Part stands = stand ? *stand : part;
    if (!stand) stands.id = nextId_;
    std::optional<Part> placed = placedForDrawing(arm, stands);
    if (!placed) placed = placement_.onFreePlace(layout_, stands, kNearFrontCorner.x, kNearFrontCorner.y);
    if (!stand || !placed) return addPlaced(part.name, placed);
    Part pencil = onStand(part, *placed);
    pencil.id = nextId_;
    if (const std::string why = whyItCannotStand(pencil, *placed); !why.empty()) {
        notice = {why, true};
        return false;
    }
    return addPlaced(pencil.name, pencil, placed);
}

std::optional<Part> SceneEditor::newPartOf(PartShape shape) {
    if (!hasRoomFor(shape == PartShape::Pencil ? 2 : 1) || (shape == PartShape::Robot && !hasRoomForRobot()) || refusesAsWorldIsLocked()) return std::nullopt;
    const ShapeStart start = startOf(shape);
    Part part;
    part.shape = shape;
    part.sizeMetres = start.sizeMetres;
    part.keepsProportions = shape == PartShape::Ball;
    part.name = nameFor(start.name);
    const bool isBare = shape == PartShape::Table || shape == PartShape::Robot || shape == PartShape::Pad;
    part.isPainted = !isBare;
    giveUsualMaterial(part);
    if (shape == PartShape::Robot) {
        part.robot = robot_;
        part.followsArm = !layout_.arm();
        if (!part.followsArm) part.joints = robot_->foldedJoints;
        if (!part.followsArm) part.job.kind = ArmJob::Kind::Sliders;
        if (part.followsArm && !isTaken(start.name)) part.name = start.name;
        placement_.setArmJoints(followerJoints());
    }
    if (!isBare) part.color = nextColor();
    if (hasMovingPiece(part)) {
        while (isSameColor(part.color, kWhiteFrame)) part.color = nextColor();
        part.opening.color = std::exchange(part.color, kWhiteFrame);
    }
    return part;
}

bool SceneEditor::addWhereItIsUseful(const Part& part) {
    if (part.shape == PartShape::Pad || part.shape == PartShape::Pencil) return addForDrawing(part);
    const Part* const arm = layout_.arm();
    const Part& armAtStart = *emptyScene_.arm();
    Place near = kNearFrontCorner;
    if (part.followsArm) near = {armAtStart.xMetres, armAtStart.yMetres};
    if (part.robot && arm) near = {arm->xMetres + kBesideArm.x, arm->yMetres + kBesideArm.y};
    if (!hasMovingPiece(part)) return addPart(part, near.x, near.y);
    const std::optional<Part> placed = placedInReachOf(arm ? *arm : armAtStart, part);
    return !placed && isControl(part) ? addPart(part, near.x, near.y) : addPlaced(part.name, placed);
}

void SceneEditor::addShape(PartShape shape) {
    const size_t colorBefore = nextColor_;
    const std::optional<Part> part = newPartOf(shape);
    if (!part || refusesToChange() || !addWhereItIsUseful(*part)) nextColor_ = colorBefore;
}

void SceneEditor::lampIsLit(bool isLit) {
    lampIsLit_ = isLit;
    if (!isLit && lampIsPicked()) selectNothing();
}

Vec3 SceneEditor::lampAt() const { return layout_.lampAt.value_or(studio::usualLampPlace()); }

void SceneEditor::moveLampTo(Vec3 wanted, EditId edit) {
    const Vec3 to = studio::nearestLampPlace(wanted);
    if (length(to - lampAt()) == 0 || refusesToChange()) return;
    rememberForUndo(edit);
    layout_.lampAt = to;
}

void SceneEditor::putLampBack() {
    if (!layout_.lampAt || refusesToChange()) return;
    rememberForUndo(kWholeEdit);
    layout_.lampAt.reset();
}

void SceneEditor::switchGrid() {
    const Part* const part = selected() ? selected() : layout_.firstTable();
    if (!part || part->robot) {
        notice = {part ? "An SO-101 has no grid." : "Pick a thing first. The grid lies on it.", true};
        return;
    }
    if (refusesToChange()) return;
    rememberForUndo(kWholeEdit);
    Part& changed = *layout_.find(part->id);
    changed.hasGrid = !changed.hasGrid;
    notice = {};
}

void SceneEditor::copySelected() {
    const Part* const original = selected();
    if (!original || !hasRoomFor(original->shape == PartShape::Pencil ? 2 : 1) || (original->robot && !hasRoomForRobot()) || refusesToChange()) return;
    if (original->stl && !hasRoomForTriangles(original->stl->mesh.triangleCount())) {
        notice = {tooBigTogether("Another " + original->name), true};
        return;
    }
    Part copy = *original;
    if (copy.followsArm) {
        if (followerJoints() != whereItStands(copy)) {
            copy.motorGoals.clear();
            copy.jointsMadeBy = physics_.makerOfPose(copy);
        }
        copy.joints = followerJoints();
        copy.followsArm = false;
    }
    const std::string base = original->robot && original->name == startOf(PartShape::Robot).name
                                 ? original->name
                                 : withoutNumber(original->name);
    copy.name = nameFor(base);
    if (copy.shape == PartShape::Pencil) {
        copy.turnDegrees = {};
        addForDrawing(copy);
        return;
    }
    addPart(copy, copy.xMetres, copy.yMetres);
}

void SceneEditor::deleteSelected() {
    const Part* const part = selected();
    if (!part) return;
    const std::string name = part->name;
    const bool followedArm = part->followsArm;
    SceneLayout after = layout_;
    after.parts.erase(after.parts.begin() + (part - layout_.parts.data()));
    if (refusesAsRecordedArmHasToStay(after) || refusesToChange() || armForbids(after)) return;
    rememberForUndo(kWholeEdit);
    layout_ = after;
    selectNothing();
    notice = {"Deleted " + name + "." + (followedArm ? " The next one that you add follows the arm." : ""), false};
}

bool SceneEditor::hasRoomFor(size_t partCount) {
    if (layout_.parts.size() + partCount <= kMostPartsInScene) return true;
    notice = {"A world can have " + std::to_string(kMostPartsInScene) + " parts at most.", true};
    return false;
}

bool SceneEditor::hasRoomForRobot() {
    const auto isRobot = [](const Part& part) { return part.shape == PartShape::Robot; };
    const long robots = std::count_if(layout_.parts.begin(), layout_.parts.end(), isRobot);
    if (robots < static_cast<long>(kMostRobotsInScene)) return true;
    notice = {"A world can have " + std::to_string(kMostRobotsInScene) + " robots at most.", true};
    return false;
}

bool SceneEditor::hasRoomForTriangles(size_t triangleCount) const {
    return stlTrianglesIn(layout_) + triangleCount <= kMostTrianglesInScene;
}

PartColor SceneEditor::nextColor() {
    return kPartColors[nextColor_++ % kPartColors.size()].color;
}

void SceneEditor::addFiles(const std::vector<std::filesystem::path>& paths, FilesBecome become, NewPartsGo go) {
    const bool isOnePart = paths.size() == 1 || become == FilesBecome::OnePart;
    if (paths.empty() || isBusyWithSomethingElse() || !hasRoomFor(isOnePart ? 1 : paths.size()) || refusesToChange()) return;
    notice = {};
    const std::string what = paths.size() == 1 ? paths[0].filename().string() : std::to_string(paths.size()) + " files";
    const size_t trianglesBefore = stlTrianglesIn(layout_);
    using Paths = std::vector<std::filesystem::path>;
    std::vector<Paths> filesOfParts;
    if (isOnePart) filesOfParts = {paths};
    if (!isOnePart) std::transform(paths.begin(), paths.end(), std::back_inserter(filesOfParts), [](const auto& path) { return Paths{path}; });
    workChangesWorld_ = false;
    work_.start("Reading " + what + "...",
                [this, filesOfParts, trianglesBefore, go](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        size_t triangles = trianglesBefore;
        std::vector<ReadFile> parts;
        std::vector<std::string> troubles;
        for (const Paths& files : filesOfParts) {
            if (cancelled) break;
            ReadFile read{commonNameOf(files), {}};
            std::string trouble;
            if (!readPartFiles(files, StlUnits::Unknown, cancelled, read.file, trouble)) {
                troubles.push_back(trouble);
                continue;
            }
            const size_t withThis = triangles + read.file.mesh->mesh.triangleCount();
            if (withThis > kMostTrianglesInScene) {
                troubles.push_back(tooBigTogether(read.name));
                continue;
            }
            triangles = withThis;
            parts.push_back(read);
        }
        return [this, parts, troubles, go] {
            if (refusesToChange()) return;
            const bool goesIntoTheHand = go == NewPartsGo::IntoTheHand && parts.size() == 1 && troubles.empty();
            if (goesIntoTheHand && hasRoomFor(1)) {
                const size_t colorBefore = nextColor_;
                partToPlace_ = PartToPlace{partOf(parts[0]), 0, colorBefore, parts[0].file.remark, std::nullopt, ""};
                partToPlace_->part.id = nextId_;
            } else {
                addReadFiles(parts, troubles);
            }
        };
    });
}

Part SceneEditor::partOf(const ReadFile& read) {
    Part part;
    part.shape = PartShape::Stl;
    part.stl = read.file.mesh;
    part.sizeMetres = part.stl->mesh.high - part.stl->mesh.low;
    part.keepsProportions = true;
    const std::string numbered = nameFor(read.name);
    part.name = numbered == read.name + "-1" ? read.name : numbered;
    part.color = nextColor();
    return part;
}

void SceneEditor::addReadFiles(const std::vector<ReadFile>& files, std::vector<std::string> troubles) {
    std::string added;
    std::string remark;
    const std::vector<UndoStep> undoStepsBefore = undoSteps_;
    const EditId openEditBefore = openEdit_;
    const SceneLayout before = layout_;
    const int selectedBefore = selectedId_;
    for (const ReadFile& read : files) {
        const bool fits = hasRoomForTriangles(read.file.mesh->mesh.triangleCount());
        if (!fits) troubles.push_back(tooBigTogether(read.name));
        if (!fits || !hasRoomFor(1)) continue;
        const Part part = partOf(read);
        if (!addPart(part, kNearFrontCorner.x, kNearFrontCorner.y)) {
            troubles.push_back(notice.text);
            continue;
        }
        added += (added.empty() ? "" : ", ") + part.name;
        remark = read.file.remark;
    }
    if (!added.empty()) {
        const auto rememberAllAsOneUndoStep = [&] {
            undoSteps_ = undoStepsBefore;
            openEdit_ = openEditBefore;
            const SceneLayout after = std::exchange(layout_, before);
            const int selectedAfter = std::exchange(selectedId_, selectedBefore);
            rememberForUndo(kWholeEdit);
            layout_ = after;
            selectedId_ = selectedAfter;
        };
        rememberAllAsOneUndoStep();
    }
    if (!troubles.empty()) {
        const size_t more = troubles.size() - 1;
        notice = {troubles[0] + (more ? " " + std::to_string(more) + " more could not be added." : ""), true};
    } else if (!added.empty()) {
        notice = {"Added " + added + "." + (remark.empty() ? "" : " " + remark), false};
    }
}

bool SceneEditor::hasUnsavedChanges() const {
    const auto saved = savedLayouts_.find(sceneName_);
    if (saved != savedLayouts_.end() && wouldBeSavedAlike(ownLayout(), saved->second)) return false;
    const bool canBeEmpty = sceneName_.empty() || saved == savedLayouts_.end();
    return !(canBeEmpty && wouldBeSavedAlike(ownLayout(), emptyScene_));
}

void SceneEditor::finishWaitingSave() {
    if (!pendingSave_) return;
    const PendingSave pending = *std::exchange(pendingSave_, std::nullopt);
    save(pending.name, pending.view);
}

void SceneEditor::save(const std::string& name, const SavedView& view, bool waitForArms) {
    if (isBusyWithSomethingElse()) return;
    if (name.empty()) return save(scenes.nextFreeName(), view, waitForArms);
    const bool isAnotherWorld = name != sceneName_;
    if (isAnotherWorld && (refusesAsRecordingIsGoingOn() || refusesTakenName(name))) return;
    notice = {};
    if (waitForArms) {
        pendingSave_ = PendingSave{name, view};
        return;
    }
    placeArmAsShown();
    const SavedScene scene{ownLayout(), view};
    const std::filesystem::path folder = scenes.pathOf(name);
    const bool wasNeverSaved = sceneName_.empty();
    const auto takeRecordings = !isAnotherWorld ? nullptr : wasNeverSaved ? moveRecordings : copyRecordings;
    const std::filesystem::path recordings = scenes.recordingsOf(sceneName_), cameAlong = recordingsThatCameAlong();
    workChangesWorld_ = isAnotherWorld;
    work_.start("Saving " + name + "...", [=](const std::atomic<bool>&) -> BackgroundWork::Finish {
        std::string error, trouble;
        const bool isSaved = saveScene(folder, scene, error);
        const bool hasThoseThatCameAlong = !isSaved || cameAlong.empty() || copyRecordings(cameAlong, recordingsOf(folder), trouble);
        const bool hasOwn = !isSaved || !takeRecordings || takeRecordings(recordings, recordingsOf(folder), trouble);
        const bool isWhole = hasThoseThatCameAlong && hasOwn;
        return [=] {
            if (!isSaved) {
                notice = {error, true};
                return;
            }
            sceneName_ = name;
            copyOf_.clear();
            savedLayouts_[name] = scene.layout;
            notice = isWhole ? Notice{"Saved " + name + ".", false}
                             : Notice{"Saved " + name + ", but not all of its recordings: " + trouble, true};
            scenes.rescan();
        };
    });
}

std::filesystem::path SceneEditor::recordingsThatCameAlong() const {
    return copyOf_.empty() ? std::filesystem::path() : recordingsOf(scenes.pathOfDefault(copyOf_));
}

std::string SceneEditor::undoHint() const {
    return hasUnsavedChanges() ? " Undo brings back what was there." : "";
}

void SceneEditor::openFrom(const std::filesystem::path& folder, const WhichWorld& then, const std::string& news) {
    if (refusesAsRecordingIsGoingOn() || isBusyWithSomethingElse() || refusesToChange()) return;
    notice = {};
    workChangesWorld_ = true;
    const int firstId = takeIdsForWorld();
    work_.start("Opening " + folder.filename().string() + "...",
                [this, then, news, folder, robot = robot_, firstId](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        SavedScene scene;
        std::string error;
        const bool isOpened = openScene(folder, robot, firstId, cancelled, scene, error);
        return [this, then, news, scene, isOpened, error] {
            if (!isOpened) {
                notice = {error, true};
                return;
            }
            if (refusesToChange() || armForbids(scene.layout)) return;
            const std::string hint = undoHint();
            rememberSceneForUndo();
            layout_ = scene.layout;
            sceneName_ = then.name;
            copyOf_ = then.copyOf;
            savedLayouts_[then.name] = scene.layout;
            openedView_ = scene.view;
            ++worldsShown_;
            selectNothing();
            notice = {news + hint, false};
        };
    });
}

void SceneEditor::clearScene() {
    rememberSceneForUndo();
    layout_ = emptyScene_;
    for (Part& part : layout_.parts) part.id = nextId_++;
    sceneName_.clear();
    copyOf_.clear();
    selectNothing();
}

void SceneEditor::startNewScene() {
    if (refusesAsRecordingIsGoingOn() || isBusyWithSomethingElse() || refusesToChange()) return;
    if (armForbids(emptyScene_)) return;
    const std::string hint = undoHint();
    clearScene();
    notice = {"This is a new world." + hint, false};
}

void SceneEditor::finishBackgroundWork() {
    const std::string trouble = work_.finishIfDone();
    if (!trouble.empty()) notice = {trouble, true};
}

std::optional<SavedView> SceneEditor::takeOpenedView() {
    return std::exchange(openedView_, std::nullopt);
}
