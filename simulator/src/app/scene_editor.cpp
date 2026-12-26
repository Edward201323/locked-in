#include "scene_editor.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <set>

const std::vector<NamedColor> kPartColors = {
    {"Red", {0.01, 0.75, 0.85}},   {"Orange", {0.08, 0.80, 0.95}}, {"Yellow", {0.13, 0.75, 0.95}},
    {"Green", {0.38, 0.55, 0.65}}, {"Blue", {0.58, 0.65, 0.80}},   {"Purple", {0.76, 0.40, 0.70}},
    {"White", {0.10, 0.03, 0.95}}, {"Black", {0.60, 0.10, 0.22}},
};

namespace {

const size_t kMostUndoSteps = 100;
const size_t kMostTrianglesHeld = 2 * kMostTrianglesInScene;  // Undo steps keep the files of parts deleted since.
const size_t kLongestBaseName = 18;
const Vec3 kNearFrontCorner{0.25, -0.12, 0};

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

std::string withoutNumber(const std::string& name) {
    const size_t dash = name.find_last_not_of("0123456789");
    const bool endsInNumber = dash != std::string::npos && dash > 0 && dash + 1 < name.size() && name[dash] == '-';
    return endsInNumber ? name.substr(0, dash) : name.substr(0, kLongestBaseName);
}

std::string tooBigTogether(const std::string& name) {
    return name + " does not fit: the STL parts in this scene are too big together.";
}

struct Rectangle {
    double lowX, highX, lowY, highY;

    bool overlaps(const Rectangle& other) const {
        return lowX < other.highX && other.lowX < highX && lowY < other.highY && other.lowY < highY;
    }
    bool holds(const Rectangle& other) const {
        return lowX <= other.lowX && other.highX <= highX && lowY <= other.lowY && other.highY <= highY;
    }
    bool holds(Vec3 point) const {
        return point.x > lowX && point.x < highX && point.y > lowY && point.y < highY;
    }
    Rectangle movedBy(double x, double y) const { return {lowX + x, highX + x, lowY + y, highY + y}; }
    Rectangle widenedBy(double margin) const {
        return {lowX - margin, highX + margin, lowY - margin, highY + margin};
    }
};

Rectangle rectangleAround(const Part& part) {
    return Rectangle{-reachMetres(part, {-1, 0, 0}), reachMetres(part, {1, 0, 0}), -reachMetres(part, {0, -1, 0}),
                     reachMetres(part, {0, 1, 0})}
        .movedBy(part.xMetres, part.yMetres);
}

Rectangle rectangleOf(const Table& table) {
    const double halfWidth = table.widthMetres / 2;
    const double halfDepth = table.depthMetres / 2;
    return Rectangle{-halfWidth, halfWidth, -halfDepth, halfDepth}.movedBy(table.centreXMetres, table.centreYMetres);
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
        case PartShape::Stl:
            return {"part", {}};
    }
}

}

SceneEditor::SceneEditor(const ArmCollision& collision, const ArmOnScreen& armOnScreen,
                         const std::filesystem::path& scenesDir, SceneLayout& layout)
    : scenes(scenesDir), collision_(collision), armOnScreen_(armOnScreen), layout_(layout), emptyScene_(layout) {}

Part* SceneEditor::findPart(int id) {
    for (Part& part : layout_.parts) {
        if (part.id == id) return &part;
    }
    return nullptr;
}

const Part* SceneEditor::selected() const {
    return const_cast<SceneEditor*>(this)->findPart(selectedId_);
}

const Part& SceneEditor::selectedBefore(EditId edit) const {
    if (edit == openEdit_ && !undoSteps_.empty()) {
        for (const Part& part : undoSteps_.back().layout.parts) {
            if (part.id == selectedId_) return part;
        }
    }
    return *selected();
}

bool SceneEditor::isOnTheWayOfArm(const Table& table) const {
    return collision_.wouldHitArm(table, armOnScreen_.modelJoints) ||
           (armAhead_ && collision_.wouldHitArm(table, *armAhead_));
}

bool SceneEditor::mayUse(const Table& table) {
    if (table == layout_.table) return true;
    if (tableIsLocked_) {
        notice = {"The table stays as it is while the arm is at work.", true};
        return false;
    }
    if (isOnTheWayOfArm(table)) {
        notice = {"The arm is in the way of that table. Move the arm first.", true};
        return false;
    }
    return true;
}

bool SceneEditor::isBusyWithSomethingElse() {
    if (work_.isBusy()) notice = {"Wait a moment: " + busyWith(), true};
    return work_.isBusy();
}

void SceneEditor::rememberForUndo(EditId edit) {
    notice = {};
    if (edit != kWholeEdit && edit == openEdit_) return;
    openEdit_ = edit;
    undoSteps_.push_back({layout_, selectedId_, std::nullopt});
    while (undoSteps_.size() > kMostUndoSteps || trianglesHeld() > kMostTrianglesHeld) {
        undoSteps_.erase(undoSteps_.begin());
    }
    forgetScenesNoLongerReachable();
}

void SceneEditor::rememberSceneForUndo() {
    rememberForUndo(kWholeEdit);
    undoSteps_.back().sceneLeft = sceneName_;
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
                                              [&](const UndoStep& step) { return step.sceneLeft == name; });
        saved = canComeBack ? std::next(saved) : savedLayouts_.erase(saved);
    }
}

void SceneEditor::undo() {
    if (undoSteps_.empty() || isBusyWithSomethingElse() || !mayUse(undoSteps_.back().layout.table)) return;
    const UndoStep step = std::move(undoSteps_.back());
    undoSteps_.pop_back();
    layout_ = step.layout;
    if (step.sceneLeft) sceneName_ = *step.sceneLeft;
    selectedId_ = step.selectedId;
    openEdit_ = kWholeEdit;
    notice = {};
}

void SceneEditor::changeTable(const Table& table, EditId edit) {
    if (table == layout_.table || !mayUse(table)) return;
    rememberForUndo(edit);
    layout_.table = table;
}

void SceneEditor::changeSelected(const Part& changed, EditId edit) {
    Part* const part = findPart(selectedId_);
    if (!part || *part == changed) return;
    rememberForUndo(edit);
    *part = changed;
}

std::string SceneEditor::nameFor(const std::string& base) const {
    const auto isTaken = [&](const std::string& name) {
        return std::any_of(layout_.parts.begin(), layout_.parts.end(),
                           [&](const Part& part) { return part.name == name; });
    };
    for (int number = isTaken(base) ? 2 : 1;; ++number) {
        const std::string name = base + "-" + std::to_string(number);
        if (!isTaken(name)) return name;
    }
}

Vec3 SceneEditor::freePlaceFor(const Part& part, Vec3 near) const {
    const double kStepsPerMetre = 100;
    const double kGapMetres = 0.01;
    Part atOrigin = part;
    atOrigin.xMetres = 0;
    atOrigin.yMetres = 0;
    const Rectangle needed = rectangleAround(atOrigin).widenedBy(kGapMetres);
    std::vector<Rectangle> taken;
    for (const Part& other : layout_.parts) taken.push_back(rectangleAround(other));
    const std::vector<Vec3> armPoints = collision_.outlinePoints(armOnScreen_.modelJoints);
    const Rectangle table = rectangleOf(layout_.table);
    const auto isFree = [&](Vec3 place) {
        const Rectangle there = needed.movedBy(place.x, place.y);
        const bool isAcrossTableEdge = there.overlaps(table) && !table.holds(there);
        const auto isInTheWay = [&](const Rectangle& other) { return other.overlaps(there); };
        const auto isUnderArm = [&](Vec3 point) { return there.holds(point); };
        return !isAcrossTableEdge && std::none_of(taken.begin(), taken.end(), isInTheWay) &&
               std::none_of(armPoints.begin(), armPoints.end(), isUnderArm);
    };

    const PlaceRanges places = partPlacesAround(layout_.table);
    std::vector<Vec3> candidates = {near};
    for (double x = std::ceil(places.x.low * kStepsPerMetre); x <= places.x.high * kStepsPerMetre; ++x) {
        for (double y = std::ceil(places.y.low * kStepsPerMetre); y <= places.y.high * kStepsPerMetre; ++y) {
            candidates.push_back({x / kStepsPerMetre, y / kStepsPerMetre, 0});
        }
    }
    const auto badness = [&](Vec3 place) {
        const double kRatherOnTable = 10;
        const bool isOnTable = layout_.table.distanceTo(place.x, place.y) <= 0;
        return length(place - near) + (isOnTable ? 0 : kRatherOnTable);
    };
    std::sort(candidates.begin(), candidates.end(), [&](Vec3 a, Vec3 b) { return badness(a) < badness(b); });
    const auto found = std::find_if(candidates.begin(), candidates.end(), isFree);
    return found != candidates.end() ? *found : near;
}

void SceneEditor::addPart(Part part, Vec3 near) {
    const Vec3 place = freePlaceFor(part, near);
    part.id = nextId_++;
    part.xMetres = place.x;
    part.yMetres = place.y;
    layout_.parts.push_back(part);
    selectedId_ = part.id;
}

void SceneEditor::addShape(PartShape shape) {
    if (!hasRoomFor(1)) return;
    const ShapeStart start = startOf(shape);
    Part part;
    part.shape = shape;
    part.sizeMetres = start.sizeMetres;
    part.keepsProportions = shape == PartShape::Ball;
    part.name = nameFor(start.name);
    part.color = nextColor();
    rememberForUndo(kWholeEdit);
    addPart(part, kNearFrontCorner);
}

void SceneEditor::copySelected() {
    const Part* const original = selected();
    if (!original || !hasRoomFor(1)) return;
    if (original->stl && !hasRoomForTriangles(original->stl->mesh.triangleCount())) {
        notice = {tooBigTogether("Another " + original->name), true};
        return;
    }
    Part copy = *original;
    copy.name = nameFor(withoutNumber(original->name));
    rememberForUndo(kWholeEdit);
    addPart(copy, {copy.xMetres, copy.yMetres, 0});
}

void SceneEditor::deleteSelected() {
    const Part* const part = selected();
    if (!part) return;
    const std::string name = part->name;
    rememberForUndo(kWholeEdit);
    layout_.parts.erase(layout_.parts.begin() + (part - layout_.parts.data()));
    selectNothing();
    notice = {"Deleted " + name + ".", false};
}

bool SceneEditor::hasRoomFor(size_t partCount) {
    if (layout_.parts.size() + partCount <= kMostPartsInScene) return true;
    notice = {"A scene can have " + std::to_string(kMostPartsInScene) + " parts at most.", true};
    return false;
}

bool SceneEditor::hasRoomForTriangles(size_t triangleCount) const {
    return stlTrianglesIn(layout_) + triangleCount <= kMostTrianglesInScene;
}

PartColor SceneEditor::nextColor() {
    return kPartColors[nextColor_++ % kPartColors.size()].color;
}

void SceneEditor::addFiles(const std::vector<std::filesystem::path>& paths) {
    if (paths.empty() || isBusyWithSomethingElse() || !hasRoomFor(paths.size())) return;
    notice = {};
    const std::string what = paths.size() == 1 ? paths[0].filename().string() : std::to_string(paths.size()) + " files";
    const size_t trianglesBefore = stlTrianglesIn(layout_);
    work_.start("Reading " + what + "...",
                [this, paths, trianglesBefore](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        size_t triangles = trianglesBefore;
        std::vector<ReadFile> files;
        std::vector<std::string> troubles;
        for (const std::filesystem::path& path : paths) {
            if (cancelled) break;
            ReadFile read{baseNameOf(path), {}};
            std::string trouble;
            if (!readPartFile(path, StlUnits::Unknown, cancelled, read.file, trouble)) {
                troubles.push_back(trouble);
                continue;
            }
            const size_t withThis = triangles + read.file.mesh->mesh.triangleCount();
            if (withThis > kMostTrianglesInScene) {
                troubles.push_back(tooBigTogether(read.name));
                continue;
            }
            triangles = withThis;
            files.push_back(read);
        }
        return [this, files, troubles] { addReadFiles(files, troubles); };
    });
}

void SceneEditor::addReadFiles(const std::vector<ReadFile>& files, std::vector<std::string> troubles) {
    std::string added;
    std::string remark;
    for (const ReadFile& read : files) {
        const bool fits = hasRoomForTriangles(read.file.mesh->mesh.triangleCount());
        if (!fits) troubles.push_back(tooBigTogether(read.name));
        if (!fits || !hasRoomFor(1)) continue;
        Part part;
        part.shape = PartShape::Stl;
        part.stl = read.file.mesh;
        part.sizeMetres = part.stl->mesh.high - part.stl->mesh.low;
        part.keepsProportions = true;
        const std::string numbered = nameFor(read.name);
        part.name = numbered == read.name + "-1" ? read.name : numbered;
        part.color = nextColor();
        if (added.empty()) rememberForUndo(kWholeEdit);
        addPart(part, kNearFrontCorner);
        added += (added.empty() ? "" : ", ") + part.name;
        remark = read.file.remark;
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
    return !(layout_ == (saved != savedLayouts_.end() ? saved->second : emptyScene_));
}

void SceneEditor::save(const std::string& name, const SavedView& view) {
    if (isBusyWithSomethingElse()) return;
    if (name.empty()) {
        notice = {"Give the scene a name first.", true};
        return;
    }
    if (name != sceneName_ && scenes.isTaken(name)) {
        notice = {"There is already a scene called " + name + ". Pick another name.", true};
        return;
    }
    notice = {};
    const SavedScene scene{layout_, view};
    const std::filesystem::path folder = scenes.pathOf(name);
    work_.start("Saving " + name + "...", [this, name, scene, folder](const std::atomic<bool>&) -> BackgroundWork::Finish {
        std::string error;
        const bool isSaved = saveScene(folder, scene, error);
        return [this, name, scene, isSaved, error] {
            if (!isSaved) {
                notice = {error, true};
                return;
            }
            sceneName_ = name;
            savedLayouts_[name] = scene.layout;
            notice = {"Saved " + name + ".", false};
            scenes.rescan();
        };
    });
}

std::string SceneEditor::undoHint() const {
    return hasUnsavedChanges() ? " Undo brings back what was there." : "";
}

void SceneEditor::open(const std::string& name) {
    if (isBusyWithSomethingElse()) return;
    notice = {};
    const std::filesystem::path folder = scenes.pathOf(name);
    const Footprint armBase = collision_.baseFootprint();
    const int firstId = nextId_;
    nextId_ += static_cast<int>(kMostPartsInScene);
    work_.start("Opening " + name + "...",
                [this, name, folder, armBase, firstId](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        SavedScene scene;
        std::string error;
        const bool isOpened = openScene(folder, armBase, firstId, cancelled, scene, error);
        return [this, name, scene, isOpened, error] {
            if (!isOpened) {
                notice = {error, true};
                return;
            }
            if (!mayUse(scene.layout.table)) return;
            const std::string hint = undoHint();
            rememberSceneForUndo();
            layout_ = scene.layout;
            sceneName_ = name;
            savedLayouts_[name] = scene.layout;
            openedView_ = scene.view;
            selectNothing();
            notice = {"Opened " + name + "." + hint, false};
        };
    });
}

void SceneEditor::startNewScene() {
    if (isBusyWithSomethingElse() || !mayUse(emptyScene_.table)) return;
    const std::string hint = undoHint();
    rememberSceneForUndo();
    layout_ = emptyScene_;
    sceneName_.clear();
    selectNothing();
    notice = {"This is a new scene." + hint, false};
}

void SceneEditor::finishBackgroundWork() {
    const std::string trouble = work_.finishIfDone();
    if (!trouble.empty()) notice = {trouble, true};
}

std::optional<SavedView> SceneEditor::takeOpenedView() {
    return std::exchange(openedView_, std::nullopt);
}
