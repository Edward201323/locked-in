#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "../part_file.h"
#include "../scene_file.h"
#include "../scene_layout.h"
#include "arm_collision.h"
#include "arm_session.h"
#include "background_work.h"
#include "scene_list.h"

// The colours a new part gets, one after the other. The menu shows them as swatches.
struct NamedColor {
    const char* name;
    PartColor color;
};
extern const std::vector<NamedColor> kPartColors;

// Changes with the same id that follow each other, such as those of one drag, are one step for undo until editsEnded.
using EditId = int;
constexpr EditId kWholeEdit = -1;

class SceneEditor {
public:
    SceneEditor(const ArmCollision& collision, const ArmOnScreen& armOnScreen, const std::filesystem::path& scenesDir,
                SceneLayout& layout);

    const SceneLayout& layout() const { return layout_; }
    const Part* selected() const;
    void select(int partId) { selectedId_ = partId; }
    void selectNothing() { selectedId_ = kNoPart; }

    // The selected part as it was when the edit that is going on began.
    const Part& selectedBefore(EditId edit) const;

    // The sliders have the arm there already. The arm on screen follows some frames later.
    void setArmAhead(std::optional<std::vector<double>> modelJoints) { armAhead_ = std::move(modelJoints); }
    void lockTable(bool locked) { tableIsLocked_ = locked; }
    bool tableIsLocked() const { return tableIsLocked_; }
    void changeTable(const Table& table, EditId edit);
    void changeSelected(const Part& part, EditId edit);
    void editsEnded() { openEdit_ = kWholeEdit; }

    void addShape(PartShape shape);
    void addFiles(const std::vector<std::filesystem::path>& paths);
    void copySelected();
    void deleteSelected();
    bool canUndo() const { return !undoSteps_.empty(); }
    size_t undoStepCount() const { return undoSteps_.size(); }
    void undo();

    const std::string& sceneName() const { return sceneName_; }
    bool hasUnsavedChanges() const;
    void save(const std::string& name, const SavedView& view);
    void open(const std::string& name);
    void startNewScene();

    void finishBackgroundWork();
    bool isBusy() const { return work_.isBusy(); }
    const std::string& busyWith() const { return work_.whatItDoes(); }

    // Set by opening a scene, for the camera to go there.
    std::optional<SavedView> takeOpenedView();

    // Goes away with the next thing that is done.
    Notice notice;
    SceneList scenes;

private:
    static constexpr int kNoPart = 0;

    struct UndoStep {
        SceneLayout layout;
        int selectedId;
        std::optional<std::string> sceneLeft;  // Only if the step went to another scene.
    };
    struct ReadFile {
        std::string name;
        PartFile file;
    };

    Part* findPart(int id);
    bool mayUse(const Table& table);
    bool isBusyWithSomethingElse();
    bool isOnTheWayOfArm(const Table& table) const;
    void rememberForUndo(EditId edit);
    void rememberSceneForUndo();
    size_t trianglesHeld() const;
    void forgetScenesNoLongerReachable();
    void addPart(Part part, Vec3 near);
    void addReadFiles(const std::vector<ReadFile>& files, std::vector<std::string> troubles);
    bool hasRoomFor(size_t partCount);
    bool hasRoomForTriangles(size_t triangleCount) const;
    PartColor nextColor();
    std::string undoHint() const;
    std::string nameFor(const std::string& base) const;
    Vec3 freePlaceFor(const Part& part, Vec3 near) const;

    const ArmCollision& collision_;
    const ArmOnScreen& armOnScreen_;
    SceneLayout& layout_;
    const SceneLayout emptyScene_;
    int selectedId_ = kNoPart;
    int nextId_ = 1;
    size_t nextColor_ = 0;
    std::optional<std::vector<double>> armAhead_;
    bool tableIsLocked_ = false;

    std::vector<UndoStep> undoSteps_;
    EditId openEdit_ = kWholeEdit;

    std::string sceneName_;  // Empty until it is saved.
    std::map<std::string, SceneLayout> savedLayouts_;
    std::optional<SavedView> openedView_;
    BackgroundWork work_;
};
