#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../part_file.h"
#include "../scene_file.h"
#include "../scene_layout.h"
#include "../solids/placement.h"
#include "arm_collision.h"
#include "arm_session.h"
#include "background_work.h"
#include "scene_list.h"
#include "scene_physics.h"

struct NamedColor {
    const char* name;
    PartColor color;
};
extern const std::vector<NamedColor> kPartColors;
extern const std::string kSavesOnceStill;

using EditId = int;
constexpr EditId kWholeEdit = -1;

enum class HowFar { WhollyOrNotAtAll, AsFarAsItFits };

enum class FilesBecome { OnePart, SeparateParts };
enum class NewPartsGo { ToFreePlaces, IntoTheHand };

struct PartToPlace {
    Part part;
    int quarterTurns = 0;
    size_t colorBefore = 0;
    std::string remark;
    std::optional<Vec3> pointedAt;
    std::string whyNot;
    std::optional<Part> stand = std::nullopt;

    bool fits() const { return pointedAt && whyNot.empty(); }
};

class SceneEditor {
public:
    SceneEditor(const ArmSession& session, const ArmCollision& collision, const ArmOnScreen& armOnScreen,
                ScenePhysics& physics, const SceneList& saved, SceneLayout& layout);

    const SceneLayout& layout() const { return layout_; }
    const SceneLayout& ownLayout() const { return own_ ? own_->layout : layout_; }
    void borrow(const SceneLayout& shown);
    void markAsHit(int partId) { hitPart_ = partId; }
    std::optional<int> partMarkedAsHit() const { return hitPart_; }
    bool isMarkedAsHit(int partId) const { return hitPart_ && *hitPart_ == partId; }
    void giveBack();
    bool isBorrowed() const { return own_.has_value(); }
    int takeIdsForWorld();
    const std::shared_ptr<const RobotModel>& robot() const { return robot_; }
    const Part* selected() const { return layout_.find(selectedId_); }
    void select(int partId) { selectedId_ = partId; }
    void selectNothing() { selectedId_ = kNoPart; }

    static constexpr int kLamp = -1;
    void lampIsLit(bool isLit);
    bool canPickLamp() const { return lampIsLit_; }
    bool lampIsPicked() const { return selectedId_ == kLamp; }
    bool hasPicked() const { return selected() || lampIsPicked(); }
    Vec3 lampAt() const;
    void moveLampTo(Vec3 wanted, EditId edit);
    void putLampBack();

    const Part& selectedBefore(EditId edit) const;

    void setJointsOfSliders(std::optional<std::vector<double>> modelJoints) { jointsOfSliders_ = std::move(modelJoints); }
    bool isAsPlaced() const { return !physicsIsInUse() && !physics_.isRecording() && !isBorrowed(); }
    bool cannotChange() const { return waitingToSave() || physics_.isRecording() || isBorrowed(); }
    bool physicsIsInUse() const { return physics_.isOn() || physics_.isWaiting() || physics_.jobs.areOn(); }
    bool recordingIsGoingOn() const { return session_.recordingIsGoingOn() || physics_.isRecording(); }
    bool refusesToChange();
    bool physicsMovesThings() const { return physics_.isOn() || physics_.isWaiting(); }
    void sayNothingIsMovedByHand();
    bool isNameOfAnotherArm(const Part& arm, const std::string& name) const;
    bool refusesAsRecordedArmHasToStay(const SceneLayout& after);
    bool isLocked(const Part& part) const;
    bool hasUsualSurroundings() const { return haveSameSurroundings(layout_, emptyScene_); }

    void changeSelected(const Part& part, EditId edit, HowFar howFar = HowFar::WhollyOrNotAtAll);
    void dragSelectedTo(double xMetres, double yMetres, EditId edit);
    void slideSelected(Vec3 from, Vec3 along, double metres, EditId edit);
    void putSelectedDown();
    bool poseArm(int id, const std::vector<double>& modelJoints, EditId edit);
    std::vector<double> whereItStands(const Part& robot) const;
    bool canUseFoldedPose(const std::vector<double>& joints) const;
    void keepAsItIsNow();
    void loopRecordingOfSelected(bool loops);
    void changeGravity(double metresPerSecond2, EditId edit);
    void editsEnded();
    void armsStandStill() { armsUnderWay_.clear(); }
    void giveUpEdit();

    void addShape(PartShape shape);
    void addFiles(const std::vector<std::filesystem::path>& paths, FilesBecome become, NewPartsGo go = NewPartsGo::ToFreePlaces);

    void takeInHand(PartShape shape);
    const std::optional<PartToPlace>& partToPlace() const { return partToPlace_; }
    void pointPartToPlaceAt(const std::optional<Vec3>& inRoom);
    void turnPartToPlace();
    bool putPartToPlaceDown();
    bool putPartToPlaceOnFreePlace();
    void letGoOfPartToPlace();
    void copySelected();
    void switchGrid();
    void deleteSelected();
    bool canUndo() const { return !undoSteps_.empty(); }
    size_t undoStepCount() const { return undoSteps_.size(); }
    void undo();

    bool recordingWasRenamed(const std::string& from, const std::string& to, std::string& error);

    void lookAtScene(double now);
    const std::vector<Placement::Pair>& insideEachOther() const { return seen_.insideEachOther; }
    bool isInsideAnother(int partId) const;
    bool selectedHangsInTheAir() const { return seen_.selectedHangs; }
    double floorRisePerMetreLonger(int axis) const { return alongAxis(seen_.floorRisePerMetreLonger, axis); }
    std::string nameOf(int partId) const;

    const std::string& sceneName() const { return sceneName_; }
    std::filesystem::path recordingsThatCameAlong() const;
    bool hasUnsavedChanges() const;
    void save(const std::string& name, const SavedView& view, bool waitForArms = false);
    bool waitingToSave() const { return pendingSave_.has_value(); }
    void finishWaitingSave();
    void cancelWaitingSave() { pendingSave_.reset(); }
    void open(const std::string& name);
    void openCopyOfDefault(const std::string& name);
    void startNewScene();

    bool renameWorld(const std::string& from, const std::string& to);
    std::string copyWorld(const std::string& name);
    void deleteWorld(const std::string& name);

    void finishBackgroundWork();
    bool isBusy() const { return waitingToSave() || work_.isBusy(); }
    const std::string& busyWith() const { return waitingToSave() ? kSavesOnceStill : work_.whatItDoes(); }
    bool mayLeaveScene() const {
        return !work_.isBusy() && !surroundingsAreLocked() && !isBorrowed() && !recordingIsGoingOn();
    }
    bool isChangingWorld() const { return waitingToSave() || (work_.isBusy() && workChangesWorld_); }

    std::optional<SavedView> takeOpenedView();
    unsigned worldsShown() const { return worldsShown_; }

    Notice notice;
    SceneList scenes;

private:
    static constexpr int kNoPart = 0;

    struct WhichWorld {
        std::string name;
        std::string copyOf;
    };
    struct PendingSave {
        std::string name;
        SavedView view;
    };
    struct UndoStep {
        SceneLayout layout;
        int selectedId;
        std::optional<WhichWorld> sceneLeft;
        std::optional<int> armPosed;
    };
    struct Own {
        SceneLayout layout;
        int selectedId;
    };
    struct ReadFile {
        std::string name;
        PartFile file;
    };
    struct Seen {
        SceneLayout layout;
        std::vector<double> armJoints;
        int selectedId = kNoPart;
        double at = -1;
        std::vector<Placement::Pair> insideEachOther;
        bool selectedHangs = false;
        Vec3 floorRisePerMetreLonger;
    };

    bool surroundingsAreLocked() const;
    const SceneLayout& layoutBefore(EditId edit) const;
    std::vector<double> followerJoints() const;
    void placeArmAsShown();
    Vec3 floorRisePerMetreLongerOfSelected();
    SceneLayout layoutAsFarAsItFits(const SceneLayout& before, const Part& changed);
    std::string whyNot(const SceneLayout& before, const SceneLayout& after);
    std::string whyArmForbids(const SceneLayout& after) const;
    bool armForbids(const SceneLayout& after);
    std::optional<int> moveSelectedUntilBlocked(Vec3 way, EditId edit);

    bool isBusyWithSomethingElse();
    bool refusesAsRecordingIsGoingOn();
    bool refusesAsWorldIsLocked();
    bool refusesToMove();
    bool refusesTakenName(const std::string& name);
    void renameRememberedWorld(const std::string& from, const std::string& to);
    void clearScene();
    void openFrom(const std::filesystem::path& folder, const WhichWorld& then, const std::string& news);
    void rememberForUndo(EditId edit);
    void takeLastStepBack();
    void rememberSceneForUndo();
    size_t trianglesHeld() const;
    void forgetScenesNoLongerReachable();
    std::optional<Part> armWhereItStandsAtStart(Part arm);
    std::optional<Part> placedInReachOf(const Part& arm, Part part);
    std::optional<Part> newPartOf(PartShape shape);
    bool addWhereItIsUseful(const Part& part);
    std::string whyItCannotStand(const Part& part);
    std::string whyItCannotStand(const Part& part, const Part& onStand);
    void findPlaceForPartToPlace();
    bool addPart(Part part, double nearX, double nearY);
    bool addPlaced(const std::string& name, const std::optional<Part>& placed, const std::optional<Part>& stand = std::nullopt);
    std::optional<Part> standOf(const Part& part) const;
    std::optional<Part> placedForDrawing(const Part& arm, Part padOrStand);
    bool addForDrawing(const Part& part);
    Part partOf(const ReadFile& read);
    void addReadFiles(const std::vector<ReadFile>& files, std::vector<std::string> troubles);
    bool hasRoomFor(size_t partCount);
    bool hasRoomForRobot();
    bool hasRoomForTriangles(size_t triangleCount) const;
    PartColor nextColor();
    std::string undoHint() const;
    bool isTaken(const std::string& name) const;
    std::string nameFor(const std::string& base) const;

    const ArmSession& session_;
    const ArmCollision& collision_;
    const ArmOnScreen& armOnScreen_;
    ScenePhysics& physics_;
    SceneLayout& layout_;
    std::optional<Own> own_;
    std::optional<int> hitPart_;
    const SceneLayout emptyScene_;
    const std::shared_ptr<const RobotModel> robot_;
    Placement placement_;
    int selectedId_ = kNoPart;
    bool lampIsLit_ = false;
    int nextId_;
    size_t nextColor_ = 0;
    std::optional<std::vector<double>> jointsOfSliders_;
    Seen seen_;

    std::optional<PartToPlace> partToPlace_;
    std::optional<Placement::Drag> levelDrag_;

    std::vector<UndoStep>::iterator stepOfPosing(int id);

    std::vector<UndoStep> undoSteps_;
    EditId openEdit_ = kWholeEdit;
    std::set<int> armsUnderWay_;

    std::string sceneName_;
    std::string copyOf_;
    std::map<std::string, SceneLayout> savedLayouts_;
    std::optional<SavedView> openedView_;
    unsigned worldsShown_ = 0;
    std::optional<PendingSave> pendingSave_;
    bool workChangesWorld_ = false;
    BackgroundWork work_;
};
