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

// The colours a new part gets, one after the other. The menu shows them as swatches.
struct NamedColor {
    const char* name;
    PartColor color;
};
extern const std::vector<NamedColor> kPartColors;
extern const std::string kSavesOnceStill;

// Changes with the same id that follow each other, such as those of one drag, are one step for undo until editsEnded.
using EditId = int;
constexpr EditId kWholeEdit = -1;

// A typed number has to fit as it is. One that is changed by dragging goes as far as it can.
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

    bool fits() const { return pointedAt && whyNot.empty(); }
};

class SceneEditor {
public:
    // The program starts with the arm in the scene. Without it none could be added.
    SceneEditor(const ArmSession& session, const ArmCollision& collision, const ArmOnScreen& armOnScreen,
                ScenePhysics& physics, const SceneList& saved, SceneLayout& layout);

    const SceneLayout& layout() const { return layout_; }
    const SceneLayout& ownLayout() const { return own_ ? own_->layout : layout_; }
    void borrow(const SceneLayout& shown);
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

    // The selected part as it was when the edit that is going on began.
    const Part& selectedBefore(EditId edit) const;

    // The sliders have the arm there already. The arm on screen follows some frames later.
    void setArmAhead(std::optional<std::vector<double>> modelJoints) { armAhead_ = std::move(modelJoints); }
    bool isAsPlaced() const { return !physicsIsInUse() && !physics_.isRecording() && !isBorrowed(); }
    bool cannotChange() const { return waitingToSave() || physics_.isRecording() || isBorrowed(); }
    bool physicsIsInUse() const { return physics_.isOn() || physics_.isWaiting() || physics_.jobs.areOn(); }
    bool recordingIsGoingOn() const { return session_.recordingIsGoingOn() || physics_.isRecording(); }
    bool refusesToChange();
    bool isNameOfAnotherArm(const Part& arm, const std::string& name) const;
    bool refusesAsRecordedArmHasToStay(const SceneLayout& after);
    bool isLocked(const Part& part) const;
    // The arm on the table the program starts with.
    bool hasUsualSurroundings() const { return haveSameSurroundings(layout_, emptyScene_); }

    // Each of these keeps the parts out of each other. `notice` says what is in the way.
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
    // Takes back what has changed since the drag began that is going on.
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

    // False if the file of the world could not be changed. The world then counts as not saved.
    bool recordingWasRenamed(const std::string& from, const std::string& to, std::string& error);

    // Once a frame, before what follows is asked for.
    void lookAtScene(double now);
    const std::vector<Placement::Pair>& insideEachOther() const { return seen_.insideEachOther; }
    bool isInsideAnother(int partId) const;
    bool selectedHangsInTheAir() const { return seen_.selectedHangs; }
    // How far the floor goes up for each metre that the selected part gets longer along one of its axes. It goes down
    // under a part that gets higher with the arm on it, because the arm stays where it is.
    double floorRisePerMetre(int axis) const { return alongAxis(seen_.floorRisePerMetre, axis); }
    std::string nameOf(int partId) const;

    const std::string& sceneName() const { return sceneName_; }
    std::filesystem::path recordingsThatCameAlong() const;
    bool hasUnsavedChanges() const;
    void save(const std::string& name, const SavedView& view, bool waitForArms = false);
    bool waitingToSave() const { return pendingSave_.has_value(); }
    void finishWaitingSave();
    void cancelWaitingSave() { pendingSave_.reset(); }
    void open(const std::string& name);
    // It has no name then, as a new world.
    void openCopyOfDefault(const std::string& name);
    void startNewScene();

    // Of any world that is saved, also the one that is open. In scene_editor_worlds.cpp.
    bool renameWorld(const std::string& from, const std::string& to);
    // Returns the name that the copy will have.
    std::string copyWorld(const std::string& name);
    void deleteWorld(const std::string& name);

    void finishBackgroundWork();
    bool isBusy() const { return waitingToSave() || work_.isBusy(); }
    const std::string& busyWith() const { return waitingToSave() ? kSavesOnceStill : work_.whatItDoes(); }
    // For another scene, saved or new. While the arm is at work it goes by the tables of this one.
    // A recording that is played or made belongs to the world that is open.
    bool mayLeaveScene() const {
        return !work_.isBusy() && !surroundingsAreLocked() && !isBorrowed() && !recordingIsGoingOn();
    }
    // It is about to be another world or to get another name, or its recordings are being copied.
    bool isChangingWorld() const { return waitingToSave() || (work_.isBusy() && workChangesWorld_); }

    // Set by opening a scene, for the camera to go there.
    std::optional<SavedView> takeOpenedView();

    // Goes away with the next thing that is done.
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
        std::optional<WhichWorld> sceneLeft;  // Only if the step went to another scene.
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
        Vec3 floorRisePerMetre;
    };

    // The tables and the robot that follows the arm stay as they are while the arm is at work.
    bool surroundingsAreLocked() const;
    const SceneLayout& layoutBefore(EditId edit) const;
    std::vector<double> followerJoints() const;
    void placeArmAsShown();
    Vec3 floorRisePerMetreOfSelected();
    SceneLayout layoutAsFarAsItFits(const SceneLayout& before, const Part& changed);
    std::string whyNot(const SceneLayout& before, const SceneLayout& after);
    std::string whyArmForbids(const SceneLayout& after) const;
    bool armForbids(const SceneLayout& after);
    // Returns the part that stopped it, if one did.
    std::optional<int> moveSelectedStraight(Vec3 way, EditId edit);

    bool isBusyWithSomethingElse();
    bool refusesAsRecordingIsGoingOn();
    bool refusesAsWorldIsLocked();
    bool refusesTakenName(const std::string& name);
    void worldIsCalled(const std::string& from, const std::string& to);
    void clearScene();
    void openFrom(const std::filesystem::path& folder, const WhichWorld& then, const std::string& news);
    void rememberForUndo(EditId edit);
    void takeLastStepBack();
    void rememberSceneForUndo();
    size_t trianglesHeld() const;
    void forgetScenesNoLongerReachable();
    std::optional<Part> whereItStandsAtStart(Part arm);
    std::optional<Part> inReachOf(const Part& arm, Part part);
    std::optional<Part> newPartOf(PartShape shape);
    bool addWhereItIsUseful(const Part& part);
    std::string whyItCannotStand(const Part& part);
    void findPlaceForPartToPlace();
    bool addPart(Part part, double nearX, double nearY);
    bool addPlaced(const std::string& name, const std::optional<Part>& placed);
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
    const SceneLayout emptyScene_;
    const std::shared_ptr<const RobotModel> robot_;
    Placement placement_;
    int selectedId_ = kNoPart;
    bool lampIsLit_ = false;
    int nextId_;
    size_t nextColor_ = 0;
    std::optional<std::vector<double>> armAhead_;
    Seen seen_;

    std::optional<PartToPlace> partToPlace_;
    std::optional<Placement::Drag> levelDrag_;

    std::vector<UndoStep>::iterator stepOfPosing(int id);

    std::vector<UndoStep> undoSteps_;
    EditId openEdit_ = kWholeEdit;
    std::set<int> armsUnderWay_;

    std::string sceneName_;  // Empty until it is saved.
    std::string copyOf_;
    std::map<std::string, SceneLayout> savedLayouts_;  // Without a name, the default world that was opened last.
    std::optional<SavedView> openedView_;
    std::optional<PendingSave> pendingSave_;
    bool workChangesWorld_ = false;
    BackgroundWork work_;
};
