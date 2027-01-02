#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "../renderer.h"
#include "../scene_layout.h"
#include "../ui.h"
#include "arm_in_hand.h"
#include "grabber.h"
#include "arm_model.h"
#include "arm_session.h"
#include "captures.h"
#include "frame_stats.h"
#include "gripper_target.h"
#include "recording_list.h"
#include "remembered_settings.h"
#include "scene_editor.h"
#include "scene_physics.h"
#include "tool_in_hand.h"
#include "touches_in_view.h"
#include "user_input.h"
#include "stop_check.h"
#include "view_camera.h"
#include "window.h"
#include "world_player.h"
#include "world_tries.h"

enum class Section { Home, Toolbox, World, View, Settings, Keys };
constexpr int kSectionCount = 6;

enum class Page { Main, ConfirmDriveArm, ConfirmPlayOnArm, ConfirmDelete };

enum class OpenList { None, Speed, Gravity, MovesOf, WristOf, WristCamera, Grab };

extern const char* const kRealArmSection;
extern const char* const kMoreOfWeight;

struct ListScroll {
    size_t firstVisibleRow = 0;
    double notches = 0;
};

struct BuildState {
    struct Joint {
        int partId;
        int joint;
    };
    struct RefusedMass {
        Part whose;
        std::string words;
    };

    std::string sceneNameField;
    std::optional<std::string> worldInNameField;
    std::string partNameField;
    std::string partNameBefore;
    int shownSelection = 0;
    std::optional<int> shownHit;
    bool scrollsToPicked = false;
    std::string numberProblem;
    std::optional<RefusedMass> refusedMass;
    bool fileDialogRequested = false;
    std::vector<std::filesystem::path> filesAskedAbout;

    std::string search;
    std::string toolboxSearch;
    std::set<int> robotsShowingJoints;
    std::optional<Joint> pickedJoint;
    std::set<std::string> foldedSections{kRealArmSection, kMoreOfWeight};
    bool choosingMaterial = false;
    bool showsColorSliders = false;
    bool colorsMovingPiece = false;
};

struct LeavingScene {
    enum class Step { NotLeaving, Asked, WaitingForArms, SavingFirst, Agreed };
    enum class To { Quit, NewScene, SavedScene, DefaultWorld };

    Step step = Step::NotLeaving;
    To to = To::Quit;
    std::string sceneToOpen;
    double buttonsTop = 0;
};

struct CheckedRecording {
    std::string recordingFile;
    SceneLayout surroundings;
    double intoTableMetres = 0;
    std::string stopInWords;
    std::string collisionsInWords;
    bool isStopKnown = false;
};

struct WorldsState {
    std::string picked;
    ListScroll scroll;
    ListScroll defaultScroll;
    bool renaming = false;
    std::string nameField;
    bool asksToDelete = false;
    size_t recordingsInWorldToDelete = 0;
};

struct ScreenRect {
    double left = 0, top = 0, right = 0, bottom = 0;
};

struct MenuState {
    bool open = true;
    Section section = Section::Home;
    Section sectionBeforeKeys = Section::Home;
    Page page = Page::Main;
    OpenList openList = OpenList::None;
    std::string selectedRecording;
    std::string nameField;
    bool renaming = false;
    bool physicsWanted = true;
    bool moveRealArm = false;
    bool realArmIsPluggedIn = false;
    std::map<Setting, std::string> notKept;
    std::string recordingForRealArm;
    double pressY = 0;
    double motorQuestionPressY = 0;
    double motorQuestionTop = 0;
    std::tuple<bool, double, double> motorQuestionPlace;
    using QuestionLeftTopWidth = std::tuple<std::string, double, double, double>;
    std::optional<QuestionLeftTopWidth> motorButton, motorButtonBefore;
    ListScroll recordingScroll;
    bool showsAllCollisions = false;
    bool awaitsTries = false;
    BuildState build;
    ToolInHand inHand;
    std::optional<CheckedRecording> checkedRecording;
    LeavingScene leaving;
    WorldsState worlds;
    double noteHeight = 80;
    std::optional<ScreenRect> buttonsAtThing;
    std::optional<ScreenRect> thingOnScreen;
    bool wasBusy = false;
    Notice pinned;
    std::string pinnedOfWorld;
    Notice shownStatus;
    double statusChangedAt = 0;
    double lastHadSourceAt = 0;
    std::string shownActivity;
};

enum class Task {
    None,
    ConfirmLeaving,
    MotorsOn,
    ConfirmMotors,
    ConfirmDelete,
    ConfirmDeleteWorld,
    Countdown,
    RecordByHand,
};

Task currentTask(const MenuState& menu, const ArmSession& session);
bool mustBeFinishedFirst(Task task);
bool isQuestion(Task task);
const char* sectionName(Section section);
Section sectionOfTask(const MenuState& menu, const ArmSession& session);

struct FrameKeys {
    bool space = false;
    bool undo = false;
    bool save = false;
    bool deleteKey = false;
    bool enter = false;
    bool escape = false;
    bool turn = false;
    bool tryIt = false;
};

extern const char* const kNoWristWords;

struct SceneControls {
    void goToPreset(ViewPreset view);
    void lookFromWrist();
    void lookFromWristOf(int robot);
    void goToOpenedScene();
    SavedView currentView() const;

    ViewCamera& camera;
    const WristCameras& wristCameras;
    Renderer& renderer;
    Captures& captures;
    int& lightRigIndex;
    Toast& toast;
    const Arm& arm;
    const ArmCollision& collision;
    const ArmOnScreen& armOnScreen;
    SceneEditor& editor;
    ScenePhysics& physics;
    TouchesShown& touches;
    ArmInHand& hand;
    Grabber& grabber;
    WorldPlayer& player;
    StopCheck& stopCheck;
    WorldTries& tries;
    const RememberedSettings& remembered;
    const std::string& streamerDir;
};

struct MenuFrame {
    double frameStart;
    FrameKeys keys;
    bool menuOpen;
    ViewSize view;
    int windowWidth;
    Readings readings;
};

ViewSize viewSize(bool interactive, bool menuOpen, WindowSize windowPoints);

FrameKeys applyShortcuts(const std::vector<Shortcut>& shortcuts, SceneControls& sceneControls, bool& menuOpen);
void handleMenuKeys(const FrameKeys& keys, MenuState& menu, ArmSession& session, const RecordingList& recordings,
                    SceneControls& controls, Ui& ui);
bool scenePageIsShown(const MenuState& menu);

std::optional<int> pickedJoint(const MenuState& menu, const SceneEditor& editor);
const Part* partToChange(const MenuState& menu, const SceneEditor& editor);
void showPartClickedInView(MenuState& menu);
bool lampCanBeMovedFrom(const MenuState& menu);
bool ballIsWanted(const MenuState& menu, const SceneControls& controls);
bool mustAskBeforeMoving(const MenuState& menu, const ArmSession& session, const ArmInHand& hand);
void askBeforeMotorsGoOn(MenuState& menu, Page question);
bool playCanBeUsed(const MenuState& menu, const ArmSession& session, const SceneControls& controls);
void openKeys(MenuState& menu);
void closeKeys(MenuState& menu);
void sayWhatWasAdded(const SceneEditor& editor, Toast& toast, double now);

void saveScene(MenuState& menu, SceneControls& sceneControls);
void followSaving(MenuState& menu, SceneControls& sceneControls);
void leaveScene(MenuState& menu, const SceneEditor& editor, LeavingScene::To to, const std::string& sceneToOpen = "");
void stayInScene(MenuState& menu, ArmSession& session);
void followLeaving(MenuState& menu, const ArmSession& session, SceneControls& sceneControls);
bool mayQuit(const MenuState& menu);
void forgetRecordings(MenuState& menu);
void followArmInMenu(MenuState& menu, ArmSession& session, const RecordingList& recordings, const SceneLayout& layout, StopCheck& stopCheck);

void drawMenu(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches);
