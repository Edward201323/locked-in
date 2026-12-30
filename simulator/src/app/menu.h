#pragma once

#include <filesystem>
#include <optional>
#include <set>
#include <string>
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
#include "scene_editor.h"
#include "scene_physics.h"
#include "tool_in_hand.h"
#include "touches_in_view.h"
#include "user_input.h"
#include "view_camera.h"
#include "window.h"
#include "world_player.h"

enum class Section { Home, Toolbox, World, View, Keys };
constexpr int kSectionCount = 5;

enum class Page { Main, ConfirmDriveArm, ConfirmPlayOnArm, ConfirmDelete };

enum class OpenList { None, Speed, Gravity, MovesOf, WristOf, Grab };

extern const char* const kRealArmSection;
extern const char* const kMoreOfWeight;

struct ListScroll {
    size_t firstVisibleRow = 0;
    double notches = 0;
};

// What the pages keep on which the scene is built.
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
    std::optional<std::string> sceneNameShown;
    std::string partNameField;
    std::string partNameBefore;
    int partShown = 0;
    bool scrollsToPicked = false;
    std::string numberProblem;
    std::optional<RefusedMass> refusedMass;
    bool fileDialogRequested = false;
    std::vector<std::filesystem::path> filesAskedAbout;  // Several at once: one object, or separate parts?

    std::string search;
    std::string toolboxSearch;
    std::set<int> openRobots;  // Those that show their joints.
    std::optional<Joint> pickedJoint;
    std::set<std::string> foldedSections{kRealArmSection, kMoreOfWeight};
    bool choosingMaterial = false;
    bool showsColorSliders = false;
    bool colorsWhatOpens = false;  // Of a part that opens, its lid, door or drawer, and not its frame.
};

// Quitting, starting a new scene or opening another one. If the scene is not saved, that is asked about first.
struct LeavingScene {
    enum class Step { NotLeaving, Asked, WaitingForArms, SavingFirst, Agreed };
    enum class To { Quit, NewScene, SavedScene, DefaultWorld };

    Step step = Step::NotLeaving;
    To to = To::Quit;
    std::string sceneToOpen;
    size_t recordingCount = 0;
    double buttonsTop = 0;
};

// Worked out while the menu asks whether to play the recording on the real arm.
struct RecordingAndTable {
    std::string recordingFile;  // The one that is played if the answer is yes.
    SceneLayout surroundings;
    double intoTableMetres = 0;
};

// The list of the worlds that are saved, and what one does with the one that is picked in it.
struct WorldsState {
    std::string picked;
    ListScroll scroll;
    ListScroll defaultScroll;
    bool renaming = false;
    std::string nameField;
    bool asksToDelete = false;
    size_t recordingCount = 0;  // Of the one that is asked about.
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
    std::string recordingForRealArm;
    std::optional<double> gapAboveMotorsButton;
    double motorQuestionTop = 0;
    std::optional<std::string> savesWhenArmsAreThereAs;
    ListScroll recordingScroll;
    BuildState build;
    ToolInHand inHand;
    std::optional<RecordingAndTable> recordingAndTable;
    LeavingScene leaving;
    WorldsState worlds;
    double noteHeight = 80;
    std::optional<ScreenRect> buttonsAtThing;
    std::optional<ScreenRect> thingOnScreen;
    bool wasBusy = false;
    Notice pinned;  // What the arm does or is asked about, if anything.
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
};

extern const char* const kNoWristWords;

struct SceneControls {
    void goToPreset(ViewPreset view);
    void lookFromWrist();
    void lookFromWristOf(int robot);
    void goToOpenedScene();
    SavedView currentView() const;

    ViewCamera& camera;
    Renderer& renderer;
    Captures& captures;
    int& lightRig;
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
// A page on which the scene is built is open: its parts can be picked and dragged in the 3D view.
bool scenePageIsShown(const MenuState& menu);

// The joint whose robot is picked, if one of its joints is what is meant.
std::optional<int> pickedJoint(const MenuState& menu, const SceneEditor& editor);
// What Anchor, Copy and Delete are for: the picked part, but not when a joint of it is meant.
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
// Another world is open now, and what is on these pages is of the one before.
void forgetRecordings(MenuState& menu);
// Once a frame: what was said or asked while the arm was there or not, or stood elsewhere.
void followArmInMenu(MenuState& menu, ArmSession& session, const RecordingList& recordings, const SceneLayout& layout);

void drawMenu(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches);
