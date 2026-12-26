#pragma once

#include <optional>
#include <string>
#include <vector>

#include "../renderer.h"
#include "../scene_layout.h"
#include "../ui.h"
#include "arm_session.h"
#include "captures.h"
#include "frame_stats.h"
#include "gripper_target.h"
#include "recording_list.h"
#include "scene_editor.h"
#include "user_input.h"
#include "view_camera.h"
#include "window.h"

enum class Section { Arm, Recordings, Build, View, Keys };
constexpr int kSectionCount = 5;

enum class Page { Main, SelectedRecording, NewRecording, ConfirmDriveArm, ConfirmPlayOnArm, ConfirmDelete };

struct ListScroll {
    size_t firstVisibleRow = 0;
    double notches = 0;
};

struct BuildPageState {
    bool choosingScene = false;
    std::string sceneNameField;
    std::optional<std::string> sceneNameShown;
    std::string partNameField;
    int partShown = 0;
    std::string numberProblem;
    ListScroll partList;
    bool fileDialogRequested = false;
};

enum class QuitQuestion { NotAsked, Asked, SavingFirst, MayQuit };

struct MenuState {
    bool open = true;
    Section section = Section::Arm;
    Page page = Page::Main;
    std::string selectedRecording;
    std::string nameField;
    bool renaming = false;
    bool playOnRealArm = true;
    bool recordFromRealArm = true;
    bool driveRealArm = true;
    ListScroll recordingScroll;
    BuildPageState build;
    QuitQuestion quitQuestion = QuitQuestion::NotAsked;
    double noteHeight = 80;
    bool wasBusy = false;
    Notice shownStatus;
    std::string shownActivity;
};

enum class Task {
    None,
    ConfirmQuit,
    MotorsOn,
    ConfirmMotors,
    ConfirmDelete,
    Countdown,
    RecordByHand,
    SlidersOnScreen,
    RecordingPage,
};

Task currentTask(const MenuState& menu, const ArmSession& session);
bool mustBeFinishedFirst(Task task);
const char* sectionName(Section section);
Section sectionOfTask(const MenuState& menu, const ArmSession& session);
bool playingSelectedRecording(const MenuState& menu, const ArmSession& session);

struct FrameKeys {
    bool space = false;
    bool undo = false;
    bool deleteKey = false;
    bool enter = false;
    bool escape = false;
};

struct SceneControls {
    void goToPreset(ViewPreset view);
    void goToOpenedScene();
    SavedView currentView() const { return {camera.pose, tableGrid}; }

    ViewCamera& camera;
    Renderer& renderer;
    Captures& captures;
    bool& tableGrid;
    Toast& toast;
    const ArmCollision& collision;
    const ArmOnScreen& armOnScreen;
    SceneEditor& editor;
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
void handleMenuKeys(const FrameKeys& keys, MenuState& menu, ArmSession& session, SceneEditor& editor, Ui& ui,
                    GLFWwindow* window);
bool buildPageIsShown(const MenuState& menu, const ArmSession& session);

// The program may quit once menu.quitQuestion is MayQuit. It asks first if the scene is not saved.
void askBeforeQuitting(MenuState& menu, const SceneEditor& editor);
void followSavingBeforeQuitting(MenuState& menu, const SceneEditor& editor);
void playSelectedRecording(MenuState& menu, ArmSession& session);

void drawMenu(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches);
