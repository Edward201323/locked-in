#pragma once

#include <string>
#include <vector>

#include "../renderer.h"
#include "../ui.h"
#include "arm_session.h"
#include "captures.h"
#include "frame_stats.h"
#include "gripper_target.h"
#include "recording_list.h"
#include "user_input.h"
#include "view_camera.h"
#include "window.h"

enum class Section { Arm, Recordings, View, Keys };
constexpr int kSectionCount = 4;

enum class Page { Main, SelectedRecording, NewRecording, ConfirmDriveArm, ConfirmPlayOnArm, ConfirmDelete };

struct StatusLine {
    std::string text;
    bool isWarning = false;
};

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
    size_t firstVisibleRow = 0;
    double listScrollNotches = 0;
    double noteHeight = 80;
    bool wasBusy = false;
    StatusLine shownStatus;
    std::string shownActivity;
};

enum class Task {
    None,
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
Section sectionOfTask(const MenuState& menu, const ArmSession& session);
bool playingSelectedRecording(const MenuState& menu, const ArmSession& session);

struct FrameKeys {
    bool space = false;
    bool deleteKey = false;
    bool enter = false;
    bool escape = false;
};

struct SceneControls {
    void goToPreset(ViewPreset view);

    ViewCamera& camera;
    Renderer& renderer;
    Captures& captures;
    bool& tableGrid;
    Toast& toast;
    const ArmCollision& collision;
    const ArmOnScreen& armOnScreen;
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
void handleMenuKeys(const FrameKeys& keys, MenuState& menu, ArmSession& session, GLFWwindow* window);
void playSelectedRecording(MenuState& menu, ArmSession& session);

void drawMenu(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches);
