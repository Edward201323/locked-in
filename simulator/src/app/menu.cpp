#include "menu.h"

#include <algorithm>

#include <GLFW/glfw3.h>

#include "menu_pages.h"
#include "status_text.h"

namespace {

const double kRailWidth = 68;
const double kPageWidth = 272;
const double kPageMargin = 14;
const double kTitleHeight = 44;
const double kNoteWidth = 300;
const double kNoteMargin = 8;

struct SectionEntry {
    const char* name;
    Icon icon;
    bool usableWhileBusy;
};

const SectionEntry kSections[kSectionCount] = {
    {"Arm", Icon::Arm, false},
    {"Recordings", Icon::Recordings, false},
    {"Build", Icon::Build, true},
    {"View", Icon::View, true},
    {"Keys", Icon::Keys, true},
};

Section sectionOfSource(Source source) {
    const bool onArmPage = source == Source::LiveArm || source == Source::PoseOnScreen || source == Source::DriveArm;
    return onArmPage ? Section::Arm : Section::Recordings;
}

bool sectionRunning(Section section, const ArmSession& session, bool filming) {
    const bool sourceRuns = session.source != Source::None && sectionOfSource(session.source) == section;
    switch (section) {
        case Section::Arm:
            return sourceRuns;
        case Section::Recordings:
            return sourceRuns || session.countingDown();
        case Section::View:
            return filming;
        case Section::Build:
        case Section::Keys:
            return false;
    }
}

bool taskInSight(const MenuState& menu, const ArmSession& session) {
    return currentTask(menu, session) != Task::None && menu.section == sectionOfTask(menu, session);
}

void drawStatusAndStop(Column& column, const MenuFrame& frame, bool taskBelow, MenuState& menu, ArmSession& session,
                       RecordingList& recordings, SceneControls& sceneControls, const GripperTarget& target) {
    const bool busy = mustBeFinishedFirst(currentTask(menu, session));
    const bool running = session.source != Source::None || busy || frame.readings.samplesPerSecond > 0;
    drawStatusBox(column, menu.shownStatus, session, running);
    if (busy) {
        if (!taskBelow) drawTask(column, frame, TaskDetail::ButtonsOnly, menu, session, recordings, sceneControls, target);
        return;
    }
    const bool playerBelow =
        taskBelow && menu.page == Page::SelectedRecording && playingSelectedRecording(menu, session);
    const bool canStop = session.source == Source::LiveArm || session.source == Source::PlayOnScreen;
    if (canStop && !playerBelow && column.wideButton("Stop")) session.stop();
}

void drawPage(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches) {
    const double left = frame.windowWidth - kRailWidth - kPageWidth;
    ui.panel(left, 0, kPageWidth, frame.view.height, theme::panel);
    ui.rect(left - 1, 0, 1, frame.view.height, theme::edge);
    Column column{ui, left + kPageMargin, kPageWidth - 2 * kPageMargin, 0};
    ui.textInRow(column.left, 0, kTitleHeight, sectionName(menu.section), 15, theme::strong);
    column.y = kTitleHeight;
    drawStatusAndStop(column, frame, taskInSight(menu, session), menu, session, recordings, sceneControls, target);
    column.y += 4;

    const double scrollTop = column.y;
    const double scrolledDown =
        ui.beginScroll(static_cast<int>(menu.section), left, scrollTop, kPageWidth, frame.view.height - 6 - scrollTop);
    const double contentTop = scrollTop - scrolledDown;
    column.y = contentTop;
    if (taskInSight(menu, session)) {
        drawTask(column, frame, TaskDetail::Full, menu, session, recordings, sceneControls, target);
    } else {
        switch (menu.section) {
            case Section::Arm:
                drawArmPage(column, menu, session);
                break;
            case Section::Recordings:
                drawRecordingsPage(column, menu, session, recordings, wheelNotches);
                break;
            case Section::Build:
                drawBuildPage(column, menu, sceneControls, wheelNotches);
                break;
            case Section::View:
                drawViewPage(column, sceneControls, frame.frameStart);
                break;
            case Section::Keys:
                drawKeysPage(column);
                break;
        }
    }
    ui.endScroll(column.y - contentTop, wheelNotches);
}

void drawRail(Ui& ui, const MenuFrame& frame, const bool running[kSectionCount], const ArmSession& session,
              MenuState& menu) {
    const double left = frame.windowWidth - kRailWidth;
    const double tabSpacing = std::min(58.0, (frame.view.height - 8 - 44) / kSectionCount);
    ui.panel(left, 0, kRailWidth, frame.view.height, theme::rail);
    for (int i = 0; i < kSectionCount; ++i) {
        const Section section = static_cast<Section>(i);
        const bool busy = mustBeFinishedFirst(currentTask(menu, session));
        const bool enabled = kSections[i].usableWhileBusy || !busy || section == sectionOfTask(menu, session);
        const bool current = frame.menuOpen && menu.section == section;
        const Tab tab{kSections[i].name, kSections[i].icon, current, running[i], enabled};
        if (!ui.tab(left + 4, 8 + i * tabSpacing, kRailWidth - 8, tabSpacing - 4, tab)) continue;
        menu.open = !current;
        menu.section = section;
    }
    const Icon icon = frame.menuOpen ? Icon::Hide : Icon::Show;
    const char* const label = frame.menuOpen ? "Hide menu" : "Show menu";
    if (ui.iconButton(left + (kRailWidth - 28) / 2, frame.view.height - 40, 28, icon, label)) {
        menu.open = !frame.menuOpen;
    }
}

void drawNoteOverView(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session,
                      RecordingList& recordings, SceneControls& sceneControls, const GripperTarget& target) {
    const double left = 10;
    const double top = 42;
    ui.panel(left, top, kNoteWidth, menu.noteHeight, theme::panel, 6);
    Column column{ui, left + kNoteMargin, kNoteWidth - 2 * kNoteMargin, top + kNoteMargin};
    drawStatusAndStop(column, frame, false, menu, session, recordings, sceneControls, target);
    menu.noteHeight = column.y - top;
}

}

Task currentTask(const MenuState& menu, const ArmSession& session) {
    if (menu.leaving.step != LeavingScene::Step::NotLeaving) return Task::ConfirmLeaving;
    if (session.motorsOn()) return Task::MotorsOn;
    if (menu.page == Page::ConfirmDriveArm || menu.page == Page::ConfirmPlayOnArm) return Task::ConfirmMotors;
    if (menu.page == Page::ConfirmDelete) return Task::ConfirmDelete;
    if (session.countingDown()) return Task::Countdown;
    if (session.source == Source::RecordByHand) return Task::RecordByHand;
    if (session.slidersMoveScreenArm()) return Task::SlidersOnScreen;
    if (menu.page == Page::NewRecording || menu.page == Page::SelectedRecording) return Task::RecordingPage;
    return Task::None;
}

bool mustBeFinishedFirst(Task task) {
    return task != Task::None && task != Task::RecordingPage;
}

Section sectionOfTask(const MenuState& menu, const ArmSession& session) {
    if (currentTask(menu, session) == Task::ConfirmLeaving) return Section::Build;
    if (menu.page == Page::ConfirmDriveArm) return Section::Arm;
    const bool taskIsNotTheSource = session.source == Source::None || session.source == Source::LiveArm;
    return taskIsNotTheSource ? Section::Recordings : sectionOfSource(session.source);
}

const char* sectionName(Section section) {
    return kSections[static_cast<int>(section)].name;
}

bool playingSelectedRecording(const MenuState& menu, const ArmSession& session) {
    return session.source == Source::PlayOnScreen && session.recordingName == menu.selectedRecording;
}

void SceneControls::goToPreset(ViewPreset view) {
    camera.goToPreset(view, collision.outlinePoints(armOnScreen.modelJoints));
}

void SceneControls::goToOpenedScene() {
    const std::optional<SavedView> opened = editor.takeOpenedView();
    if (!opened) return;
    camera.goTo(opened->camera, collision.outlinePoints(armOnScreen.modelJoints));
    tableGrid = opened->tableGrid;
}

ViewSize viewSize(bool interactive, bool menuOpen, WindowSize windowPoints) {
    const double height = windowPoints.height;
    if (!interactive) return {static_cast<double>(windowPoints.width), height};
    const double menuWidth = kRailWidth + (menuOpen ? kPageWidth : 0);
    return {std::max(windowPoints.width - menuWidth, 1.0), height};
}

FrameKeys applyShortcuts(const std::vector<Shortcut>& shortcuts, SceneControls& sceneControls, bool& menuOpen) {
    FrameKeys keys;
    for (const Shortcut& shortcut : shortcuts) {
        switch (shortcut.key) {
            case GLFW_KEY_R:
                sceneControls.goToPreset(ViewPreset::Home);
                break;
            case GLFW_KEY_1:
                sceneControls.goToPreset(ViewPreset::Front);
                break;
            case GLFW_KEY_2:
                sceneControls.goToPreset(ViewPreset::Side);
                break;
            case GLFW_KEY_3:
                sceneControls.goToPreset(ViewPreset::Top);
                break;
            case GLFW_KEY_P:
                sceneControls.captures.pictureRequest =
                    shortcut.shift ? PictureRequest::WholeWindow : PictureRequest::ViewOnly;
                break;
            case GLFW_KEY_V:
                sceneControls.captures.videoToggleRequested = true;
                break;
            case GLFW_KEY_G:
                sceneControls.tableGrid = !sceneControls.tableGrid;
                break;
            case GLFW_KEY_TAB:
                menuOpen = !menuOpen;
                break;
            case GLFW_KEY_SPACE:
                keys.space = true;
                break;
            case GLFW_KEY_DELETE:
                keys.deleteKey = true;
                break;
            case GLFW_KEY_Z:
                keys.undo = true;
                break;
            case GLFW_KEY_ENTER:
                keys.enter = true;
                break;
            case GLFW_KEY_ESCAPE:
                keys.escape = true;
                break;
        }
    }
    return keys;
}

bool buildPageIsShown(const MenuState& menu, const ArmSession& session) {
    return menu.open && menu.section == Section::Build && currentTask(menu, session) != Task::ConfirmLeaving;
}

void leaveScene(MenuState& menu, const SceneEditor& editor, LeavingScene::To to, const std::string& sceneToOpen) {
    const bool mustAsk = editor.hasUnsavedChanges();
    menu.leaving = {mustAsk ? LeavingScene::Step::Asked : LeavingScene::Step::Agreed, to, sceneToOpen};
    if (mustAsk) menu.section = Section::Build;
}

void followLeaving(MenuState& menu, SceneEditor& editor) {
    LeavingScene& leaving = menu.leaving;
    if (leaving.step == LeavingScene::Step::SavingFirst && !editor.isBusy()) {
        leaving.step = editor.hasUnsavedChanges() ? LeavingScene::Step::NotLeaving : LeavingScene::Step::Agreed;
    }
    if (leaving.step != LeavingScene::Step::Agreed || leaving.to == LeavingScene::To::Quit) return;
    if (leaving.to == LeavingScene::To::NewScene) editor.startNewScene();
    if (leaving.to == LeavingScene::To::SavedScene) editor.open(leaving.sceneToOpen);
    leaving = {};
}

bool mayQuit(const MenuState& menu) {
    return menu.leaving.step == LeavingScene::Step::Agreed && menu.leaving.to == LeavingScene::To::Quit;
}

void handleMenuKeys(const FrameKeys& keys, MenuState& menu, ArmSession& session, SceneEditor& editor, Ui& ui,
                    GLFWwindow* window) {
    const bool onBuildPage = buildPageIsShown(menu, session);
    if (keys.undo && onBuildPage) {
        ui.stopEditing();
        editor.undo();
    }
    if (keys.deleteKey && onBuildPage) editor.deleteSelected();

    if (keys.space && session.source == Source::PlayOnScreen) session.togglePause();
    if (keys.space && session.source == Source::PlayOnArm) session.sendRealArmToRest();

    const bool idleOnRecording = menu.page == Page::SelectedRecording && menu.section == Section::Recordings &&
                                 session.source == Source::None && !menu.renaming;
    if (keys.space && idleOnRecording) playSelectedRecording(menu, session);
    if (keys.deleteKey && idleOnRecording && menu.open) menu.page = Page::ConfirmDelete;

    if (!keys.escape) return;
    if (menu.leaving.step == LeavingScene::Step::Asked) {
        menu.leaving = {};
    } else if (onBuildPage && session.motorsOn() && session.returnToRest == ReturnToRest::NotAsked) {
        session.sendRealArmToRest();
    } else if (onBuildPage && !menu.build.filesAskedAbout.empty()) {
        menu.build.filesAskedAbout.clear();
    } else if (onBuildPage && menu.build.choosingScene) {
        menu.build.choosingScene = false;
    } else if (onBuildPage && editor.selected()) {
        editor.selectNothing();
    } else if (session.countingDown()) {
        session.cancelCountdown();
    } else if (menu.page == Page::ConfirmDriveArm) {
        menu.page = Page::Main;
    } else if (menu.page == Page::ConfirmPlayOnArm || menu.page == Page::ConfirmDelete) {
        menu.page = Page::SelectedRecording;
    } else {
        glfwSetWindowShouldClose(window, GLFW_TRUE);
    }
}

void checkAskedRecording(MenuState& menu, const ArmSession& session, const SceneLayout& layout) {
    std::optional<RecordingAndTable>& known = menu.recordingAndTable;
    if (menu.page != Page::ConfirmPlayOnArm) {
        known.reset();
    } else if (!known || known->recording != menu.selectedRecording || !haveSameSurroundings(known->surroundings, layout)) {
        const std::string& name = menu.selectedRecording;
        known = RecordingAndTable{name, surroundingsOfArm(layout), session.recordingIntoTableMetres(name)};
    }
}

void playSelectedRecording(MenuState& menu, ArmSession& session) {
    if (menu.playOnRealArm) {
        menu.page = Page::ConfirmPlayOnArm;
    } else {
        session.start(Source::PlayOnScreen, menu.selectedRecording);
    }
}

void drawMenu(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches) {
    const bool busy = mustBeFinishedFirst(currentTask(menu, session));
    if (busy && !menu.wasBusy) menu.section = sectionOfTask(menu, session);
    menu.wasBusy = busy;

    bool running[kSectionCount];
    for (int i = 0; i < kSectionCount; ++i) {
        running[i] = sectionRunning(static_cast<Section>(i), session, sceneControls.captures.video.filming());
    }
    if (frame.menuOpen) drawPage(ui, frame, menu, session, recordings, sceneControls, target, wheelNotches);
    drawRail(ui, frame, running, session, menu);

    const bool somethingToSay = session.source != Source::None || menu.shownStatus.isWarning ||
                                mustBeFinishedFirst(currentTask(menu, session));
    if (!frame.menuOpen && somethingToSay) drawNoteOverView(ui, frame, menu, session, recordings, sceneControls, target);
}
