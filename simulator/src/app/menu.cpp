#include "menu.h"

#include <algorithm>

#include <GLFW/glfw3.h>

#include "../styles/studio/light_rig.h"
#include "menu_pages.h"
#include "status_text.h"

const char* const kNoWristWords =
    "This world has no SO-101 to look from. Add one first.";

namespace {

const double kRailWidth = 72;
const double kPageWidth = 358;
const double kLeastPageWidth = 300;
const double kPageMargin = 14;
const double kNoteWidth = 350;
const double kNoteMargin = 10;

struct RailPage {
    const char* name;
    Icon icon;
    bool usableWhileBusy;
    bool buildsScene;
    void (*draw)(Column& column, PageContext& context);
};

const RailPage kRailPages[kSectionCount] = {
    {"Home", Icon::Home, true, true, drawHomePage},
    {"Toolbox", Icon::Toolbox, true, true, drawToolboxPage},
    {"World", Icon::World, true, true, drawWorldPage},
    {"Arm", Icon::Arm, false, false, drawArmPage},
    {"Recordings", Icon::Recordings, false, false, drawRecordingsPage},
    {"View", Icon::View, true, false, drawViewPage},
    {"Keys", Icon::Keys, true, false, drawKeysPage},
};

const RailPage& railPage(Section section) {
    return kRailPages[static_cast<int>(section)];
}

Section sectionOfSource(Source source) {
    const bool onArmPage = source == Source::LiveArm || source == Source::PoseOnScreen || source == Source::DriveArm;
    return onArmPage ? Section::Arm : Section::Recordings;
}

// Where the list of worlds is, its question can be asked too.
Section sectionForLeaving(const MenuState& menu) {
    return menu.section == Section::World ? Section::World : Section::Home;
}

bool sectionRunning(Section section, const ArmSession& session, bool isOfWorld, bool filming) {
    if (section == Section::View) return filming;
    if (section == Section::Recordings && session.countingDown()) return true;
    return (section == Section::Recordings && isOfWorld) || (session.source != Source::None && sectionOfSource(session.source) == section);
}

// The way to end it is pinned then.
bool somethingCanBeEnded(const MenuState& menu, const ArmSession& session) {
    return mustBeFinishedFirst(currentTask(menu, session)) || session.source != Source::None;
}

void drawPage(Ui& ui, PageContext& context) {
    const MenuFrame& frame = context.frame;
    const Section section = context.menu.section;
    const RailPage& page = railPage(section);
    const bool somethingElseCanBeEnded = somethingCanBeEnded(context.menu, context.session);
    const bool hasPhysicsBar =
        page.buildsScene && !context.sceneControls.player.wantsFilmPicture() && (context.sceneControls.editor.physicsIsInUse() || !somethingElseCanBeEnded);
    const double left = frame.view.width;
    const double width = frame.windowWidth - kRailWidth - left;
    ui.panel(left, 0, width, frame.view.height, theme::panel);
    Column column{ui, left + kPageMargin, width - 2 * kPageMargin, kPageMargin};
    drawPinned(column, context);
    if (hasPhysicsBar) drawPhysicsBar(column, context, somethingElseCanBeEnded);

    const bool hasPartsAbove = column.y > kPageMargin;
    const double scrollTop = hasPartsAbove ? column.y : 0;
    const double marginAtTop = hasPartsAbove && !hasPhysicsBar ? 0 : kPageMargin;  // drawPinned ends with a gap.
    const double scrolledDown =
        ui.beginScroll(static_cast<int>(section), left, scrollTop, width, frame.view.height - scrollTop);
    const double contentTop = scrollTop - scrolledDown;
    column.y = contentTop + marginAtTop;
    const bool isAskedHere =
        isQuestion(currentTask(context.menu, context.session)) && section == sectionOfTask(context.menu, context.session);
    if (!isAskedHere) page.draw(column, context);
    ui.endScroll(column.y + kPageMargin - contentTop, context.wheelNotches);
}

void drawRail(Ui& ui, PageContext& context) {
    const double kFirstTop = 10;
    const double kButtonWidth = 62, kButtonHeight = 60;
    const double kHideButtonSize = 34;
    const MenuFrame& frame = context.frame;
    MenuState& menu = context.menu;
    const ArmSession& session = context.session;
    const double left = frame.windowWidth - kRailWidth;
    const double hideTop = frame.view.height - kHideButtonSize - 6;
    const double spacing = std::min(kButtonHeight + kGap, (hideTop - kFirstTop) / kSectionCount);
    const bool busy = mustBeFinishedFirst(currentTask(menu, session));
    ui.panel(left, 0, kRailWidth, frame.view.height, theme::rail);
    for (int i = 0; i < kSectionCount; ++i) {
        const Section section = static_cast<Section>(i);
        const RailPage& page = kRailPages[i];
        const bool enabled = page.usableWhileBusy || !busy || section == sectionOfTask(menu, session);
        const bool current = frame.menuOpen && menu.section == section;
        const bool running = sectionRunning(section, session, !menu.pinnedOfWorld.empty(), context.sceneControls.captures.video.filming());
        const Tab tab{page.name, page.icon, current, running, enabled};
        if (!ui.tab(left + (kRailWidth - kButtonWidth) / 2, kFirstTop + i * spacing, kButtonWidth, spacing - kGap, tab)) {
            continue;
        }
        menu.open = !current;
        menu.section = section;
    }
    const Icon icon = frame.menuOpen ? Icon::Hide : Icon::Show;
    const char* const label = frame.menuOpen ? "Hide menu" : "Show menu";
    if (ui.iconButton(left + (kRailWidth - kHideButtonSize) / 2, hideTop, kHideButtonSize, icon, label)) {
        menu.open = !frame.menuOpen;
    }
}

void drawNoteOverView(Ui& ui, PageContext& context) {
    const double left = 12;
    const double top = 50;
    const double width = std::min(kNoteWidth, context.frame.view.width - 2 * left);
    ui.panel(left, top, width, context.menu.noteHeight, theme::panel, 8);
    Column column{ui, left + kNoteMargin, width - 2 * kNoteMargin, top + kNoteMargin};
    drawPinned(column, context);
    context.menu.noteHeight = column.y - top;
}

}

Task currentTask(const MenuState& menu, const ArmSession& session) {
    if (menu.leaving.step != LeavingScene::Step::NotLeaving) return Task::ConfirmLeaving;
    if (session.motorsOn()) return Task::MotorsOn;
    if (menu.page == Page::ConfirmDriveArm || menu.page == Page::ConfirmPlayOnArm) return Task::ConfirmMotors;
    if (menu.page == Page::ConfirmDelete) return Task::ConfirmDelete;
    if (menu.worlds.asksToDelete) return Task::ConfirmDeleteWorld;
    if (session.countingDown()) return Task::Countdown;
    if (session.source == Source::RecordByHand) return Task::RecordByHand;
    if (session.slidersMoveScreenArm()) return Task::SlidersOnScreen;
    if (menu.page == Page::NewRecording || menu.page == Page::SelectedRecording) return Task::RecordingPage;
    return Task::None;
}

bool mustBeFinishedFirst(Task task) {
    return task != Task::None && task != Task::RecordingPage;
}

bool isQuestion(Task task) {
    return task == Task::ConfirmLeaving || task == Task::ConfirmMotors || task == Task::ConfirmDelete ||
           task == Task::ConfirmDeleteWorld;
}

Section sectionOfTask(const MenuState& menu, const ArmSession& session) {
    const Task task = currentTask(menu, session);
    if (task == Task::ConfirmLeaving) return sectionForLeaving(menu);
    if (task == Task::ConfirmDeleteWorld) return Section::World;
    if (menu.page == Page::ConfirmDriveArm) return Section::Arm;
    const bool taskIsNotTheSource = session.source == Source::None || session.source == Source::LiveArm;
    return taskIsNotTheSource ? Section::Recordings : sectionOfSource(session.source);
}

const char* sectionName(Section section) {
    return railPage(section).name;
}

bool playingSelectedRecording(const MenuState& menu, const ArmSession& session) {
    return session.source == Source::PlayOnScreen && session.recordingName == menu.selectedRecording;
}

void SceneControls::goToPreset(ViewPreset view) {
    camera.goToPreset(view, collision.outlinePoints(armOnScreen.modelJoints));
}

void SceneControls::lookFromWrist() {
    if (!hand.chosen()) {
        toast = {kNoWristWords, glfwGetTime() + kToastSeconds};
        return;
    }
    if (arm.gripperLink < 0) return;
    if (camera.looksFromWrist()) hand.chooseNext();
    camera.lookFromWrist();
}

void SceneControls::goToOpenedScene() {
    const std::optional<SavedView> opened = editor.takeOpenedView();
    if (!opened) return;
    camera.goTo(opened->camera, collision.outlinePoints(armOnScreen.modelJoints));
    const int light = opened->light ? studio::lightRigNamed(*opened->light) : -1;
    if (light >= 0) lightRig = light;
    physics.timeSpeed = opened->timeSpeed.value_or(physics.timeSpeed);
}

SavedView SceneControls::currentView() const {
    return {camera.freeView, studio::lightRigs()[lightRig].name, physics.timeSpeed};
}

ViewSize viewSize(bool interactive, bool menuOpen, WindowSize windowPoints) {
    const double height = windowPoints.height;
    if (!interactive) return {static_cast<double>(windowPoints.width), height};
    // In a small window the page gives way, so that the view keeps half of it for as long as that goes.
    const double pageWidth = std::clamp(windowPoints.width / 2 - kRailWidth, kLeastPageWidth, kPageWidth);
    return {std::max(windowPoints.width - kRailWidth - (menuOpen ? pageWidth : 0), 1.0), height};
}

FrameKeys applyShortcuts(const std::vector<Shortcut>& shortcuts, SceneControls& sceneControls, bool& menuOpen) {
    FrameKeys keys;
    for (const Shortcut& shortcut : shortcuts) {
        switch (shortcut.key) {
            case GLFW_KEY_1:
                sceneControls.goToPreset(ViewPreset::Home);
                break;
            case GLFW_KEY_2:
                sceneControls.goToPreset(ViewPreset::Front);
                break;
            case GLFW_KEY_3:
                sceneControls.goToPreset(ViewPreset::Side);
                break;
            case GLFW_KEY_4:
                sceneControls.goToPreset(ViewPreset::Top);
                break;
            case GLFW_KEY_5:
                sceneControls.lookFromWrist();
                break;
            case GLFW_KEY_P:
                sceneControls.captures.pictureRequest =
                    shortcut.shift ? PictureRequest::WholeWindow : PictureRequest::ViewOnly;
                break;
            case GLFW_KEY_V:
                sceneControls.captures.videoToggleRequested = true;
                break;
            case GLFW_KEY_G:
                sceneControls.editor.switchGrid();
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
            case GLFW_KEY_S:
                keys.save = true;
                break;
            case GLFW_KEY_ENTER:
                keys.enter = true;
                break;
            case GLFW_KEY_R:
                keys.turn = true;
                break;
            case GLFW_KEY_ESCAPE:
                keys.escape = true;
                break;
        }
    }
    return keys;
}

bool scenePageIsShown(const MenuState& menu) {
    return menu.open && railPage(menu.section).buildsScene && menu.leaving.step == LeavingScene::Step::NotLeaving &&
           !menu.worlds.asksToDelete;
}

std::optional<int> pickedJoint(const MenuState& menu, const SceneEditor& editor) {
    const std::optional<BuildState::Joint>& picked = menu.build.pickedJoint;
    const bool isOfPickedPart = picked && editor.selected() && editor.selected()->id == picked->partId;
    return isOfPickedPart ? std::optional<int>(picked->joint) : std::nullopt;
}

const Part* partToChange(const MenuState& menu, const SceneEditor& editor) {
    return pickedJoint(menu, editor) ? nullptr : editor.selected();
}

void showPartClickedInView(MenuState& menu) {
    menu.section = Section::Home;
    menu.build.pickedJoint.reset();
}

void sayWhatWasAdded(const SceneEditor& editor, Toast& toast, double now) {
    if (editor.selected() && editor.notice.text.empty()) toast = {"Added " + editor.selected()->name + ".", now + kToastSeconds};
}

void saveScene(const MenuState& menu, SceneControls& sceneControls) {
    sceneControls.editor.save(trimSpaces(menu.build.sceneNameField), sceneControls.currentView());
}

void leaveScene(MenuState& menu, const SceneEditor& editor, LeavingScene::To to, const std::string& sceneToOpen) {
    const bool mustAsk = editor.hasUnsavedChanges();
    menu.leaving = {mustAsk ? LeavingScene::Step::Asked : LeavingScene::Step::Agreed, to, sceneToOpen,
                    editor.scenes.recordingCount(editor.sceneName())};
    if (mustAsk) menu.section = sectionForLeaving(menu);
}

void followLeaving(MenuState& menu, SceneEditor& editor) {
    LeavingScene& leaving = menu.leaving;
    if (leaving.step == LeavingScene::Step::SavingFirst && !editor.isBusy()) {
        leaving.step = editor.hasUnsavedChanges() ? LeavingScene::Step::NotLeaving : LeavingScene::Step::Agreed;
    }
    if (leaving.step != LeavingScene::Step::Agreed || leaving.to == LeavingScene::To::Quit) return;
    if (leaving.to == LeavingScene::To::NewScene) editor.startNewScene();
    if (leaving.to == LeavingScene::To::SavedScene) editor.open(leaving.sceneToOpen);
    if (leaving.to == LeavingScene::To::DefaultWorld) editor.openCopyOfDefault(leaving.sceneToOpen);
    leaving = {};
}

bool mayQuit(const MenuState& menu) {
    return menu.leaving.step == LeavingScene::Step::Agreed && menu.leaving.to == LeavingScene::To::Quit;
}

void handleMenuKeys(const FrameKeys& keys, MenuState& menu, ArmSession& session, const RecordingList& recordings,
                    SceneEditor& editor, WorldPlayer& player, Ui& ui) {
    const bool onScenePage = scenePageIsShown(menu);
    if (keys.undo && onScenePage) {
        ui.stopEditing();
        editor.undo();
    }
    if (keys.deleteKey && onScenePage && partToChange(menu, editor)) editor.deleteSelected();

    if (keys.turn) editor.turnPartToPlace();

    if (keys.space && session.source == Source::PlayOnScreen) session.togglePause();
    if (keys.space && session.source == Source::PlayOnArm) session.sendRealArmToRest();

    const bool idleOnRecording = menu.page == Page::SelectedRecording && menu.section == Section::Recordings &&
                                 session.source == Source::None && !menu.renaming && !player.isShown();
    if (keys.space && player.isShown()) player.togglePause();
    if (keys.space && idleOnRecording && recordings.hasMoves(menu.selectedRecording)) {
        playSelectedRecording(menu, session, recordings);
    } else if (keys.space && idleOnRecording) {
        player.show(recordings.pathOf(menu.selectedRecording), WorldPlayer::How::Replay);
    }
    const bool mayDelete = idleOnRecording && menu.open && !recordings.comesWithProgram(menu.selectedRecording);
    if (keys.deleteKey && mayDelete) menu.page = Page::ConfirmDelete;

    if (!keys.escape) return;
    if (session.motorsOn() && session.returnToRest == ReturnToRest::NotAsked) {
        session.sendRealArmToRest();
    } else if (menu.leaving.step == LeavingScene::Step::Asked) {
        menu.leaving = {};
    } else if (menu.worlds.asksToDelete) {
        menu.worlds.asksToDelete = false;
    } else if (editor.partToPlace()) {
        editor.letGoOfPartToPlace();
    } else if (onScenePage && menu.inHand.holdsSomething()) {
        editor.giveUpEdit();
        menu.inHand.grip = GivenUp{};
    } else if (onScenePage && !menu.build.filesAskedAbout.empty()) {
        menu.build.filesAskedAbout.clear();
    } else if (onScenePage && menu.section == Section::World && menu.worlds.renaming) {
        menu.worlds.renaming = false;
    } else if (onScenePage && menu.build.choosingMaterial) {
        menu.build.choosingMaterial = false;
    } else if (onScenePage && editor.hasPicked()) {
        editor.selectNothing();
    } else if (session.countingDown()) {
        session.cancelCountdown();
    } else if (menu.page == Page::ConfirmDriveArm) {
        menu.page = Page::Main;
    } else if (menu.page == Page::ConfirmPlayOnArm || menu.page == Page::ConfirmDelete) {
        menu.page = Page::SelectedRecording;
    } else if (player.isShown()) {
        player.close();
    }
}

void leaveRecordingPages(MenuState& menu) {
    if (menu.page != Page::ConfirmDriveArm) menu.page = Page::Main;
    menu.renaming = false;
}

void followArmInMenu(MenuState& menu, ArmSession& session, const RecordingList& recordings, const SceneLayout& layout) {
    if (!session.hasArm()) {
        if (menu.page == Page::ConfirmDriveArm) menu.page = Page::Main;
        if (menu.page == Page::ConfirmPlayOnArm) menu.page = Page::SelectedRecording;
    } else if (session.notice.text == kAddArmFirstWords) {
        session.notice = {};
    }
    std::optional<RecordingAndTable>& known = menu.recordingAndTable;
    const std::string file = recordings.pathOf(menu.selectedRecording);
    if (menu.page != Page::ConfirmPlayOnArm) {
        known.reset();
    } else if (!known || known->recordingFile != file || !haveSameSurroundings(known->surroundings, layout)) {
        known = RecordingAndTable{file, surroundingsOfArm(layout), session.recordingIntoTableMetres(file)};
    }
}

void playSelectedRecording(MenuState& menu, ArmSession& session, const RecordingList& recordings) {
    if (menu.playOnRealArm && session.hasArm()) {
        menu.page = Page::ConfirmPlayOnArm;
    } else {
        session.start(Source::PlayOnScreen, recordings.pathOf(menu.selectedRecording));
    }
}

void drawMenu(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches) {
    const bool busy = mustBeFinishedFirst(currentTask(menu, session));
    if (busy && !menu.wasBusy) menu.section = sectionOfTask(menu, session);
    menu.wasBusy = busy;

    followSceneName(menu.build, sceneControls.editor);
    PageContext context{frame, menu, session, recordings, sceneControls, target, wheelNotches};
    if (frame.menuOpen) drawPage(ui, context);
    drawRail(ui, context);
    if (!frame.menuOpen && (!menu.pinned.text.empty() || !menu.pinnedOfWorld.empty())) drawNoteOverView(ui, context);
}
