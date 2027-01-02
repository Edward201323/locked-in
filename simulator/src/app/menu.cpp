#include "menu.h"

#include <algorithm>
#include <utility>

#include <GLFW/glfw3.h>

#include "../styles/studio/light_rig.h"
#include "menu_pages.h"
#include "playing.h"
#include "status_text.h"

const char* const kRealArmSection = "Real arm";
const char* const kMoreOfWeight = "More";
const char* const kNoWristWords =
    "The wrist view needs an SO-101.";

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
    bool buildsScene;
    void (*draw)(Column& column, PageContext& context);
};

const RailPage kRailPages[kSectionCount] = {
    {"Home", Icon::Home, true, drawHomePage},
    {"Toolbox", Icon::Toolbox, true, drawToolboxPage},
    {"World", Icon::World, true, drawWorldPage},
    {"View", Icon::View, false, drawViewPage},
    {"Settings", Icon::Settings, false, drawSettingsPage},
    {"Keys", Icon::Keys, false, drawKeysPage},
};
const int kTabCount = kSectionCount - 1;

const RailPage& railPage(Section section) {
    return kRailPages[static_cast<int>(section)];
}

Section sectionForLeaving(const MenuState& menu) {
    return menu.section == Section::World ? Section::World : Section::Home;
}

bool isAtWork(Section section, const PageContext& context) {
    const SceneControls& controls = context.sceneControls;
    if (section == Section::View) return controls.captures.video.filming();
    if (section != Section::Home) return false;
    const bool sessionIsAtWork = context.session.source != Source::None || context.session.countingDown();
    return sessionIsAtWork || !context.menu.pinnedOfWorld.empty() || controls.physics.jobs.playSomething();
}

void drawPage(Ui& ui, PageContext& context) {
    const MenuFrame& frame = context.frame;
    const Section section = context.menu.section;
    const bool hasBar = barIsShown(context);
    const double left = frame.view.width;
    const double width = frame.windowWidth - kRailWidth - left;
    ui.panel(left, 0, width, frame.view.height, theme::panel);
    Column column{ui, left + kPageMargin, width - 2 * kPageMargin, kPageMargin};
    drawPinned(column, context);
    if (hasBar) drawPhysicsBar(column, context);

    const bool hasPartsAbove = column.y > kPageMargin;
    const double scrollTop = hasPartsAbove ? column.y : 0;
    const bool pinnedLeftAGap = hasPartsAbove && !hasBar;
    const double marginAtTop = pinnedLeftAGap ? 0 : kPageMargin;
    const double scrolledDown =
        ui.beginScroll(static_cast<int>(section), left, scrollTop, width, frame.view.height - scrollTop);
    const double contentTop = scrollTop - scrolledDown;
    column.y = contentTop + marginAtTop;
    const bool isAskedHere =
        isQuestion(currentTask(context.menu, context.session)) && section == sectionOfTask(context.menu, context.session);
    if (!isAskedHere) railPage(section).draw(column, context);
    ui.endScroll(column.y + kPageMargin - contentTop, context.wheelNotches);
}

void drawRail(Ui& ui, PageContext& context) {
    const double kFirstTop = 10;
    const double kButtonWidth = 62, kButtonHeight = 60, kLeastGap = 2;
    const double kKeysWidth = 40, kKeysHeight = 34, kKeysFromBottom = 84;
    const double kHideButtonSize = 34;
    const MenuFrame& frame = context.frame;
    MenuState& menu = context.menu;
    const double left = frame.windowWidth - kRailWidth;
    const double hideTop = frame.view.height - kHideButtonSize - 6;
    const double keysTop = frame.view.height - kKeysFromBottom;
    const double spacing = std::min(kButtonHeight + kGap, (keysTop - kFirstTop) / kTabCount);
    ui.panel(left, 0, kRailWidth, frame.view.height, theme::rail);
    for (int i = 0; i < kTabCount; ++i) {
        const Section section = static_cast<Section>(i);
        const bool current = frame.menuOpen && menu.section == section;
        const Tab tab{kRailPages[i].name, kRailPages[i].icon, current, isAtWork(section, context), true};
        if (!ui.tab(left + (kRailWidth - kButtonWidth) / 2, kFirstTop + i * spacing, kButtonWidth, std::min(kButtonHeight, spacing - kLeastGap), tab)) {
            continue;
        }
        menu.open = !current;
        menu.section = section;
        menu.openList = OpenList::None;
    }
    const bool showsKeys = frame.menuOpen && menu.section == Section::Keys;
    if (ui.signButton(left + (kRailWidth - kKeysWidth) / 2, keysTop, kKeysWidth, kKeysHeight, "Keys", "?", showsKeys)) {
        if (showsKeys) closeKeys(menu);
        if (!showsKeys) openKeys(menu);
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

bool cancelCurrentTask(MenuState& menu, ArmSession& session) {
    const bool mayStay = menu.leaving.step == LeavingScene::Step::Asked || menu.leaving.step == LeavingScene::Step::WaitingForArms;
    if (session.motorsOn()) {
        session.sendRealArmToRest();
        session.closeRequested = false;
        if (mayStay) stayInScene(menu, session);
    } else if (mayStay) {
        stayInScene(menu, session);
    } else if (menu.worlds.asksToDelete) {
        menu.worlds.asksToDelete = false;
    } else if (menu.page != Page::Main) {
        menu.page = Page::Main;
    } else if (session.countingDown()) {
        session.cancelCountdown();
    } else if (menu.open && menu.section == Section::Keys) {
        closeKeys(menu);
    } else if (menu.openList != OpenList::None) {
        menu.openList = OpenList::None;
    } else {
        return false;
    }
    return true;
}

void letGoOfSelection(MenuState& menu, SceneControls& controls) {
    SceneEditor& editor = controls.editor;
    const bool onScenePage = scenePageIsShown(menu), canHold = onScenePage || lampCanBeMovedFrom(menu);
    if (editor.partToPlace()) {
        editor.letGoOfPartToPlace();
    } else if (controls.grabber.choosing().isOn()) {
        controls.grabber.giveUpChoosing();
    } else if (canHold && menu.inHand.holdsSomething()) {
        editor.giveUpEdit();
        menu.inHand.grip = GivenUp{};
    } else if (onScenePage && !menu.build.filesAskedAbout.empty()) {
        menu.build.filesAskedAbout.clear();
    } else if (onScenePage && menu.section == Section::World && menu.worlds.renaming) {
        menu.worlds.renaming = false;
    } else if (onScenePage && menu.build.choosingMaterial) {
        menu.build.choosingMaterial = false;
    } else if (canHold && editor.hasPicked()) {
        editor.selectNothing();
    } else if (controls.player.isShown()) {
        controls.player.close();
    }
}

void followRecordingForRealArm(MenuState& menu, const ArmSession& session, const RecordingList& recordings, const SceneLayout& layout) {
    std::optional<CheckedRecording>& known = menu.checkedRecording;
    const std::string file = recordings.pathToPlay(menu.recordingForRealArm);
    const Part* const arm = layout.arm();
    const bool armStillPlaysIt = arm && arm->job.kind == ArmJob::Kind::Recording && arm->job.recording == menu.recordingForRealArm;
    const bool isAnotherFile = known && known->recordingFile != file;
    if (menu.page == Page::ConfirmPlayOnArm && (!armStillPlaysIt || isAnotherFile)) menu.page = Page::Main;
    if (menu.page != Page::ConfirmPlayOnArm) {
        known.reset();
    } else if (!known || !haveSameSurroundings(known->surroundings, layout)) {
        known = CheckedRecording{file, surroundingsOfArm(layout), session.recordingIntoTableMetres(file)};
    }
}

bool armsAreOnTheirWay(const SceneControls& controls) {
    return controls.editor.isAsPlaced() && controls.hand.someArmMoves();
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
    return Task::None;
}

bool mustBeFinishedFirst(Task task) {
    return task != Task::None;
}

bool isQuestion(Task task) {
    return task == Task::ConfirmLeaving || task == Task::ConfirmMotors || task == Task::ConfirmDelete ||
           task == Task::ConfirmDeleteWorld;
}

Section sectionOfTask(const MenuState& menu, const ArmSession& session) {
    const Task task = currentTask(menu, session);
    if (task == Task::ConfirmLeaving) return sectionForLeaving(menu);
    return task == Task::ConfirmDeleteWorld ? Section::World : Section::Home;
}

bool playCanBeUsed(const MenuState& menu, const ArmSession& session, const SceneControls& controls) {
    const Task task = currentTask(menu, session);
    const bool worldIsAtWork = controls.editor.physicsIsInUse() || controls.player.isRecording() || controls.player.isShown();
    const bool isBesideRealArm = task == Task::MotorsOn || task == Task::RecordByHand;
    return !isQuestion(task) && !controls.player.wantsFilmPicture() && (worldIsAtWork || isBesideRealArm || !mustBeFinishedFirst(task));
}

const char* sectionName(Section section) {
    return railPage(section).name;
}

void SceneControls::goToPreset(ViewPreset view) {
    camera.goToPreset(view, collision.outlinePointsInWorld(armOnScreen.modelJoints));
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

void SceneControls::lookFromWristOf(int robot) {
    hand.choose(robot);
    if (arm.gripperLink >= 0) camera.lookFromWrist();
}

void SceneControls::goToOpenedScene() {
    const std::optional<SavedView> opened = editor.takeOpenedView();
    if (!opened) return;
    camera.goTo(opened->camera, collision.outlinePointsInWorld(armOnScreen.modelJoints));
    const int light = opened->light ? studio::lightRigNamed(*opened->light) : -1;
    if (light >= 0) lightRigIndex = light;
    physics.timeSpeed = opened->timeSpeed.value_or(physics.timeSpeed);
}

SavedView SceneControls::currentView() const {
    return {camera.freeView, studio::lightRigs()[lightRigIndex].name, physics.timeSpeed};
}

ViewSize viewSize(bool interactive, bool menuOpen, WindowSize windowPoints) {
    const double height = windowPoints.height;
    if (!interactive) return {static_cast<double>(windowPoints.width), height};
    const double widthLeavingHalfForTheView = windowPoints.width / 2 - kRailWidth;
    const double pageWidth = std::clamp(widthLeavingHalfForTheView, kLeastPageWidth, kPageWidth);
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
            case GLFW_KEY_T:
                keys.tryIt = true;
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

bool lampCanBeMovedFrom(const MenuState& menu) {
    return menu.open && menu.section == Section::View && menu.leaving.step == LeavingScene::Step::NotLeaving;
}

bool ballIsWanted(const MenuState& menu, const SceneControls& controls) {
    if (!controls.hand.chosen()) return false;
    if (controls.hand.movedBy() == ArmInHand::MovedBy::Session) return true;
    const Part* const picked = controls.editor.selected();
    const bool isInUse = (picked && picked->robot) || controls.grabber.thingHeld() || controls.grabber.isAtWork();
    return isInUse && !controls.grabber.choosing().isOn() && scenePageIsShown(menu);
}

bool mustAskBeforeMoving(const MenuState& menu, const ArmSession& session, const ArmInHand& hand) {
    const bool isIdle = session.source == Source::None && !session.countingDown();
    return menu.moveRealArm && isIdle && hand.chosen() && hand.chosen()->followsArm;
}

void askBeforeMotorsGoOn(MenuState& menu, Page question) {
    menu.page = question;
    menu.motorQuestionPressY = menu.pressY;
    menu.motorQuestionTop = 0;
    menu.openList = OpenList::None;
}

void openKeys(MenuState& menu) {
    if (menu.section != Section::Keys) menu.sectionBeforeKeys = menu.section;
    menu.section = Section::Keys;
    menu.open = true;
}

void closeKeys(MenuState& menu) {
    menu.section = menu.sectionBeforeKeys;
}

void sayWhatWasAdded(const SceneEditor& editor, Toast& toast, double now) {
    if (editor.selected() && editor.notice.text.empty()) toast = {"Added " + editor.selected()->name + ".", now + kToastSeconds};
}

void saveScene(MenuState& menu, SceneControls& sceneControls) {
    SceneEditor& editor = sceneControls.editor;
    if (editor.waitingToSave()) return;
    const std::string typed = trimSpaces(menu.build.sceneNameField);
    const bool nameIsInSight = menu.open && menu.section == Section::World && menu.leaving.step == LeavingScene::Step::NotLeaving;
    const bool savesAsTyped = !typed.empty() && (nameIsInSight || editor.sceneName().empty());
    const std::string known = editor.sceneName().empty() ? editor.scenes.nextFreeName() : editor.sceneName();
    const std::string name = savesAsTyped ? typed : known;
    const bool isRefused = name != editor.sceneName() && editor.scenes.isTaken(name);
    if (isRefused) menu.section = Section::World;
    editor.save(name, sceneControls.currentView(), armsAreOnTheirWay(sceneControls));
}

void followSaving(MenuState& menu, SceneControls& sceneControls) {
    const bool isLeaving = menu.leaving.step != LeavingScene::Step::NotLeaving;
    if (isLeaving || sceneControls.hand.someArmMoves()) return;
    sceneControls.editor.finishWaitingSave();
}

void leaveScene(MenuState& menu, const SceneEditor& editor, LeavingScene::To to, const std::string& sceneToOpen) {
    const bool isLeavingAlready = menu.leaving.step == LeavingScene::Step::WaitingForArms || menu.leaving.step == LeavingScene::Step::SavingFirst;
    if (isLeavingAlready) return;
    const bool mustAsk = editor.waitingToSave() || editor.hasUnsavedChanges();
    const double buttonsTop = menu.leaving.step == LeavingScene::Step::Asked ? menu.leaving.buttonsTop : 0;
    menu.leaving = {mustAsk ? LeavingScene::Step::Asked : LeavingScene::Step::Agreed, to, sceneToOpen, buttonsTop};
    if (mustAsk) menu.section = sectionForLeaving(menu);
}

void stayInScene(MenuState& menu, ArmSession& session) {
    menu.leaving = {};
    session.closeRequested = false;
}

void followLeaving(MenuState& menu, const ArmSession& session, SceneControls& sceneControls) {
    SceneEditor& editor = sceneControls.editor;
    LeavingScene& leaving = menu.leaving;
    const bool mustWait = session.motorsOn() || armsAreOnTheirWay(sceneControls);
    if (leaving.step == LeavingScene::Step::WaitingForArms && !mustWait) {
        if (editor.waitingToSave()) {
            editor.finishWaitingSave();
        } else {
            saveScene(menu, sceneControls);
        }
        leaving.step = LeavingScene::Step::SavingFirst;
    }
    if (leaving.step == LeavingScene::Step::SavingFirst && !editor.isBusy()) {
        leaving.step = editor.hasUnsavedChanges() ? LeavingScene::Step::NotLeaving : LeavingScene::Step::Agreed;
    }
    if (leaving.step != LeavingScene::Step::Agreed) return;
    editor.cancelWaitingSave();
    if (leaving.to == LeavingScene::To::Quit) return;
    if (leaving.to == LeavingScene::To::NewScene) editor.startNewScene();
    if (leaving.to == LeavingScene::To::SavedScene) editor.open(leaving.sceneToOpen);
    if (leaving.to == LeavingScene::To::DefaultWorld) editor.openCopyOfDefault(leaving.sceneToOpen);
    leaving = {};
}

bool mayQuit(const MenuState& menu) {
    return menu.leaving.step == LeavingScene::Step::Agreed && menu.leaving.to == LeavingScene::To::Quit;
}

void handleMenuKeys(const FrameKeys& keys, MenuState& menu, ArmSession& session, const RecordingList& recordings,
                    SceneControls& controls, Ui& ui) {
    SceneEditor& editor = controls.editor;
    const bool onScenePage = scenePageIsShown(menu);
    if (keys.undo && (onScenePage || lampCanBeMovedFrom(menu))) {
        ui.stopEditing();
        editor.undo();
    }
    const bool recordingIsPicked = !menu.selectedRecording.empty() && !editor.hasPicked() && menu.section == Section::Home;
    if (keys.deleteKey && onScenePage && partToChange(menu, editor)) {
        editor.deleteSelected();
    } else if (keys.deleteKey && onScenePage && recordingIsPicked && mayChangeRecording(menu.selectedRecording, recordings, session, controls)) {
        menu.page = Page::ConfirmDelete;
    }

    if (keys.turn) {
        editor.turnPartToPlace();
        controls.grabber.turnThing();
    }
    if (keys.tryIt) controls.tries.tryPlace();

    if (keys.space && session.motorsOn()) {
        session.sendRealArmToRest();
    } else if (keys.space && session.source != Source::RecordByHand && playCanBeUsed(menu, session, controls)) {
        const PlayState now = playStateOf(session, controls);
        const bool canPlay = now == PlayState::Paused || (now == PlayState::Idle && !editor.isBusy());
        if (now == PlayState::Recording) stopRecordingTheWorld(session, controls);
        if (now == PlayState::Going) pressPause(session, controls);
        if (canPlay) pressPlay(menu, session, recordings, controls);
    }

    if (keys.escape && !cancelCurrentTask(menu, session)) letGoOfSelection(menu, controls);
}

void forgetRecordings(MenuState& menu) {
    if (menu.page != Page::ConfirmDriveArm) menu.page = Page::Main;
    menu.renaming = false;
    menu.selectedRecording.clear();
}

void followArmInMenu(MenuState& menu, ArmSession& session, const RecordingList& recordings, const SceneLayout& layout, StopCheck& stopCheck) {
    if (!session.hasArm()) menu.moveRealArm = false;
    if (!menu.moveRealArm && (menu.page == Page::ConfirmDriveArm || menu.page == Page::ConfirmPlayOnArm)) menu.page = Page::Main;
    if (!session.hasArm()) {
    } else if (session.notice.text == kAddArmFirstWords) {
        session.notice = {};
    }
    followRecordingForRealArm(menu, session, recordings, layout);
    if (!menu.checkedRecording) return;
    stopCheck.ask(menu.checkedRecording->recordingFile);
    const RealArmTrial* const trial = stopCheck.answerFor(menu.checkedRecording->recordingFile);
    menu.checkedRecording->stopInWords = trial && trial->stop ? inWords(*trial->stop) + " " + kNoRealGripWords : "";
    menu.checkedRecording->collisionsInWords = trial ? inWords(trial->collisions) : "";
    menu.checkedRecording->isStopKnown = trial && trial->trouble.empty();
}

void drawMenu(Ui& ui, const MenuFrame& frame, MenuState& menu, ArmSession& session, RecordingList& recordings,
              SceneControls& sceneControls, const GripperTarget& target, double& wheelNotches) {
    menu.motorButtonBefore = std::exchange(menu.motorButton, std::nullopt);
    const bool busy = mustBeFinishedFirst(currentTask(menu, session));
    if (busy && !menu.wasBusy) menu.section = sectionOfTask(menu, session);
    menu.wasBusy = busy;

    showOpenWorldInNameField(menu, sceneControls.editor);
    PageContext context{frame, menu, session, recordings, sceneControls, target, wheelNotches};
    if (frame.menuOpen) drawPage(ui, context);
    drawRail(ui, context);
    if (!frame.menuOpen && (!menu.pinned.text.empty() || !menu.pinnedOfWorld.empty())) drawNoteOverView(ui, context);
}
