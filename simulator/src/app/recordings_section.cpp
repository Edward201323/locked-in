#include <algorithm>
#include <string>

#include "../trash.h"
#include "../world_files.h"
#include "home_page.h"

namespace {

const size_t kRows = 3;

Notice nameTakenNotice(const std::string& name) {
    return {"There is already a recording called " + name + ". Pick another name.", true};
}

std::string whyItCannotBeChanged(const std::string& name, const RecordingList& recordings) {
    if (recordings.cameAlongWithWorld(name)) return "This one comes with this world. Save the world to rename or delete it.";
    if (recordings.comesWithProgram(name)) return "This one comes with the program. It is in every world, and cannot be renamed or deleted.";
    return "";
}

void deleteSelectedRecording(MenuState& menu, ArmSession& session, RecordingList& recordings) {
    if (session.refusesAsWorldIsChanging()) return;
    std::string error;
    if (!moveToTrash(recordings.pathOf(menu.selectedRecording), error)) {
        session.notice = {"Could not delete " + menu.selectedRecording + ": " + error, true};
    } else {
        session.notice = {"Deleted " + menu.selectedRecording + ".", false};
    }
    recordings.rescanNextFrame();
    menu.selectedRecording.clear();
    menu.page = Page::Main;
}

bool renameSelectedRecording(const std::string& name, MenuState& menu, ArmSession& session, RecordingList& recordings, SceneEditor& editor) {
    if (session.refusesAsWorldIsChanging()) return false;
    if (editor.isBusy()) {
        session.notice = {"Wait a moment: " + editor.busyWith(), true};
        return false;
    }
    std::string error;
    if (!renameWithoutReplacing(recordings.pathOf(menu.selectedRecording), recordings.pathOf(name), error)) {
        session.notice = {"Could not rename " + menu.selectedRecording + ": " + error, true};
    } else {
        const bool isInFile = editor.recordingWasRenamed(menu.selectedRecording, name, error);
        const std::string renamed = "Renamed " + menu.selectedRecording + " to " + name;
        const std::string oldNameInFile = ", but the saved world still asks for " + menu.selectedRecording + ": " + error + ". Save the world.";
        session.notice = isInFile ? Notice{renamed + ".", false} : Notice{renamed + oldNameInFile, true};
        menu.selectedRecording = name;
    }
    menu.nameField = menu.selectedRecording;
    recordings.rescanNextFrame();
    return true;
}

void drawNameField(Column& column, MenuState& menu, ArmSession& session, RecordingList& recordings, SceneEditor& editor) {
    column.fieldLabel("Name");
    const FieldResult result = column.ui.textField(kRecordingNameField, column.left + kValueLeft, column.y, column.width - kValueLeft,
                                                   menu.nameField, kLongestSavedName);
    column.y += kFieldHeight + kGap;
    const ButtonPair pressed = column.buttonPair("Save name", "Cancel", ButtonKind::Main);
    const std::string name = trimSpaces(menu.nameField);
    const bool isSaved = result == FieldResult::Accepted || pressed.leftPressed;
    const bool isCancelled = result == FieldResult::Cancelled || pressed.rightPressed;
    if (isCancelled || (isSaved && name == menu.selectedRecording)) {
        menu.renaming = false;
        column.ui.stopEditing();
    } else if (isSaved && name.empty()) {
        session.notice = {"A recording needs a name.", true};
    } else if (isSaved && recordings.isTaken(name)) {
        session.notice = nameTakenNotice(name);
    } else if (isSaved && renameSelectedRecording(name, menu, session, recordings, editor)) {
        menu.renaming = false;
        column.ui.stopEditing();
    }
}

void drawUnassignedRecordings(Column& column, PageContext& context) {
    RecordingList& recordings = context.recordings;
    ArmSession& session = context.session;
    const SceneEditor& editor = context.sceneControls.editor;
    const size_t count = recordings.unassignedCount;
    if (count == 0) return;
    column.y += kGap;
    column.note(recordingsInWords(count) + (count == 1 ? " belongs" : " belong") + " to no world yet");
    column.y += kGap;
    const bool canMove = !editor.recordingIsGoingOn() && !editor.isBusy();
    if (!column.wideButton(count == 1 ? "Add it to this world" : "Add them to this world", ButtonKind::Plain, canMove)) return;
    std::string error;
    if (recordings.addUnassigned(error)) {
        session.notice = {"Added " + recordingsInWords(count) + " to " + editor.sceneName() + ".", false};
    } else {
        session.notice = {"Could not add all of them: " + error, true};
    }
}

void drawRecordingActions(Column& column, PageContext& context) {
    const double kShowHeight = 38;
    const std::string name = context.menu.selectedRecording;
    const RecordingList& recordings = context.recordings;
    WorldPlayer& player = context.sceneControls.player;
    ArmSession& session = context.session;
    const std::string file = recordings.pathOf(name);
    const bool isChosen = !name.empty();
    const std::string whyNot = player.whyNotShow();
    const bool canShow = isChosen && whyNot.empty() && !player.isOpening();
    const bool canRunAgain = canShow && recordings.hasWorld(name);
    const auto look = [&](ButtonKind kind, bool enabled) {
        ButtonLook made{kind, enabled};
        made.saysWhyNot = isChosen;
        return made;
    };
    const double half = (column.width - kGap) / 2;
    const bool replays = column.ui.button(column.left, column.y, half, kShowHeight, "Replay", look(ButtonKind::Main, canShow));
    const bool runs = column.ui.button(column.left + half + kGap, column.y, half, kShowHeight, "Run again", look(ButtonKind::Plain, canRunAgain));
    column.y += kShowHeight + kGap;
    const bool canChange = mayChangeRecording(name, recordings, session, context.sceneControls);
    enum { kSaveAsVideo, kRename, kDelete };
    const int pressed = column.buttonRow({{"Save as video", look(ButtonKind::Plain, canShow)},
                                          {"Rename", look(ButtonKind::Plain, canChange)},
                                          {"Delete recording", {ButtonKind::Plain, canChange, theme::textSize, "Delete", isChosen}}});
    const bool wantsToShow = replays || runs || pressed == kSaveAsVideo;
    const bool wantsToChange = pressed == kRename || pressed == kDelete;
    if (wantsToShow && !canShow) {
        session.notice = {whyNot, !whyNot.empty()};
    } else if (runs && !canRunAgain) {
        session.notice = {name + " holds only the moves of an arm. Replay shows them, or give it to an arm.", false};
    } else if (wantsToShow) {
        player.show(file, replays ? WorldPlayer::How::Replay : runs ? WorldPlayer::How::RunAgain : WorldPlayer::How::Film);
    }
    if (wantsToChange && !canChange) {
        const std::string why = whyItCannotBeChanged(name, recordings);
        session.notice = {why.empty() ? "Press Reset or stop the arm first." : why, true};
    } else if (pressed == kRename) {
        session.notice = {};
        context.menu.nameField = name;
        context.menu.renaming = true;
        column.ui.focus(kRecordingNameField);
    } else if (pressed == kDelete) {
        context.menu.page = Page::ConfirmDelete;
    }
    if (!canChange) context.menu.renaming = false;
}

}

bool mayChangeRecording(const std::string& name, const RecordingList& recordings, const ArmSession& session, const SceneControls& controls) {
    const bool isThere = std::count(recordings.names.begin(), recordings.names.end(), name) > 0;
    return isThere && !recordings.comesWithProgram(name) && session.source == Source::None && !session.countingDown() &&
           !controls.player.isRecording() && !controls.player.isShown();
}

void drawDeleteRecordingQuestion(Column& column, PageContext& context) {
    if (column.wideButton("Delete", ButtonKind::Main) || context.frame.keys.enter) {
        return deleteSelectedRecording(context.menu, context.session, context.recordings);
    }
    if (column.wideButton("Cancel")) context.menu.page = Page::Main;
}

void offerArmIfMissing(Column& column, PageContext& context) {
    if (context.session.hasArm()) return;
    column.note(kNoArmWords + std::string(" Without one there is no arm to move, record or play."));
    column.y += 8;
    if (column.tallButton("Add SO-101", {ButtonKind::Main})) addArmTo(context.sceneControls, context.frame.frameStart);
    column.y += kSectionGap - kGap;
}

void addArmTo(SceneControls& controls, double frameStart) {
    controls.editor.addShape(PartShape::Robot);
    if (const Part* const added = controls.editor.layout().arm()) controls.toast = {"Added " + added->name + ".", frameStart + kToastSeconds};
}

void drawRecordingsOfWorld(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    RecordingList& recordings = context.recordings;
    const std::vector<std::string>& names = recordings.names;
    Column fullWidth{column.ui, column.left - kSectionInset, column.width + 2 * kSectionInset, column.y};
    if (std::count(names.begin(), names.end(), menu.selectedRecording) == 0 && !menu.renaming) menu.selectedRecording.clear();
    const std::string* const clicked = drawRecordingRows(fullWidth, context, names, menu.selectedRecording, true, kRows);
    drawRecordingActions(fullWidth, context);
    if (menu.renaming) drawNameField(fullWidth, menu, context.session, recordings, context.sceneControls.editor);
    column.y = fullWidth.y + 2;
    if (const std::string& name = menu.selectedRecording; !name.empty() && !menu.renaming) {
        const WorldTries& now = context.sceneControls.tries;
        drawTries(column, context, {0, name}, "Try it in 100 slightly wrong worlds", now.whyNot(), [&](WorldTries& tries) { tries.tryRecording(name, recordings.pathOf(name)); });
    }
    column.note("To give a recording to an arm, click the arm.");
    if (clicked) {
        menu.selectedRecording = *clicked;
        menu.renaming = false;
    }
    fullWidth.y = column.y;
    drawUnassignedRecordings(fullWidth, context);
    column.y = fullWidth.y;
}
