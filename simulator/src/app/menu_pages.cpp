#include "menu_pages.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

#include "../styles/studio/light_rig.h"
#include "../trash.h"
#include "../world_files.h"

namespace {

const size_t kMostRows = 14;
const double kLowSupplyVolts = 4.2;
const int kNewNameField = 1;
const int kRenameField = 2;
const int kPlaybackBar = 100;
const int kReplayBar = 101;

Notice nameTakenNotice(const std::string& name) {
    return {"There is already a recording called " + name + ". Pick another name.", true};
}

void drawSupply(Column& column, const MotorRun& motors) {
    const double kHeight = 24;
    Ui& ui = column.ui;
    const bool isKnown = motors.supplyVolts > 0;
    char present[32] = "-";
    char lowest[48] = "";
    if (isKnown) {
        std::snprintf(present, sizeof present, "%.1f V", motors.supplyVolts);
        std::snprintf(lowest, sizeof lowest, "lowest %.1f V", motors.lowestSupplyVolts);
    }
    const auto inkFor = [&](double volts, Color usual) {
        return isKnown && volts < kLowSupplyVolts ? theme::warning : usual;
    };
    ui.textInRow(column.left, column.y, kHeight, "Supply", theme::textSize, theme::dim);
    ui.textInRow(column.left + kValueLeft, column.y, kHeight, present, theme::textSize,
                 inkFor(motors.supplyVolts, theme::ink));
    ui.textEndingAt(column.left + column.width, column.y, kHeight, lowest, theme::textSize,
                    inkFor(motors.lowestSupplyVolts, theme::dim));
    column.y += kHeight + kGap;
}

// While physics moves the arm. A joint at its limit cannot reach its goal. For the gripper that only means that it holds something.
SliderNote loadOf(const std::vector<double>& motorLoads, const Arm& arm, int joint) {
    if (motorLoads.empty()) return {};
    const double percent = std::round(motorLoads[arm.jointMaps[joint].modelJoint] * 100);
    return {formatted("%.0f %%", percent), percent >= 100 && joint != kGripper};
}

// While they cannot be dragged they stand where the arm on screen is.
void drawServos(Column& column, PageContext& context) {
    ArmSession& session = context.session;
    ArmInHand& hand = context.sceneControls.hand;
    Sliders& sliders = hand.sliders();
    const Part* const robot = hand.chosen();
    const std::vector<double> motorLoads = robot ? context.sceneControls.physics.motorLoadsOf(robot->id) : std::vector<double>{};
    const bool usable = hand.slidersUsable();
    const Pose shown = usable ? sliders.goal : hand.pose();
    column.caption("Servos", motorLoads.empty() ? "" : "Load");
    bool moved = false;
    for (int k = 0; k < kJointCount; ++k) {
        ServoShown servo = servoShown(sliders, k, shown[k]);
        if (column.ui.slider(k, column.left, column.y, column.width, kServoNames[k], servo.words, servo.fraction,
                             usable, loadOf(motorLoads, context.sceneControls.arm, k))) {
            sliders.goal[k] = sliders.low[k] + servo.fraction * (sliders.high[k] - sliders.low[k]);
            moved = true;
        }
        column.y += kSliderHeight;
    }
    const bool isTheRealOne = hand.movedBy() == ArmInHand::MovedBy::Session && session.source == Source::DriveArm;
    if (moved && isTheRealOne) session.sendPose(session.sliders.goal);
    column.sectionGap();
}

void drawTargetReadout(Column& column, const GripperTarget& target) {
    if (!target.shown) return;
    const bool outOfReach = target.missDistance > kReachTolerance;
    char position[64];
    char reach[48] = "on target";
    std::snprintf(position, sizeof position, "x %.1f  y %.1f  z %.1f cm", target.position.x * 100,
                  target.position.y * 100, target.position.z * 100);
    if (outOfReach) std::snprintf(reach, sizeof reach, "%.1f cm out of reach", target.missDistance * 100);
    column.caption("Gripper target");
    const auto line = [&](const char* name, const char* value, Color ink) {
        column.name(name);
        column.ui.textInRow(column.left + kValueLeft, column.y, kFieldHeight, value, theme::textSize, ink);
        column.y += 26;
    };
    line("Position", position, theme::ink);
    line("Reach", reach, outOfReach ? theme::warning : theme::ink);
    column.y += 8;
    column.note("Drag the orange ball at the gripper in the 3D view: the arm works out its own joint angles (inverse "
                "kinematics). Scroll while dragging to push it away or pull it nearer.");
    column.sectionGap();
}

void drawMotorButtons(Column& column, ArmSession& session) {
    if (session.returnToRest != ReturnToRest::NotAsked) return;
    const bool followsSliders = session.source == Source::DriveArm && session.sliders.ready;
    const char* const label = followsSliders ? "Done" : "Stop: back to rest";
    if (column.wideButton(label, ButtonKind::Stop)) session.sendRealArmToRest();
}

void drawMotorQuestion(Column& column, MenuState& menu, ArmSession& session) {
    const bool driving = menu.page == Page::ConfirmDriveArm;
    const Page pageAfterwards = driving ? Page::Main : Page::SelectedRecording;
    if (column.wideButton(driving ? "Switch the motors on" : "Switch the motors on and play", ButtonKind::Main)) {
        menu.page = pageAfterwards;
        if (driving) {
            session.start(Source::DriveArm);
        } else {
            session.start(Source::PlayOnArm, menu.recordingAndTable->recordingFile);
        }
    }
    if (column.wideButton("Cancel")) menu.page = pageAfterwards;
}

void deleteSelectedRecording(MenuState& menu, ArmSession& session, RecordingList& recordings) {
    if (session.refusesAsWorldIsChanging()) return;
    if (playingSelectedRecording(menu, session)) session.stop();
    std::string error;
    if (!moveToTrash(recordings.pathOf(menu.selectedRecording), error)) {
        session.notice = {"Could not delete " + menu.selectedRecording + ": " + error, true};
    } else {
        session.notice = {"Deleted " + menu.selectedRecording + ".", false};
    }
    recordings.rescanNextFrame();
    menu.page = Page::Main;
}

void drawDeleteQuestion(Column& column, bool enterPressed, MenuState& menu, ArmSession& session,
                        RecordingList& recordings) {
    if (column.wideButton("Delete", ButtonKind::Main) || enterPressed) deleteSelectedRecording(menu, session, recordings);
    if (column.wideButton("Cancel")) menu.page = Page::SelectedRecording;
}

void drawScreenArmButtons(Column& column, bool spacePressed, ArmSession& session) {
    if (session.returnToRest != ReturnToRest::NotAsked) return;
    const bool recording = session.source == Source::RecordWithSliders;
    const bool finish = column.wideButton(recording ? "Stop and save (Space)" : "Done", ButtonKind::Stop);
    if (finish || (recording && spacePressed)) session.sendScreenArmToRest();
}

void offerArmIfMissing(Column& column, PageContext& context) {
    if (context.session.hasArm()) return;
    SceneControls& sceneControls = context.sceneControls;
    SceneEditor& editor = sceneControls.editor;
    column.note(kNoArmWords + std::string(" Without one nothing can be moved, recorded or played."));
    column.y += 8;
    if (column.tallButton("Add SO-101", {ButtonKind::Main})) editor.addShape(PartShape::Robot);
    if (const Part* const added = editor.layout().arm()) {
        sceneControls.toast = {"Added " + added->name + ".", context.frame.frameStart + kToastSeconds};
    }
    column.y += kSectionGap - kGap;
}

void startNewRecording(const std::string& name, double frameStart, MenuState& menu, ArmSession& session,
                       const RecordingList& recordings) {
    if (name.empty()) {
        session.notice = {"Give the recording a name first.", true};
        return;
    }
    if (recordings.isTaken(name)) {
        session.notice = nameTakenNotice(name);
        return;
    }
    menu.page = Page::Main;
    if (menu.recordFromRealArm) {
        session.startHandRecording(recordings.pathOf(name), frameStart);
    } else {
        session.startSliderRecording(recordings.pathOf(name), frameStart);
    }
}

void drawNewRecordingPage(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    column.name("Name");
    const FieldResult nameResult = column.ui.textField(kNewNameField, column.left + kValueLeft, column.y,
                                                       column.width - kValueLeft, menu.nameField, kLongestSavedName);
    column.y += kFieldHeight + kGap;
    column.ui.toggle(column.left, column.y, column.width, "Use the real arm", menu.recordFromRealArm);
    column.y += kToggleHeight + kGap;
    column.note(menu.recordFromRealArm ? "Move the arm by hand. Its motors stay off."
                                       : "Move sliders on screen. The real arm is not touched.");
    column.sectionGap();
    offerArmIfMissing(column, context);
    const bool usable = context.session.hasArm();
    const bool startPressed = column.tallButton("Start", {ButtonKind::Main, usable});
    if (usable && (startPressed || nameResult == FieldResult::Accepted)) {
        startNewRecording(trimSpaces(menu.nameField), context.frame.frameStart, menu, context.session,
                          context.recordings);
    }
}

void renameSelectedRecording(const std::string& name, MenuState& menu, ArmSession& session,
                             RecordingList& recordings, SceneEditor& editor) {
    if (session.refusesAsWorldIsChanging()) return;
    std::string error;
    if (!renameWithoutReplacing(recordings.pathOf(menu.selectedRecording), recordings.pathOf(name), error)) {
        session.notice = {"Could not rename " + menu.selectedRecording + ": " + error, true};
    } else {
        session.notice = {"Renamed " + menu.selectedRecording + " to " + name + ".", false};
        editor.recordingWasRenamed(menu.selectedRecording, name);
        menu.selectedRecording = name;
    }
    menu.nameField = menu.selectedRecording;
    recordings.rescanNextFrame();
}

void drawNameField(Column& column, MenuState& menu, ArmSession& session, RecordingList& recordings, SceneEditor& editor) {
    const FieldResult nameResult = column.ui.textField(kRenameField, column.left + kValueLeft, column.y,
                                                       column.width - kValueLeft, menu.nameField, kLongestSavedName);
    column.y += kFieldHeight + kGap;
    const std::string name = trimSpaces(menu.nameField);
    menu.renaming = column.ui.typingIn(kRenameField) || name != menu.selectedRecording;
    bool save = nameResult == FieldResult::Accepted;
    bool cancel = nameResult == FieldResult::Cancelled;
    if (menu.renaming) {
        const ButtonPair saveOrCancel = column.buttonPair("Save name", "Cancel", ButtonKind::Main);
        save = save || saveOrCancel.leftPressed;
        cancel = cancel || saveOrCancel.rightPressed;
    }

    if (cancel || (save && name == menu.selectedRecording)) {
        menu.nameField = menu.selectedRecording;
    } else if (save && name.empty()) {
        session.notice = {"A recording needs a name.", true};
    } else if (save && recordings.isTaken(name)) {
        session.notice = nameTakenNotice(name);
    } else if (save) {
        renameSelectedRecording(name, menu, session, recordings, editor);
    }
}

void drawPlayer(Column& column, double frameStart, ArmSession& session) {
    const double kTimeHeight = 20;
    Ui& ui = column.ui;
    const Playback& playback = session.playback;
    const bool lengthKnown = playback.totalSeconds > 0;
    double fraction = lengthKnown ? std::min(playback.positionSeconds / playback.totalSeconds, 1.0) : 0;
    if (ui.progressBar(kPlaybackBar, column.left, column.y, column.width, fraction, lengthKnown)) {
        session.seekTo(fraction * playback.totalSeconds, frameStart);
    }
    column.y += 18;
    ui.textInRow(column.left, column.y, kTimeHeight, minutesAndSeconds(playback.positionSeconds), theme::smallTextSize,
                 theme::dim);
    ui.textEndingAt(column.left + column.width, column.y, kTimeHeight, minutesAndSeconds(playback.totalSeconds),
                    theme::smallTextSize, theme::dim);
    column.y += kTimeHeight + kGap;
    const double half = (column.width - kGap) / 2;
    if (ui.button(column.left, column.y, half, kTallButtonHeight, playback.paused ? "Resume" : "Pause",
                  {ButtonKind::Main, true, theme::bigTextSize})) {
        session.togglePause();
    }
    if (ui.button(column.left + half + kGap, column.y, half, kTallButtonHeight, "Stop",
                  {ButtonKind::Stop, true, theme::bigTextSize})) {
        session.stop();
    }
    column.y += kTallButtonHeight + kGap;
}

void drawSpeedAndLoop(Column& column, const MenuState& menu, ArmSession& session) {
    Ui& ui = column.ui;
    Playback& playback = session.playback;
    const double speeds[4] = {0.25, 0.5, 1, 2};
    const std::vector<std::string> labels = {"0.25x", "0.5x", "1x", "2x"};
    column.sectionGap();
    column.caption("Speed");
    const int current = static_cast<int>(std::find(speeds, speeds + 4, playback.speed) - speeds);
    const int picked = column.choice(labels, current);
    if (picked >= 0 && playback.speed != speeds[picked]) {
        playback.speed = speeds[picked];
        const std::string command = "speed " + std::to_string(playback.speed) + "\n";
        if (playingSelectedRecording(menu, session)) session.armScript.send(command);
    }
    const bool loopChanged = ui.toggle(column.left, column.y, column.width, "Loop", playback.loop);
    if (loopChanged && playingSelectedRecording(menu, session)) {
        session.armScript.send(playback.loop ? "loop 1\n" : "loop 0\n");
    }
    column.y += kToggleHeight;
}

void drawReplay(Column& column, PageContext& context) {
    const double kTimeHeight = 20;
    Ui& ui = column.ui;
    ScenePhysics& physics = context.sceneControls.physics;
    WorldPlayer& player = context.sceneControls.player;
    const double seconds = physics.seconds(), all = player.shownSeconds();
    double fraction = all > 0 ? std::min(seconds / all, 1.0) : 0;
    if (ui.progressBar(kReplayBar, column.left, column.y, column.width, fraction, player.how() == WorldPlayer::How::Replay && all > 0)) {
        physics.goTo(fraction * all);
    }
    column.y += 18;
    ui.textInRow(column.left, column.y, kTimeHeight, minutesAndSeconds(seconds), theme::smallTextSize, theme::dim);
    ui.textEndingAt(column.left + column.width, column.y, kTimeHeight, minutesAndSeconds(all), theme::smallTextSize, theme::dim);
    column.y += kTimeHeight + kGap;
    const double half = (column.width - kGap) / 2;
    const bool isFilm = player.wantsFilmPicture();
    if (!isFilm && ui.button(column.left, column.y, half, kTallButtonHeight, physics.isPlaying() ? "Pause replay" : "Go on with replay",
                             {ButtonKind::Main, true, theme::bigTextSize, physics.isPlaying() ? "Pause" : "Go on"})) {
        player.togglePause();
    }
    const double left = isFilm ? 0 : half + kGap;
    if (ui.button(column.left + left, column.y, column.width - left, kTallButtonHeight, "Close recording",
                  {ButtonKind::Stop, true, theme::bigTextSize, isFilm ? "Cancel" : "Close"})) {
        player.close();
    }
    column.y += kTallButtonHeight + kGap;
}

void drawWholeWorld(Column& column, PageContext& context) {
    WorldPlayer& player = context.sceneControls.player;
    const std::string& name = context.menu.selectedRecording;
    const std::string file = context.recordings.pathOf(name);
    const std::string whyNot = player.whyNotShow();
    const bool usable = whyNot.empty() && !player.isOpening();
    if (context.recordings.hasWorld(name)) {
        column.sectionGap();
        column.caption("With all that was in the world");
        const double half = (column.width - kGap) / 2;
        const auto isPressed = [&](double left, const char* label) {
            return column.ui.button(left, column.y, half, kTallButtonHeight, label, {ButtonKind::Main, usable, theme::bigTextSize});
        };
        if (isPressed(column.left, "Replay")) player.show(file, WorldPlayer::How::Replay);
        if (isPressed(column.left + half + kGap, "Run again")) player.show(file, WorldPlayer::How::RunAgain);
        column.y += kTallButtonHeight + kGap;
        column.note("Replay shows what happened. Run again begins the same way and lets physics do the rest.");
    }
    column.sectionGap();
    if (column.wideButton("Save as video", ButtonKind::Plain, usable)) player.show(file, WorldPlayer::How::Film);
    if (!whyNot.empty()) column.note(whyNot);
}

void drawSelectedRecordingPage(Column& column, PageContext& context) {
    Ui& ui = column.ui;
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    const WorldPlayer& player = context.sceneControls.player;
    const bool isShown = player.shows(context.recordings.pathOf(menu.selectedRecording));
    column.name("Name");
    const bool idle = session.source == Source::None && !isShown;
    const bool comesWithProgram = context.recordings.comesWithProgram(menu.selectedRecording);
    if (idle && !comesWithProgram) {
        drawNameField(column, menu, session, context.recordings, context.sceneControls.editor);
    } else {
        const double room = column.width - kValueLeft;
        ui.textInRow(column.left + kValueLeft, column.y, kFieldHeight,
                     ui.shortenedTo(room, menu.selectedRecording, theme::textSize), theme::textSize, theme::ink);
        column.y += kFieldHeight + kGap;
    }
    column.name("Length");
    ui.textInRow(column.left + kValueLeft, column.y, kFieldHeight, context.recordings.lengthOf(menu.selectedRecording),
                 theme::textSize, theme::ink);
    column.y += kFieldHeight;
    if (isShown) return drawReplay(column, context);
    if (context.recordings.hasMoves(menu.selectedRecording)) {
        ui.toggle(column.left, column.y, column.width, "Move the real arm", menu.playOnRealArm, idle && session.hasArm());
        column.y += kToggleHeight + 8;
        offerArmIfMissing(column, context);
        if (playingSelectedRecording(menu, session)) {
            drawPlayer(column, context.frame.frameStart, session);
        } else if (column.tallButton("Play", {ButtonKind::Main, session.hasArm() && !player.isShown(), theme::bigTextSize})) {
            playSelectedRecording(menu, session, context.recordings);
        }
        if (playingSelectedRecording(menu, session) || !menu.playOnRealArm) drawSpeedAndLoop(column, menu, session);
    }
    drawWholeWorld(column, context);
    const bool idleAfterButtons = session.source == Source::None;
    if (comesWithProgram) {
        column.y += 8;
        column.note(context.recordings.cameAlongWithWorld(menu.selectedRecording)
                        ? "This one comes with this world. Save the world to rename or delete it."
                        : "This one comes with the program. It is in every world, and cannot be renamed or deleted.");
    } else if (idleAfterButtons && !menu.renaming) {
        column.y += 8;
        const ButtonPair renameOrDelete = column.buttonPair("Rename", "Delete");
        if (renameOrDelete.leftPressed) {
            session.notice = {};
            ui.focus(kRenameField);
        }
        if (renameOrDelete.rightPressed) menu.page = Page::ConfirmDelete;
    }
}

void drawRecordingPage(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    const bool isNew = menu.page != Page::SelectedRecording;
    if (column.titleWithButton(isNew ? "New recording" : "Recording", "< Back")) menu.page = Page::Main;
    if (isNew) {
        drawNewRecordingPage(column, context);
    } else {
        drawSelectedRecordingPage(column, context);
    }
}

void drawRecordingRow(Ui& ui, double left, double top, double width, const std::string& name,
                      const std::string& length, bool playing, MenuState& menu) {
    const Color ink = playing ? theme::onAccent : theme::dim;
    const double lengthRight = width - 26;
    const double nameWidth = lengthRight - ui.textWidth(length, theme::smallTextSize) - 8;
    if (ui.row(left, top, width, kRowHeight, name, playing, true, nameWidth)) {
        menu.selectedRecording = name;
        menu.nameField = name;
        menu.renaming = false;
        menu.page = Page::SelectedRecording;
    }
    ui.icon(Icon::Right, left + width - 13, top + kRowHeight / 2, 16, ink);
    ui.textEndingAt(left + lengthRight, top, kRowHeight, length, theme::smallTextSize, ink);
}

void scrollList(ListScroll& scroll, size_t hiddenRows) {
    const int notches = static_cast<int>(scroll.notches);
    scroll.notches -= notches;
    const long wanted = static_cast<long>(scroll.firstVisibleRow) - notches;
    scroll.firstVisibleRow = std::max(0L, std::min(static_cast<long>(hiddenRows), wanted));
}

void drawRecordingList(Column& column, PageContext& context) {
    const RecordingList& recordings = context.recordings;
    const ArmSession& session = context.session;
    const VisibleRows rows =
        beginList(column, context.menu.recordingScroll, recordings.names.size(), kMostRows, context.wheelNotches);
    for (size_t i = 0; i < rows.count; ++i) {
        const std::string& name = recordings.names[rows.first + i];
        const bool playing = (session.source == Source::PlayOnScreen && session.recordingName == name) ||
                             context.sceneControls.player.shows(recordings.pathOf(name));
        const std::string origin = recordings.cameAlongWithWorld(name) ? "comes with this world   " : recordings.comesWithProgram(name) ? "comes with the program   " : "";
        drawRecordingRow(column.ui, column.left + kListEdge, rows.top + i * kRowHeight, rows.width, name,
                         origin + recordings.lengthOf(name), playing, context.menu);
    }
}

void drawThoseOfNoWorld(Column& column, PageContext& context) {
    RecordingList& recordings = context.recordings;
    ArmSession& session = context.session;
    const SceneEditor& editor = context.sceneControls.editor;
    const size_t count = recordings.countOfNoWorld;
    if (count == 0) return;
    column.note(recordingsInWords(count) + (count == 1 ? " belongs" : " belong") + " to no world yet");
    column.y += kGap;
    const bool canMove = !editor.recordingIsGoingOn() && !editor.isBusy();
    if (!column.wideButton(count == 1 ? "Add it to this world" : "Add them to this world", ButtonKind::Plain, canMove)) return;
    std::string error;
    if (recordings.addThoseOfNoWorld(error)) {
        session.notice = {"Added " + recordingsInWords(count) + " to " + editor.sceneName() + ".", false};
    } else {
        session.notice = {"Could not add all of them: " + error, true};
    }
}

void drawPinnedMessage(Column& column, const Notice& message) {
    const double kEdge = 10;
    const double kLightSize = 8;
    const double kTextLeft = kEdge + kLightSize + 9;
    Ui& ui = column.ui;
    const double textWidth = column.width - kTextLeft - kEdge;
    const double textHeight = ui.paragraphHeight(textWidth, message.text, theme::textSize);
    const double oneLine = ui.paragraphHeight(textWidth, "-", theme::textSize);
    const double height = textHeight + 2 * kEdge;
    ui.rect(column.left, column.y, column.width, height, theme::field, 6);
    ui.rect(column.left + kEdge, column.y + kEdge + (oneLine - kLightSize) / 2, kLightSize, kLightSize,
            message.isWarning ? theme::warning : theme::accent, kLightSize / 2);
    ui.drawParagraph(column.left + kTextLeft, column.y + kEdge, textWidth, message.text, theme::textSize,
                     message.isWarning ? theme::warning : theme::ink);
    column.y += height + kGap;
}

// The Arm page has its own button to stop following, and a recording's page its player.
bool pageItselfCanStop(const PageContext& context) {
    const MenuState& menu = context.menu;
    if (!context.frame.menuOpen) return false;
    if (context.session.source == Source::LiveArm) return menu.section == Section::Arm;
    return menu.section == Section::Recordings && menu.page == Page::SelectedRecording &&
           playingSelectedRecording(menu, context.session);
}

void drawTaskButtons(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    const FrameKeys& keys = context.frame.keys;
    switch (currentTask(menu, session)) {
        case Task::ConfirmLeaving:
            drawLeavingQuestion(column, context);
            return;
        case Task::MotorsOn:
            drawMotorButtons(column, session);
            return;
        case Task::ConfirmMotors:
            drawMotorQuestion(column, menu, session);
            return;
        case Task::ConfirmDelete:
            drawDeleteQuestion(column, keys.enter, menu, session, context.recordings);
            return;
        case Task::ConfirmDeleteWorld:
            drawDeleteWorldQuestion(column, context);
            return;
        case Task::Countdown:
            if (column.wideButton("Cancel")) session.cancelCountdown();
            return;
        case Task::RecordByHand:
            if (column.wideButton("Stop and save (Space)", ButtonKind::Stop) || keys.space) session.armScript.stop();
            return;
        case Task::SlidersOnScreen:
            drawScreenArmButtons(column, keys.space, session);
            return;
        case Task::RecordingPage:
        case Task::None:
            break;
    }
    const bool followsLiveArm = session.source == Source::LiveArm;
    if (pageItselfCanStop(context) || (!followsLiveArm && session.source != Source::PlayOnScreen)) return;
    if (column.wideButton(followsLiveArm ? "Stop following" : "Stop", ButtonKind::Stop)) session.stop();
}

void drawPinnedOfWorld(Column& column, PageContext& context) {
    const MenuState& menu = context.menu;
    WorldPlayer& player = context.sceneControls.player;
    const bool isOnItsPage = context.frame.menuOpen && menu.section == Section::Recordings && menu.page == Page::SelectedRecording &&
                             player.shows(context.recordings.pathOf(menu.selectedRecording));
    drawPinnedMessage(column, {menu.pinnedOfWorld, false});
    if (player.isRecording() && column.wideButton("Stop and save the world", ButtonKind::Stop, true)) player.stopRecording();
    if (player.isShown() && !isOnItsPage && column.wideButton("Close recording", ButtonKind::Stop)) player.close();
    column.y += kSectionGap - kGap;
}

void recordTheWorld(PageContext& context) {
    beginJobs(context);
    context.sceneControls.player.record(context.recordings.pathOf(context.recordings.nextTakeName()), context.sceneControls.currentView());
}

void drawStyleChoice(Column& column, SceneControls& sceneControls, double frameStart) {
    const std::vector<StyleEntry> styles = allStyles();
    std::vector<std::string> labels;
    int current = 0;
    for (const StyleEntry& style : styles) {
        if (sceneControls.renderer.style() == style.name) current = static_cast<int>(labels.size());
        labels.push_back(style.label);
    }
    const int picked = column.choice(labels, current);
    if (picked < 0 || picked == current) return;
    std::string error;
    if (!sceneControls.renderer.setStyle(styles[picked].name, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        sceneControls.toast = {std::string("Could not switch to ") + styles[picked].label, frameStart + kToastSeconds};
    }
}

void drawLightChoice(Column& column, int& lightRig) {
    std::vector<std::string> names;
    for (const studio::LightRig& rig : studio::lightRigs()) names.push_back(rig.name);
    const int picked = column.choice(names, lightRig);
    if (picked >= 0) lightRig = picked;
}

void drawTouchKey(Column& column, bool isPhysicsOn) {
    const double kHigh = 8, kLineHeight = 24, slidesFrom = column.width - 52, holds = slidesFrom - kGap;
    const int kSteps = 60;
    Ui& ui = column.ui;
    for (int i = 0; i < kSteps; ++i) {
        const double x = column.left + holds * i / kSteps;
        ui.rect(x, column.y, holds / kSteps, kHigh, colorOfTouch(Hold::Holds, static_cast<double>(i) / (kSteps - 1)));
    }
    ui.rect(column.left + slidesFrom, column.y, column.width - slidesFrom, kHigh, colorOfTouch(Hold::Slides, 1));
    column.y += kHigh;
    ui.textInRow(column.left, column.y, kLineHeight, "Holds", theme::textSize, theme::dim);
    ui.textEndingAt(column.left + holds, column.y, kLineHeight, "Nearly slides", theme::textSize, theme::dim);
    ui.textEndingAt(column.left + column.width, column.y, kLineHeight, "Slides", theme::textSize, theme::dim);
    column.y += kLineHeight + kGap;
    column.note(isPhysicsOn ? "The longer the line, the harder the push. A touch behind something is faint."
                            : "You see where things touch once physics is on.");
}

}

bool Column::wideButton(const std::string& label, ButtonKind kind, bool enabled) {
    const bool pressed = ui.button(left, y, width, kButtonHeight, label, {kind, enabled});
    y += kButtonHeight + kGap;
    return pressed;
}

bool Column::tallButton(const std::string& label, const ButtonLook& look) {
    const bool pressed = ui.button(left, y, width, kTallButtonHeight, label, look);
    y += kTallButtonHeight + kGap;
    return pressed;
}

ButtonPair Column::buttonPair(const std::string& leftLabel, const std::string& rightLabel, ButtonKind leftKind) {
    const double half = (width - kGap) / 2;
    ButtonPair pair;
    pair.leftPressed = ui.button(left, y, half, kButtonHeight, leftLabel, {leftKind});
    pair.rightPressed = ui.button(left + half + kGap, y, half, kButtonHeight, rightLabel);
    y += kButtonHeight + kGap;
    return pair;
}

int Column::choice(const std::vector<std::string>& labels, int current, bool enabled, int faint) {
    const int picked = ui.segmentedChoice(left, y, width, kChoiceHeight, labels, current, enabled, faint);
    y += kChoiceHeight + kGap;
    return picked;
}

void Column::title(const std::string& label) {
    const double kHeight = 22;
    ui.title(left, y, width, kHeight, label);
    y += kHeight + kSectionGap;
}

bool Column::titleWithButton(const std::string& label, const std::string& buttonLabel, const ButtonLook& look) {
    const double buttonWidth = ui.textWidth(buttonLabel, theme::textSize) + 22;
    ui.title(left, y, width - buttonWidth - 8, kButtonHeight, label);
    const bool pressed = ui.button(left + width - buttonWidth, y, buttonWidth, kButtonHeight, buttonLabel, look);
    y += kButtonHeight + kSectionGap;
    return pressed;
}

void Column::caption(const std::string& label, const std::string& atRight) {
    const double kHeight = 20;
    ui.caption(left, y, kHeight, label);
    ui.textEndingAt(left + width, y, kHeight, atRight, theme::textSize, theme::dim);
    y += kHeight + 5;
}

void Column::name(const std::string& label) {
    ui.textInRow(left, y, kFieldHeight, label, theme::textSize, theme::ink);
}

void Column::note(const std::string& words) {
    y += ui.drawParagraph(left, y, width, words, theme::textSize, theme::dim);
}

const char* const kServoNames[kJointCount] = {"Shoulder pan", "Shoulder lift", "Elbow",
                                              "Wrist flex",   "Wrist roll",    "Gripper"};

ServoShown servoShown(const Sliders& sliders, int joint, double value) {
    const bool isGripper = joint == kGripper;
    const double number = std::round(isGripper ? value * 100 : value / kRadiansPerDegree) + 0.0;  // No "-0".
    char words[32];
    std::snprintf(words, sizeof words, isGripper ? "%.0f%%" : "%.0f°", number);
    const double range = sliders.high[joint] - sliders.low[joint];
    return {words, std::clamp((value - sliders.low[joint]) / range, 0.0, 1.0)};
}

void Column::search(int id, std::string& words, const std::string& whenEmpty) {
    const FieldResult result = ui.textField(id, left, y, width, words, kLongestName, whenEmpty);
    if (result == FieldResult::Cancelled) words.clear();
    y += kFieldHeight;
}

bool isFoundBy(const std::string& search, const std::string& name) {
    const auto isSameLetter = [](unsigned char a, unsigned char b) { return std::tolower(a) == std::tolower(b); };
    const std::string wanted = trimSpaces(search);
    const auto at = std::search(name.begin(), name.end(), wanted.begin(), wanted.end(), isSameLetter);
    return wanted.empty() || at != name.end();
}

std::string formatted(const char* format, double value) {
    char text[32];
    std::snprintf(text, sizeof text, format, value);
    return text;
}

std::string trimSpaces(const std::string& text) {
    const size_t first = text.find_first_not_of(' ');
    if (first == std::string::npos) return "";
    return text.substr(first, text.find_last_not_of(' ') - first + 1);
}

VisibleRows beginList(Column& column, ListScroll& scroll, size_t rowCount, size_t mostRows, double& wheelNotches) {
    Ui& ui = column.ui;
    const size_t rows = std::min(mostRows, rowCount);
    const size_t hiddenRows = rowCount - rows;
    const double top = column.y;
    const double height = std::max<size_t>(rows, 1) * kRowHeight + 2 * kListEdge;
    ui.rect(column.left, top, column.width, height, theme::field, 6);
    if (hiddenRows && ui.hovering(column.left, top, column.width, height)) {
        scroll.notches += wheelNotches;
        wheelNotches = 0;
    }
    scrollList(scroll, hiddenRows);

    if (rowCount == 0) {
        ui.textInRow(column.left + kListEdge + 10, top + kListEdge, kRowHeight, "None yet", theme::textSize, theme::dim);
    }
    if (hiddenRows) {
        const double barHeight = height - 8;
        const double thumbHeight = barHeight * mostRows / rowCount;
        const double thumbTop = top + 4 + (barHeight - thumbHeight) * scroll.firstVisibleRow / hiddenRows;
        ui.rect(column.left + column.width - 7, thumbTop, 4, thumbHeight, theme::faint, 2);
    }
    column.y += height + kSectionGap;
    const double scrollBarRoom = hiddenRows ? 7 : 0;
    return {scroll.firstVisibleRow, rows, top + kListEdge, column.width - 2 * kListEdge - scrollBarRoom};
}

void drawPinned(Column& column, PageContext& context) {
    const Notice& pinned = context.menu.pinned;
    if (!context.menu.pinnedOfWorld.empty()) drawPinnedOfWorld(column, context);
    if (pinned.text.empty()) return;
    drawPinnedMessage(column, pinned);
    if (context.session.motorsOn()) drawSupply(column, context.session.motors);
    drawTaskButtons(column, context);
    column.y += kSectionGap - kGap;
}

std::string jobWords(const ArmJob& job) {
    switch (job.kind) {
        case ArmJob::Kind::HoldStill:
            return "Holds still";
        case ArmJob::Kind::Sliders:
            return "Sliders";
        case ArmJob::Kind::Recording:
            return job.recording;
    }
}

namespace {

void drawArmsAtWork(Column& column, PageContext& context) {
    const double kEdge = 10;
    Ui& ui = column.ui;
    ArmInHand& hand = context.sceneControls.hand;
    ScenePhysics& physics = context.sceneControls.physics;
    SceneEditor& editor = context.sceneControls.editor;
    std::vector<const Part*> robots;
    for (const Part& part : editor.layout().parts) {
        if (part.robot) robots.push_back(&part);
    }
    const bool someHaveJobs = std::any_of(robots.begin(), robots.end(), [](const Part* robot) { return robot->job.kind != ArmJob::Kind::HoldStill; });
    if (robots.size() < 2 && !someHaveJobs) return;
    std::optional<int> picked;
    for (const Part* const robot : robots) {
        const bool isChosen = robot == hand.chosen();
        const std::string job = ui.shortenedTo(column.width / 2 - kEdge, jobWords(robot->job), theme::smallTextSize);
        const double nameWidth = column.width - ui.textWidth(job, theme::smallTextSize) - 2 * kEdge;
        if (ui.row(column.left, column.y, column.width, kRowHeight, robot->name, isChosen, true, nameWidth)) picked = robot->id;
        ui.textEndingAt(column.left + column.width - kEdge, column.y, kRowHeight, job, theme::smallTextSize,
                        isChosen ? theme::onAccent : theme::dim);
        column.y += kRowHeight;
    }
    if (picked) {
        editor.select(*picked);
        hand.choose(*picked);
    }
    column.y += kGap;
    const bool isRunning = editor.allIsLocked();
    if (column.wideButton(isRunning ? "Reset" : "Play the arms", isRunning ? ButtonKind::Stop : ButtonKind::Main,
                          isRunning || (someHaveJobs && !editor.isBusy()))) {
        editor.editsEnded();
        editor.notice = {};
        if (isRunning) {
            physics.reset();
        } else {
            beginJobs(context);
        }
    }
    column.sectionGap();
}

std::string whyItIsNotYours(const Part& robot, const ArmJobs& jobs) {
    if (jobs.isPlaying(robot.id)) return "It plays " + robot.job.recording + ".";
    return "It holds still until you reset. To move it meanwhile, give it the job Sliders on the Home page first.";
}

}

void drawGrabButton(Column& column, PageContext& context, bool alsoWithoutThing) {
    const double kRoomBeside = 24;
    Grabber& grabber = context.sceneControls.grabber;
    const SceneEditor& editor = context.sceneControls.editor;
    const Part* const held = grabber.thingHeld();
    const Part* const wanted = grabber.thingWanted();
    const bool isShown = grabber.isAtWork() || held || wanted || alsoWithoutThing;
    if (!context.sceneControls.hand.chosen() || !isShown) return;
    const auto isPressed = [&](const std::string& words, ButtonKind kind, bool enabled, const char* nameInTests) {
        const std::string shown = column.ui.shortenedTo(column.width - kRoomBeside, words, theme::textSize);
        const bool pressed = column.ui.button(column.left, column.y, column.width, kButtonHeight, nameInTests, {kind, enabled, theme::textSize, shown.c_str()});
        column.y += kButtonHeight;
        return pressed;
    };
    if (grabber.isAtWork()) {
        if (isPressed("Stop", ButtonKind::Stop, true, "Stop grabbing")) grabber.stop();
    } else if (held) {
        if (isPressed("Let go of " + held->name, ButtonKind::Main, true, "Let go")) grabber.letGo();
    } else {
        const std::string whyNot = wanted ? grabber.whyNot(context.menu.driveRealArm) : "To grab a thing, click it on the Home page first.";
        const bool canBegin = context.sceneControls.physics.isOn() || !editor.isBusy();
        if (isPressed(wanted ? "Grab " + wanted->name : "Grab", ButtonKind::Plain, whyNot.empty() && canBegin, "Grab")) {
            beginJobs(context);
            grabber.grab(*wanted);
        }
        if (!whyNot.empty()) {
            column.y += kGap;
            column.note(whyNot);
        }
    }
    column.sectionGap();
}

void drawArmPage(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    ArmInHand& hand = context.sceneControls.hand;
    const ArmJobs& jobs = context.sceneControls.physics.jobs;
    if (const Part* const robot = hand.chosen(); robot && !robot->followsArm) {
        column.title(robot->name);
        offerArmIfMissing(column, context);
        drawArmsAtWork(column, context);
        if (const Part* const now = hand.chosen(); now->followsArm) return;
        drawServos(column, context);
        drawGrabButton(column, context, true);
        if (!hand.slidersUsable()) column.note(whyItIsNotYours(*hand.chosen(), jobs));
        drawTargetReadout(column, context.target);
        if (const Part* const follower = context.sceneControls.editor.layout().arm()) {
            column.note("Only " + follower->name + " can follow or move the real arm.");
        }
        return;
    }
    const bool followsLiveArm = session.source == Source::LiveArm;
    const bool hasArm = session.hasArm();
    const bool usable = hasArm && !mustBeFinishedFirst(currentTask(menu, session));
    const ButtonLook look{followsLiveArm ? ButtonKind::Stop : ButtonKind::Plain, usable};
    if (column.titleWithButton(hasArm ? hand.chosen()->name : "SO-101", followsLiveArm ? "Stop following" : "Follow live arm", look)) {
        if (followsLiveArm) {
            session.stop();
        } else {
            session.start(Source::LiveArm);
        }
    }
    offerArmIfMissing(column, context);
    drawArmsAtWork(column, context);
    const Part* const now = hand.chosen();
    if (now && !now->followsArm) return;
    if (now) drawServos(column, context);
    drawGrabButton(column, context, true);
    if (now && jobs.isPlaying(now->id)) column.note(whyItIsNotYours(*now, jobs));
    drawTargetReadout(column, context.target);
    if (session.slidersMoveScreenArm() || session.motorsOn()) return;
    const bool idle = hasArm && session.source == Source::None;
    column.ui.toggle(column.left, column.y, column.width, "Move the real arm", menu.driveRealArm, idle);
    column.y += kToggleHeight + 8;
    if (!column.tallButton("Edit servos / move gripper", {ButtonKind::Plain, usable})) return;
    if (menu.driveRealArm) {
        menu.page = Page::ConfirmDriveArm;
    } else {
        session.start(Source::PoseOnScreen);
    }
}

void drawRecordingsPage(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    const Task task = currentTask(menu, session);
    if (task == Task::RecordingPage) {
        drawRecordingPage(column, context);
        return;
    }
    if (mustBeFinishedFirst(task)) {
        column.title(session.countingDown() ? session.recording.name : session.recordingName);
        if (task != Task::SlidersOnScreen) return;
        context.sceneControls.hand.chooseFollower();
        drawServos(column, context);
        drawTargetReadout(column, context.target);
        return;
    }
    WorldPlayer& player = context.sceneControls.player;
    const bool isWorldInUse = player.isRecording() || player.isShown();
    if (column.titleWithButton("Recordings", "+ New recording", {ButtonKind::Plain, session.hasArm() && !isWorldInUse})) {
        menu.nameField = context.recordings.nextTakeName();
        menu.page = Page::NewRecording;
        session.notice = {};
    }
    offerArmIfMissing(column, context);
    if (!player.isRecording()) {
        const std::string whyNot = player.whyNotRecord();
        if (column.wideButton("Record the world", ButtonKind::Main, whyNot.empty())) recordTheWorld(context);
        column.note(whyNot.empty() ? "All arms and things, on screen only. Physics begins with it." : whyNot);
        column.sectionGap();
    }
    const std::string& world = context.sceneControls.editor.sceneName();
    column.caption(world.empty() ? "Of this world, which is not saved yet" : "Of the world " + world);
    drawRecordingList(column, context);
    drawThoseOfNoWorld(column, context);
}

void drawViewPage(Column& column, PageContext& context) {
    const ViewPreset presets[] = {ViewPreset::Home, ViewPreset::Front, ViewPreset::Side, ViewPreset::Top};
    const int kWrist = 4;
    const double kSectionGapAfterChoice = kSectionGap - kGap;
    SceneControls& sceneControls = context.sceneControls;
    column.title("View");
    column.caption("Camera");
    const bool hasWrist = sceneControls.hand.chosen();
    const int picked = column.choice({"Home (1)", "Front (2)", "Side (3)", "Top (4)", "Wrist (5)"},
                                     sceneControls.camera.looksFromWrist() ? kWrist : -1, true, hasWrist ? -1 : kWrist);
    if (!hasWrist) column.note(kNoWristWords);
    if (picked == kWrist) {
        sceneControls.lookFromWrist();
    } else if (picked >= 0) {
        sceneControls.goToPreset(presets[picked]);
    }
    column.y += kSectionGapAfterChoice;

    column.caption("Style");
    drawStyleChoice(column, sceneControls, context.frame.frameStart);
    column.y += kSectionGapAfterChoice;

    column.caption("Light");
    drawLightChoice(column, sceneControls.lightRig);
    column.y += kSectionGapAfterChoice;

    column.caption("Save");
    const double half = (column.width - kGap) / 2;
    const bool filming = sceneControls.captures.video.filming();
    if (column.ui.button(column.left, column.y, half, kTallButtonHeight, "Picture (P)",
                         {ButtonKind::Plain, true, theme::bigTextSize})) {
        sceneControls.captures.pictureRequest = PictureRequest::ViewOnly;
    }
    if (column.ui.button(column.left + half + kGap, column.y, half, kTallButtonHeight,
                         filming ? "Stop video (V)" : "Video (V)",
                         {filming ? ButtonKind::Stop : ButtonKind::Plain, true, theme::bigTextSize})) {
        sceneControls.captures.videoToggleRequested = true;
    }
    column.y += kTallButtonHeight + kSectionGap;

    column.ui.toggle(column.left, column.y, column.width, "Show touches", sceneControls.touches.wanted);
    column.y += kToggleHeight;
    if (sceneControls.touches.wanted) drawTouchKey(column, sceneControls.physics.isOn());
}

void drawKeysPage(Column& column, PageContext&) {
    struct KeyHelp {
        const char* key;
        const char* action;
    };
    const KeyHelp keys[] = {{"W A S D", "Move the camera"},       {"Shift", "Hold it to move twice as fast"},
                            {"Drag", "Look, or move an object"},  {"1", "Home view"},
                            {"2", "Front view"},                  {"3", "Side view"},
                            {"4", "Top view"},                    {"5", "Wrist view, then the next arm's"},
                            {"G", "10 cm grid on the picked object"},
                            {"R", "Turn a new object by 90°"},    {"Space", "Play or pause"},
                            {"Tab", "Hide or show the menu"},
                            {"Shift P", "Save the whole window"}, {"Cmd Z", "Undo"},
                            {"Cmd S", "Save the world"},          {"Delete", "Delete the picked object"},
                            {"Esc", "Let go, or say no to a question"}};
    const double kLineHeight = 20;
    const double kActionLeft = 78;
    Ui& ui = column.ui;
    column.title("Keys");
    for (const KeyHelp& help : keys) {
        ui.textInRow(column.left, column.y, kLineHeight, help.key, theme::textSize, theme::ink);
        ui.textInRow(column.left + kActionLeft, column.y, kLineHeight, help.action, theme::textSize, theme::dim);
        column.y += kLineHeight + 9;
    }
}
