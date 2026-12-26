#include "menu_pages.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <system_error>

namespace {

const double kButtonHeight = 28;
const double kParagraphLineHeight = 1.35;
const size_t kMostRows = 14;
const double kLowSupplyVolts = 4.2;
const int kNewNameField = 1;
const int kRenameField = 2;
const int kPlaybackBar = 100;

double halfWidth(const Column& column) {
    return (column.width - kGap) / 2;
}

Notice nameTakenNotice(const std::string& name) {
    return {"There is already a recording called " + name + ". Pick another name.", true};
}

void drawSupply(Column& column, const MotorRun& motors) {
    Ui& ui = column.ui;
    ui.textInRow(column.left, column.y, 20, "Supply", 12, theme::label);
    if (motors.supplyVolts > 0) {
        char present[32];
        char lowest[48];
        std::snprintf(present, sizeof present, "%.1f V", motors.supplyVolts);
        std::snprintf(lowest, sizeof lowest, "lowest %.1f V", motors.lowestSupplyVolts);
        const Color presentColor = motors.supplyVolts < kLowSupplyVolts ? theme::warning : theme::strong;
        const Color lowestColor = motors.lowestSupplyVolts < kLowSupplyVolts ? theme::warning : theme::faint;
        const double lowestLeft = column.left + column.width - ui.textWidth(lowest, 12);
        ui.textInRow(column.left + kValueLeft, column.y, 20, present, 12, presentColor);
        ui.textInRow(lowestLeft, column.y, 20, lowest, 12, lowestColor);
    } else {
        ui.textInRow(column.left + kValueLeft, column.y, 20, "-", 12, theme::faint);
    }
    column.y += 28;
}

void drawSliders(Column& column, ArmSession& session) {
    const char* const labels[kJointCount] = {"Shoulder pan", "Shoulder lift", "Elbow",
                                             "Wrist flex",   "Wrist roll",    "Gripper"};
    Sliders& sliders = session.sliders;
    column.heading("Servos");
    bool moved = false;
    for (int k = 0; k < kJointCount; ++k) {
        const double range = sliders.high[k] - sliders.low[k];
        double fraction = (sliders.goal[k] - sliders.low[k]) / range;
        char value[32];
        const bool isGripper = k == kGripper;
        if (isGripper) {
            std::snprintf(value, sizeof value, "%.0f%%", sliders.goal[k] * 100);
        } else {
            std::snprintf(value, sizeof value, "%+.0f deg", sliders.goal[k] / kRadiansPerDegree);
        }
        if (column.ui.slider(k, column.left, column.y, column.width, labels[k], value, fraction)) {
            sliders.goal[k] = sliders.low[k] + fraction * range;
            moved = true;
        }
        column.y += 27;
    }
    if (moved && session.source == Source::DriveArm) session.sendPose(sliders.goal);
    column.y += 8;
}

void drawTargetReadout(Column& column, const GripperTarget& target) {
    if (!target.shown) return;
    Ui& ui = column.ui;
    const double valueLeft = column.left + 72;
    const bool outOfReach = target.missDistance > kReachTolerance;
    char position[64];
    char reach[48] = "on target";
    std::snprintf(position, sizeof position, "x %.1f  y %.1f  z %.1f cm", target.position.x * 100,
                  target.position.y * 100, target.position.z * 100);
    if (outOfReach) std::snprintf(reach, sizeof reach, "%.1f cm out of reach", target.missDistance * 100);
    column.heading("Gripper target");
    ui.textInRow(column.left, column.y, 20, "Position", 12, theme::label);
    ui.textInRow(valueLeft, column.y, 20, position, 12, theme::strong);
    ui.textInRow(column.left, column.y + 22, 20, "Reach", 12, theme::label);
    ui.textInRow(valueLeft, column.y + 22, 20, reach, 12, outOfReach ? theme::warning : theme::strong);
    column.y += 48;
    const std::string help =
        "Drag the orange ball at the gripper in the 3D view: the arm works out its own joint angles (inverse "
        "kinematics). Scroll while dragging to push it away or pull it nearer.";
    column.y += ui.drawParagraph(column.left, column.y, column.width, help, 11.5, theme::label) + 12;
}

void drawMotorControls(Column& column, TaskDetail detail, ArmSession& session, const GripperTarget& target) {
    if (session.returnToRest != ReturnToRest::NotAsked) return;
    if (session.source == Source::PlayOnArm) {
        if (column.wideButton("Stop: back to rest", true)) session.sendRealArmToRest();
        return;
    }
    if (!session.sliders.ready) return;
    if (detail == TaskDetail::Full) {
        drawSliders(column, session);
        drawTargetReadout(column, target);
    }
    if (column.wideButton("Done", true)) session.sendRealArmToRest();
}

void drawMotorQuestion(Column& column, MenuState& menu, ArmSession& session) {
    const bool driving = menu.page == Page::ConfirmDriveArm;
    const Page pageAfterwards = driving ? Page::Main : Page::SelectedRecording;
    if (column.wideButton(driving ? "Switch the motors on" : "Switch the motors on and play", true)) {
        menu.page = pageAfterwards;
        if (driving) {
            session.start(Source::DriveArm);
        } else {
            session.start(Source::PlayOnArm, menu.selectedRecording);
        }
    }
    if (column.wideButton("Cancel")) menu.page = pageAfterwards;
}

void deleteSelectedRecording(MenuState& menu, ArmSession& session, RecordingList& recordings) {
    if (playingSelectedRecording(menu, session)) session.stop();
    std::error_code error;
    std::filesystem::remove(recordings.pathOf(menu.selectedRecording), error);
    if (error) {
        session.notice = {"Could not delete " + menu.selectedRecording + ": " + error.message(), true};
    } else {
        session.notice = {"Deleted " + menu.selectedRecording + ".", false};
    }
    recordings.rescanNextFrame();
    menu.page = Page::Main;
}

void drawDeleteQuestion(Column& column, bool enterPressed, MenuState& menu, ArmSession& session,
                        RecordingList& recordings) {
    if (column.wideButton("Delete", true) || enterPressed) deleteSelectedRecording(menu, session, recordings);
    if (column.wideButton("Cancel")) menu.page = Page::SelectedRecording;
}

void drawScreenArmControls(Column& column, bool spacePressed, TaskDetail detail, ArmSession& session,
                           const GripperTarget& target) {
    if (session.returnToRest != ReturnToRest::NotAsked) return;
    if (detail == TaskDetail::Full) {
        if (session.sliders.ready) drawSliders(column, session);
        drawTargetReadout(column, target);
    }
    const bool recording = session.source == Source::RecordWithSliders;
    const bool finish = column.wideButton(recording ? "Stop and save (Space)" : "Done", true);
    if (finish || (recording && spacePressed)) session.sendScreenArmToRest();
}

void startNewRecording(const std::string& name, double frameStart, MenuState& menu, ArmSession& session,
                       const RecordingList& recordings) {
    if (name.empty()) {
        session.notice = {"Give the recording a name first.", true};
        return;
    }
    if (recordings.fileExists(name)) {
        session.notice = nameTakenNotice(name);
        return;
    }
    menu.page = Page::Main;
    if (menu.recordFromRealArm) {
        session.startHandRecording(name, frameStart);
    } else {
        session.startSliderRecording(name, frameStart);
    }
}

void drawNewRecordingPage(Column& column, double frameStart, MenuState& menu, ArmSession& session,
                          const RecordingList& recordings) {
    Ui& ui = column.ui;
    ui.textInRow(column.left, column.y, 28, "Name", 12.5, theme::label);
    const FieldResult nameResult = ui.textField(kNewNameField, column.left + kValueLeft, column.y,
                                                column.width - kValueLeft, menu.nameField, kLongestName);
    column.y += 36;
    ui.toggle(column.left, column.y, column.width, "Use the real arm", menu.recordFromRealArm);
    column.y += 28;
    const char* const howToMove = menu.recordFromRealArm ? "Move the arm by hand. Its motors stay off."
                                                         : "Move sliders on screen. The real arm is not touched.";
    ui.drawParagraph(column.left, column.y, column.width, howToMove, 11.5, theme::label);
    column.y += 2 * 11.5 * kParagraphLineHeight + 8;
    if (column.wideButton("Start", true) || nameResult == FieldResult::Accepted) {
        startNewRecording(trimSpaces(menu.nameField), frameStart, menu, session, recordings);
    }
}

void renameSelectedRecording(const std::string& name, MenuState& menu, ArmSession& session,
                             RecordingList& recordings) {
    std::error_code error;
    std::filesystem::rename(recordings.pathOf(menu.selectedRecording), recordings.pathOf(name), error);
    if (error) {
        session.notice = {"Could not rename " + menu.selectedRecording + ": " + error.message(), true};
    } else {
        session.notice = {"Renamed " + menu.selectedRecording + " to " + name + ".", false};
        menu.selectedRecording = name;
    }
    menu.nameField = menu.selectedRecording;
    recordings.rescanNextFrame();
}

void drawNameField(Column& column, MenuState& menu, ArmSession& session, RecordingList& recordings) {
    const FieldResult nameResult = column.ui.textField(kRenameField, column.left + kValueLeft, column.y,
                                                       column.width - kValueLeft, menu.nameField, kLongestName);
    column.y += 34;
    const std::string name = trimSpaces(menu.nameField);
    menu.renaming = column.ui.typingIn(kRenameField) || name != menu.selectedRecording;
    bool save = nameResult == FieldResult::Accepted;
    bool cancel = nameResult == FieldResult::Cancelled;
    if (menu.renaming) {
        const ButtonPair saveOrCancel = column.buttonPair("Save name", "Cancel", true);
        save = save || saveOrCancel.leftPressed;
        cancel = cancel || saveOrCancel.rightPressed;
    }

    if (cancel || (save && name == menu.selectedRecording)) {
        menu.nameField = menu.selectedRecording;
    } else if (save && name.empty()) {
        session.notice = {"A recording needs a name.", true};
    } else if (save && recordings.fileExists(name)) {
        session.notice = nameTakenNotice(name);
    } else if (save) {
        renameSelectedRecording(name, menu, session, recordings);
    }
}

void drawPlayer(Column& column, double frameStart, ArmSession& session) {
    Ui& ui = column.ui;
    const Playback& playback = session.playback;
    const bool lengthKnown = playback.totalSeconds > 0;
    double fraction = lengthKnown ? std::min(playback.positionSeconds / playback.totalSeconds, 1.0) : 0;
    if (ui.progressBar(kPlaybackBar, column.left, column.y, column.width, fraction, lengthKnown)) {
        session.seekTo(fraction * playback.totalSeconds, frameStart);
    }
    column.y += 16;
    const std::string total = minutesAndSeconds(playback.totalSeconds);
    const double totalLeft = column.left + column.width - ui.textWidth(total, 11.5);
    ui.text(column.left, column.y, minutesAndSeconds(playback.positionSeconds), 11.5, theme::label);
    ui.text(totalLeft, column.y, total, 11.5, theme::label);
    column.y += 22;
    const ButtonPair pauseOrStop = column.buttonPair(playback.paused ? "Resume" : "Pause", "Stop", true);
    if (pauseOrStop.leftPressed) session.togglePause();
    if (pauseOrStop.rightPressed) session.stop();
}

void drawSpeedAndLoop(Column& column, const MenuState& menu, ArmSession& session) {
    Ui& ui = column.ui;
    Playback& playback = session.playback;
    const double speeds[4] = {0.25, 0.5, 1, 2};
    const std::vector<std::string> labels = {"0.25x", "0.5x", "1x", "2x"};
    column.y += 4;
    ui.textInRow(column.left, column.y, 26, "Speed", 12.5, theme::label);
    const int current = static_cast<int>(std::find(speeds, speeds + 4, playback.speed) - speeds);
    const int picked =
        ui.segmentedChoice(column.left + kValueLeft, column.y, column.width - kValueLeft, 26, labels, current);
    if (picked >= 0 && playback.speed != speeds[picked]) {
        playback.speed = speeds[picked];
        const std::string command = "speed " + std::to_string(playback.speed) + "\n";
        if (playingSelectedRecording(menu, session)) session.armScript.send(command);
    }
    column.y += 32;
    const bool loopChanged = ui.toggle(column.left, column.y, column.width, "Loop", playback.loop);
    if (loopChanged && playingSelectedRecording(menu, session)) {
        session.armScript.send(playback.loop ? "loop 1\n" : "loop 0\n");
    }
    column.y += 30;
}

void drawSelectedRecordingPage(Column& column, double frameStart, MenuState& menu, ArmSession& session,
                               RecordingList& recordings) {
    Ui& ui = column.ui;
    ui.textInRow(column.left, column.y, 28, "Name", 12.5, theme::label);
    const bool idle = session.source == Source::None;
    if (idle) {
        drawNameField(column, menu, session, recordings);
    } else {
        ui.textInRow(column.left + kValueLeft, column.y, 28, menu.selectedRecording, 13, theme::strong);
        column.y += 34;
    }
    ui.textInRow(column.left, column.y, 24, "Length", 12.5, theme::label);
    ui.textInRow(column.left + kValueLeft, column.y, 24, recordings.lengthOf(menu.selectedRecording), 12.5,
                 theme::text);
    column.y += 28;
    ui.toggle(column.left, column.y, column.width, "Move the real arm", menu.playOnRealArm, idle);
    column.y += 32;
    if (playingSelectedRecording(menu, session)) {
        drawPlayer(column, frameStart, session);
    } else if (column.wideButton("Play", true)) {
        playSelectedRecording(menu, session);
    }
    if (playingSelectedRecording(menu, session) || !menu.playOnRealArm) drawSpeedAndLoop(column, menu, session);
    const bool idleAfterButtons = session.source == Source::None;
    if (idleAfterButtons && !menu.renaming) {
        column.y += 6;
        const ButtonPair renameOrDelete = column.buttonPair("Rename", "Delete");
        if (renameOrDelete.leftPressed) {
            session.notice = {};
            ui.focus(kRenameField);
        }
        if (renameOrDelete.rightPressed) menu.page = Page::ConfirmDelete;
    }
}

void drawRecordingPage(Column& column, double frameStart, MenuState& menu, ArmSession& session,
                       RecordingList& recordings) {
    if (column.ui.button(column.left, column.y, 62, 24, "< Back", false)) menu.page = Page::Main;
    const bool isNew = menu.page != Page::SelectedRecording;
    column.ui.heading(column.left + 74, column.y, 24, isNew ? "New recording" : "Recording");
    column.y += 34;
    if (isNew) {
        drawNewRecordingPage(column, frameStart, menu, session, recordings);
    } else {
        drawSelectedRecordingPage(column, frameStart, menu, session, recordings);
    }
}

void drawRecordingRow(Ui& ui, double left, double top, double width, const std::string& name,
                      const std::string& length, bool playing, MenuState& menu) {
    const Color ink = playing ? theme::onAccent : theme::faint;
    if (ui.row(left, top, width, kRowHeight, name, playing)) {
        menu.selectedRecording = name;
        menu.nameField = name;
        menu.renaming = false;
        menu.page = Page::SelectedRecording;
    }
    ui.icon(Icon::Right, left + width - 11, top + kRowHeight / 2, 10, ink);
    ui.textInRow(left + width - 24 - ui.textWidth(length, 12), top, kRowHeight, length, 12, ink);
}

void scrollList(ListScroll& scroll, size_t hiddenRows) {
    const int notches = static_cast<int>(scroll.notches);
    scroll.notches -= notches;
    const long wanted = static_cast<long>(scroll.firstVisibleRow) - notches;
    scroll.firstVisibleRow = std::max(0L, std::min(static_cast<long>(hiddenRows), wanted));
}

void drawRecordingList(Column& column, MenuState& menu, const ArmSession& session, const RecordingList& recordings,
                       double& wheelNotches) {
    const VisibleRows rows =
        beginList(column, menu.recordingScroll, recordings.names.size(), kMostRows, wheelNotches);
    for (size_t i = 0; i < rows.count; ++i) {
        const std::string& name = recordings.names[rows.first + i];
        const bool playing = session.source == Source::PlayOnScreen && session.recordingName == name;
        drawRecordingRow(column.ui, column.left + 2, rows.top + i * kRowHeight, rows.width, name,
                         recordings.lengthOf(name), playing, menu);
    }
}

void drawStyleChoice(Column& column, SceneControls& sceneControls, double frameStart) {
    const std::vector<StyleEntry> styles = allStyles();
    std::vector<std::string> labels;
    int current = 0;
    for (const StyleEntry& style : styles) {
        if (sceneControls.renderer.style() == style.name) current = static_cast<int>(labels.size());
        labels.push_back(style.label);
    }
    const int picked =
        column.ui.segmentedChoice(column.left, column.y, column.width, kSmallButtonHeight, labels, current);
    if (picked < 0 || picked == current) return;
    std::string error;
    if (!sceneControls.renderer.setStyle(styles[picked].name, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        sceneControls.toast = {std::string("Could not switch to ") + styles[picked].label, frameStart + kToastSeconds};
    }
}

}

bool Column::wideButton(const std::string& label, bool primary) {
    const bool pressed = ui.button(left, y, width, kButtonHeight, label, primary);
    y += kButtonHeight + kGap;
    return pressed;
}

ButtonPair Column::buttonPair(const std::string& leftLabel, const std::string& rightLabel, bool leftPrimary) {
    const double half = halfWidth(*this);
    ButtonPair pair;
    pair.leftPressed = ui.button(left, y, half, kButtonHeight, leftLabel, leftPrimary);
    pair.rightPressed = ui.button(left + half + kGap, y, half, kButtonHeight, rightLabel, false);
    y += kButtonHeight + kGap;
    return pair;
}

void Column::heading(const std::string& label) {
    ui.heading(left, y, 24, label);
    y += 28;
}

void Column::caption(const std::string& label) {
    ui.caption(left, y, label);
    y += 19;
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
    const double height = std::max<size_t>(rows, 1) * kRowHeight + 4;
    ui.rect(column.left, top, column.width, height, theme::field, 4);
    if (hiddenRows && ui.hovering(column.left, top, column.width, height)) {
        scroll.notches += wheelNotches;
        wheelNotches = 0;
    }
    scrollList(scroll, hiddenRows);

    if (rowCount == 0) ui.textInRow(column.left + 12, top + 2, kRowHeight, "None yet", 12.5, theme::faint);
    if (hiddenRows) {
        const double barHeight = height - 8;
        const double thumbHeight = barHeight * mostRows / rowCount;
        const double thumbTop = top + 4 + (barHeight - thumbHeight) * scroll.firstVisibleRow / hiddenRows;
        ui.rect(column.left + column.width - 7, thumbTop, 4, thumbHeight, theme::faint, 2);
    }
    column.y += height + 8;
    const double scrollBarRoom = hiddenRows ? 8 : 0;
    return {scroll.firstVisibleRow, rows, top + 2, column.width - 4 - scrollBarRoom};
}

void drawStatusBox(Column& column, const Notice& status, const ArmSession& session, bool running) {
    Ui& ui = column.ui;
    const double lineHeight = 12.5 * kParagraphLineHeight;
    const double textWidth = column.width - 38;
    const double textHeight = ui.paragraphHeight(textWidth, status.text, 12.5);
    const double boxHeight = std::max(2 * lineHeight, textHeight) + 16;
    const double textTop = column.y + (boxHeight - textHeight) / 2;
    Color light = running ? theme::accent : theme::faint;
    if (status.isWarning) light = theme::warning;
    ui.rect(column.left, column.y, column.width, boxHeight, theme::field, 4);
    ui.rect(column.left + 12, textTop + lineHeight / 2 - 3, 7, 7, light, 3.5);
    ui.drawParagraph(column.left + 27, textTop, textWidth, status.text, 12.5,
                     status.isWarning ? theme::warning : theme::text);
    column.y += boxHeight + 10;
    if (session.motorsOn()) drawSupply(column, session.motors);
}

void drawTask(Column& column, const MenuFrame& frame, TaskDetail detail, MenuState& menu, ArmSession& session,
              RecordingList& recordings, SceneControls& sceneControls, const GripperTarget& target) {
    switch (currentTask(menu, session)) {
        case Task::None:
            break;
        case Task::ConfirmLeaving:
            drawLeavingQuestion(column, menu, sceneControls);
            break;
        case Task::MotorsOn:
            drawMotorControls(column, detail, session, target);
            break;
        case Task::ConfirmMotors:
            drawMotorQuestion(column, menu, session);
            break;
        case Task::ConfirmDelete:
            drawDeleteQuestion(column, frame.keys.enter, menu, session, recordings);
            break;
        case Task::Countdown:
            if (column.wideButton("Cancel")) session.cancelCountdown();
            break;
        case Task::RecordByHand:
            if (column.wideButton("Stop and save (Space)", true) || frame.keys.space) session.armScript.stop();
            break;
        case Task::SlidersOnScreen:
            drawScreenArmControls(column, frame.keys.space, detail, session, target);
            break;
        case Task::RecordingPage:
            drawRecordingPage(column, frame.frameStart, menu, session, recordings);
            break;
    }
}

void drawArmPage(Column& column, MenuState& menu, ArmSession& session) {
    const bool followingLiveArm = session.source == Source::LiveArm;
    if (column.wideButton("Live arm", followingLiveArm) && !followingLiveArm) session.start(Source::LiveArm);
    if (column.wideButton("Edit servos / move gripper")) {
        if (menu.driveRealArm) {
            menu.page = Page::ConfirmDriveArm;
        } else {
            session.start(Source::PoseOnScreen);
        }
    }
    const bool idle = session.source == Source::None;
    column.ui.toggle(column.left, column.y, column.width, "Move the real arm", menu.driveRealArm, idle);
    column.y += 30;
}

void drawRecordingsPage(Column& column, MenuState& menu, ArmSession& session, const RecordingList& recordings,
                        double& wheelNotches) {
    if (column.wideButton("+ New recording")) {
        menu.nameField = recordings.nextTakeName();
        menu.page = Page::NewRecording;
        session.notice = {};
    }
    drawRecordingList(column, menu, session, recordings, wheelNotches);
}

void drawViewPage(Column& column, SceneControls& sceneControls, double frameStart) {
    struct ViewButton {
        ViewPreset preset;
        const char* label;
    };
    const ViewButton buttons[] = {
        {ViewPreset::Home, "Home (R)"},
        {ViewPreset::Front, "Front (1)"},
        {ViewPreset::Side, "Side (2)"},
        {ViewPreset::Top, "Top (3)"},
    };
    column.caption("Camera");
    const double buttonWidth = (column.width - 3 * 4) / 4;
    double buttonLeft = column.left;
    for (const ViewButton& button : buttons) {
        if (column.ui.button(buttonLeft, column.y, buttonWidth, kSmallButtonHeight, button.label, false)) {
            sceneControls.goToPreset(button.preset);
        }
        buttonLeft += buttonWidth + 4;
    }
    column.y += kSmallButtonHeight + 10;

    column.caption("Style");
    drawStyleChoice(column, sceneControls, frameStart);
    column.y += kSmallButtonHeight + 4;
    column.ui.toggle(column.left, column.y, column.width, "10 cm grid on the table (G)", sceneControls.tableGrid);
    column.y += 24 + 10;

    column.caption("Save");
    const double half = halfWidth(column);
    const double videoLeft = column.left + half + kGap;
    const bool filming = sceneControls.captures.video.filming();
    if (column.ui.button(column.left, column.y, half, kSmallButtonHeight, "Picture (P)", false)) {
        sceneControls.captures.pictureRequest = PictureRequest::ViewOnly;
    }
    const char* const videoLabel = filming ? "Stop video (V)" : "Video (V)";
    if (column.ui.button(videoLeft, column.y, half, kSmallButtonHeight, videoLabel, filming)) {
        sceneControls.captures.videoToggleRequested = true;
    }
    column.y += kSmallButtonHeight + 8;
}

void drawKeysPage(Column& column) {
    struct KeyHelp {
        const char* key;
        const char* action;
    };
    const KeyHelp keys[] = {{"W A S D", "Move the camera"},   {"Drag", "Look, or move a thing"},
                            {"Space", "Play or pause"},       {"Tab", "Hide or show the menu"},
                            {"Shift P", "Save the whole window"}, {"Cmd Z", "Undo in the scene"},
                            {"Delete", "Delete the picked part"}, {"Esc", "Quit"}};
    Ui& ui = column.ui;
    for (const KeyHelp& help : keys) {
        const double keyWidth = ui.textWidth(help.key, 11.5) + 14;
        ui.rect(column.left, column.y + 2, keyWidth, 20, theme::field, 4);
        ui.textInRow(column.left + 7, column.y + 2, 20, help.key, 11.5, theme::text);
        ui.textInRow(column.left + 78, column.y + 2, 20, help.action, 12, theme::label);
        column.y += 25;
    }
    column.y += 4;
}
