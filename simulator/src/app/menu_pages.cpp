#include "menu_pages.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

#include "../styles/studio/light_rig.h"
#include "home_page.h"
#include "lens_pictures.h"
#include "playing.h"

namespace {

const double kLowSupplyVolts = 4.2;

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

double topAwayFromPress(double usualTop, double highestTop, double lowestTop, double pressY) {
    const double clearance = std::clamp((lowestTop - highestTop - kButtonHeight) / 2, kGap, kButtonHeight);
    const double above = pressY - kButtonHeight - clearance;
    const double below = pressY + clearance;
    const double top = std::max(highestTop, std::min(usualTop, lowestTop));
    const bool isAwayAlready = top <= above || top >= below;
    if (isAwayAlready) return top;
    return below <= lowestTop || above < highestTop ? below : above;
}

void drawMotorQuestion(Column& column, PageContext& context) {
    const double kUsualGap = 64;
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    SceneEditor& editor = context.sceneControls.editor;
    const bool driving = menu.page == Page::ConfirmDriveArm;
    column.y = menu.motorQuestionTop = std::max(menu.motorQuestionTop, column.y);
    if (column.tallButton("Cancel", {ButtonKind::Main, true, theme::bigTextSize, "Cancel (Esc)"})) menu.page = Page::Main;
    const double lowestTop = context.frame.view.height - kButtonHeight - kSectionGap;
    column.y = topAwayFromPress(column.y - kGap + kUsualGap, column.y, lowestTop, menu.motorQuestionPressY);
    const char* const action = driving ? "Switch the motors on" : "Switch the motors on and play";
    if (!column.wideButton(action, ButtonKind::Plain, !editor.waitingToSave())) return;
    menu.page = Page::Main;
    if (const Part* const arm = editor.layout().arm()) editor.select(arm->id);
    if (driving) {
        session.start(Source::DriveArm);
    } else {
        session.start(Source::PlayOnArm, menu.checkedRecording->recordingFile);
    }
}

void scrollList(ListScroll& scroll, size_t hiddenRows) {
    const int notches = static_cast<int>(scroll.notches);
    scroll.notches -= notches;
    const long wanted = static_cast<long>(scroll.firstVisibleRow) - notches;
    scroll.firstVisibleRow = std::max(0L, std::min(static_cast<long>(hiddenRows), wanted));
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

void drawTaskButtons(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    switch (currentTask(menu, session)) {
        case Task::ConfirmLeaving:
            return drawLeavingQuestion(column, context);
        case Task::MotorsOn:
            if (session.returnToRest != ReturnToRest::NotAsked) return;
            if (session.motors.waitForAHand) {
                if (column.tallButton("Stop", {ButtonKind::Stop, true, theme::bigTextSize, "Stop (Esc)"})) session.sendRealArmToRest();
                return;
            }
            if (column.tallButton("Stop: back to rest", {ButtonKind::Stop, true, theme::bigTextSize, "Stop: back to rest (Esc)"})) session.sendRealArmToRest();
            return;
        case Task::ConfirmMotors:
            return drawMotorQuestion(column, context);
        case Task::ConfirmDelete:
            return drawDeleteRecordingQuestion(column, context);
        case Task::ConfirmDeleteWorld:
            return drawDeleteWorldQuestion(column, context);
        case Task::Countdown:
            if (column.wideButton("Cancel")) session.cancelCountdown();
            return;
        case Task::RecordByHand:
            if (column.ui.button(column.left, column.y, column.width, kButtonHeight, "Stop and save (Space)",
                                 {ButtonKind::Stop, true, theme::textSize, column.ui.editing() ? "Stop and save" : "Stop and save (Space)"}) ||
                context.frame.keys.space) {
                session.armScript.stop();
            }
            column.y += kButtonHeight + kGap;
            return;
        case Task::None:
            break;
    }
    const bool followsLiveArm = session.source == Source::LiveArm;
    if (!followsLiveArm && session.source != Source::PlayOnScreen) return;
    if (column.wideButton(followsLiveArm ? "Stop following" : "Stop", ButtonKind::Stop)) session.stop();
}

void drawPinnedOfWorld(Column& column, PageContext& context) {
    WorldPlayer& player = context.sceneControls.player;
    drawPinnedMessage(column, {context.menu.pinnedOfWorld, false});
    if (!barIsShown(context)) {
        if (player.isRecording() && column.wideButton("Stop and save the world", ButtonKind::Stop)) stopRecordingTheWorld(context.session, context.sceneControls);
        const char* const words = player.wantsFilmPicture() ? "Cancel" : "Close";
        if (player.isShown() && column.ui.button(column.left, column.y, column.width, kButtonHeight, "Close recording",
                                                {ButtonKind::Stop, true, theme::textSize, words})) {
            player.close();
        }
        if (player.isShown()) column.y += kButtonHeight + kGap;
    }
    column.y += kSectionGap - kGap;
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

void drawLightChoice(Column& column, SceneControls& controls) {
    std::vector<std::string> names;
    for (const studio::LightRig& rig : studio::lightRigs()) names.push_back(rig.name);
    const int picked = column.choice(names, controls.lightRigIndex);
    if (picked < 0) return;
    controls.lightRigIndex = picked;
    const bool hasLamp = studio::lightRigs()[picked].lampCanBeMoved;
    controls.editor.lampIsLit(hasLamp);
    if (hasLamp) controls.editor.select(SceneEditor::kLamp);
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

int Column::buttonRow(const std::vector<NamedButton>& buttons, double height) {
    const auto wordsOf = [](const NamedButton& button) { return std::string(button.look.shownInsteadOfLabel ? button.look.shownInsteadOfLabel : button.label); };
    double room = width - (buttons.size() - 1) * kGap;
    for (const NamedButton& button : buttons) room -= ui.widthWithKey(wordsOf(button), button.look.textSize);
    int pressed = -1;
    double x = left;
    for (size_t i = 0; i < buttons.size(); ++i) {
        const double w = ui.widthWithKey(wordsOf(buttons[i]), buttons[i].look.textSize) + room / buttons.size();
        if (ui.button(x, y, w, height, buttons[i].label, buttons[i].look)) pressed = static_cast<int>(i);
        x += w + kGap;
    }
    y += height + kGap;
    return pressed;
}

int Column::choice(const std::vector<std::string>& labels, int current, bool enabled, int faintButClickable) {
    const int picked = ui.segmentedChoice(left, y, width, kChoiceHeight, labels, current, enabled, faintButClickable);
    y += kChoiceHeight + kGap;
    return picked;
}

void Column::title(const std::string& label) {
    const double kHeight = 22;
    ui.title(left, y, width, kHeight, label);
    y += kHeight + kSectionGap;
}

void Column::caption(const std::string& label, const std::string& atRight) {
    const double kHeight = 20;
    ui.caption(left, y, kHeight, label);
    ui.textEndingAt(left + width, y, kHeight, atRight, theme::textSize, theme::dim);
    y += kHeight + 5;
}

void Column::fieldLabel(const std::string& label) {
    ui.textInRow(left, y, kFieldHeight, label, theme::textSize, theme::ink);
}

void Column::note(const std::string& words) {
    y += ui.drawParagraph(left, y, width, words, theme::textSize, theme::dim);
}

const char* const kServoNames[kJointCount] = {"Shoulder pan", "Shoulder lift", "Elbow",
                                              "Wrist flex",   "Wrist roll",    "Gripper"};

ServoReading servoReading(const Sliders& sliders, int joint, double value) {
    const bool isGripper = joint == kGripper;
    const double number = withoutMinusZero(std::round(isGripper ? std::max(0.0, value) * 100 : value / kRadiansPerDegree));
    char words[32];
    std::snprintf(words, sizeof words, isGripper ? "%.0f%%" : "%.0f°", number);
    const double range = sliders.high[joint] - sliders.low[joint];
    return {words, std::clamp((value - sliders.low[joint]) / range, 0.0, 1.0)};
}

void Column::searchField(int id, std::string& searchedFor, const std::string& whenEmpty) {
    const FieldResult result = ui.textField(id, left, y, width, searchedFor, kLongestName, whenEmpty);
    if (result == FieldResult::Cancelled) searchedFor.clear();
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

void openOrClose(MenuState& menu, OpenList list) {
    menu.openList = menu.openList == list ? OpenList::None : list;
}

void drawOpenList(Column& column, double left, double width, size_t rowCount,
                  const std::function<void(size_t row, double left, double top, double width)>& drawRow) {
    column.ui.rect(left, column.y, width, rowCount * kRowHeight + 2 * kListEdge, theme::field, 6);
    column.y += kListEdge;
    for (size_t row = 0; row < rowCount; ++row, column.y += kRowHeight) drawRow(row, left + kListEdge, column.y, width - 2 * kListEdge);
    column.y += kListEdge + kGap;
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
            return NameOfMoves(job.recording).recording;
    }
}

bool barIsShown(const PageContext& context) {
    return context.frame.menuOpen && context.menu.section != Section::Keys && playCanBeUsed(context.menu, context.session, context.sceneControls);
}

namespace {

void drawCameraChoice(Column& column, SceneControls& sceneControls) {
    const ViewPreset presets[] = {ViewPreset::Home, ViewPreset::Front, ViewPreset::Side, ViewPreset::Top};
    const int kWrist = 4;
    const bool hasWrist = sceneControls.hand.chosen();
    const int picked = column.choice({"Home (1)", "Front (2)", "Side (3)", "Top (4)", "Wrist (5)"},
                                     sceneControls.camera.looksFromWrist() ? kWrist : -1, true, hasWrist ? -1 : kWrist);
    if (!hasWrist) column.note(kNoWristWords);
    if (picked == kWrist) {
        sceneControls.lookFromWrist();
    } else if (picked >= 0) {
        sceneControls.goToPreset(presets[picked]);
    }
}

void drawPictureAndVideoButtons(Column& column, Captures& captures) {
    const double half = (column.width - kGap) / 2;
    const bool filming = captures.video.filming();
    if (column.ui.button(column.left, column.y, half, kTallButtonHeight, "Picture (P)",
                         {ButtonKind::Plain, true, theme::bigTextSize})) {
        captures.pictureRequest = PictureRequest::ViewOnly;
    }
    if (column.ui.button(column.left + half + kGap, column.y, half, kTallButtonHeight,
                         filming ? "Stop video (V)" : "Video (V)",
                         {filming ? ButtonKind::Stop : ButtonKind::Plain, true, theme::bigTextSize})) {
        captures.videoToggleRequested = true;
    }
    column.y += kTallButtonHeight + kSectionGap;
}

void drawLensChoice(Column& column, SceneControls& controls) {
    Captures& captures = controls.captures;
    const int picked = column.choice({"Sharp", "f/8", "f/4"}, static_cast<int>(captures.lens));
    if (picked >= 0) captures.lens = static_cast<Lens>(picked);
    const std::string whySharp = whyPictureStaysSharp(controls);
    if (captures.lens == Lens::Sharp) {
        column.note("f/8 and f/4 blur saved pictures, but only in Traced and not from the wrist.");
    } else if (!whySharp.empty()) {
        column.note(whySharp);
    } else {
        column.note("Blurred, so not quite what the window shows. The gripper is in focus, or else the middle.");
    }
    column.y += kGap;
}

std::string wordsOf(const WristCamera& camera) {
    return camera.name + (camera.isExample ? " (example)" : "");
}

void drawWristCameraChoice(Column& column, MenuState& menu, SceneControls& controls) {
    const WristCameras& cameras = controls.wristCameras;
    if (cameras.all.size() < 2 && cameras.trouble.empty()) return;
    column.y += kSectionGap;
    column.caption("Wrist camera");
    const WristCamera& chosen = controls.camera.wristCamera;
    if (column.ui.dropDown(column.left, column.y, column.width, "Wrist camera", wordsOf(chosen), menu.openList == OpenList::WristCamera)) {
        openOrClose(menu, OpenList::WristCamera);
    }
    column.y += kFieldHeight + kGap;
    if (menu.openList == OpenList::WristCamera) {
        drawOpenList(column, column.left, column.width, cameras.all.size(), [&](size_t i, double left, double top, double width) {
            const WristCamera& camera = cameras.all[i];
            if (!column.ui.row(left, top, width, kRowHeight, wordsOf(camera), camera.name == chosen.name)) return;
            controls.camera.wristCamera = camera;
            menu.openList = OpenList::None;
        });
    }
    const bool blurs = chosen.lens && (chosen.lens->blur.apertureRadiusMetres > 0 || chosen.lens->blur.shutterSeconds > 0);
    const bool isInStudio = !controls.renderer.progress();
    const bool hasSensor = chosen.lens && (chosen.lens->exposure.isAutomatic() || chosen.lens->exposure.leastTimes != 1 || chosen.lens->noise.electronsAtWhite > 0);
    if (blurs && isInStudio) column.note("Its blur shows only in Traced.");
    if (hasSensor && isInStudio) column.note("Its exposure and noise show only in Traced.");
    if (!chosen.note.empty()) column.note(chosen.note);
    if (!cameras.trouble.empty()) column.note(cameras.trouble);
}

void drawWristChoice(Column& column, MenuState& menu, SceneControls& controls) {
    std::vector<const Part*> robots;
    for (const Part& part : controls.editor.layout().parts) {
        if (part.robot) robots.push_back(&part);
    }
    if (robots.size() < 2) return;
    const Part* const chosen = controls.hand.chosen();
    const double left = column.left + kValueLeft, width = column.width - kValueLeft;
    column.fieldLabel("Wrist of");
    if (column.ui.dropDown(left, column.y, width, "Wrist of", chosen->name, menu.openList == OpenList::WristOf)) {
        openOrClose(menu, OpenList::WristOf);
    }
    column.y += kFieldHeight + kGap;
    if (menu.openList != OpenList::WristOf) return;
    drawOpenList(column, left, width, robots.size(), [&](size_t i, double rowLeft, double top, double rowWidth) {
        if (!column.ui.row(rowLeft, top, rowWidth, kRowHeight, robots[i]->name, robots[i] == chosen)) return;
        controls.lookFromWristOf(robots[i]->id);
        menu.openList = OpenList::None;
    });
}

}

void drawViewPage(Column& column, PageContext& context) {
    const double kSectionGapAfterChoice = kSectionGap - kGap;
    SceneControls& sceneControls = context.sceneControls;
    column.title("View");
    column.caption("Camera");
    drawCameraChoice(column, sceneControls);
    drawWristChoice(column, context.menu, sceneControls);
    column.y += kSectionGapAfterChoice;

    column.caption("Style");
    drawStyleChoice(column, sceneControls, context.frame.frameStart);
    column.y += kSectionGapAfterChoice;

    column.caption("Light");
    drawLightChoice(column, sceneControls);
    if (studio::lightRigs()[sceneControls.lightRigIndex].lampCanBeMoved) {
        column.note("Drag the lamp in the scene to move the light.");
        column.y += kGap;
    }
    column.y += kSectionGapAfterChoice;

    column.caption("Save");
    drawPictureAndVideoButtons(column, sceneControls.captures);
    drawLensChoice(column, sceneControls);

    column.ui.toggle(column.left, column.y, column.width, "Show touches", sceneControls.touches.wanted);
    column.y += kToggleHeight;
    if (sceneControls.touches.wanted) drawTouchKey(column, sceneControls.physics.isOn());
    drawWristCameraChoice(column, context.menu, sceneControls);
}

void drawKeysPage(Column& column, PageContext& context) {
    struct KeyHelp {
        const char* key;
        const char* action;
    };
    const KeyHelp keys[] = {{"Space", "Play or pause"},
                            {"1 to 5", "Home, front, side, top, wrist"},
                            {"W A S D", "Move the camera, faster with Shift"},
                            {"Drag", "Look around, or move a thing"},
                            {"R", "Turn a thing before you put it down"},
                            {"T", "Try that place in 100 wrong worlds"},
                            {"G", "10 cm grid on what is picked"},
                            {"Delete", "Delete what is picked"},
                            {"Cmd Z", "Undo"},
                            {"Cmd S", "Save the world"},
                            {"P", "Save a picture, with Shift the whole window"},
                            {"V", "Start or stop a video"},
                            {"Tab", "Hide or show the menu"},
                            {"Esc", "Let go, or say no. It never closes the window."}};
    const double kLineHeight = 20, kActionLeft = 78, kBetween = 9;
    const double kCloseWidth = 60, kCloseHeight = 30, kTitleHeight = 22;
    Ui& ui = column.ui;
    ui.title(column.left, column.y, column.width - kCloseWidth, kTitleHeight, "Keys");
    if (ui.button(column.left + column.width - kCloseWidth, column.y, kCloseWidth, kCloseHeight, "Close")) closeKeys(context.menu);
    column.y += kCloseHeight + 10;
    for (const KeyHelp& help : keys) {
        ui.textInRow(column.left, column.y, kLineHeight, help.key, theme::textSize, theme::ink);
        const double height = ui.drawParagraph(column.left + kActionLeft, column.y, column.width - kActionLeft, help.action, theme::textSize, theme::dim);
        column.y += std::max(height, kLineHeight) + kBetween;
    }
}
