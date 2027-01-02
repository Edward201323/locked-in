#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "../kinematics.h"
#include "home_page.h"
#include "playing.h"
#include "stop_check.h"

namespace {

const size_t kRecordingRows = 3;
const char* const kFollowLabel = "Follow live arm";

SliderNote loadOf(const std::vector<double>& motorLoads, const Arm& arm, int joint) {
    if (motorLoads.empty()) return {};
    const double percent = std::round(motorLoads[arm.jointMaps[joint].modelJoint] * 100);
    return {formatted("%.0f %%", percent), percent >= 100 && joint != kGripper};
}

void drawServos(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    SceneControls& controls = context.sceneControls;
    ArmInHand& hand = controls.hand;
    Sliders& sliders = hand.sliders();
    const std::vector<double> motorLoads = controls.physics.motorLoadsOf(hand.chosen()->id);
    const std::optional<int> picked = pickedJoint(menu, controls.editor);
    const bool usable = hand.slidersUsable();
    const Pose shown = usable || controls.editor.waitingToSave() ? sliders.goal : hand.pose();
    std::optional<Pose> wanted;
    for (int k = 0; k < kJointCount; ++k) {
        ServoReading servo = servoReading(sliders, k, shown[k]);
        SliderNote note = loadOf(motorLoads, controls.arm, k);
        note.isLit = picked == k;
        if (column.ui.slider(k, column.left, column.y, column.width, kServoNames[k], servo.valueInWords, servo.fractionOfRange, usable, note)) {
            if (!wanted) wanted = sliders.goal;
            (*wanted)[k] = sliders.low[k] + servo.fractionOfRange * (sliders.high[k] - sliders.low[k]);
        }
        column.y += kSliderHeight;
    }
    if (!wanted) return;
    if (mustAskBeforeMoving(menu, session, hand)) return askBeforeMotorsGoOn(menu, Page::ConfirmDriveArm);
    sliders.goal = *wanted;
    const bool isTheRealOne = hand.movedBy() == ArmInHand::MovedBy::Session && session.source == Source::DriveArm;
    if (isTheRealOne) session.sendPose(sliders.goal);
}

void drawGripperPosition(Column& column, const GripperTarget& target, const SceneControls& controls) {
    const double kHeight = 26;
    const std::vector<Mat4> links = controls.hand.linksInRoom();
    if (controls.arm.tipLink < 0 || links.empty()) return;
    const bool outOfReach = target.shown && target.missDistance > kReachTolerance;
    const Vec3 at = target.shown ? target.position : tipPosition(controls.arm, links);
    char position[64];
    std::snprintf(position, sizeof position, "x %.1f   y %.1f   z %.1f cm",
                  withoutMinusZero(at.x * 100), withoutMinusZero(at.y * 100), withoutMinusZero(at.z * 100));
    const std::string name = outOfReach ? formatted("%.1f cm out of reach", target.missDistance * 100) : "Gripper at";
    const Color ink = outOfReach ? theme::warning : theme::ink;
    column.ui.textInRow(column.left, column.y, kHeight, name, theme::textSize, outOfReach ? theme::warning : theme::dim);
    column.ui.textEndingAt(column.left + column.width, column.y, kHeight, position, theme::textSize, ink);
    column.y += kHeight + 8;
}

std::string originAndLength(const RecordingList& recordings, const std::string& name) {
    const size_t arms = recordings.movesIn(name).size();
    std::string from = arms == 0 ? "" : arms == 1 ? "1 arm" : std::to_string(arms) + " arms";
    if (recordings.comesWithProgram(name)) from = "comes with the program";
    if (recordings.cameAlongWithWorld(name)) from = "comes with this world";
    return from + "    " + recordings.lengthOf(name);
}

const RecordingList::MovesOfArm& movesFor(const std::vector<RecordingList::MovesOfArm>& moves, const std::string& arm) {
    const auto own = std::find_if(moves.begin(), moves.end(), [&](const auto& one) { return one.arm == arm; });
    return own != moves.end() ? *own : moves.front();
}

void giveJob(SceneEditor& editor, const ArmJob& job) {
    Part changed = *editor.selected();
    changed.job = job;
    editor.changeSelected(changed, kWholeEdit);
}

void drawMovesOf(Column& column, MenuState& menu, SceneEditor& editor, const std::vector<RecordingList::MovesOfArm>& moves) {
    const ArmJob job = editor.selected()->job;
    const auto chosen = std::find_if(moves.begin(), moves.end(), [&](const auto& one) { return one.job == job.recording; });
    const double left = column.left + kValueLeft - 4, width = column.width - kValueLeft + 8;
    const auto wordsOf = [](const RecordingList::MovesOfArm& one) { return one.arm.empty() ? std::string("SO-101") : one.arm; };
    column.fieldLabel("Moves of");
    if (column.ui.dropDown(left, column.y, width, "Moves of", chosen == moves.end() ? "" : wordsOf(*chosen), menu.openList == OpenList::MovesOf)) {
        openOrClose(menu, OpenList::MovesOf);
    }
    column.y += kFieldHeight + kGap;
    if (menu.openList != OpenList::MovesOf) return;
    drawOpenList(column, left, width, moves.size(), [&](size_t i, double rowLeft, double top, double rowWidth) {
        const bool isNow = moves[i].job == job.recording;
        if (!column.ui.row(rowLeft, top, rowWidth, kRowHeight, "Moves of " + wordsOf(moves[i]), isNow)) return;
        menu.openList = OpenList::None;
        if (!isNow) giveJob(editor, {ArmJob::Kind::Recording, moves[i].job, job.loops, job.asRealArm});
    });
}

void drawPlaybackPosition(Column& column, PageContext& context, int arm) {
    const double kTimeHeight = 18;
    SceneControls& controls = context.sceneControls;
    const std::optional<ArmJobs::Position> at = controls.physics.jobs.positionOf(arm);
    if (!at || at->total <= 0) return;
    double fraction = at->seconds / at->total;
    if (column.ui.progressBar(kPlayedPartOfArm, column.left, column.y, column.width, fraction, !controls.player.isRecording())) {
        jumpTo(fraction * at->total, context.session, controls, context.frame.frameStart);
    }
    column.y += 18;
    column.ui.textInRow(column.left, column.y, kTimeHeight, minutesAndSeconds(at->seconds), theme::smallTextSize, theme::dim);
    column.ui.textEndingAt(column.left + column.width, column.y, kTimeHeight, minutesAndSeconds(at->total), theme::smallTextSize, theme::dim);
    column.y += kTimeHeight + 8;
}

void drawCollisions(Column& column, PageContext& context, const std::string& file, const RealArmTrial& trial) {
    const size_t kFirstOnes = 4;
    const double kEdge = 8;
    WorldPlayer& player = context.sceneControls.player;
    bool& showsAll = context.menu.showsAllCollisions;
    const std::vector<Collision>& all = trial.collisions;
    if (all.empty()) return column.note(trial.stop ? "No collision found until then." : "No collision found either, from rest to the start, through the recording and home.");
    const std::string howMany = all.size() == 1 ? "1 collision" : std::to_string(all.size()) + " collisions";
    column.y += column.ui.drawParagraph(column.left, column.y, column.width, howMany + " found from rest to the start, through the recording" + (trial.stop ? " until it stops" : " and home") + ". Click one to look at it:", theme::textSize, theme::warning) + kGap;
    const bool canShow = player.whyNotShow().empty() && !player.isOpening();
    const size_t shown = showsAll ? all.size() : std::min(all.size(), kFirstOnes);
    for (size_t i = 0; i < shown; ++i) {
        const std::string words = inWords(all[i]);
        const double height = column.ui.paragraphHeight(column.width - 2 * kEdge, words, theme::textSize) + 2 * kEdge;
        ButtonLook look{ButtonKind::Plain, canShow};
        look.shownInsteadOfLabel = "";
        if (column.ui.button(column.left, column.y, column.width, height, words, look)) player.showCollision(file, trial.wholeWay, all[i]);
        column.ui.drawParagraph(column.left + kEdge, column.y + kEdge, column.width - 2 * kEdge, words, theme::textSize, canShow ? theme::ink : theme::faint);
        column.y += height + kGap;
    }
    if (all.size() <= kFirstOnes) return;
    if (column.ui.button(column.left, column.y, column.width, kButtonHeight, showsAll ? "Show only the first " + std::to_string(kFirstOnes) : "Show all " + std::to_string(all.size()))) showsAll = !showsAll;
    column.y += kButtonHeight;
}

void drawStopOfRealArm(Column& column, PageContext& context, const std::string& file) {
    StopCheck& check = context.sceneControls.stopCheck;
    WorldPlayer& player = context.sceneControls.player;
    check.ask(file);
    if (player.showsAnotherWorld() && !player.shows(file)) return;
    const RealArmTrial* const trial = check.answerFor(file);
    if (!trial && (context.session.motorsOn() || player.isShown())) return;
    if (!trial) {
        column.note("Looking for a moment where the real arm would stop or hit something...");
    } else if (!trial->trouble.empty()) {
        column.note("It was not checked whether the real arm would stop or hit something. " + trial->trouble);
    } else if (!trial->stop) {
        column.note("No stop found in the simulator. " + std::string(kNoRealGripWords));
    } else {
        column.y += column.ui.drawParagraph(column.left, column.y, column.width, inWords(*trial->stop), theme::textSize, theme::warning) + kGap;
        column.note(kNoRealGripWords);
        column.y += kGap;
        const std::string whyNot = player.whyNotShow();
        ButtonLook look{ButtonKind::Plain, whyNot.empty() && !player.isOpening()};
        if (column.ui.button(column.left, column.y, column.width, kButtonHeight, "Show where it stops", look)) player.showEndOf(file, trial->stop->world);
        column.y += kButtonHeight;
    }
    if (trial && trial->trouble.empty()) {
        column.y += kGap;
        drawCollisions(column, context, file, *trial);
    }
    column.y += kGap;
}

void drawRecordingToPlay(Column& column, PageContext& context, bool canChange) {
    SceneEditor& editor = context.sceneControls.editor;
    const RecordingList& recordings = context.recordings;
    const Part robot = *editor.selected();
    const std::string playedNow = NameOfMoves(robot.job.recording).recording;
    std::vector<std::string> names;
    for (const std::string& name : recordings.names) {
        if (!recordings.movesIn(name).empty()) names.push_back(name);
    }
    Column fullWidth{column.ui, column.left - kSectionInset, column.width + 2 * kSectionInset, column.y};
    const std::string* const clicked = drawRecordingRows(fullWidth, context, names, playedNow, canChange, kRecordingRows);
    column.y = fullWidth.y;
    if (std::count(names.begin(), names.end(), playedNow) == 0) {
        column.note(playedNow.empty() ? "Pick the recording it plays." : playedNow + " is not among the recordings of this world. Pick another one.");
        column.y += kGap;
    } else if (const auto& moves = recordings.movesIn(playedNow); moves.size() > 1) {
        drawMovesOf(column, context.menu, editor, moves);
    }
    bool asRealArm = playsAsRealArm(robot.job);
    bool loops = robot.job.loops && !asRealArm;
    if (column.ui.toggle(column.left, column.y, column.width, "Loop", loops, canChange && !asRealArm)) {
        editor.loopRecordingOfSelected(loops);
        context.sceneControls.physics.jobs.loop(robot.id, loops);
    }
    column.y += kToggleHeight + kGap;
    const bool isOfArmOnScreen = !NameOfMoves(robot.job.recording).arm.empty();
    if (column.ui.toggle(column.left, column.y, column.width, "As the real arm", asRealArm, canChange && !isOfArmOnScreen)) {
        giveJob(editor, {robot.job.kind, robot.job.recording, asRealArm ? false : robot.job.loops, asRealArm});
    }
    column.y += kToggleHeight + kGap;
    if (playsAsRealArm(robot.job) && context.menu.physicsWanted && !robot.isAnchored) {
        column.note("The real arm is clamped down. Anchor " + robot.name + ", or a fast move can tip it over.");
        column.y += kGap;
    }
    if (robot.followsArm && !isOfArmOnScreen && std::count(names.begin(), names.end(), playedNow) > 0) drawStopOfRealArm(column, context, recordings.pathToPlay(playedNow));
    if (std::count(names.begin(), names.end(), playedNow) > 0) {
        WorldTries& tries = context.sceneControls.tries;
        drawTries(column, context, {robot.id}, "Try it in 100 slightly wrong worlds", tries.whyNot(), [&](WorldTries& asked) { asked.tryJob(robot, recordings); });
    }
    drawPlaybackPosition(column, context, robot.id);
    if (clicked && *clicked != playedNow) {
        giveJob(editor, {ArmJob::Kind::Recording, movesFor(recordings.movesIn(*clicked), robot.name).job, robot.job.loops, robot.job.asRealArm});
    }
}

void drawThingsToGrab(Column& column, PageContext& context) {
    const SceneEditor& editor = context.sceneControls.editor;
    std::vector<const Part*> things;
    for (const Part& part : editor.layout().parts) {
        if (Grabber::canBeTaken(part)) things.push_back(&part);
    }
    if (things.empty()) {
        column.note("There is nothing here that it can take.");
        column.y += kGap;
        return;
    }
    const Part* wanted = nullptr;
    drawOpenList(column, column.left, column.width, things.size(), [&](size_t i, double left, double top, double width) {
        if (column.ui.row(left, top, width, kRowHeight, "Grab " + things[i]->name, false)) wanted = things[i];
    });
    if (wanted) beginGrab(context.menu, context.sceneControls, *wanted);
}

void drawArmActions(Column& column, PageContext& context) {
    MenuState& menu = context.menu;
    SceneControls& controls = context.sceneControls;
    Grabber& grabber = controls.grabber;
    ArmInHand& hand = controls.hand;
    const Part& robot = *hand.chosen();
    const bool wouldLetGo = !grabber.isAtWork() && grabber.thingHeld();
    const std::string whyNot = wouldLetGo ? grabber.whyNotLetGo() : grabber.whyNot(menu.moveRealArm, menu.physicsWanted);
    const bool canGrab = whyNot.empty();
    const bool isMovedOnScreen = hand.movedBy() == ArmInHand::MovedBy::Job || hand.movedBy() == ArmInHand::MovedBy::Placing;
    const bool canRest = isMovedOnScreen && hand.slidersUsable() && !(menu.moveRealArm && robot.followsArm);
    NamedButton grab{"Grab a thing", {ButtonKind::Plain, canGrab}};
    if (wouldLetGo) grab = {"Let go", {ButtonKind::Main, canGrab}};
    grab.look.saysWhyNot = !whyNot.empty();
    if (grabber.isAtWork()) grab = {"Stop grabbing", {ButtonKind::Stop, true}};
    enum { kGrab, kRest, kWristView };
    const int pressed = column.buttonRow({grab, {"Back to rest", {ButtonKind::Plain, canRest}}, {"Wrist view (5)", {}}});
    if (pressed == kRest) hand.goToRest();
    if (pressed == kWristView) controls.lookFromWristOf(robot.id);
    if (pressed == kGrab) {
        if (grabber.isAtWork()) {
            grabber.stop();
        } else if (!whyNot.empty()) {
            grabber.sayWhyNot(whyNot);
        } else if (wouldLetGo) {
            grabber.letGo();
        } else {
            openOrClose(menu, OpenList::Grab);
        }
    }
    if (!canGrab || grabber.isAtWork() || wouldLetGo) {
        if (menu.openList == OpenList::Grab) menu.openList = OpenList::None;
    }
    if (menu.openList == OpenList::Grab) drawThingsToGrab(column, context);
}

}

const std::string* drawRecordingRows(Column& column, PageContext& context, const std::vector<std::string>& names, const std::string& chosen,
                                     bool enabled, size_t mostRows) {
    const double kEdge = 10;
    const std::string* clicked = nullptr;
    ListScroll& scroll = context.menu.recordingScroll;
    const auto asked = std::find_if(names.begin(), names.end(), [&](const std::string& name) { return column.ui.scriptClicks(name); });
    const size_t rowAsked = asked - names.begin();
    const bool isInSight = rowAsked >= scroll.firstVisibleRow && rowAsked < scroll.firstVisibleRow + mostRows;
    if (asked != names.end() && !isInSight) scroll.firstVisibleRow = rowAsked;
    const VisibleRows rows = beginList(column, scroll, names.size(), mostRows, context.wheelNotches);
    for (size_t i = 0; i < rows.count; ++i) {
        const std::string& name = names[rows.first + i];
        const double top = rows.top + i * kRowHeight;
        const std::string words = originAndLength(context.recordings, name);
        const bool isChosen = name == chosen;
        const double nameWidth = rows.width - column.ui.textWidth(words, theme::smallTextSize) - 2 * kEdge;
        if (column.ui.row(column.left + kListEdge, top, rows.width, kRowHeight, name, isChosen, enabled, nameWidth)) clicked = &name;
        column.ui.textEndingAt(column.left + kListEdge + rows.width - kEdge, top, kRowHeight, words, theme::smallTextSize,
                               isChosen ? theme::onAccent : theme::dim);
    }
    column.y -= kSectionGap - 8;
    return clicked;
}

void drawMoveSection(Column& column, PageContext& context) {
    SceneControls& controls = context.sceneControls;
    SceneEditor& editor = controls.editor;
    ArmInHand& hand = controls.hand;
    const Part robot = *editor.selected();
    if (!hand.chosen() || hand.chosen()->id != robot.id) return;
    const bool canChange = !editor.isLocked(robot);
    Column fullWidth{column.ui, column.left - kSectionInset, column.width + 2 * kSectionInset, column.y};
    const int picked = fullWidth.choice({"Hold still", "Sliders", "Recording"}, static_cast<int>(robot.job.kind), canChange);
    column.y = fullWidth.y;
    if (picked >= 0 && picked != static_cast<int>(robot.job.kind)) {
        const auto kind = static_cast<ArmJob::Kind>(picked);
        const auto& names = context.recordings.names;
        const auto first = std::find_if(names.begin(), names.end(), [&](const std::string& name) { return !context.recordings.movesIn(name).empty(); });
        if (kind != ArmJob::Kind::Recording) {
            giveJob(editor, {kind, "", robot.job.loops, robot.job.asRealArm});
        } else if (first == names.end()) {
            editor.notice = {"There is no recording here that an arm can play. Press Record first.", true};
        } else {
            giveJob(editor, {kind, movesFor(context.recordings.movesIn(*first), robot.name).job, robot.job.loops, robot.job.asRealArm});
        }
    }
    const bool sessionMovesIt = hand.movedBy() == ArmInHand::MovedBy::Session && context.session.source == Source::DriveArm;
    if (robot.job.kind == ArmJob::Kind::Recording && !sessionMovesIt) {
        drawRecordingToPlay(column, context, canChange);
    } else {
        drawServos(column, context);
        drawGripperPosition(column, context.target, controls);
    }
    fullWidth.y = column.y;
    drawArmActions(fullWidth, context);
    column.y = fullWidth.y - kGap;
}

AtRight cableWords(bool isPluggedIn) {
    return isPluggedIn ? AtRight{"plugged in", theme::good} : AtRight{"not plugged in", theme::dim};
}

void drawRealArmSection(Column& column, PageContext& context) {
    const double kShareOfFollowButton = 160.0 / 330;
    MenuState& menu = context.menu;
    ArmSession& session = context.session;
    const WorldPlayer& player = context.sceneControls.player;
    const bool isFollowed = session.source == Source::LiveArm;
    const bool isFree = !mustBeFinishedFirst(currentTask(menu, session)) && !player.isShown() && !context.sceneControls.editor.waitingToSave();
    if (!session.motorsOn()) {
        column.note(context.menu.realArmIsPluggedIn ? "Its motors are off. You can move it by hand." : "Plug in its cable and its power to use it.");
        column.y += 10;
    }
    Column fullWidth{column.ui, column.left - kSectionInset, column.width + 2 * kSectionInset, column.y};
    const double followWidth = std::round(fullWidth.width * kShareOfFollowButton) - kGap;
    if (column.ui.button(fullWidth.left, fullWidth.y, followWidth, kButtonHeight, kFollowLabel,
                         {ButtonKind::Plain, isFree && !isFollowed, theme::textSize, "Show it here"})) {
        session.start(Source::LiveArm);
    }
    const double recordLeft = followWidth + kGap;
    if (column.ui.button(fullWidth.left + recordLeft, fullWidth.y, fullWidth.width - recordLeft, kButtonHeight, "Record by hand",
                         {ButtonKind::Plain, isFree && !player.isRecording()})) {
        session.startHandRecording(context.recordings.pathOf(context.recordings.nextTakeName()), context.frame.frameStart);
    }
    column.y += kButtonHeight + 10;
    column.ui.rect(fullWidth.left, column.y, fullWidth.width, 1, theme::line);
    column.y += 10;
    const bool isIdle = session.source == Source::None && !session.countingDown();
    const bool canTick = isIdle && (menu.moveRealArm || !context.sceneControls.physics.jobs.playSomething());
    column.ui.toggle(column.left, column.y, column.width, "Move the real arm", menu.moveRealArm, canTick);
    column.y += kToggleHeight + 2;
    column.note("Off at every start. With it on, the sliders, the orange ball and your recordings move the real arm too. "
                "You are asked before its motors go on.");
    column.y += 8;
}
