#include "status_text.h"

#include "home_page.h"
#include "playing.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <utility>

#include "../control_part.h"
namespace {

std::string rateText(const Readings& readings) {
    char text[64];
    std::snprintf(text, sizeof text, "%.0f samples a second", readings.samplesPerSecond);
    return text;
}

std::string countdownText(const ArmSession& session, double frameStart) {
    const int secondsLeft = static_cast<int>(std::ceil(session.recording.countdownEndsAt - frameStart));
    const char* const whatNext = session.recording.kind == Source::RecordByHand
                                     ? " Get your hands on the arm; nothing is saved until the count reaches zero."
                                     : " The sliders appear when the count reaches zero.";
    return "Recording " + session.recording.name + " starts in " + std::to_string(secondsLeft) + "." + whatNext;
}

std::string handRecordingText(const ArmSession& session, double frameStart) {
    const std::string& name = session.recordingName;
    if (session.recording.phase != RecordingPhase::Recording) return "Recording " + name + ": connecting to the arm...";
    return "Recording " + name + ", " + minutesAndSeconds(frameStart - session.recording.startedAt) +
           ". Move the arm by hand. Start and finish folded at rest if you will play it on the real arm.";
}

std::string sliderRecordingText(const ArmSession& session, double frameStart) {
    const std::string& name = session.recordingName;
    if (session.returnToRest != ReturnToRest::NotAsked) {
        const char* const whatNext = session.closeRequested
                                         ? " and the simulator quits. Close the window again to quit now."
                                         : ".";
        return "Finishing " + name + ": the arm on screen goes back to rest, then it is saved" + whatNext;
    }
    std::string length;
    if (session.recording.phase == RecordingPhase::Recording) {
        length = ", " + minutesAndSeconds(frameStart - session.recording.startedAt);
    }
    return "Recording " + name + length + ". The sliders move the arm on screen; the real arm is not touched.";
}

std::string leavingQuestion(const LeavingScene& leaving) {
    const auto whatNext = [&]() -> std::string {
        switch (leaving.to) {
            case LeavingScene::To::Quit:
                return "quit";
            case LeavingScene::To::NewScene:
                return "start a new one";
            case LeavingScene::To::SavedScene:
            case LeavingScene::To::DefaultWorld:
                return "open " + leaving.sceneToOpen;
        }
    };
    const std::string kept = " It has " + recordingsInWords(leaving.recordingCount) + ", kept either way.";
    return "The world is not saved. Save it before you " + whatNext() + "?" + (leaving.recordingCount ? kept : "");
}

std::string deletingWorldQuestion(const WorldsState& worlds, const SceneEditor& editor) {
    const std::string whichOne = worlds.picked == editor.sceneName() ? " It is the one that is open." : "";
    const std::string with = worlds.recordingsInWorldToDelete ? " with its " + recordingsInWords(worlds.recordingsInWorldToDelete) : "";
    return "Delete the world " + worlds.picked + "?" + whichOne + " It goes into the Trash" + with +
           ", so you can get it back.";
}

std::optional<Notice> scenePageNews(const MenuState& menu, const SceneEditor& editor) {
    if (editor.isBusy()) return Notice{editor.busyWith(), false};
    if (!menu.build.numberProblem.empty()) return Notice{menu.build.numberProblem, true};
    if (!editor.notice.text.empty()) return editor.notice;
    return std::nullopt;
}

std::string whoseSliders(const SceneLayout& layout) {
    const auto robots = std::count_if(layout.parts.begin(), layout.parts.end(), [](const Part& part) { return part.robot != nullptr; });
    return robots > 1 && layout.arm() ? " of " + layout.arm()->name : "";
}

bool isWorthSaying(double intoTableMetres) {
    return intoTableMetres > Placement::kArmMeasuringErrorMetres;
}

std::string centimetres(double metres, int decimals) {
    char text[32];
    std::snprintf(text, sizeof text, "%.*f", decimals, metres * 100);
    return text;
}

std::string surroundingsQuestion(const SceneLayout& layout) {
    std::vector<const Part*> tables;
    for (const Part& part : layout.parts) {
        if (part.shape == PartShape::Table) tables.push_back(&part);
    }
    if (tables.empty()) return " This world has no table, so the arm is only kept off the floor. Is that how it stands?";
    if (tables.size() > 1) {
        return " The arm is kept off the " + std::to_string(tables.size()) +
               " tables of this world. Is that how it really stands?";
    }
    const Vec3 size = tables[0]->sizeMetres;
    return " The arm is kept off the table of this world, " + centimetres(size.x, 0) + " x " + centimetres(size.y, 0) +
           " cm. Is that the table it stands on?";
}

std::string motorQuestion(const MenuState& menu, const SceneEditor& editor) {
    const std::string question =
        "This switches the real arm's motors on, and the arm goes stiff. If it is not folded at rest it folds itself "
        "there first. Keep your hands clear.";
    if (menu.page == Page::ConfirmDriveArm) {
        return editor.hasUsualSurroundings() ? question : question + surroundingsQuestion(editor.layout());
    }
    const std::string stop = menu.checkedRecording ? menu.checkedRecording->stopInWords : "";
    const std::string collisions = menu.checkedRecording ? menu.checkedRecording->collisionsInWords : "";
    const std::string questionWithName = (stop.empty() ? "" : stop + " ") + (collisions.empty() || !stop.empty() ? "" : collisions + " ") + question + " Then it plays " + menu.recordingForRealArm + "." +
                                         (menu.checkedRecording && !menu.checkedRecording->isStopKnown ? " Whether it would stop or hit something on the way is not known." : "");
    const double intoTable = menu.checkedRecording ? menu.checkedRecording->intoTableMetres : 0;
    if (!isWorthSaying(intoTable)) return questionWithName;
    return "In this recording the arm goes " + centimetres(intoTable, 1) + " cm into the table of this world. " +
           questionWithName;
}

std::string whatOverlaps(const SceneEditor& editor) {
    if (editor.insideEachOther().empty()) return "";
    const Placement::Pair& pair = editor.insideEachOther()[0];
    const size_t more = editor.insideEachOther().size() - 1;
    const std::string others = more == 0   ? ""
                               : more == 1 ? " One more pair overlaps."
                                           : " " + std::to_string(more) + " more pairs overlap.";
    const std::string first = editor.nameOf(pair.partId);
    if (pair.otherId == Placement::kFloor) return first + " is in the floor. Drag it up." + others;
    return first + " and " + editor.nameOf(pair.otherId) + " are inside each other. Drag one of them out." + others;
}

std::string toolHint(Tool tool, const Part& picked) {
    const std::string& name = picked.name;
    switch (tool) {
        case Tool::Select:
            return "Click a thing to pick it. Dragging turns the camera, and moves nothing.";
        case Tool::Move:
            return "Drag " + name + " to move it, or pull an arrow to slide it that way.";
        case Tool::Scale:
            if (picked.robot) return "An SO-101 has one size. You can scale all the other things.";
            return "Drag a handle of " + name + " to make it bigger or smaller" +
                   (picked.keepsProportions || isControl(picked) ? ", with all its sides." : " that way.");
        case Tool::Rotate:
            return "Drag a ring around " + name + " to turn it: red about X, green about Y, blue about Z.";
    }
}

Notice scenePageHint(const MenuState& menu, const SceneEditor& editor) {
    if (editor.partToPlace()) {
        return {"Click to put it down.  R turns it.  Esc lets go.", false};
    }
    if (!menu.build.filesAskedAbout.empty() || !editor.isAsPlaced()) return {};
    if (const std::string overlaps = whatOverlaps(editor); !overlaps.empty()) return {overlaps, true};
    if (editor.lampIsPicked()) return {"Drag the lamp to move it, or pull an arrow to slide it that way.", false};
    if (!editor.selected()) return {"Click a thing to pick it. You can also drop STL files on this window.", false};
    const std::string& name = editor.selected()->name;
    if (editor.selectedHangsInTheAir()) {
        return {name + " hangs in the air. \"Put down\" lowers it onto what is below.", false};
    }
    return {toolHint(menu.inHand.tool, *editor.selected()), false};
}

Notice pinnedMessage(const MenuState& menu, const ArmSession& session, const SceneEditor& editor,
                     const Readings& readings, double armIntoTableMetres, double frameStart) {
    if (menu.leaving.step == LeavingScene::Step::Asked) return {leavingQuestion(menu.leaving), true};
    if (menu.leaving.step == LeavingScene::Step::WaitingForArms) return {kSavesOnceStill, false};
    if (menu.leaving.step == LeavingScene::Step::SavingFirst) return {editor.busyWith(), false};
    if (menu.page == Page::ConfirmDriveArm || menu.page == Page::ConfirmPlayOnArm) {
        return {motorQuestion(menu, editor), true};
    }
    if (menu.page == Page::ConfirmDelete) {
        return {"Delete the recording " + menu.selectedRecording + "? It goes into the Trash, so you can get it back.", true};
    }
    if (menu.worlds.asksToDelete) return {deletingWorldQuestion(menu.worlds, editor), true};
    if (session.motorsOn() && session.closeRequested && !session.motors.waitForAHand) {
        return {"Going back to rest, then quitting. Close the window again to quit now.", false};
    }
    const bool followsSliders = session.source == Source::DriveArm && session.sliders.ready && session.returnToRest == ReturnToRest::NotAsked;
    if (followsSliders && session.motors.status == "Motors on. The arm follows the sliders.") {
        return {"The real arm follows the sliders" + whoseSliders(editor.layout()) + ".", false};
    }
    if (session.motorsOn()) return {session.motors.status, false};
    if (session.countingDown()) return {countdownText(session, frameStart), false};
    if (session.source == Source::RecordByHand) return {handRecordingText(session, frameStart), false};
    if (session.source == Source::RecordWithSliders) return {sliderRecordingText(session, frameStart), false};
    if (session.source == Source::PoseOnScreen) {
        if (session.returnToRest != ReturnToRest::NotAsked) return {"Going back to rest...", false};
        return {"Edit servos, on screen only. Move the sliders or drag the orange ball; the real arm is not touched.",
                false};
    }
    const bool samplesArriving = readings.samplesPerSecond > 0;
    const bool isInTable = samplesArriving && isWorthSaying(armIntoTableMetres);
    const std::string inTable =
        isInTable ? " Here it is " + centimetres(armIntoTableMetres, 1) + " cm inside the table of this world." : "";
    if (session.source == Source::LiveArm) {
        if (!samplesArriving) return {"Live: connecting to the arm...", false};
        return {"Live: following the real arm, " + rateText(readings) + "." + inTable, isInTable};
    }
    if (session.source == Source::PlayOnScreen) {
        const char* const verb = session.playback.paused ? "Paused " : "Playing ";
        return {verb + session.recordingName + " on screen only." + inTable, isInTable};
    }
    const double kSecondsUntilItsSamplesAreForgotten = 2.2;
    if (samplesArriving && frameStart > menu.lastHadSourceAt + kSecondsUntilItsSamplesAreForgotten) {
        return {"Receiving " + rateText(readings) + " from a streamer started outside this window." + inTable,
                isInTable};
    }
    return {};
}

Notice mostImportantNotice(const MenuState& menu, const ArmSession& session, const SceneEditor& editor, const Grabber& grabber) {
    const Notice& pinned = menu.pinned;
    const Task task = currentTask(menu, session);
    if (isQuestion(task) || (session.motorsOn() && session.closeRequested)) return pinned;
    const bool onScenePage = scenePageIsShown(menu);
    const bool armWarns = !pinned.text.empty() && pinned.isWarning;
    if (onScenePage) {
        const std::optional<Notice> news = scenePageNews(menu, editor);
        if (news && news->isWarning) return *news;
        if (const std::optional<Notice> hint = grabber.hintWhileChoosing(); hint && !editor.isBusy()) return *hint;
        if (news && !armWarns) {
            const std::string overlaps = editor.isBusy() ? "" : whatOverlaps(editor);
            return overlaps.empty() ? *news : Notice{news->text + " " + overlaps, true};
        }
    }
    if (mustBeFinishedFirst(task)) return pinned;
    if (session.notice.isWarning) return session.notice;
    const bool saysWhatIsOnScreen = !session.notice.text.empty() && !editor.partToPlace();
    if (saysWhatIsOnScreen && !armWarns) return session.notice;
    if (onScenePage && !armWarns) return scenePageHint(menu, editor);
    return pinned;
}

std::string activityOf(const MenuState& menu, const ArmSession& session, const SceneControls& controls) {
    const ScenePhysics& physics = controls.physics;
    const bool sessionComesFirst = session.motorsOn() || session.countingDown() || session.source == Source::RecordByHand;
    if (sessionComesFirst) return activityLabel(session);
    if (const auto& held = controls.editor.partToPlace()) return "Placing a " + kindNameOf(held->part.shape);
    if (!menu.pinnedOfWorld.empty()) return controls.player.label();
    if (physics.isWaiting()) return "Getting ready";
    const std::string verb = physics.isGoing() ? "Playing " : "Paused ";
    if (physics.isOn()) return verb + clockWords(physics.seconds());
    if (physics.playsArmsOnly()) return verb + clockWords(physics.jobs.seconds());
    return activityLabel(session);
}

}

const char* const kIdleWords = "Idle";

void keepOnlyTheNewest(Notice& ofScene, ArmSession& session, NewsBefore& before) {
    const auto isNews = [](const Notice& notice, std::string& saidBefore) {
        return std::exchange(saidBefore, notice.text) != notice.text && !notice.text.empty();
    };
    const bool sceneHasNews = isNews(ofScene, before.ofScene), sessionHasNews = isNews(session.notice, before.ofSession);
    if (session.source != Source::None) return;
    if (sessionHasNews) {
        ofScene = {};
    } else if (sceneHasNews) {
        session.notice = {};
    }
}

void followMessages(MenuState& menu, const ArmSession& session, const SceneControls& controls, const Readings& readings,
                    double armIntoTableMetres, double frameStart) {
    const SceneEditor& editor = controls.editor;
    if (session.source != Source::None) menu.lastHadSourceAt = frameStart;
    menu.pinned = pinnedMessage(menu, session, editor, readings, armIntoTableMetres, frameStart);
    menu.pinnedOfWorld = controls.player.news();
    Notice status = mostImportantNotice(menu, session, editor, controls.grabber);
    const bool armGoesThroughTable = controls.physics.playsArmsOnly() && isWorthSaying(armIntoTableMetres);
    if (armGoesThroughTable && !status.isWarning) {
        status = {"Here the arm is " + centimetres(armIntoTableMetres, 1) + " cm inside the table of this world.", true};
    }
    if (status.text != menu.shownStatus.text) menu.statusChangedAt = frameStart;
    menu.shownStatus = std::move(status);
    menu.shownActivity = activityOf(menu, session, controls);
}

Notice messageOverView(const MenuState& menu, const Toast& toast, double now) {
    const double kLeastSeconds = 2.5, kSecondsPerLetter = 0.05;
    const Notice& status = menu.shownStatus;
    const bool isPinned = status.text == menu.pinned.text;
    const bool changedUnderToast = menu.statusChangedAt > toast.until - kToastSeconds;
    const bool isUrgent = status.isWarning && !isPinned && changedUnderToast;
    if (now < toast.until && !isUrgent) return {toast.text, false};
    if (isPinned) return {};
    const double shownSince = changedUnderToast ? std::max(menu.statusChangedAt, toast.until) : menu.statusChangedAt;
    const double readingSeconds = kLeastSeconds + kSecondsPerLetter * status.text.size();
    const bool isNew = now < shownSince + readingSeconds;
    return isNew || status.isWarning ? status : Notice{};
}

std::string activityLabel(const ArmSession& session) {
    const std::string& name = session.recordingName;
    if (session.source == Source::PlayOnArm) return "Playing " + name + " on the arm";
    if (session.source == Source::PoseOnScreen) return "Edit servos, on screen";
    if (session.source == Source::DriveArm) return "Real arm moves";
    if (session.countingDown()) return "Getting ready: " + session.recording.name;
    switch (session.source) {
        case Source::LiveArm:
            return "Live arm";
        case Source::PlayOnScreen:
            return (session.playback.paused ? "Paused " : "Playing ") + name;
        case Source::RecordByHand:
        case Source::RecordWithSliders:
            return "Recording " + name;
        default:
            return kIdleWords;
    }
}
