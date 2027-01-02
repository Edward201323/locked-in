#include "playing.h"

#include <algorithm>
#include <cmath>
#include <filesystem>

#include "menu_pages.h"
#include "rehearsal.h"

namespace {

bool isPlayedBySession(const ArmSession& session) {
    return session.source == Source::PlayOnScreen;
}

bool someArmHasRecording(const SceneLayout& layout) {
    return std::any_of(layout.parts.begin(), layout.parts.end(),
                       [](const Part& part) { return part.robot && part.job.kind == ArmJob::Kind::Recording; });
}

bool playsOnRealArm(MenuState& menu, const ArmSession& session, const RecordingList& recordings, SceneEditor& editor) {
    const Part* const arm = editor.layout().arm();
    const bool isWanted = menu.moveRealArm && arm && arm->job.kind == ArmJob::Kind::Recording && session.source == Source::None;
    if (!isWanted) return false;
    if (!NameOfMoves(arm->job.recording).arm.empty()) {
        editor.notice = {arm->job.recording + " was made by an arm on screen, so it stays on the screen. The real arm plays only what was made with its own.", true};
        return true;
    }
    if (!std::filesystem::exists(recordings.pathToPlay(arm->job.recording))) {
        editor.notice = {"The recording " + arm->job.recording + " is not there, so the real arm cannot play it. Give " + arm->name + " another one.", true};
        return true;
    }
    menu.recordingForRealArm = arm->job.recording;
    askBeforeMotorsGoOn(menu, Page::ConfirmPlayOnArm);
    return true;
}

}

PlayState playStateOf(const ArmSession& session, const SceneControls& controls) {
    const ScenePhysics& physics = controls.physics;
    if (controls.player.isRecording()) return PlayState::Recording;
    if (physics.isWaiting() || controls.player.isOpening()) return PlayState::Waiting;
    if (physics.isGoing()) return PlayState::Going;
    if (physics.isOn() || physics.playsArmsOnly()) return PlayState::Paused;
    if (isPlayedBySession(session)) return session.playback.paused ? PlayState::Paused : PlayState::Going;
    return PlayState::Idle;
}

bool somethingPlays(const ArmSession& session, const ScenePhysics& physics) {
    return physics.isOn() || physics.isGoing() || physics.isRecording() || (isPlayedBySession(session) && !session.playback.paused);
}

void beginJobs(const MenuState& menu, SceneControls& controls, const RecordingList& recordings) {
    if (controls.physics.isOn()) return;
    std::string trouble;
    const Rehearse rehearse = [&](const std::string& recording, const std::vector<double>& joints) {
        if (!std::filesystem::exists(recording)) return std::shared_ptr<const RecordedMoves>();
        const Rehearsal done = rehearseOnRealArm(controls.streamerDir + "/rehearse.py", recording, joints, controls.arm);
        if (!done.moves) trouble = done.trouble;
        return done.moves;
    };
    const std::vector<std::string> without =
        controls.physics.jobs.beginUnlessOn(controls.editor.layout(), controls.physics.armJointsWithoutPhysics(), controls.arm,
                                            [&](const std::string& name) { return recordings.pathToPlay(name); },
                                            controls.physics.makerWithoutPhysics(), rehearse);
    if (!menu.physicsWanted && controls.physics.jobs.mayHoldAtTheEnd()) {
        controls.editor.notice = {"With Physics off this arm holds nothing. If the real one still holds something at the end, it first puts it back.", false};
    }
    if (without.empty()) return;
    if (!trouble.empty()) {
        controls.editor.notice = {"The real arm would not play this, so the arm here holds still. " + trouble, true};
        return;
    }
    const std::string more = without.size() > 1 ? " and " + std::to_string(without.size() - 1) + " more" : "";
    controls.editor.notice = {"The recording of " + without[0] + more + " is not there, so it holds still.", true};
}

void sayWhatTheRealArmMeets(SceneControls& controls) {
    for (const std::string& warning : controls.physics.jobs.takeWarnings()) controls.editor.notice = {"The real arm would do this too. Its program says: " + warning, true};
}

void pressPlay(MenuState& menu, ArmSession& session, const RecordingList& recordings, SceneControls& controls) {
    ScenePhysics& physics = controls.physics;
    SceneEditor& editor = controls.editor;
    editor.letGoOfPartToPlace();
    editor.editsEnded();
    editor.notice = {};
    if (controls.player.isShown()) return controls.player.togglePause();
    if (isPlayedBySession(session) && session.playback.paused) session.togglePause();
    if (physics.isOn()) return physics.play(editor.layout());
    if (physics.playsArmsOnly() && physics.jobs.playSomething()) return physics.goOnWithArmsOnly();
    if (physics.playsArmsOnly()) physics.reset();
    if (playsOnRealArm(menu, session, recordings, editor)) return;
    if (!menu.physicsWanted && !someArmHasRecording(editor.layout())) {
        editor.notice = {"With physics off only recordings play, and no arm here has one. Tick Physics, or give an arm a recording.", true};
        return;
    }
    beginJobs(menu, controls, recordings);
    if (menu.physicsWanted) physics.play(editor.layout());
}

void pressPause(ArmSession& session, SceneControls& controls) {
    if (controls.player.isShown()) return controls.player.togglePause();
    if (controls.physics.isOn() || controls.physics.playsArmsOnly()) controls.physics.pause();
    if (isPlayedBySession(session) && !session.playback.paused) session.togglePause();
}

void pressStep(SceneControls& controls) {
    if (!controls.physics.isOn() && controls.editor.isBusy()) return;
    controls.editor.editsEnded();
    controls.editor.notice = {};
    controls.physics.step(controls.editor.layout());
}

void pressReset(ArmSession& session, SceneControls& controls) {
    controls.editor.notice = {};
    if (controls.player.isShown()) return controls.player.close();
    if (isPlayedBySession(session)) session.stop();
    controls.physics.reset();
}

void recordTheWorld(const MenuState& menu, const RecordingList& recordings, SceneControls& controls) {
    controls.editor.letGoOfPartToPlace();
    controls.editor.notice = {};
    if (controls.physics.playsArmsOnly() && !controls.physics.jobs.playSomething()) controls.physics.reset();
    beginJobs(menu, controls, recordings);
    controls.player.record(recordings.pathOf(recordings.nextTakeName()), controls.currentView(), menu.physicsWanted);
}

void stopRecordingTheWorld(ArmSession& session, SceneControls& controls) {
    controls.player.stopRecording();
    pressPause(session, controls);
}

void beginGrab(MenuState& menu, SceneControls& controls, const Part& thing) {
    menu.openList = OpenList::None;
    controls.editor.letGoOfPartToPlace();
    controls.grabber.grab(thing);
}

void switchPhysics(MenuState& menu, SceneControls& controls) {
    if (controls.editor.physicsIsInUse()) controls.physics.reset();
    menu.physicsWanted = !menu.physicsWanted;
}

std::optional<PlayedPart> playedPart(const ArmSession& session, const SceneControls& controls, double now) {
    const WorldPlayer& player = controls.player;
    if (player.isShown()) {
        const double all = player.shownSeconds();
        const bool canJump = player.how() != WorldPlayer::How::RunAgain && player.how() != WorldPlayer::How::Film;
        return PlayedPart{std::min(controls.physics.seconds(), all), all, canJump && all > 0};
    }
    const bool isOnArm = session.source == Source::PlayOnArm;
    if ((isOnArm || isPlayedBySession(session)) && session.playback.totalSeconds > 0) {
        const double since = isOnArm ? now - session.playback.positionHeardAt : 0;
        return PlayedPart{std::clamp(session.playback.positionSeconds + since, 0.0, session.playback.totalSeconds), session.playback.totalSeconds, !isOnArm};
    }
    const std::optional<ArmJobs::Position> ofArms = controls.physics.jobs.positionInLongest();
    if (ofArms) return PlayedPart{ofArms->seconds, ofArms->total, !controls.player.isRecording()};
    return std::nullopt;
}

void jumpTo(double seconds, ArmSession& session, SceneControls& controls, double now) {
    if (controls.player.isShown()) return controls.physics.goTo(seconds);
    if (isPlayedBySession(session)) return session.seekTo(seconds, now);
    controls.physics.jobs.jumpTo(seconds);
}

std::string clockWords(double seconds) {
    return formatted(seconds < 100 ? "%.2f s" : seconds < 1000 ? "%.1f s" : "%.0f s", seconds);
}
