#include "status_text.h"

#include <cmath>
#include <cstdio>

namespace {

std::string rateText(const Readings& readings) {
    char text[64];
    std::snprintf(text, sizeof text, "%.0f samples a second", readings.samplesPerSecond);
    return text;
}

std::string countdownText(const ArmSession& session, double frameStart) {
    const int secondsLeft = static_cast<int>(std::ceil(session.recording.countdownEndsAt - frameStart));
    const char* const whatNext = session.source == Source::RecordByHand
                                     ? " Get your hands on the arm; nothing is saved until the count reaches zero."
                                     : " The sliders appear when the count reaches zero.";
    return "Recording " + session.countdownName() + " starts in " + std::to_string(secondsLeft) + "." + whatNext;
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
        const char* const whatNext = session.quitWhenFinished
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

}

StatusLine statusLine(const MenuState& menu, const ArmSession& session, const Readings& readings, double frameStart) {
    if (menu.page == Page::ConfirmDriveArm || menu.page == Page::ConfirmPlayOnArm) {
        return {"This switches the real arm's motors on, and the arm goes stiff. If it is not folded at rest it folds "
                "itself there first. Keep your hands clear.",
                true};
    }
    if (menu.page == Page::ConfirmDelete) {
        return {"Delete the recording " + menu.selectedRecording + "? This cannot be undone.", true};
    }
    if (session.motorsOn()) {
        if (session.quitWhenFinished) {
            return {"Going back to rest, then quitting. Close the window again to quit now.", false};
        }
        return {session.motors.status, false};
    }
    if (session.countingDown()) return {countdownText(session, frameStart), false};
    if (session.source == Source::RecordByHand) return {handRecordingText(session, frameStart), false};
    if (session.source == Source::RecordWithSliders) return {sliderRecordingText(session, frameStart), false};
    if (session.source == Source::PoseOnScreen) {
        if (session.returnToRest != ReturnToRest::NotAsked) return {"Going back to rest...", false};
        return {"Edit servos, on screen only. Move the sliders or drag the orange ball; the real arm is not touched.",
                false};
    }
    if (!session.notice.text.empty()) return {session.notice.text, session.notice.isError};

    const bool samplesArriving = readings.samplesPerSecond > 0;
    if (session.source == Source::LiveArm) {
        if (!samplesArriving) return {"Live: connecting to the arm...", false};
        return {"Live: following the real arm, " + rateText(readings) + ".", false};
    }
    if (session.source == Source::PlayOnScreen) {
        const char* const verb = session.playback.paused ? "Paused " : "Playing ";
        return {verb + session.recordingName + " on screen only.", false};
    }
    if (samplesArriving) {
        return {"Receiving " + rateText(readings) + " from a streamer started outside this window.", false};
    }
    return {"Nothing is arriving. Pick a source.", false};
}

std::string activityLabel(const ArmSession& session) {
    const std::string& name = session.recordingName;
    if (session.source == Source::PlayOnArm) return "Playing " + name + " on the arm";
    if (session.source == Source::PoseOnScreen) return "Edit servos, on screen";
    if (session.source == Source::DriveArm) return "Edit servos";
    if (session.countingDown()) return "Getting ready: " + session.countdownName();
    switch (session.source) {
        case Source::LiveArm:
            return "Live arm";
        case Source::PlayOnScreen:
            return (session.playback.paused ? "Paused " : "Playing ") + name;
        case Source::RecordByHand:
        case Source::RecordWithSliders:
            return "Recording " + name;
        default:
            return "Idle";
    }
}
