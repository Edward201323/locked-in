#include "arm_session.h"

#include <cstdio>
#include <filesystem>
#include <set>
#include <sstream>

#include <GLFW/glfw3.h>

#include "../kinematics.h"

namespace {

const double kCountdownSeconds = 3;
const double kIgnorePositionAfterCommandSeconds = 0.15;
const std::set<std::string> kRoutineFirstWords = {"Motors",  "Going",      "Back",  "Fold",
                                                  "Playing", "Recording:", "Press", "They"};

bool startsWith(const std::string& line, const std::string& prefix) {
    return line.rfind(prefix, 0) == 0;
}

std::string firstWordOf(const std::string& line) {
    std::istringstream words(line);
    std::string first;
    words >> first;
    return first;
}

std::string withoutEnterPrompt(const std::string& line) {
    if (!startsWith(line, "Press Enter")) return line;
    const std::string promptEnd = "... ";
    const size_t end = line.find(promptEnd);
    return end == std::string::npos ? "" : line.substr(end + promptEnd.size());
}

}

ArmSession::ArmSession(const Options& options, const Arm& arm, ArmCollision& collision)
    : arm_(arm),
      collision_(collision),
      poseDepth_([this](const Pose& pose) { return collision_.depthWithMargin(jointValuesFor(arm_, pose.data())); }),
      scriptsDir_(options.streamerDir),
      port_(std::to_string(options.port)) {}

bool ArmSession::motorsOn() const {
    return source == Source::DriveArm || source == Source::PlayOnArm;
}

bool ArmSession::slidersMoveScreenArm() const {
    return source == Source::PoseOnScreen || source == Source::RecordWithSliders;
}

bool ArmSession::slidersUsable() const {
    const bool hasSliders = slidersMoveScreenArm() || source == Source::DriveArm;
    return hasSliders && sliders.ready && returnToRest == ReturnToRest::NotAsked;
}

bool ArmSession::countingDown() const {
    return recording.phase == RecordingPhase::CountingDown;
}

std::string ArmSession::countdownName() const {
    return recording.sliderRecordingName.empty() ? recordingName : recording.sliderRecordingName;
}

std::vector<std::string> ArmSession::commandFor(Source kind, const std::string& name) const {
    switch (kind) {
        case Source::None:
            return {};
        case Source::LiveArm:
            return {scriptsDir_ + "/stream_angles.py", "--udp-port", port_, "live"};
        case Source::PlayOnScreen: {
            const std::string file = scriptsDir_ + "/recordings/" + name + ".txt";
            std::vector<std::string> command = {scriptsDir_ + "/stream_angles.py", "--udp-port", port_, "replay", file,
                                                "--controls", "--speed", std::to_string(playback.speed)};
            if (playback.loop) command.push_back("--loop");
            return command;
        }
        case Source::RecordByHand:
            return {scriptsDir_ + "/record.py", name, "--udp-port", port_, "--armed"};
        case Source::RecordWithSliders:
            return {scriptsDir_ + "/record_sliders.py", name, "--udp-port", port_, "--exact"};
        case Source::PoseOnScreen:
            return {scriptsDir_ + "/record_sliders.py", "--no-save", "--udp-port", port_, "--exact"};
        case Source::DriveArm:
            return {scriptsDir_ + "/drive_arm.py", "--udp-port", port_};
        case Source::PlayOnArm:
            return {scriptsDir_ + "/play_on_arm.py", name, "--udp-port", port_, "--from-anywhere"};
    }
}

void ArmSession::start(Source kind, const std::string& name) {
    notice = {};
    returnToRest = ReturnToRest::NotAsked;
    motors = {};
    sliders.ready = false;
    screenArm.pathToRest.clear();
    screenArm.blockedSince = -1;
    if (!countingDown()) recording.phase = RecordingPhase::NotRecording;
    playback.paused = false;
    playback.positionSeconds = 0;
    playback.totalSeconds = 0;

    std::string error;
    const bool switchesMotorsOn = kind == Source::DriveArm || kind == Source::PlayOnArm;
    if (!streamer.start(commandFor(kind, name), error, switchesMotorsOn)) {
        source = Source::None;
        notice = {error, true};
        return;
    }
    source = kind;
    recordingName = name;
    if (kind == Source::PlayOnArm) streamer.send("\n");
}

void ArmSession::stop() {
    streamer.stop();
    source = Source::None;
}

bool ArmSession::mayQuitNow() const {
    const bool mustReturnToRestFirst = motorsOn() || source == Source::RecordWithSliders;
    return !mustReturnToRestFirst || quitWhenFinished;
}

void ArmSession::finishThenQuit() {
    quitWhenFinished = true;
    if (motorsOn()) {
        sendRealArmToRest();
    } else {
        sendScreenArmToRest();
    }
}

void ArmSession::sendRealArmToRest() {
    if (!motorsOn() || returnToRest != ReturnToRest::NotAsked) return;
    if (source == Source::DriveArm) {
        streamer.send("q\n");
    } else {
        streamer.interrupt();
    }
    returnToRest = ReturnToRest::RealArmReturning;
    playback.totalSeconds = 0;
    motors.status = "Going back to rest...";
}

void ArmSession::startCountdown(double now) {
    recording.phase = RecordingPhase::CountingDown;
    recording.countdownEndsAt = now + kCountdownSeconds;
}

void ArmSession::cancelCountdown() {
    recording.phase = RecordingPhase::NotRecording;
    if (!recording.sliderRecordingName.empty()) {
        recording.sliderRecordingName.clear();
        notice = {"Cancelled. Nothing was recorded.", false};
    } else if (source == Source::RecordByHand) {
        streamer.stop();
    }
}

void ArmSession::updateRecordingProgress(double frameStart, long long samplesReceived) {
    if (countingDown() && frameStart >= recording.countdownEndsAt) {
        recording.phase = RecordingPhase::NotRecording;
        if (!recording.sliderRecordingName.empty()) {
            const std::string name = recording.sliderRecordingName;
            recording.sliderRecordingName.clear();
            start(Source::RecordWithSliders, name);
        } else if (source == Source::RecordByHand) {
            streamer.send("go\n");
            recording.samplesAtGo = samplesReceived;
        }
    }
    if (recording.phase != RecordingPhase::NotRecording) return;
    const bool handRecordingBegan = source == Source::RecordByHand && samplesReceived > recording.samplesAtGo;
    const bool sliderRecordingBegan = source == Source::RecordWithSliders && sliders.ready;
    if (handRecordingBegan || sliderRecordingBegan) {
        recording.phase = RecordingPhase::Recording;
        recording.startedAt = frameStart;
    }
}

void ArmSession::togglePause() {
    playback.paused = !playback.paused;
    playback.commandSentAt = glfwGetTime();
    streamer.send(playback.paused ? "pause\n" : "resume\n");
}

void ArmSession::seekTo(double seconds, double now) {
    playback.positionSeconds = seconds;
    playback.commandSentAt = now;
    char line[48];
    std::snprintf(line, sizeof line, "seek %.2f\n", seconds);
    streamer.send(line);
}

void ArmSession::readStreamer(double frameStart) {
    const bool heard = motorsOn() || slidersMoveScreenArm() || source == Source::PlayOnScreen;
    if (!heard) return;
    for (const std::string& line : streamer.takeLines()) handleStreamerLine(line, frameStart);
}

void ArmSession::handleStreamerLine(const std::string& rawLine, double frameStart) {
    const std::string line = withoutEnterPrompt(rawLine);
    if (line.empty() || readDataLine(line, frameStart)) return;
    if (motorsOn()) readMotorMessage(line);
}

bool ArmSession::readDataLine(const std::string& line, double frameStart) {
    std::istringstream in(line);
    std::string kind;
    in >> kind;
    if (kind == "RANGES") {
        for (int k = 0; k < 6; ++k) in >> sliders.low[k] >> sliders.high[k];
        return true;
    }
    if (kind == "POSE") {
        for (double& value : sliders.goal) in >> value;
        sliders.ready = true;
        screenArm.arm = {sliders.goal, {}};
        screenArm.restPose = sliders.goal;
        collision_.forgiveContactsAt(forwardKinematics(arm_.robot, jointValuesFor(arm_, sliders.goal.data())));
        return true;
    }
    if (kind == "SUPPLY") {
        in >> motors.supplyVolts >> motors.lowestSupplyVolts;
        return true;
    }
    if (kind == "AT") {
        double position = 0;
        double total = 0;
        in >> position >> total;
        if (frameStart - playback.commandSentAt > kIgnorePositionAfterCommandSeconds) {
            playback.positionSeconds = position;
            playback.positionHeardAt = frameStart;
        }
        if (returnToRest != ReturnToRest::RealArmReturning) playback.totalSeconds = total;
        return true;
    }
    return false;
}

void ArmSession::readMotorMessage(const std::string& line) {
    std::printf("[arm] %s\n", line.c_str());
    const std::string first = firstWordOf(line);
    if (first == "Supply") {
        motors.voltageLine = line;
        return;
    }
    if (startsWith(line, "The arm will move there slowly first")) {
        streamer.send("\n");
        motors.status = "Moving slowly to where the recording starts...";
        return;
    }
    const bool aboutTheStart = first == "Torque" || startsWith(line, "The recording starts with the arm") ||
                               line.find("has to turn") != std::string::npos;
    if (aboutTheStart) return;

    if (first == "Back") motors.backAtRest = true;
    if (first == "Going") playback.totalSeconds = 0;
    const bool returning = returnToRest == ReturnToRest::RealArmReturning;
    if (!returning || first != "Motors") motors.status = line;
    const bool routine = kRoutineFirstWords.count(first) || (returning && first == "Stopping");
    if (!routine) motors.problem = line;
}

bool ArmSession::endRunIfStreamerExited(double frameStart, RecordingList& recordings, Toast& toast) {
    if (source == Source::None || streamer.running()) return false;
    const bool failed = streamer.exitCode() != 0;
    if (motorsOn()) {
        for (const std::string& line : streamer.takeLines()) handleStreamerLine(line, frameStart);
        notice = motorRunNotice(failed);
        std::printf("[arm] finished with exit code %d\n", streamer.exitCode());
    } else if (source == Source::RecordByHand || source == Source::RecordWithSliders) {
        notice = finishedRecordingNotice(failed, recordings, frameStart, toast);
        recording.phase = RecordingPhase::NotRecording;
        returnToRest = ReturnToRest::NotAsked;
        recordings.rescanNextFrame();
    } else {
        notice = screenRunNotice(failed);
    }
    source = Source::None;
    return true;
}

Notice ArmSession::motorRunNotice(bool failed) const {
    const std::string atRest = "The arm is back at rest and its motors are off. " + motors.voltageLine;
    if (!failed && source == Source::DriveArm) return {atRest, false};
    if (!failed) return {"Played " + recordingName + ". " + atRest, false};
    if (motors.backAtRest && motors.problem.empty()) return {"Stopped early. " + atRest, false};
    if (motors.backAtRest) return {motors.problem + " " + atRest, true};
    const std::string& reason = motors.problem.empty() ? streamer.lastLine() : motors.problem;
    return {reason + " The arm did NOT get back to rest.", true};
}

Notice ArmSession::finishedRecordingNotice(bool failed, const RecordingList& recordings, double frameStart,
                                           Toast& toast) const {
    if (failed) return {"Could not record: " + streamer.lastLine(), true};
    if (!recordings.fileExists(recordingName)) return {"Cancelled. Nothing was recorded.", false};

    const std::string length = minutesAndSeconds(recordingSeconds(recordings.pathOf(recordingName)));
    toast = {"Stopped: saved " + recordingName + " (" + length + ")", frameStart + 4};
    std::string text = "Recording stopped. Saved " + recordingName + ", " + length + " long.";
    const bool endsAwayFromRest = source == Source::RecordWithSliders && screenArm.arm.pose != screenArm.restPose;
    if (endsAwayFromRest) text += " It does not end at rest: the arm found no clear way back.";
    return {text, false};
}

Notice ArmSession::screenRunNotice(bool failed) const {
    if (source == Source::PlayOnScreen) {
        if (failed) return {"Could not play " + recordingName + ": " + streamer.lastLine(), true};
        return {"Finished " + recordingName + ". The arm is back at rest.", false};
    }
    if (source == Source::PoseOnScreen) {
        if (failed) return {"Edit servos stopped: " + streamer.lastLine(), true};
        return {};
    }
    if (failed) return {"Live stopped: " + streamer.lastLine(), true};
    return {"Live stopped.", false};
}
