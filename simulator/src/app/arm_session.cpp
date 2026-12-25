#include "arm_session.h"

#include <cstdio>
#include <sstream>

#include <GLFW/glfw3.h>

#include "../kinematics.h"

namespace {

const double kCountdownSeconds = 3;
const double kIgnorePositionAfterCommandSeconds = 0.15;

enum class Match { FirstWord, Start, Anywhere };

enum class MotorMessage {
    Voltage,
    MoveToStartPrompt,
    WhyItMovesToStart,
    BackAtRest,
    GoingToRest,
    MotorsSwitched,
    Stopping,
    Progress,
    Problem,
};

struct MotorMessageRule {
    Match match;
    const char* text;
    MotorMessage meaning;
};

const MotorMessageRule kMotorMessageRules[] = {
    {Match::FirstWord, "Supply", MotorMessage::Voltage},
    {Match::Start, "The arm will move there slowly first", MotorMessage::MoveToStartPrompt},
    {Match::FirstWord, "Torque", MotorMessage::WhyItMovesToStart},
    {Match::Start, "The recording starts with the arm", MotorMessage::WhyItMovesToStart},
    {Match::Anywhere, "has to turn", MotorMessage::WhyItMovesToStart},
    {Match::FirstWord, "Back", MotorMessage::BackAtRest},
    {Match::FirstWord, "Going", MotorMessage::GoingToRest},
    {Match::FirstWord, "Motors", MotorMessage::MotorsSwitched},
    {Match::FirstWord, "Stopping", MotorMessage::Stopping},
    {Match::FirstWord, "Fold", MotorMessage::Progress},
    {Match::FirstWord, "Playing", MotorMessage::Progress},
    {Match::FirstWord, "Recording:", MotorMessage::Progress},
    {Match::FirstWord, "Press", MotorMessage::Progress},
    {Match::FirstWord, "They", MotorMessage::Progress},
};

bool startsWith(const std::string& line, const std::string& prefix) {
    return line.rfind(prefix, 0) == 0;
}

std::string firstWordOf(const std::string& line) {
    std::istringstream words(line);
    std::string first;
    words >> first;
    return first;
}

bool matches(const MotorMessageRule& rule, const std::string& line) {
    switch (rule.match) {
        case Match::FirstWord:
            return firstWordOf(line) == rule.text;
        case Match::Start:
            return startsWith(line, rule.text);
        case Match::Anywhere:
            return line.find(rule.text) != std::string::npos;
    }
}

MotorMessage meaningOf(const std::string& line) {
    for (const MotorMessageRule& rule : kMotorMessageRules) {
        if (matches(rule, line)) return rule.meaning;
    }
    return MotorMessage::Problem;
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
      poseDepth_([this](const Pose& pose) {
          return collision_.penetrationWithMarginMetres(modelJointsFor(arm_, pose));
      }),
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
    screenArm.blockedSince.reset();
    recording.phase = RecordingPhase::NotRecording;
    playback.paused = false;
    playback.positionSeconds = 0;
    forgetPlaybackLength();

    std::string error;
    const bool finishesWhenInputCloses = kind == Source::DriveArm || kind == Source::PlayOnArm;
    if (!armScript.start(commandFor(kind, name), error, finishesWhenInputCloses)) {
        source = Source::None;
        notice = {error, true};
        return;
    }
    source = kind;
    recordingName = name;
    if (kind == Source::PlayOnArm) answerEnterPrompt();
}

void ArmSession::answerEnterPrompt() {
    armScript.send("\n");
}

void ArmSession::forgetPlaybackLength() {
    playback.totalSeconds = 0;
}

void ArmSession::stop() {
    armScript.stop();
    source = Source::None;
}

bool ArmSession::mayQuitNow() const {
    const bool mustReturnToRestFirst = motorsOn() || source == Source::RecordWithSliders;
    return !mustReturnToRestFirst || closeRequested;
}

void ArmSession::finishThenQuit() {
    closeRequested = true;
    if (motorsOn()) {
        sendRealArmToRest();
    } else {
        sendScreenArmToRest();
    }
}

void ArmSession::sendRealArmToRest() {
    if (!motorsOn() || returnToRest != ReturnToRest::NotAsked) return;
    if (source == Source::DriveArm) {
        armScript.send("q\n");
    } else {
        armScript.interrupt();
    }
    returnToRest = ReturnToRest::RealArmReturning;
    forgetPlaybackLength();
    motors.status = "Going back to rest...";
}

void ArmSession::startHandRecording(const std::string& name, double now) {
    start(Source::RecordByHand, name);
    if (source == Source::RecordByHand) startCountdown(Source::RecordByHand, name, now);
}

void ArmSession::startSliderRecording(const std::string& name, double now) {
    notice = {};
    startCountdown(Source::RecordWithSliders, name, now);
}

void ArmSession::startCountdown(Source kind, const std::string& name, double now) {
    recording.phase = RecordingPhase::CountingDown;
    recording.kind = kind;
    recording.name = name;
    recording.countdownEndsAt = now + kCountdownSeconds;
}

void ArmSession::cancelCountdown() {
    recording.phase = RecordingPhase::NotRecording;
    if (recording.kind == Source::RecordByHand) {
        armScript.stop();
    } else {
        notice = {"Cancelled. Nothing was recorded.", false};
    }
}

void ArmSession::finishCountdown(long long samplesReceived) {
    if (recording.kind == Source::RecordByHand) {
        armScript.send("go\n");
        recording.samplesBeforeRecording = samplesReceived;
    } else {
        start(Source::RecordWithSliders, recording.name);
        if (source == Source::None) return;
    }
    recording.phase = RecordingPhase::WaitingForFirstSample;
}

void ArmSession::updateRecording(double frameStart, long long samplesReceived) {
    if (countingDown() && frameStart >= recording.countdownEndsAt) finishCountdown(samplesReceived);
    if (recording.phase != RecordingPhase::WaitingForFirstSample) return;
    const bool byHand = recording.kind == Source::RecordByHand;
    const bool began = byHand ? samplesReceived > recording.samplesBeforeRecording : sliders.ready;
    if (!began) return;
    recording.phase = RecordingPhase::Recording;
    recording.startedAt = frameStart;
}

void ArmSession::togglePause() {
    playback.paused = !playback.paused;
    playback.commandSentAt = glfwGetTime();
    armScript.send(playback.paused ? "pause\n" : "resume\n");
}

void ArmSession::seekTo(double seconds, double now) {
    playback.positionSeconds = seconds;
    playback.commandSentAt = now;
    char line[48];
    std::snprintf(line, sizeof line, "seek %.2f\n", seconds);
    armScript.send(line);
}

void ArmSession::readScriptOutput(double frameStart) {
    const bool scriptReportsState = motorsOn() || slidersMoveScreenArm() || source == Source::PlayOnScreen;
    if (!scriptReportsState) return;
    for (const std::string& line : armScript.takeLines()) handleScriptLine(line, frameStart);
}

void ArmSession::handleScriptLine(const std::string& rawLine, double frameStart) {
    const std::string line = withoutEnterPrompt(rawLine);
    if (line.empty() || readDataLine(line, frameStart)) return;
    if (motorsOn()) readMotorMessage(line);
}

bool ArmSession::readDataLine(const std::string& line, double frameStart) {
    std::istringstream in(line);
    std::string kind;
    in >> kind;
    if (kind == "RANGES") {
        for (int k = 0; k < kJointCount; ++k) in >> sliders.low[k] >> sliders.high[k];
        return true;
    }
    if (kind == "POSE") {
        Pose restPose{};
        for (double& value : restPose) in >> value;
        sliders.goal = restPose;
        sliders.ready = true;
        screenArm.arm = {restPose, {}};
        screenArm.restPose = restPose;
        collision_.ignoreContactsAlreadyIn(forwardKinematics(arm_.robot, modelJointsFor(arm_, restPose)));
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
        const bool sentBeforeCommand =
            playback.commandSentAt && frameStart - *playback.commandSentAt <= kIgnorePositionAfterCommandSeconds;
        if (!sentBeforeCommand) {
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
    const bool returning = returnToRest == ReturnToRest::RealArmReturning;
    switch (meaningOf(line)) {
        case MotorMessage::Voltage:
            motors.voltageLine = line;
            break;
        case MotorMessage::MoveToStartPrompt:
            answerEnterPrompt();
            motors.status = "Moving slowly to where the recording starts...";
            break;
        case MotorMessage::WhyItMovesToStart:
            break;
        case MotorMessage::BackAtRest:
            motors.backAtRest = true;
            motors.status = line;
            break;
        case MotorMessage::GoingToRest:
            forgetPlaybackLength();
            motors.status = line;
            break;
        case MotorMessage::MotorsSwitched:
            if (!returning) motors.status = line;
            break;
        case MotorMessage::Stopping:
            motors.status = line;
            if (!returning) motors.problem = line;
            break;
        case MotorMessage::Progress:
            motors.status = line;
            break;
        case MotorMessage::Problem:
            motors.status = line;
            motors.problem = line;
            break;
    }
}

bool ArmSession::endRunIfScriptExited(double frameStart, RecordingList& recordings, Toast& toast) {
    if (source == Source::None || armScript.running()) return false;
    const bool failed = armScript.exitCode() != 0;
    if (motorsOn()) {
        for (const std::string& line : armScript.takeLines()) handleScriptLine(line, frameStart);
        notice = motorRunNotice(failed);
        std::printf("[arm] finished with exit code %d\n", armScript.exitCode());
    } else if (source == Source::RecordByHand || source == Source::RecordWithSliders) {
        endRecording(failed, frameStart, recordings, toast);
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
    const std::string& reason = motors.problem.empty() ? armScript.lastLine() : motors.problem;
    return {reason + " The arm did NOT get back to rest.", true};
}

void ArmSession::endRecording(bool failed, double frameStart, RecordingList& recordings, Toast& toast) {
    recording.phase = RecordingPhase::NotRecording;
    returnToRest = ReturnToRest::NotAsked;
    recordings.rescanNextFrame();
    if (failed) {
        notice = {"Could not record: " + armScript.lastLine(), true};
        return;
    }
    if (!recordings.fileExists(recordingName)) {
        notice = {"Cancelled. Nothing was recorded.", false};
        return;
    }
    const std::string length = minutesAndSeconds(recordingSeconds(recordings.pathOf(recordingName)));
    toast = {"Stopped: saved " + recordingName + " (" + length + ")", frameStart + kToastSeconds};
    notice = {"Recording stopped. Saved " + recordingName + ", " + length + " long.", false};
    const bool endsAwayFromRest = source == Source::RecordWithSliders && screenArm.arm.pose != screenArm.restPose;
    if (endsAwayFromRest) notice.text += " It does not end at rest: the arm found no clear way back.";
}

Notice ArmSession::screenRunNotice(bool failed) const {
    if (source == Source::PlayOnScreen) {
        if (failed) return {"Could not play " + recordingName + ": " + armScript.lastLine(), true};
        return {"Finished " + recordingName + ". The arm is back at rest.", false};
    }
    if (source == Source::PoseOnScreen) {
        if (failed) return {"Edit servos stopped: " + armScript.lastLine(), true};
        return {};
    }
    if (failed) return {"Live stopped: " + armScript.lastLine(), true};
    return {"Live stopped.", false};
}
