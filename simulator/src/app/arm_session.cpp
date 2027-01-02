#include "arm_session.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <map>
#include <random>
#include <sstream>
#include <utility>

#include <GLFW/glfw3.h>

#include "../kinematics.h"
#include "recorded_samples.h"
#include "recorded_world.h"
#include "recording_check.h"

const char* const kNoArmWords = "No SO-101 here follows the real arm.";
const char* const kAddArmFirstWords = "No SO-101 here follows the real arm. Add one first.";

namespace {

std::string lowestVoltage(const std::string& voltageLine) {
    const std::string before = "before starting, ";
    const size_t from = voltageLine.find(before), to = voltageLine.find(" V at its lowest");
    if (from == std::string::npos || to == std::string::npos || to < from + before.size()) return "";
    const std::string volts = voltageLine.substr(from + before.size(), to - from - before.size());
    const bool isNumber = volts.find_first_of("0123456789") != std::string::npos && volts.find_first_not_of("0123456789.") == std::string::npos && std::count(volts.begin(), volts.end(), '.') <= 1;
    if (!isNumber) return "";
    return " Lowest voltage: " + volts + " V.";
}

const double kCountdownSeconds = 3;
const double kIgnorePositionAfterCommandSeconds = 0.15;

enum class MotorMessage {
    Voltage,
    MoveToStartPrompt,
    WhyItMovesToStart,
    BackAtRest,
    GoingToRest,
    MotorsSwitched,
    MotorsGoOn,
    MotorsReleased,
    MotorsMayBeOn,
    WaitsForAHand,
    Stopping,
    Progress,
    NotMoved,
    Problem,
    ProblemGoesOn,
    Traceback,
    Interrupted,
    Unknown,
};

const std::vector<std::pair<std::string, MotorMessage>> kMeaningByBeginning = {
    {"Supply voltage:", MotorMessage::Voltage},
    {"The recording starts with the arm", MotorMessage::WhyItMovesToStart},
    {"The arm will move there slowly first", MotorMessage::MoveToStartPrompt},
    {"Back at rest", MotorMessage::BackAtRest},
    {"Cancelled; letting go of the arm at rest", MotorMessage::BackAtRest},
    {"Going back to rest", MotorMessage::GoingToRest},
    {"Motors on.", MotorMessage::MotorsSwitched},
    {"Playing ", MotorMessage::MotorsGoOn},
    {"The arm is not folded at rest. Folding it there first", MotorMessage::MotorsGoOn},
    {"Torque is off", MotorMessage::MotorsReleased},
    {"Could not confirm that torque is off", MotorMessage::MotorsMayBeOn},
    {"If the arm is stiff", MotorMessage::MotorsMayBeOn},
    {"Hold the arm with your hand", MotorMessage::WaitsForAHand},
    {"Stopping early", MotorMessage::Stopping},
    {"Recording: ", MotorMessage::Progress},
    {"Fold the arm into its rest position", MotorMessage::Progress},
    {"They are answering again", MotorMessage::Progress},
    {"The gripper still holds something", MotorMessage::Progress},
    {"No way straight back to rest", MotorMessage::Progress},
    {"Slow ", MotorMessage::Progress},
    {"Cancelled; the arm was not moved", MotorMessage::NotMoved},
    {"Stopped: ", MotorMessage::Problem},
    {"Could not ", MotorMessage::Problem},
    {"Letting go of the arm now", MotorMessage::Problem},
    {"The servos ", MotorMessage::Problem},
    {"The arm ", MotorMessage::Problem},
    {"No USB serial port found", MotorMessage::Problem},
    {"Several arms are plugged in", MotorMessage::Problem},
    {"That is what a dip in their supply voltage does", MotorMessage::ProblemGoesOn},
    {"what the motors were drawing", MotorMessage::ProblemGoesOn},
    {"Check power and cables", MotorMessage::ProblemGoesOn},
    {"Fold it all the way down", MotorMessage::ProblemGoesOn},
    {"  /dev/", MotorMessage::ProblemGoesOn},
    {"Traceback (", MotorMessage::Traceback},
    {"Exception ignored in", MotorMessage::Traceback},
    {"KeyboardInterrupt", MotorMessage::Interrupted},
};

bool startsWith(const std::string& line, const std::string& prefix) {
    return line.rfind(prefix, 0) == 0;
}

std::string nameOf(const std::string& recordingFile) {
    return std::filesystem::path(recordingFile).stem().string();
}

MotorMessage meaningOf(const std::string& line) {
    if (line.find("has to turn") != std::string::npos) return MotorMessage::WhyItMovesToStart;
    for (const auto& [beginning, meaning] : kMeaningByBeginning) {
        if (startsWith(line, beginning)) return meaning;
    }
    return MotorMessage::Unknown;
}

void addSentence(std::string& text, const std::string& sentence) {
    const size_t begin = sentence.find_first_not_of(' ');
    if (begin != std::string::npos) text += (text.empty() ? "" : " ") + sentence.substr(begin);
}

std::string withoutEnterPrompt(const std::string& line) {
    if (!startsWith(line, "Press Enter")) return line;
    const std::string promptEnd = "... ";
    const size_t end = line.find(promptEnd);
    return end == std::string::npos ? "" : line.substr(end + promptEnd.size());
}

long long newSessionNumber() {
    std::random_device random;
    return (static_cast<long long>(random() >> 1) << 32 | random()) | 1;
}

}

MadeBy makerFor(Source source) {
    switch (source) {
        case Source::None:
            return MadeBy::Nothing;
        case Source::LiveArm:
        case Source::RecordByHand:
            return MadeBy::Hand;
        case Source::RecordWithSliders:
        case Source::PoseOnScreen:
        case Source::DriveArm:
            return MadeBy::Sliders;
        case Source::PlayOnScreen:
        case Source::PlayOnArm:
            return MadeBy::Recording;
    }
}

ArmSession::ArmSession(const Options& options, const Arm& arm, ArmCollision& collision)
    : arm_(arm),
      collision_(collision),
      posePenetration_([this](const Pose& pose) {
          return collision_.penetrationWithMarginMetres(modelJointsFor(arm_, pose));
      }),
      scriptsDir_(options.streamerDir),
      port_(std::to_string(options.port)) {
    sliders.low = arm.lowestTold;
    sliders.high = arm.highestTold;
}

bool ArmSession::motorsOn() const {
    return source == Source::DriveArm || source == Source::PlayOnArm;
}

bool ArmSession::followsRealArm() const {
    return motorsOn() || source == Source::LiveArm || source == Source::RecordByHand;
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

bool ArmSession::recordingIsGoingOn() const {
    return countingDown() || source == Source::PlayOnScreen || source == Source::PlayOnArm ||
           source == Source::RecordByHand || source == Source::RecordWithSliders;
}

bool ArmSession::returningToRest() const {
    return source != Source::None && returnToRest != ReturnToRest::NotAsked;
}

std::string ArmSession::howToFreeArm() const {
    if (countingDown()) return "Press \"Cancel\" first.";
    if (returningToRest()) return "Wait until the arm is at rest.";
    switch (source) {
        case Source::None:
            return "";
        case Source::LiveArm:
            return "Press \"Stop following\" first.";
        case Source::PlayOnScreen:
            return "Press \"Stop\" first.";
        case Source::RecordByHand:
        case Source::RecordWithSliders:
            return "Press \"Stop and save\" first.";
        case Source::PoseOnScreen:
            return "Press \"Done\" first.";
        case Source::DriveArm:
            return "Press \"Stop: back to rest\" first.";
        case Source::PlayOnArm:
            return "Press \"Stop: back to rest\" first.";
    }
}

bool ArmSession::refusesWithoutArm() {
    if (hasArm()) return false;
    recording.phase = RecordingPhase::NotRecording;
    notice = {kAddArmFirstWords, true};
    return true;
}

bool ArmSession::refusesAsRecordedWorldIsShown() {
    if (!recordedWorldIsShown()) return false;
    recording.phase = RecordingPhase::NotRecording;
    notice = {"Close the recording first.", true};
    return true;
}

std::vector<std::string> ArmSession::commandFor(Source kind, const std::string& file) const {
    switch (kind) {
        case Source::None:
            return {};
        case Source::LiveArm:
            return {scriptsDir_ + "/stream_angles.py", "--udp-port", port_, "live"};
        case Source::PlayOnScreen: {
            std::vector<std::string> command = {scriptsDir_ + "/stream_angles.py", "--udp-port", port_, "replay", file,
                                                "--controls", "--speed", std::to_string(playback.speed)};
            if (playback.loop) command.push_back("--loop");
            return command;
        }
        case Source::RecordByHand:
            return {scriptsDir_ + "/record.py", file, "--udp-port", port_, "--armed"};
        case Source::RecordWithSliders:
            return {scriptsDir_ + "/record_sliders.py", file, "--udp-port", port_, "--exact"};
        case Source::PoseOnScreen:
            return {scriptsDir_ + "/record_sliders.py", "--no-save", "--udp-port", port_, "--exact"};
        case Source::DriveArm:
            return {scriptsDir_ + "/drive_arm.py", "--udp-port", port_};
        case Source::PlayOnArm:
            return {scriptsDir_ + "/play_on_arm.py", file, "--udp-port", port_, "--from-anywhere"};
    }
}

double ArmSession::recordingIntoTableMetres(const std::string& file) const {
    return deepestInTableMetres(file, arm_, collision_);
}

bool ArmSession::refusesAsWorldIsChanging() {
    const bool refuses = worldIsChanging();
    if (refuses) notice = {"Wait a moment: the world is being saved or opened.", true};
    return refuses;
}

void ArmSession::start(Source kind, const std::string& file) {
    if (refusesWithoutArm() || refusesAsRecordedWorldIsShown()) return;
    if (!file.empty() && refusesAsWorldIsChanging()) return;
    if (kind == Source::PlayOnArm && !RecordedWorld::mayMoveRealArm(file, arm_)) {
        notice = {nameOf(file) + " stays on the screen: not made by hand or the real arm's sliders.", true};
        return;
    }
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
    const bool movesRealArm = kind == Source::DriveArm || kind == Source::PlayOnArm;
    const OnStop onStop = movesRealArm ? OnStop::LetFinish : OnStop::Interrupt;
    sessionNumber_ = newSessionNumber();
    makerOfSession_[sessionNumber_] = makerFor(kind);
    setenv("SO101_SESSION", std::to_string(sessionNumber_).c_str(), 1);
    setenv("SO101_JOINTS", linesOfJoints(arm_).c_str(), 1);
    const bool hasStarted = armScript.start(commandFor(kind, file), error, onStop);
    unsetenv("SO101_SESSION");
    unsetenv("SO101_JOINTS");
    if (!hasStarted) {
        source = Source::None;
        notice = {error, true};
        return;
    }
    source = kind;
    recordingFile = file;
    recordingName = nameOf(file);
    if (kind == Source::PlayOnArm) answerEnterPrompt();
}

MadeBy ArmSession::makerOf(const Sample& sample) const {
    const auto session = makerOfSession_.find(sample.session);
    return session != makerOfSession_.end() ? session->second : MadeBy::Unknown;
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
    return !mustReturnToRestFirst || (closeRequested && !motors.waitForAHand);
}

void ArmSession::finishThenQuit() {
    closeRequested = true;
    if (motorsOn()) {
        if (!motors.waitForAHand) sendRealArmToRest();
    } else {
        sendScreenArmToRest();
    }
}

void ArmSession::sendRealArmToRest() {
    if (!motorsOn() || returnToRest != ReturnToRest::NotAsked) return;
    if (motors.waitForAHand) {
        armScript.interrupt();
        return;
    }
    if (source == Source::DriveArm) {
        armScript.send("q\n");
    } else {
        armScript.interrupt();
    }
    returnToRest = ReturnToRest::RealArmReturning;
    forgetPlaybackLength();
    motors.status = "Going back to rest...";
}

void ArmSession::startHandRecording(const std::string& file, double now) {
    start(Source::RecordByHand, file);
    if (source == Source::RecordByHand) startCountdown(Source::RecordByHand, file, now);
}

void ArmSession::startSliderRecording(const std::string& file, double now) {
    if (refusesWithoutArm() || refusesAsRecordedWorldIsShown()) return;
    if (refusesAsWorldIsChanging()) return;
    notice = {};
    startCountdown(Source::RecordWithSliders, file, now);
}

void ArmSession::startCountdown(Source kind, const std::string& file, double now) {
    recording.phase = RecordingPhase::CountingDown;
    recording.kind = kind;
    recording.file = file;
    recording.name = nameOf(file);
    recording.countdownEndsAt = now + kCountdownSeconds;
}

void ArmSession::cancelCountdown() {
    recording.phase = RecordingPhase::NotRecording;
    if (recording.kind == Source::RecordByHand) stop();
    notice = {"Cancelled. Nothing was recorded.", false};
}

void ArmSession::finishCountdown(long long samplesReceived) {
    if (recording.kind == Source::RecordByHand) {
        armScript.send("go\n");
        recording.samplesBeforeRecording = samplesReceived;
    } else {
        start(Source::RecordWithSliders, recording.file);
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
        for (int k = 0; k < kIkJointCount && !motorsOn(); ++k) {
            const double low = std::max(sliders.low[k], arm_.lowestTold[k]), high = std::min(sliders.high[k], arm_.highestTold[k]);
            if (low >= high) continue;
            sliders.low[k] = low;
            sliders.high[k] = high;
        }
        return true;
    }
    if (kind == "POSE") {
        for (double& value : sliders.goal) in >> value;
        sliders.ready = true;
        if (motorsOn() && motors.wentOn == MotorsWentOn::No) motors.wentOn = MotorsWentOn::Perhaps;
        const Pose restPose = sliders.goal;
        screenArm.arm = {restPose, {}};
        screenArm.restPose = restPose;
        collision_.ignoreContactsAlreadyIn(forwardKinematics(arm_.robot, modelJointsFor(arm_, restPose)));
        return true;
    }
    if (kind == "SUPPLY") {
        in >> motors.supplyVolts >> motors.lowestSupplyVolts;
        motors.wentOn = MotorsWentOn::Yes;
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
    const MotorMessage message = meaningOf(line);
    const bool returning = returnToRest == ReturnToRest::RealArmReturning;
    if (message == MotorMessage::MotorsReleased) motors.areReleased = true;
    if (message == MotorMessage::WhyItMovesToStart || message == MotorMessage::MotorsReleased) return;
    if (message == MotorMessage::Traceback && !motors.problemBeforeTraceback) motors.problemBeforeTraceback = motors.problem;
    if (message == MotorMessage::Interrupted && returning) {
        motors.problem = motors.problemBeforeTraceback.value_or(motors.problem);
        motors.problemBeforeTraceback.reset();
        return;
    }
    if (message == MotorMessage::Voltage) {
        motors.voltageLine = line;
        return;
    }
    if (message == MotorMessage::MoveToStartPrompt) {
        answerEnterPrompt();
        motors.status = "Moving slowly to where the recording starts...";
        return;
    }
    if (message == MotorMessage::WaitsForAHand) {
        const bool saidWhatIsWrong = motors.status == motors.problem;
        motors.status = saidWhatIsWrong ? motors.problem + " " + line : line;
        motors.waitForAHand = true;
        returnToRest = ReturnToRest::NotAsked;
        return;
    }
    if (message == MotorMessage::ProblemGoesOn) {
        addSentence(motors.problem, line);
        motors.status = motors.problem;
        return;
    }

    if (message == MotorMessage::MotorsGoOn || message == MotorMessage::MotorsSwitched) motors.wentOn = MotorsWentOn::Yes;
    if (message == MotorMessage::NotMoved) motors.wentOn = MotorsWentOn::No;
    if (message == MotorMessage::MotorsMayBeOn) addSentence(motors.notReleased, line);
    if (message == MotorMessage::BackAtRest) motors.backAtRest = true;
    if (message == MotorMessage::GoingToRest) forgetPlaybackLength();
    if (!returning || message != MotorMessage::MotorsSwitched) motors.status = line;
    const bool stoppedUnasked = message == MotorMessage::Stopping && !returning;
    const bool isProblem = message == MotorMessage::Problem || message == MotorMessage::Unknown || message == MotorMessage::Traceback ||
                           message == MotorMessage::Interrupted || stoppedUnasked;
    if (isProblem) motors.problem = line;
}

bool ArmSession::endRunIfScriptExited(double frameStart, RecordingList& recordings, Toast& toast) {
    if (source == Source::None || armScript.pollRunning()) return false;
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
    const bool areOff = motors.areReleased && motors.notReleased.empty();
    const std::string mayBeStiff = motors.notReleased.empty() ? "" : " " + motors.notReleased;
    const std::string atRest = areOff ? "The arm is back at rest and its motors are off." + lowestVoltage(motors.voltageLine)
                                      : "The arm is back at rest." + (mayBeStiff.empty() ? " It is not known whether its motors are off." : mayBeStiff);
    if (!failed && source == Source::DriveArm) return {atRest, !areOff};
    if (!failed) return {"Played " + recordingName + ". " + atRest, !areOff};
    if (motors.backAtRest && motors.problem.empty()) return {"Stopped early. " + atRest, !areOff};
    if (motors.backAtRest) return {motors.problem + " " + atRest, true};
    const bool wasStopped = returnToRest == ReturnToRest::RealArmReturning;
    if (motors.wentOn == MotorsWentOn::No && motors.problem.empty() && wasStopped) {
        return {"Stopped before the motors went on. The arm was not moved." + mayBeStiff, !mayBeStiff.empty()};
    }
    const std::string reason = motors.problem.empty() ? "The arm's program ended without saying why." : motors.problem;
    const bool saysSoItself = reason.find("arm was not moved") != std::string::npos;
    const auto whereItIs = [&]() -> std::string {
        switch (motors.wentOn) {
            case MotorsWentOn::No:
                return saysSoItself ? "" : " The arm was not moved.";
            case MotorsWentOn::Perhaps:
                return areOff ? " The arm's motors are off." : " It is not known whether the arm's motors are on.";
            case MotorsWentOn::Yes:
                return " The arm did NOT get back to rest.";
        }
    };
    return {reason + whereItIs() + mayBeStiff, true};
}

void ArmSession::endRecording(bool failed, double frameStart, RecordingList& recordings, Toast& toast) {
    recording.phase = RecordingPhase::NotRecording;
    returnToRest = ReturnToRest::NotAsked;
    recordings.rescanNextFrame();
    if (failed) {
        notice = {"Could not record: " + armScript.lastLine(), true};
        return;
    }
    if (!std::filesystem::exists(recordingFile)) {
        notice = {"Cancelled. Nothing was recorded.", false};
        return;
    }
    const std::string length = minutesAndSeconds(recordingSeconds(recordingFile));
    toast = {"Stopped: saved " + recordingName + " (" + length + ")", frameStart + kToastSeconds};
    notice = {"Saved " + recordingName + ", " + length + " long.", false};
    const bool endsAwayFromRest = source == Source::RecordWithSliders && screenArm.arm.pose != screenArm.restPose;
    if (endsAwayFromRest) notice.text += " It does not end at rest.";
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
