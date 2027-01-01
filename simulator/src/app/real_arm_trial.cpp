#include "real_arm_trial.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <thread>
#include <utility>

#include <pthread/qos.h>

#include "../process.h"
#include "piece_work.h"
#include "recorded_samples.h"
#include "scene_physics.h"
#include "world_trial.h"

namespace {

using Clock = std::chrono::steady_clock;

class RealArmProgram {
public:
    // Without this the program, which does not end when it is interrupted, would hold up the window for two seconds.
    ~RealArmProgram() { process_.closeInput(); }

    bool start(const std::vector<std::string>& command, const Arm& arm, std::string& error) {
        setenv("SO101_JOINTS", linesOfJoints(arm).c_str(), 1);
        const bool hasStarted = process_.start(command, error);
        unsetenv("SO101_JOINTS");
        return hasStarted;
    }

    std::optional<std::string> nextLine(const std::atomic<bool>& cancelled) {
        const auto kAnswersWithin = std::chrono::seconds(30);
        const auto askedAt = Clock::now();
        while (waiting_.empty()) {
            const bool isRunning = process_.pollRunning();
            waiting_ = process_.takeLines();
            std::reverse(waiting_.begin(), waiting_.end());
            const auto waited = Clock::now() - askedAt;
            if (waiting_.empty() && (!isRunning || cancelled || waited > kAnswersWithin)) return std::nullopt;
            const bool answersSoon = waited < std::chrono::milliseconds(2);
            if (waiting_.empty() && answersSoon) std::this_thread::yield();
            if (waiting_.empty() && !answersSoon) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::string line = std::move(waiting_.back());
        waiting_.pop_back();
        return line;
    }

    void startPlaying() {
        if (std::exchange(hasPlayed_, true)) process_.send("again\n");
    }

    void answer(const Pose& pose) {
        std::string words;
        for (const double value : pose) words += formattedExactly(value);
        process_.send(words + "\n");
    }

    const std::string& lastLine() const { return process_.lastLine(); }

private:
    static std::string formattedExactly(double value) {
        char word[40];
        std::snprintf(word, sizeof word, "%.9f ", value);
        return word;
    }

    ChildProcess process_;
    std::vector<std::string> waiting_;
    bool hasPlayed_ = false;
};

struct Goal {
    double untilSeconds = 0, secondsOfRecording = 0;
    Pose pose{};
};

std::optional<Goal> goalIn(std::istringstream& words) {
    Goal goal;
    words >> goal.untilSeconds >> goal.secondsOfRecording;
    for (double& value : goal.pose) words >> value;
    return words ? std::optional(goal) : std::nullopt;
}

RealArmTrial play(RealArmProgram& program, const WorldOfRecording& around, const WorldErrors& errors, const Arm& arm, const std::atomic<bool>& cancelled) {
    const double kSettlesSeconds = 1;
    pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
    if (!around.start.arm()) return {std::nullopt, "its world has no arm that follows the real one"};
    waitForPiecesOf(around.start, cancelled);
    program.startPlaying();
    std::optional<WorldTrial> trial;
    long stepsDone = 0, lastStep = 0;
    std::vector<double> joints;
    while (const std::optional<std::string> line = cancelled ? std::nullopt : program.nextLine(cancelled)) {
        std::istringstream words(*line);
        std::string kind;
        words >> kind;
        if (kind == "plays_to_the_end") {
            if (!trial) return {};
            const long settles = std::lround(kSettlesSeconds * physics::World::kStepsPerSecond);
            trial->goOn(static_cast<int>(settles), joints, lastStep);
            trial->noteAt(lastStep - around.recordingBegins + settles);
            return {std::nullopt, "", trial->takeWhatHappened(), trial->pressedButtons()};
        }
        if (kind == "stops") {
            StopOfRealArm stop;
            words >> stop.seconds >> std::ws;
            std::getline(words, stop.why);
            std::replace(stop.why.begin(), stop.why.end(), '_', ' ');
            if (trial) stop.world = trial->takeWhatHappened();
            return {stop, ""};
        }
        const std::optional<Goal> goal = kind == "until" ? goalIn(words) : std::nullopt;
        if (!goal) continue;
        joints = modelJointsFor(arm, goal->pose);
        if (!trial) trial.emplace(arm, around.start, around.recorded, joints, errors);
        const long stepsUntilThen = std::lround(goal->untilSeconds * physics::World::kStepsPerSecond);
        lastStep = around.recordingBegins + std::lround(goal->secondsOfRecording * physics::World::kStepsPerSecond);
        trial->goOn(static_cast<int>(stepsUntilThen - stepsDone), joints, lastStep);
        trial->noteAt(lastStep - around.recordingBegins);
        stepsDone = stepsUntilThen;
        program.answer(armWith(arm, trial->armJoints()).pose);
    }
    return {std::nullopt, program.lastLine().empty() ? "The trial ended without an answer." : program.lastLine()};
}

PlayAsRealArm playerFrom(const std::vector<std::string>& command, const Arm& arm) {
    const auto program = std::make_shared<RealArmProgram>();
    std::string error;
    if (!program->start(command, arm, error)) {
        return [error](const WorldOfRecording&, const WorldErrors&, const std::atomic<bool>&) { return RealArmTrial{std::nullopt, error}; };
    }
    return [program, arm](const WorldOfRecording& around, const WorldErrors& errors, const std::atomic<bool>& cancelled) {
        return play(*program, around, errors, arm, cancelled);
    };
}

}

std::string inWords(const StopOfRealArm& stop) {
    if (stop.seconds <= 0) return "The real arm would stop on its way to the start: " + stop.why + ".";
    char after[32];
    std::snprintf(after, sizeof after, "%.1f", stop.seconds);
    return std::string("The real arm would stop here after ") + after + " s: " + stop.why + ".";
}

std::optional<WorldOfRecording> worldOf(const RecordingToTry& recording, std::string& error) {
    if (!RecordedWorld::isIn(recording.file)) return WorldOfRecording{recording.around, nullptr, 0};
    const auto recorded = RecordedWorld::from(recording.file, recording.robot, recording.firstId, error);
    if (!recorded) return std::nullopt;
    WorldOfRecording found{ScenePhysics::startOf(*recorded), recorded, 0};
    for (size_t i = 0; i < recorded->parts.size(); ++i) {
        const RecordedWorld::OfPart& of = recorded->parts[i];
        Part& part = found.start.parts[i];
        if (part.robot && !of.start.empty()) part.joints = of.start;
        if (part.followsArm && !of.told.isEmpty()) found.recordingBegins = of.told.firstStep();
    }
    return found;
}

PlayAsRealArm beginPlayingAsRealArm(const std::string& script, const std::string& file, const Arm& arm) {
    return playerFrom({script, file, "--again"}, arm);
}

FindStop beginRealArmTrial(const std::string& script, const RecordingToTry& recording, const Arm& arm) {
    return [play = playerFrom({script, recording.file}, arm), recording](const std::atomic<bool>& cancelled) {
        std::string error;
        const std::optional<WorldOfRecording> around = worldOf(recording, error);
        return around ? play(*around, {}, cancelled) : RealArmTrial{std::nullopt, error};
    };
}
