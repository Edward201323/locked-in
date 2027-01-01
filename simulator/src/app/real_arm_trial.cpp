#include "real_arm_trial.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <thread>

#include <pthread/qos.h>

#include "../process.h"
#include "piece_work.h"
#include "recorded_samples.h"
#include "scene_physics.h"
#include "world_trial.h"

namespace {

using Clock = std::chrono::steady_clock;

class WouldStopScript {
public:
    // Without this the program, which does not end when it is interrupted, would hold up the window for two seconds.
    ~WouldStopScript() { process_.closeInput(); }

    bool start(const std::string& script, const std::string& recording, const Arm& arm, std::string& error) {
        setenv("SO101_JOINTS", linesOfJoints(arm).c_str(), 1);
        const bool hasStarted = process_.start({script, recording}, error);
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

struct Surroundings {
    SceneLayout start;
    std::shared_ptr<const RecordedWorld> recorded;
    long recordingBegins = 0;
};

std::optional<Surroundings> surroundingsOf(const RecordingToTry& recording, std::string& error) {
    if (!RecordedWorld::isIn(recording.file)) return Surroundings{recording.around, nullptr, 0};
    const auto recorded = RecordedWorld::from(recording.file, recording.robot, recording.firstId, error);
    if (!recorded) return std::nullopt;
    Surroundings found{ScenePhysics::startOf(*recorded), recorded, 0};
    for (size_t i = 0; i < recorded->parts.size(); ++i) {
        const RecordedWorld::OfPart& of = recorded->parts[i];
        Part& part = found.start.parts[i];
        if (part.robot && !of.start.empty()) part.joints = of.start;
        if (part.followsArm && !of.told.isEmpty()) found.recordingBegins = of.told.firstStep();
    }
    return found;
}

RealArmTrial findStop(WouldStopScript& program, const RecordingToTry& recording, const Arm& arm, const std::atomic<bool>& cancelled) {
    pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
    std::string error;
    const std::optional<Surroundings> around = surroundingsOf(recording, error);
    if (!around) return {std::nullopt, error};
    if (!around->start.arm()) return {std::nullopt, "its world has no arm that follows the real one"};
    PieceWork pieceWork;
    while (partWithoutPieces(around->start) && !cancelled) {
        pieceWork.startCuttingPiecesOf(around->start);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::optional<WorldTrial> trial;
    long stepsDone = 0;
    while (const std::optional<std::string> line = cancelled ? std::nullopt : program.nextLine(cancelled)) {
        std::istringstream words(*line);
        std::string kind;
        words >> kind;
        if (kind == "plays_to_the_end") return {};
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
        const std::vector<double> joints = modelJointsFor(arm, goal->pose);
        if (!trial) trial.emplace(around->start, around->recorded, joints);
        const long stepsUntilThen = std::lround(goal->untilSeconds * physics::World::kStepsPerSecond);
        const long stepOfRecording = std::lround(goal->secondsOfRecording * physics::World::kStepsPerSecond);
        trial->goOn(static_cast<int>(stepsUntilThen - stepsDone), joints, around->recordingBegins + stepOfRecording);
        trial->noteAt(stepOfRecording);
        stepsDone = stepsUntilThen;
        program.answer(armWith(arm, trial->armJoints()).pose);
    }
    return {std::nullopt, program.lastLine().empty() ? "The trial ended without an answer." : program.lastLine()};
}

}

FindStop beginRealArmTrial(const std::string& script, const RecordingToTry& recording, const Arm& arm) {
    const auto program = std::make_shared<WouldStopScript>();
    std::string error;
    if (!program->start(script, recording.file, arm, error)) return [error](const std::atomic<bool>&) { return RealArmTrial{std::nullopt, error}; };
    return [program, recording, arm](const std::atomic<bool>& cancelled) { return findStop(*program, recording, arm, cancelled); };
}
