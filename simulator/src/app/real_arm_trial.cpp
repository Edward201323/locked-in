#include "real_arm_trial.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <thread>
#include <utility>

#include "../process.h"
#include "piece_work.h"
#include "recorded_samples.h"
#include "scene_physics.h"
#include "world_trial.h"

namespace {

using Clock = std::chrono::steady_clock;

class WouldStopScript {
public:
    // Without this a program that does not end when it is interrupted would hold up the window for two seconds.
    ~WouldStopScript() { process_.closeInput(); }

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

enum class LooksFor { Collisions, HowItEnds };

class WholeWay {
public:
    WholeWay(const WorldTrial& trial, const SceneLayout& start) : watch(start, trial.bodies()), world_(trial.emptyNotes()) { trial.noteIn(*world_, 0); }

    void goesOn(const WorldTrial& trial, long stepNow, double secondsOfRecording) {
        trial.noteIn(*world_, stepNow);
        goals_.push_back({stepNow, secondsOfRecording});
    }
    void setsOffHome(long stepNow) { homeBegins_ = stepNow; }

    RealArmTrial answer(std::optional<StopOfRealArm> stop) const {
        const bool stops = stop.has_value();
        RealArmTrial trial{std::move(stop), "", watch.foundOn(*world_, stops), world_};
        std::vector<Collision>& all = trial.collisions;
        for (Collision& collision : all) tellWhen(collision);
        std::vector<Collision> each;
        for (const Collision& one : all) {
            const bool isTriedAgain = one.during != Collision::During::Recording && std::any_of(each.begin(), each.end(), [&](const Collision& before) {
                return before.during == one.during && before.partHit == one.partHit && before.who == one.who && before.kind >= one.kind;
            });
            if (!isTriedAgain) each.push_back(one);
        }
        all = std::move(each);
        return trial;
    }

    CollisionWatch watch;

private:
    struct AtGoal {
        long until = 0;
        double secondsOfRecording = 0;
    };

    void tellWhen(Collision& collision) const {
        const auto goal = std::upper_bound(goals_.begin(), goals_.end(), collision.step, [](long step, const AtGoal& at) { return step < at.until; });
        collision.seconds = collision.step * physics::World::kStepSeconds;
        collision.during = Collision::During::WayToStart;
        if (homeBegins_ && collision.step >= *homeBegins_) {
            collision.during = Collision::During::WayHome;
            collision.seconds -= *homeBegins_ * physics::World::kStepSeconds;
        } else if (goal != goals_.end() && goal->secondsOfRecording > 0) {
            collision.during = Collision::During::Recording;
            collision.seconds = goal->secondsOfRecording;
        }
    }

    std::shared_ptr<RecordedWorld> world_;
    std::vector<AtGoal> goals_;
    std::optional<long> homeBegins_;
};

RealArmTrial play(WouldStopScript& program, const WorldOfRecording& around, const WorldErrors& errors, const Arm& arm, LooksFor what, const std::atomic<bool>& cancelled) {
    const double kSettlesSeconds = 1;
    if (!around.start.arm()) return {std::nullopt, "its world has no arm that follows the real one"};
    waitForPiecesOf(around.start, cancelled);
    program.startPlaying();
    std::optional<WorldTrial> trial;
    std::optional<WholeWay> wholeWay;
    long stepsDone = 0, lastStep = 0;
    std::vector<double> joints;
    while (const std::optional<std::string> line = cancelled ? std::nullopt : program.nextLine(cancelled)) {
        std::istringstream words(*line);
        std::string kind;
        words >> kind;
        if (kind == "way_home" && wholeWay) wholeWay->setsOffHome(stepsDone);
        if (kind == "plays_to_the_end") {
            if (wholeWay) return wholeWay->answer(std::nullopt);
            if (!trial) return {};
            const long settles = std::lround(kSettlesSeconds * physics::World::kStepsPerSecond);
            trial->goOn(static_cast<int>(settles), joints, lastStep);
            trial->noteAt(lastStep - around.recordingBegins + settles);
            RealArmTrial played;
            played.playedToTheEnd = trial->takeWhatHappened();
            played.pressedButtons = trial->pressedButtons();
            return played;
        }
        if (kind == "stops") {
            StopOfRealArm stop;
            words >> stop.seconds >> std::ws;
            std::getline(words, stop.why);
            std::replace(stop.why.begin(), stop.why.end(), '_', ' ');
            if (trial) stop.world = trial->takeWhatHappened();
            return wholeWay ? wholeWay->answer(stop) : RealArmTrial{stop, ""};
        }
        const std::optional<Goal> goal = kind == "until" ? goalIn(words) : std::nullopt;
        if (!goal) continue;
        joints = modelJointsFor(arm, goal->pose);
        if (!trial) {
            trial.emplace(arm, around.start, around.recorded, joints, errors);
            if (what == LooksFor::Collisions) wholeWay.emplace(*trial, around.start);
        }
        const long stepsUntilThen = std::lround(goal->untilSeconds * physics::World::kStepsPerSecond);
        const long stepOfRecording = std::lround(goal->secondsOfRecording * physics::World::kStepsPerSecond);
        lastStep = around.recordingBegins + stepOfRecording;
        trial->goOn(static_cast<int>(stepsUntilThen - stepsDone), joints, lastStep, wholeWay ? &wholeWay->watch : nullptr);
        trial->noteAt(stepOfRecording);
        stepsDone = stepsUntilThen;
        if (wholeWay) wholeWay->goesOn(*trial, stepsDone, goal->secondsOfRecording);
        program.answer(armWith(arm, trial->armJoints()).pose);
    }
    return {std::nullopt, program.lastLine().empty() ? "The trial ended without an answer." : program.lastLine()};
}

PlayAsRealArm playerFrom(const std::vector<std::string>& command, const Arm& arm, LooksFor what) {
    const auto program = std::make_shared<WouldStopScript>();
    std::string error;
    if (!program->start(command, arm, error)) {
        return [error](const WorldOfRecording&, const WorldErrors&, const std::atomic<bool>&) { return RealArmTrial{std::nullopt, error}; };
    }
    return [program, arm, what](const WorldOfRecording& around, const WorldErrors& errors, const std::atomic<bool>& cancelled) {
        return play(*program, around, errors, arm, what, cancelled);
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
    return playerFrom({script, file, "--again"}, arm, LooksFor::HowItEnds);
}

FindStop beginRealArmTrial(const std::string& script, const RecordingToTry& recording, const Arm& arm) {
    return [play = playerFrom({script, recording.file}, arm, LooksFor::Collisions), recording](const std::atomic<bool>& cancelled) {
        std::string error;
        const std::optional<WorldOfRecording> around = worldOf(recording, error);
        return around ? play(*around, {}, cancelled) : RealArmTrial{std::nullopt, error};
    };
}
