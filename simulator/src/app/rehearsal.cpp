#include "rehearsal.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <thread>

#include "../process.h"
#include "recorded_samples.h"
#include "scratch_folder.h"

namespace {

std::string plainNumber(double value) {
    char word[32];
    std::snprintf(word, sizeof word, "%.15f", value);
    return word;
}

struct CopyOfRecording {
    ScratchFolder folder;
    std::string path;

    explicit CopyOfRecording(const std::filesystem::path& recording) : path((folder.path / recording.filename()).string()) {
        std::error_code ignored;
        std::filesystem::copy_file(recording, path, ignored);
    }
};

Rehearsal rehearse(const std::string& script, const std::shared_ptr<const CopyOfRecording>& recording, const std::vector<double>& joints, const Arm& arm, std::optional<double> jawOnTheWayHome) {
    using Clock = std::chrono::steady_clock;
    const auto kLongest = std::chrono::seconds(30);
    std::vector<std::string> command = {script, recording->path};
    for (const double value : armWith(arm, joints).pose) command.push_back(plainNumber(value));
    if (jawOnTheWayHome) command.push_back("--jaw=" + plainNumber(*jawOnTheWayHome));
    ChildProcess program;
    std::string error;
    setenv("SO101_JOINTS", linesOfJoints(arm).c_str(), 1);
    const bool hasStarted = program.start(command, error);
    unsetenv("SO101_JOINTS");
    if (!hasStarted) return {nullptr, error};
    const auto giveUpAt = Clock::now() + kLongest;
    while (program.pollRunning()) {
        if (Clock::now() > giveUpAt) return {nullptr, "The real arm's program took too long to work out its way."};
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (program.exitCode() != 0) return {nullptr, program.lastLine()};
    std::vector<RecordedMoves::Moment> moments;
    std::optional<double> wayHomeBegins;
    bool mayHoldSomething = false;
    double first = 0;
    for (const std::string& line : program.takeLines()) {
        const std::string kWayHomeBegins = "# way_home_begins ";
        if (line.rfind(kWayHomeBegins, 0) == 0) wayHomeBegins = std::atof(line.c_str() + kWayHomeBegins.size()) - first;
        mayHoldSomething = mayHoldSomething || line == "# may_hold_something";
        const std::optional<RecordedSample> sample = parseRecordedSample(line);
        if (!sample) continue;
        if (moments.empty()) first = sample->seconds;
        moments.push_back({sample->seconds - first, modelJointsFor(arm, sample->pose)});
    }
    if (!wayHomeBegins || jawOnTheWayHome) return {RecordedMoves::of(std::move(moments)), "The real arm's program gave no poses."};
    const int jaw = arm.jointMaps[kGripper].modelJoint;
    const auto withJawHeldAt = [=, &arm](double angle) {
        std::vector<double> held = joints;
        held[jaw] = angle;
        return rehearse(script, recording, joints, arm, poseValueFor(arm, kGripper, held)).moves;
    };
    return {RecordedMoves::of(std::move(moments), RecordedMoves::WayHome{*wayHomeBegins, jaw, mayHoldSomething, withJawHeldAt}), ""};
}

}

Rehearsal rehearseOnRealArm(const std::string& script, const std::string& recording, const std::vector<double>& joints, const Arm& arm) {
    return rehearse(script, std::make_shared<const CopyOfRecording>(recording), joints, arm, std::nullopt);
}
