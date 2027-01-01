#include "rehearsal.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "../process.h"
#include "recorded_samples.h"

Rehearsal rehearseOnRealArm(const std::string& script, const std::string& recording, const std::vector<double>& joints, const Arm& arm) {
    using Clock = std::chrono::steady_clock;
    const auto kLongest = std::chrono::seconds(30);
    std::vector<std::string> command = {script, recording};
    for (const double value : armWith(arm, joints).pose) {
        char word[32];
        std::snprintf(word, sizeof word, "%.17g", value);
        command.push_back(word);
    }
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
    double first = 0;
    for (const std::string& line : program.takeLines()) {
        const std::optional<RecordedSample> sample = parseRecordedSample(line);
        if (!sample) continue;
        if (moments.empty()) first = sample->seconds;
        moments.push_back({sample->seconds - first, modelJointsFor(arm, sample->pose)});
    }
    return {RecordedMoves::of(std::move(moments)), "The real arm's program gave no poses."};
}
