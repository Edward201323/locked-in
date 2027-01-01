#include "rehearsal.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "../process.h"
#include "recorded_samples.h"

namespace {

std::optional<RecordedMoves::WayIfItHolds> wayIfItHolds(const Arm& arm, const std::vector<RecordedMoves::Moment>& ifNot,
                                                        std::vector<RecordedMoves::Moment> after, std::optional<double> widerThan) {
    if (!widerThan || after.empty()) return std::nullopt;
    const auto partsAt = std::find_if(ifNot.begin(), ifNot.end(), [&](const auto& moment) { return moment.seconds >= after.front().seconds; });
    const double beginsAt = partsAt == ifNot.begin() ? 0 : std::prev(partsAt)->seconds;
    after.insert(after.begin(), ifNot.begin(), partsAt);
    Pose jaw{};
    jaw[kGripper] = *widerThan;
    const int joint = arm.jointMaps[kGripper].modelJoint;
    return RecordedMoves::WayIfItHolds{beginsAt, joint, modelJointsFor(arm, jaw)[joint], RecordedMoves::of(std::move(after))};
}

}

Rehearsal rehearseOnRealArm(const std::string& script, const std::string& recording, const std::vector<double>& joints, const Arm& arm) {
    using Clock = std::chrono::steady_clock;
    const auto kLongest = std::chrono::seconds(30);
    std::vector<std::string> command = {script, recording};
    for (const double value : armWith(arm, joints).pose) {
        char word[32];
        std::snprintf(word, sizeof word, "%.15f", value);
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
    std::vector<RecordedMoves::Moment> moments, ifItHolds;
    std::optional<double> widerThan;
    double first = 0;
    for (const std::string& line : program.takeLines()) {
        const std::string kIfItHolds = "# if_jaw_wider_than ";
        if (line.rfind(kIfItHolds, 0) == 0) widerThan = std::stod(line.substr(kIfItHolds.size()));
        const std::optional<RecordedSample> sample = parseRecordedSample(line);
        if (!sample) continue;
        if (moments.empty()) first = sample->seconds;
        (widerThan ? ifItHolds : moments).push_back({sample->seconds - first, modelJointsFor(arm, sample->pose)});
    }
    return {RecordedMoves::of(moments, wayIfItHolds(arm, moments, std::move(ifItHolds), widerThan)), "The real arm's program gave no poses."};
}
