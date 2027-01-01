#include "rehearsal.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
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

double jawIn(const Arm& arm, double angle) {
    std::vector<double> joints(arm.robot.joints.size());
    joints[arm.jointMaps[kGripper].modelJoint] = angle;
    return poseValueFor(arm, kGripper, joints);
}

std::optional<std::string> after(const std::string& beginning, const std::string& line) {
    if (line.rfind(beginning, 0) != 0) return std::nullopt;
    return line.substr(beginning.size());
}

class ProgramOfRealArm : public RealArmProgram {
public:
    ProgramOfRealArm(const std::filesystem::path& recording, const Arm& arm)
        : recording_((folder_.path / recording.filename()).string()), arm_(arm) {
        std::error_code ignored;
        std::filesystem::copy_file(recording, recording_, ignored);
    }

    ~ProgramOfRealArm() override { program_.closeInput(); }

    Rehearsal start(const std::string& script, const std::vector<double>& joints, const std::shared_ptr<RealArmProgram>& self) {
        std::vector<std::string> command = {script, recording_};
        for (const double value : armWith(arm_, joints).pose) command.push_back(plainNumber(value));
        command.push_back("--screen=" + jawsFile().string());
        std::string error;
        setenv("SO101_JOINTS", linesOfJoints(arm_).c_str(), 1);
        const bool hasStarted = program_.start(command, error);
        unsetenv("SO101_JOINTS");
        if (!hasStarted) return {nullptr, error};
        const Heard heard = hear();
        if (!isReady_) return {nullptr, program_.exitCode() > 128 ? "The real arm's program took too long to work out its way." : program_.lastLine()};
        return {RecordedMoves::of(heard.moments, RecordedMoves::RealArm{arm_.jointMaps[kGripper].modelJoint, mayHoldAtTheEnd_, self}), "The real arm's program gave no poses."};
    }

    Heard playAgain(const std::vector<JawAt>& known) override {
        {
            std::ofstream file(jawsFile());
            for (const JawAt& jaw : known) file << plainNumber(jaw.seconds) << " " << plainNumber(jawIn(arm_, jaw.angle)) << "\n";
        }
        program_.send("again\n");
        return hear();
    }

    Heard tellJaw(double angle) override {
        program_.send(plainNumber(jawIn(arm_, angle)) + "\n");
        return hear();
    }

private:
    std::filesystem::path jawsFile() const { return folder_.path / "jaws"; }

    Heard hear() {
        using Clock = std::chrono::steady_clock;
        const auto giveUpAt = Clock::now() + std::chrono::seconds(30);
        Heard heard;
        while (Clock::now() < giveUpAt) {
            const bool isRunning = program_.pollRunning();
            for (const std::string& line : program_.takeLines()) {
                if (understand(line, heard)) return heard;
            }
            if (!isRunning) break;
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
        program_.closeInput();
        program_.stop();
        heard.isGone = true;
        heard.warnings.push_back("The real arm's program has stopped answering, so the arm here no longer shows what the real one would do.");
        return heard;
    }

    bool understand(const std::string& line, Heard& heard) {
        if (const auto asks = after("# asks ", line)) heard.asksForJawAt = std::atof(asks->c_str());
        if (const auto says = after("# says ", line)) heard.warnings.push_back(*says);
        mayHoldAtTheEnd_ = mayHoldAtTheEnd_ || line == "# may_hold_something";
        isReady_ = isReady_ || line == "# ready";
        if (const std::optional<RecordedSample> sample = parseRecordedSample(line)) {
            if (!beginsAt_) beginsAt_ = sample->seconds;
            heard.moments.push_back({sample->seconds - *beginsAt_, modelJointsFor(arm_, sample->pose)});
        }
        return heard.asksForJawAt || line == "# ready" || line == "# ends";
    }

    ScratchFolder folder_;
    std::string recording_;
    const Arm& arm_;
    ChildProcess program_;
    std::optional<double> beginsAt_;
    bool mayHoldAtTheEnd_ = false, isReady_ = false;
};

}

Rehearsal rehearseOnRealArm(const std::string& script, const std::string& recording, const std::vector<double>& joints, const Arm& arm) {
    try {
        const auto program = std::make_shared<ProgramOfRealArm>(recording, arm);
        return program->start(script, joints, program);
    } catch (const std::filesystem::filesystem_error&) {
        return {nullptr, "There is no room for a copy of the recording."};
    }
}
