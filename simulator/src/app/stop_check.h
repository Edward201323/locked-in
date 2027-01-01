#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "arm_session.h"
#include "background_work.h"
#include "real_arm_trial.h"
#include "scene_editor.h"

extern const char* const kNoRealGripWords;

std::string inWords(const StopOfRealArm& stop);

class StopCheck {
public:
    StopCheck(const Arm& arm, const ArmSession& session, SceneEditor& editor, const std::string& streamerDir);

    void ask(const std::string& file);
    const RealArmTrial* answer() const { return answer_ ? &*answer_ : nullptr; }
    const RealArmTrial* answerFor(const std::string& file) const { return question_ && question_->file == file ? answer() : nullptr; }
    void follow(double now);
    bool isLooking() const { return question_ && !answer_; }

private:
    struct Question {
        std::string file;
        std::filesystem::file_time_type writtenAt;
        bool hasItsOwnWorld = false;
        SceneLayout around;
    };
    void forget();
    bool isSameFile(const std::string& file, std::filesystem::file_time_type writtenAt) const;

    const Arm& arm_;
    const ArmSession& session_;
    SceneEditor& editor_;
    const std::string script_;
    std::optional<Question> question_;
    std::optional<double> askedAt_;
    bool isBegun_ = false;
    int questionNumber_ = 0;
    std::optional<RealArmTrial> answer_;
    BackgroundWork work_;  // Stays last: it waits for the work, which uses the members above.
};
