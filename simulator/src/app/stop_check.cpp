#include "stop_check.h"

#include <cstdio>
#include <utility>

#include "piece_work.h"

std::string inWords(const StopOfRealArm& stop) {
    if (stop.seconds <= 0) return "The real arm would stop on its way to the start: " + stop.why + ".";
    char after[32];
    std::snprintf(after, sizeof after, "%.1f", stop.seconds);
    return std::string("The real arm would stop here after ") + after + " s: " + stop.why + ".";
}

StopCheck::StopCheck(const Arm& arm, const ArmSession& session, SceneEditor& editor, const std::string& streamerDir)
    : arm_(arm), session_(session), editor_(editor), script_(streamerDir + "/would_stop.py") {}

bool StopCheck::isStillAsked(const std::string& file, std::filesystem::file_time_type writtenAt) const {
    if (!question_ || question_->file != file || question_->writtenAt != writtenAt) return false;
    return question_->hasItsOwnWorld || question_->around == editor_.layout();
}

void StopCheck::ask(const std::string& file) {
    if (editor_.isBorrowed()) return;
    std::error_code missing;
    const auto writtenAt = std::filesystem::last_write_time(file, missing);
    if (missing || isStillAsked(file, writtenAt)) return;
    question_ = Question{file, writtenAt, RecordedWorld::isIn(file), editor_.layout()};
    askedAt_.reset();
    isBegun_ = false;
    answer_.reset();
    work_.cancel();
}

void StopCheck::follow(double now) {
    const double kStaysTheSameSeconds = 0.4;
    const std::string trouble = work_.finishIfDone();
    if (!trouble.empty()) answer_ = RealArmTrial{std::nullopt, trouble};
    if (!question_ || isBegun_) return;
    if (!askedAt_) askedAt_ = now;
    const bool mustWait = now < *askedAt_ + kStaysTheSameSeconds || work_.isBusy() || session_.motorsOn() || editor_.isBusy() ||
                          (!question_->hasItsOwnWorld && partWithoutPieces(question_->around));
    if (mustWait) return;
    isBegun_ = true;
    const FindStop find = beginRealArmTrial(script_, {question_->file, question_->around, editor_.robot(), editor_.takeIdsForWorld()}, arm_);
    work_.start("", [this, find](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        const RealArmTrial trial = find(cancelled);
        const bool isOutdated = cancelled;
        return [this, trial, isOutdated] {
            if (!isOutdated) answer_ = trial;
        };
    });
}
