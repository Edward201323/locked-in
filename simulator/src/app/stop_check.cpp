#include "stop_check.h"

#include <cstdio>
#include <utility>

#include <pthread/qos.h>

#include "piece_work.h"

const char* const kNoRealGripWords = "How the real gripper holds a thing was never measured.";

std::string inWords(const StopOfRealArm& stop) {
    if (stop.seconds <= 0) return "The real arm would stop on its way to the start: " + stop.why + ".";
    char after[32];
    std::snprintf(after, sizeof after, "%.1f", stop.seconds);
    return std::string("The real arm would stop here after ") + after + " s: " + stop.why + ".";
}

namespace {

bool haveTheSameThings(SceneLayout one, SceneLayout other) {
    for (SceneLayout* const layout : {&one, &other}) {
        for (Part& part : layout->parts) {
            part.id = 0;
            if (!part.followsArm) continue;
            part.joints.clear();
            part.motorGoals.clear();
            part.jointsMadeBy = MadeBy::Sliders;
            part.job = {};
        }
    }
    return wouldBeSavedAlike(one, other);
}

}

StopCheck::StopCheck(const Arm& arm, const ArmSession& session, SceneEditor& editor, const std::string& streamerDir)
    : arm_(arm), session_(session), editor_(editor), script_(streamerDir + "/would_stop.py") {}

const RealArmTrial* StopCheck::answerFor(const std::string& file) const {
    if (!question_ || question_->file != file) return nullptr;
    const bool isForAnotherWorld = editor_.isBorrowed() && !question_->hasItsOwnWorld && !haveTheSameThings(question_->around, editor_.layout());
    return isForAnotherWorld ? nullptr : answer();
}

void StopCheck::forget() {
    question_.reset();
    askedAt_.reset();
    isBegun_ = false;
    answer_.reset();
    work_.cancel();
}

void StopCheck::ask(const std::string& file) {
    const std::optional<FileStamp> stamp = stampOf(file);
    if (!stamp) return forget();
    const bool isSame = question_ && question_->file == file && question_->stamp == *stamp;
    if (editor_.isBorrowed()) {
        if (!isSame && question_ && question_->file == file) forget();
        return;
    }
    if (isSame && (question_->hasItsOwnWorld || question_->around == editor_.layout())) return;
    const bool hasItsOwnWorld = !isSame && RecordedWorld::isIn(file);
    forget();
    question_ = Question{file, *stamp, hasItsOwnWorld, editor_.layout()};
}

void StopCheck::follow(double now) {
    const double kStaysTheSameSeconds = 0.4;
    const std::string trouble = work_.finishIfDone();
    if (!trouble.empty() && isBegun_) answer_ = RealArmTrial{std::nullopt, trouble};
    if (question_ && !editor_.isBorrowed() && !editor_.layout().arm()) forget();
    if (!question_ || isBegun_) return;
    if (!askedAt_) askedAt_ = now;
    const bool mustWait = now < *askedAt_ + kStaysTheSameSeconds || work_.isBusy() || session_.motorsOn() || editor_.isBusy() || editor_.isBorrowed() ||
                          (!question_->hasItsOwnWorld && partWithoutPieces(question_->around));
    if (mustWait) return;
    isBegun_ = true;
    const FindStop find = beginRealArmTrial(script_, {question_->file, question_->around, editor_.robot(), editor_.takeIdsForWorld()}, arm_);
    work_.start("", [this, find](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
        const RealArmTrial trial = find(cancelled);
        return [this, trial] {
            if (isBegun_) answer_ = trial;
        };
    });
}
