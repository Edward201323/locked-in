#include "world_tries.h"

#include <algorithm>
#include <map>
#include <utility>

#include "piece_work.h"

using Kind = TriedMove::Kind;

WorldTries::WorldTries(const Arm& arm, const ArmSession& session, SceneEditor& editor, const ScenePhysics& physics, const ArmInHand& hand,
                       const Grabber& grabber, const std::string& streamerDir)
    : arm_(arm), session_(session), editor_(editor), physics_(physics), hand_(hand), grabber_(grabber), script_(streamerDir + "/would_stop.py") {}

std::string WorldTries::whyNot() const {
    if (session_.motorsOn()) return "The real arm is at work. " + session_.howToFreeArm();
    if (editor_.isBorrowed()) return "Close the recording first.";
    if (editor_.isBusy()) return "Wait a moment: " + editor_.busyWith();
    return "";
}

std::string WorldTries::whyNotGrab(const Part& thing) const {
    const Part* const robot = hand_.chosen();
    if (!robot) return "There is no SO-101 here.";
    if (!robot->isAnchored) return "Anchor " + robot->name + " first. Loose, it tips over when it reaches out.";
    if (robot->job.kind == ArmJob::Kind::Recording) return "The job of " + robot->name + " is to play " + robot->job.recording + ".";
    if (grabber_.isAtWork()) return robot->name + " is grabbing. Stop it first.";
    if (const Part* const held = grabber_.thingHeld()) return robot->name + " holds " + held->name + ". Let go of it first.";
    return Grabber::canBeTaken(thing) ? whyNot() : thing.name + " can't be grabbed.";
}

std::vector<double> WorldTries::followerJoints() const {
    const std::vector<double>& without = physics_.armJointsWithoutPhysics();
    return physics_.isOn() ? physics_.armJoints().value_or(without) : without;
}

SceneLayout WorldTries::layoutNow() const { return physics_.isOn() ? physics_.asItIsNow(editor_.layout()) : editor_.layout(); }

void WorldTries::tryGrab(const Part& thing) {
    if (!whyNotGrab(thing).empty()) return;
    GrabToTry grab{layoutNow(), followerJoints(), hand_.chosen()->id, thing.id, std::nullopt, hand_.collision().selfPenetrationAsItIsNow()};
    ask({{thing.id}, Kind::Grab, "Grab " + thing.name, [this, grab](const std::atomic<bool>& cancelled) {
        waitForPiecesOf(grab.start, cancelled);
        return planned(arm_, grab, cancelled);
    }});
}

void WorldTries::tryPlace() {
    const Part* const thing = grabber_.thingHeld();
    const std::optional<PlaceWish> wish = grabber_.choosing().wish();
    const Grabber::BeforeGrab* const before = thing ? grabber_.beforeGrabOf(thing->id) : nullptr;
    if (!wish || !before || !whyNot().empty()) return;
    GrabToTry grab{before->layout, before->followerJoints, before->arm, before->thing, wish, hand_.collision().selfPenetrationAsItIsNow()};
    ask({{thing->id}, Kind::PutDown, "Put " + thing->name + " down", [this, grab](const std::atomic<bool>& cancelled) {
        return planned(arm_, grab, cancelled);
    }});
}

void WorldTries::tryJob(const Part& robot, const RecordingList& recordings) {
    if (!whyNot().empty()) return;
    const SceneLayout layout = editor_.layout();
    std::map<std::string, std::string> paths;
    for (const Part& part : layout.parts) {
        if (part.job.kind == ArmJob::Kind::Recording) paths[NameOfMoves(part.job.recording).recording] = recordings.pathToPlay(NameOfMoves(part.job.recording).recording);
    }
    const std::string file = paths[NameOfMoves(robot.job.recording).recording];
    const auto isPlaying = [](const Part& part) { return part.robot && part.job.kind == ArmJob::Kind::Recording; };
    const bool isOnlyOne = std::count_if(layout.parts.begin(), layout.parts.end(), isPlaying) == 1;
    const bool isForRealArm = isOnlyOne && robot.followsArm && NameOfMoves(robot.job.recording).arm.empty() && RecordedWorld::mayMoveRealArm(file, arm_);
    const auto plan = [this, layout, joints = physics_.armJointsWithoutPhysics(), paths](const std::atomic<bool>& cancelled) {
        waitForPiecesOf(layout, cancelled);
        return planned(arm_, layout, joints, [&](const std::string& name) { return paths.at(name); });
    };
    ask({{robot.id}, Kind::Recording, "Play " + robot.job.recording, plan, isForRealArm ? file : ""});
}

void WorldTries::tryRecording(const std::string& name, const std::string& file) {
    if (!whyNot().empty()) return;
    const bool isForRealArm = editor_.layout().arm() && RecordedWorld::mayMoveRealArm(file, arm_);
    const RecordingToTry recording{file, editor_.layout(), editor_.robot(), editor_.takeIdsForWorld()};
    const auto plan = [this, recording, joints = physics_.armJointsWithoutPhysics()](const std::atomic<bool>& cancelled) {
        PlannedMove move = planned(arm_, recording, joints);
        if (move.move) waitForPiecesOf(move.move->start, cancelled);
        return move;
    };
    ask({{0, name}, Kind::Recording, "Play " + name, plan, isForRealArm ? file : ""});
}

void WorldTries::ask(Question question) {
    if (answer_ && answer_->whyNot.empty()) last_ = std::move(answer_);
    stop();
    question.asAsked = editor_.layout();
    question_ = std::move(question);
}

void WorldTries::stop() {
    question_.reset();
    answer_.reset();
    tried_.reset();
    failure_.reset();
    realArms_.clear();
    isBegun_ = false;
    work_.cancel();
}

void WorldTries::begin() {
    isBegun_ = true;
    done_ = std::make_shared<std::atomic<int>>(0);
    work_.start("", [this, plan = question_->plan, kind = question_->kind, name = question_->name, realArms = std::exchange(realArms_, {}), done = done_](const std::atomic<bool>& cancelled) mutable -> BackgroundWork::Finish {
        auto tried = std::make_shared<Tried>(tryInAllWorlds(plan, std::move(realArms), arm_, *done, cancelled));
        tried->answer.kind = kind;
        tried->answer.name = name;
        return [this, tried, done] {
            if (done != done_ || !isBegun_) return;
            answer_ = std::move(tried->answer);
            tried_ = std::move(tried->move);
            together_ = std::move(tried->together);
        };
    });
}

bool WorldTries::canShowFailure() const { return tried_ && answer_ && !answer_->failedMostOften().empty() && !work_.isBusy() && !failure_ && whyNot().empty(); }

void WorldTries::showFailure() {
    if (!canShowFailure()) return;
    const std::string how = answer_->failedMostOften();
    const auto world = std::find_if(answer_->outcomes.begin(), answer_->outcomes.end(), [&](const Outcome& outcome) { return outcome.how == how; }) - answer_->outcomes.begin();
    work_.start("", [this, how, move = *tried_, errors = errorsIn(static_cast<int>(world), *tried_, together_), done = done_](const std::atomic<bool>& cancelled) -> BackgroundWork::Finish {
        const PlayedMove seen = played(move, errors, arm_, Keep::WholeWay, cancelled);
        return [this, how, done, world = seen.world] {
            if (done == done_ && answer_ && world) failure_ = Failure{how, world};
        };
    });
}

void WorldTries::follow(WorldPlayer& player) {
    const std::string trouble = work_.finishIfDone();
    if (!trouble.empty() && isBegun_ && !answer_) answer_ = TriesAnswer{question_->kind, question_->name, {}, trouble};
    if (!question_) return;
    const bool isOtherWorld = !editor_.isBorrowed() && !(editor_.layout() == question_->asAsked);
    if (isOtherWorld && answer_ && answer_->whyNot.empty()) last_ = answer_;
    if (isOtherWorld || session_.motorsOn()) return stop();
    if (failure_ && player.whyNotShow().empty()) {
        player.showSlightlyWrong(failure_->how, failure_->world);
        failure_.reset();
    }
    if (isBegun_ || work_.isBusy()) return;
    const bool needsRealArms = !question_->playsAsRealArm.empty() && realArms_.size() < threadsForTries();
    if (needsRealArms) return realArms_.push_back(beginPlayingAsRealArm(script_, question_->playsAsRealArm, arm_));
    begin();
}
