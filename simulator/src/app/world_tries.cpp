#include "world_tries.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include <pthread/qos.h>

using Kind = TriedMove::Kind;

WorldTries::WorldTries(const Arm& arm, const ArmSession& session, SceneEditor& editor, const ScenePhysics& physics, const ArmInHand& hand,
                       const Grabber& grabber, const std::string& streamerDir)
    : arm_(arm), session_(session), editor_(editor), physics_(physics), hand_(hand), grabber_(grabber), script_(streamerDir + "/would_stop.py") {}

WorldTries::~WorldTries() { endAtOnce(std::move(realArms_)); }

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

bool WorldTries::isAbout(const About& about) const {
    const Part* const robot = hand_.chosen();
    return question_ && question_->about == about && (!question_->arm || (robot && robot->id == question_->arm));
}

void WorldTries::tryGrab(const Part& thing) {
    if (!whyNotGrab(thing).empty()) return;
    const int arm = hand_.chosen()->id;
    GrabToTry grab{layoutNow(), followerJoints(), arm, thing.id, std::nullopt, hand_.collision().selfPenetrationAsItIsNow()};
    ask({{thing.id}, arm, Kind::Grab, "Grab " + thing.name, [this, grab](const std::atomic<bool>& cancelled) { return planned(arm_, grab, cancelled); }});
}

void WorldTries::tryPlace() {
    const std::optional<PlaceWish> wish = grabber_.choosing().wish();
    const Grabber::BeforeGrab* const before = grabber_.beforeThisGrab();
    if (!grabber_.choosing().isOn() || !before) return;
    const std::string why = !wish && !grabber_.choosing().place() ? "Point at a place first, then press T." : whyNot();
    if (!why.empty()) editor_.notice = {why, true};
    if (!wish || !why.empty()) return;
    GrabToTry grab{before->layout, before->followerJoints, before->arm, before->thing, wish, hand_.collision().selfPenetrationAsItIsNow()};
    ask({{before->thing}, before->arm, Kind::PutDown, "Put " + editor_.nameOf(before->thing) + " down", [this, grab](const std::atomic<bool>& cancelled) {
        return planned(arm_, grab, cancelled);
    }});
}

void WorldTries::tryJob(const Part& robot, const RecordingList& recordings) {
    if (!whyNot().empty()) return;
    SceneLayout layout = editor_.layout();
    std::map<std::string, std::string> paths;
    for (const Part& part : layout.parts) {
        if (part.job.kind == ArmJob::Kind::Recording) paths[NameOfMoves(part.job.recording).recording] = recordings.pathToPlay(NameOfMoves(part.job.recording).recording);
    }
    std::vector<std::string> files;
    for (const auto& [name, file] : paths) files.push_back(file);
    const auto isPlaying = [](const Part& part) { return part.robot && part.job.kind == ArmJob::Kind::Recording; };
    const bool isOnlyOne = std::count_if(layout.parts.begin(), layout.parts.end(), isPlaying) == 1;
    const bool mayBeForRealArm = isOnlyOne && robot.followsArm && NameOfMoves(robot.job.recording).arm.empty();
    const bool isOnlyForRealArm = mayBeForRealArm && playsAsRealArm(robot.job);
    if (mayBeForRealArm) layout.find(robot.id)->job.asRealArm = false;
    const auto plan = [this, layout, joints = physics_.armJointsWithoutPhysics(), paths](const std::atomic<bool>& cancelled) {
        return planned(arm_, layout, joints, [&](const std::string& name) { return paths.at(name); }, cancelled);
    };
    ask({{robot.id}, 0, Kind::Recording, "Play " + robot.job.recording, plan, files, mayBeForRealArm ? files[0] : "", isOnlyForRealArm});
}

void WorldTries::tryRecording(const std::string& name, const std::string& file) {
    if (!whyNot().empty()) return;
    const RecordingToTry recording{file, editor_.layout(), editor_.robot(), editor_.takeIdsForWorld()};
    const auto plan = [this, recording, joints = physics_.armJointsWithoutPhysics()](const std::atomic<bool>& cancelled) {
        PlannedMove move = planned(arm_, recording, joints, cancelled);
        if (move.move) waitForPiecesOf(move.move->start, cancelled);
        return move;
    };
    ask({{0, name}, 0, Kind::Recording, "Play " + name, plan, {file}, editor_.layout().arm() ? file : ""});
}

void WorldTries::ask(Question question) {
    if (answer_ && answer_->whyNot.empty()) last_ = std::move(answer_);
    stop();
    question.asAsked = editor_.layout();
    question_ = std::move(question);
    question_->world = editor_.sceneName();
    question_->stamps = stampsNow();
    question_->thingAsAsked = thingNow();
}

std::optional<physics::Pose> WorldTries::thingNow() const {
    if (question_->kind == Kind::Recording) return std::nullopt;
    const int thing = question_->about.part;
    if (const auto moved = physics_.moved().find(thing); moved != physics_.moved().end()) return physics::poseOf(moved->second);
    const Part* const placed = editor_.layout().find(thing);
    return placed ? std::optional(physics::poseOf(worldFromPart(*placed, editor_.layout().floorZ))) : std::nullopt;
}

bool WorldTries::isOutdated() const {
    const double kMovedMetres = 0.003, kTurnedDegrees = 5;
    if (question_->stamps != stampsNow()) return true;
    if (editor_.isBorrowed()) return false;
    if (question_->world != editor_.sceneName()) return true;
    if (!(editor_.layout() == question_->asAsked)) return true;
    if (question_->kind == Kind::Recording) return false;
    const std::optional<physics::Pose> now = thingNow();
    const physics::Pose& then = *question_->thingAsAsked;
    const double halfTurn = now ? std::fabs((physics::inverseOf(then.turn) * now->turn).w) : 0;
    return !now || length(now->position - then.position) > kMovedMetres || halfTurn < std::cos(kTurnedDegrees / 2 * kRadiansPerDegree);
}

std::vector<std::optional<FileStamp>> WorldTries::stampsNow() const {
    std::vector<std::optional<FileStamp>> stamps;
    for (const std::string& file : question_->files) stamps.push_back(stampOf(file));
    return stamps;
}

void WorldTries::stop() {
    question_.reset();
    answer_.reset();
    tried_.reset();
    failure_.reset();
    isBegun_ = false;
    done_.reset();
    work_.cancel();
    // To end these programs takes up to seconds, which the picture and the real arm must not wait for.
    if (!realArms_.empty()) {
        work_.start("", [ending = std::exchange(realArms_, {})](const std::atomic<bool>&) mutable -> BackgroundWork::Finish {
            endAtOnce(std::move(ending));
            return [] {};
        });
    }
}

void WorldTries::findOutIfForRealArm() {
    done_ = std::make_shared<std::atomic<int>>(0);
    work_.start("", [this, file = question_->playsAsRealArm, done = done_](const std::atomic<bool>&) -> BackgroundWork::Finish {
        const bool isForRealArm = RecordedWorld::mayMoveRealArm(file, arm_);
        return [this, isForRealArm, done] {
            if (!question_ || done != done_ || question_->isReadByRealArm) return;
            question_->isReadByRealArm = true;
            if (isForRealArm) return;
            question_->playsAsRealArm.clear();
            if (question_->isOnlyForRealArm) question_->plan = [](const std::atomic<bool>&) { return PlannedMove{std::nullopt, "The real arm can't play it."}; };
        };
    });
}

void WorldTries::begin() {
    isBegun_ = true;
    done_ = std::make_shared<std::atomic<int>>(0);
    work_.start("", [this, plan = question_->plan, kind = question_->kind, name = question_->name, realArms = std::exchange(realArms_, {}), done = done_](const std::atomic<bool>& cancelled) mutable -> BackgroundWork::Finish {
        auto tried = std::make_shared<Tried>(tryInAllWorlds(plan, std::move(realArms), arm_, *done, cancelled));
        tried->answer.kind = kind;
        tried->answer.name = name;
        tried->answer.isInOwnWorld = tried->move && tried->move->isInOwnWorld;
        return [this, tried, done] {
            if (done != done_ || !isBegun_) return;
            answer_ = std::move(tried->answer);
            tried_ = std::move(tried->move);
            together_ = std::move(tried->together);
        };
    });
}

bool WorldTries::canShowFailure() const { return tried_ && answer_ && !answer_->failedMostOften().empty() && !work_.isBusy() && !failure_ && canShowWorlds_ && whyNot().empty(); }

void WorldTries::showFailure() {
    if (!canShowFailure()) return;
    wantsToSeeFailure_ = true;
    const std::string how = answer_->failedMostOften();
    const auto world = std::find_if(answer_->outcomes.begin(), answer_->outcomes.end(), [&](const Outcome& outcome) { return outcome.how == how; }) - answer_->outcomes.begin();
    const std::string& file = question_->playsAsRealArm;
    PlayAsRealArm asRealArm = file.empty() ? nullptr : beginPlayingAsRealArm(script_, file, arm_);
    work_.start("", [this, how, move = *tried_, asRealArm = std::move(asRealArm), errors = errorsIn(static_cast<int>(world), *tried_, together_), done = done_](const std::atomic<bool>& cancelled) mutable -> BackgroundWork::Finish {
        pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
        TriedMove again = std::move(move);
        again.asRealArm = std::exchange(asRealArm, nullptr);
        const PlayedMove seen = played(again, errors, arm_, Keep::WholeWay, cancelled);
        return [this, how, done, world = seen.world] {
            if (done == done_ && answer_ && world && wantsToSeeFailure_) failure_ = Failure{how, world};
        };
    });
}

void WorldTries::follow(WorldPlayer& player) {
    const std::string trouble = work_.finishIfDone();
    if (!trouble.empty() && isBegun_ && !answer_) answer_ = TriesAnswer{question_->kind, question_->name, {}, trouble};
    if (!question_) return;
    const bool isOld = isOutdated();
    if (isOld && answer_ && answer_->whyNot.empty()) last_ = answer_;
    if (isOld || session_.motorsOn()) return stop();
    canShowWorlds_ = player.whyNotShow().empty() && !player.isOpening();
    if (editor_.isBorrowed() || !canShowWorlds_) {
        wantsToSeeFailure_ = false;
        failure_.reset();
    }
    if (failure_) {
        player.showSlightlyWrong(failure_->how, failure_->world);
        failure_.reset();
    }
    if (isBegun_ || work_.isBusy()) return;
    if (partWithoutPieces(question_->asAsked)) return pieceWork_.startCuttingPiecesOf(question_->asAsked);
    if (!question_->playsAsRealArm.empty() && !question_->isReadByRealArm) return findOutIfForRealArm();
    const bool needsRealArms = !question_->playsAsRealArm.empty() && realArms_.size() < threadsForTries();
    if (needsRealArms) return realArms_.push_back(beginPlayingAsRealArm(script_, question_->playsAsRealArm, arm_));
    begin();
}
