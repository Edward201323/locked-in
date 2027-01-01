#include "arm_jobs.h"

#include <algorithm>
#include <utility>
#include <cmath>

#include "recorded_samples.h"
#include "recorded_world.h"

namespace {

const double kRadiansPerSecondToStart = 60 * kRadiansPerDegree;
const double kGoalsPerSecond = 60, kLeapSeconds = 0.1, kSecondsAfterALeap = 0.2;

std::vector<double> between(const std::vector<double>& from, const std::vector<double>& to, double share) {
    std::vector<double> joints = from;
    for (size_t i = 0; i < joints.size(); ++i) joints[i] += share * (to[i] - from[i]);
    return joints;
}

double farthestTurn(const std::vector<double>& from, const std::vector<double>& to) {
    double farthest = 0;
    for (size_t i = 0; i < from.size(); ++i) farthest = std::max(farthest, std::fabs(to[i] - from[i]));
    return farthest;
}

}

NameOfMoves::NameOfMoves(const std::string& whole) : recording(whole.substr(0, whole.find('/'))) {
    if (recording.size() < whole.size()) arm = whole.substr(recording.size() + 1);
}

bool playsAsRealArm(const ArmJob& job) {
    return job.asRealArm && NameOfMoves(job.recording).arm.empty();
}

std::string movesAfterRenaming(const std::string& moves, const std::string& from, const std::string& to) {
    const NameOfMoves name(moves);
    if (name.recording != from) return moves;
    return name.arm.empty() ? to : to + "/" + name.arm;
}

std::shared_ptr<const RecordedMoves> RecordedMoves::from(const std::string& path, const Arm& arm) {
    auto moves = std::make_shared<RecordedMoves>();
    std::vector<Moment>& moments = moves->moments_;
    const std::vector<RecordedSample> samples = samplesWithZerosOfNow(path, arm);
    for (const RecordedSample& sample : samples) {
        const double at = sample.seconds - samples.front().seconds;
        if (moments.empty() || at > moments.back().seconds) moments.push_back({at, modelJointsFor(arm, sample.pose)});
    }
    return moments.empty() ? nullptr : moves;
}

std::shared_ptr<const RecordedMoves> RecordedMoves::of(std::vector<Moment> moments, std::optional<RealArm> realArm) {
    auto moves = std::make_shared<RecordedMoves>();
    moves->moments_ = std::move(moments);
    moves->realArm_ = std::move(realArm);
    return moves->moments_.empty() ? nullptr : moves;
}

std::shared_ptr<const RecordedMoves> RecordedMoves::ofArmIn(const std::string& path, const std::string& armName) {
    return of(RecordedWorld::movesToldTo(armName, path));
}

void RecordedMoves::goOnWith(const std::vector<Moment>& moments) {
    moments_.insert(moments_.end(), moments.begin(), moments.end());
}

std::vector<double> RecordedMoves::jointsAt(double seconds) const {
    const auto next = std::upper_bound(moments_.begin(), moments_.end(), seconds,
                                       [](double at, const Moment& moment) { return at < moment.seconds; });
    if (next == moments_.begin()) return moments_.front().joints;
    if (next == moments_.end()) return moments_.back().joints;
    const Moment& before = *std::prev(next);
    return between(before.joints, next->joints, (seconds - before.seconds) / (next->seconds - before.seconds));
}

std::vector<std::string> ArmJobs::beginUnlessOn(const SceneLayout& placed, const std::vector<double>& followerJoints,
                                                const Arm& arm, const RecordingPaths& pathOf, MadeBy followerIsMadeBy,
                                                const Rehearse& rehearse) {
    std::vector<std::string> withoutRecording;
    if (areOn()) return withoutRecording;
    end();
    std::map<std::string, std::shared_ptr<const RecordedMoves>> read;
    for (const Part& part : placed.parts) {
        if (!part.robot || part.job.kind == ArmJob::Kind::HoldStill) continue;
        AtWork atWork{part.followsArm ? followerJoints : part.joints, nullptr};
        atWork.madeBy = part.followsArm ? followerIsMadeBy : part.jointsMadeBy;
        if (part.job.kind == ArmJob::Kind::Recording) {
            const NameOfMoves name(part.job.recording);
            const bool isRehearsed = playsAsRealArm(part.job) && rehearse;
            if (isRehearsed) {
                atWork.plays = rehearse(pathOf(name.recording), atWork.joints);
                atWork.isAsRealArm = true;
            } else {
                const auto [known, isNew] = read.insert({part.job.recording, nullptr});
                const std::string path = isNew ? pathOf(name.recording) : "";
                if (isNew) known->second = name.arm.empty() ? RecordedMoves::from(path, arm) : RecordedMoves::ofArmIn(path, name.arm);
                atWork.plays = known->second;
            }
            if (!atWork.plays) {
                withoutRecording.push_back(part.name);
                continue;
            }
            const std::vector<double> first = atWork.plays->jointsAt(0), last = atWork.plays->jointsAt(atWork.plays->seconds());
            atWork.loops = part.job.loops && !isRehearsed;
            atWork.backToStartSeconds = farthestTurn(last, first) / kRadiansPerSecondToStart;
            recordingsBeginAt_ = std::max(recordingsBeginAt_, farthestTurn(atWork.joints, first) / kRadiansPerSecondToStart);
        }
        if (part.followsArm) follower_ = part.id;
        atWork_[part.id] = std::move(atWork);
    }
    return withoutRecording;
}

void ArmJobs::leaveFollowerToSession() {
    atWork_.erase(follower_);
    follower_ = 0;
}

bool ArmJobs::isPlaying(int part) const {
    const auto found = atWork_.find(part);
    return found != atWork_.end() && found->second.plays;
}

bool ArmJobs::isLedByRecording(int part) const {
    const auto found = atWork_.find(part);
    return found != atWork_.end() && (found->second.plays || found->second.played);
}

bool ArmJobs::playSomething() const {
    return std::any_of(atWork_.begin(), atWork_.end(), [](const auto& each) { return each.second.plays != nullptr; });
}

bool ArmJobs::mayHoldAtTheEnd() const {
    return std::any_of(atWork_.begin(), atWork_.end(), [](const auto& each) { return each.second.plays && each.second.plays->realArm() && each.second.plays->realArm()->mayHoldAtTheEnd; });
}

bool ArmJobs::isAsRealArm(int part) const {
    const auto found = atWork_.find(part);
    return found != atWork_.end() && found->second.isAsRealArm;
}

bool ArmJobs::isLed(int part) const {
    const auto found = atWork_.find(part);
    return found != atWork_.end() && !found->second.plays;
}

void ArmJobs::lead(int part, const std::vector<double>& joints, MadeBy maker) {
    if (!isLed(part)) return;
    AtWork& arm = atWork_[part] = {joints, nullptr};
    arm.madeBy = maker;
    arm.isMovedBySliders = maker == MadeBy::Sliders;
}

MadeBy ArmJobs::makerOf(int part) const {
    const auto found = atWork_.find(part);
    if (found == atWork_.end()) return MadeBy::Unknown;
    return isLedByRecording(part) ? MadeBy::Recording : found->second.madeBy;
}

bool ArmJobs::isMovedBySliders(int part) const {
    const auto found = atWork_.find(part);
    return found != atWork_.end() && found->second.isMovedBySliders;
}

void ArmJobs::leadFrom(const Part& robot, const std::vector<double>& joints) {
    holdFrom(robot, {joints, false, MadeBy::Sliders});
    atWork_[robot.id].isMovedBySliders = true;
}

void ArmJobs::holdFrom(const Part& robot, const ArmLead& lead) {
    if (robot.followsArm) follower_ = robot.id;
    AtWork& arm = atWork_[robot.id] = {lead.joints, nullptr};
    arm.madeBy = lead.madeBy;
}

void ArmJobs::advance(double seconds, const std::function<std::vector<double>(int part)>& measured) {
    seconds_ += seconds;
    for (auto& [part, arm] : atWork_) {
        if (!measured) arm.onScreen.reset();
        if (measured && arm.plays && arm.plays->realArm()) followTheScreen(arm, measured(part)[arm.plays->realArm()->jaw]);
        if (!arm.plays || arm.loops || secondsIn(arm) < lengthOf(arm)) continue;
        arm.joints = movesOf(arm, lengthOf(arm)).jointsAt(lengthOf(arm));
        arm.played = std::move(arm.plays);
        arm.plays.reset();
    }
}

void ArmJobs::followTheScreen(AtWork& arm, double jaw) {
    const auto [jawPart, mayHold, program] = *arm.plays->realArm();
    const double at = secondsIn(arm), kRounding = 1e-6;
    if (!arm.onScreen) arm.onScreen = OnScreen{{}, {}, {}, at, at - kSecondsAfterALeap, false};
    OnScreen& screen = *arm.onScreen;
    if (at < screen.at || at > screen.at + kLeapSeconds) {
        screen.isFollowing = false;
        screen.leaptTo = at;
    }
    screen.at = at;
    const auto hear = [&](const RealArmProgram::Heard& heard) {
        if (heard.isGone) screen.moves = *arm.plays;
        else screen.moves.goOnWith(heard.moments);
        screen.asksForJawAt = heard.asksForJawAt;
        warnings_.insert(warnings_.end(), heard.warnings.begin(), heard.warnings.end());
    };
    if (!screen.isFollowing) {
        if (at - screen.leaptTo < kSecondsAfterALeap - kRounding) return;
        std::vector<RealArmProgram::JawAt>& jaws = screen.jaws;
        while (!jaws.empty() && jaws.back().seconds > screen.leaptTo) jaws.pop_back();
        for (double next = jaws.empty() ? 0 : jaws.back().seconds + 1 / kGoalsPerSecond; next < at - kRounding; next += 1 / kGoalsPerSecond) {
            jaws.push_back({next, arm.plays->jointsAt(next)[jawPart]});
        }
        screen.moves = {};
        hear(program->playAgain(jaws));
        screen.isFollowing = true;
    }
    while (screen.asksForJawAt && *screen.asksForJawAt <= at + kRounding) {
        screen.jaws.push_back({*screen.asksForJawAt, jaw});
        hear(program->tellJaw(jaw));
    }
}

const RecordedMoves& ArmJobs::movesOf(const AtWork& arm, double at) {
    const bool areKnown = arm.onScreen && !arm.onScreen->moves.isEmpty() && (arm.onScreen->isFollowing || at <= arm.onScreen->moves.seconds());
    return areKnown ? arm.onScreen->moves : arm.plays ? *arm.plays : *arm.played;
}

double ArmJobs::lengthOf(const AtWork& arm) {
    const double rehearsed = (arm.plays ? arm.plays : arm.played)->seconds();
    if (!arm.onScreen || arm.onScreen->moves.isEmpty()) return rehearsed;
    const double soFar = arm.onScreen->moves.seconds();
    const bool hasEnded = arm.onScreen->isFollowing && !arm.onScreen->asksForJawAt;
    return hasEnded ? soFar : std::max(rehearsed, soFar);
}

double ArmJobs::secondsIn(const AtWork& arm) const {
    const double since = std::max(seconds_ - recordingsBeginAt_ - arm.skipped, 0.0);
    return arm.loops ? std::fmod(since, lengthOf(arm) + arm.backToStartSeconds) : since;
}

std::optional<ArmJobs::Position> ArmJobs::positionOf(int part) const {
    const auto found = atWork_.find(part);
    if (found == atWork_.end()) return std::nullopt;
    const AtWork& arm = found->second;
    if (arm.plays) return Position{std::min(secondsIn(arm), lengthOf(arm)), lengthOf(arm)};
    if (arm.played) return Position{lengthOf(arm), lengthOf(arm)};
    return std::nullopt;
}

std::optional<ArmJobs::Position> ArmJobs::positionInLongest() const {
    std::optional<Position> longest;
    for (const auto& [part, arm] : atWork_) {
        const std::optional<Position> own = positionOf(part);
        if (own && (!longest || own->total > longest->total)) longest = own;
    }
    return longest;
}

void ArmJobs::jumpTo(double seconds) {
    seconds_ = recordingsBeginAt_ + std::max(seconds, 0.0);
    for (auto& [part, arm] : atWork_) {
        arm.skipped = 0;
        if (arm.played && seconds < lengthOf(arm)) arm.plays = std::exchange(arm.played, nullptr);
    }
}

void ArmJobs::loop(int part, bool loops) {
    const auto found = atWork_.find(part);
    if (found == atWork_.end() || !found->second.plays) return;
    AtWork& arm = found->second;
    const double since = secondsIn(arm);
    arm.loops = loops;
    arm.skipped = std::max(seconds_ - recordingsBeginAt_, 0.0) - since;
}

std::vector<double> ArmJobs::jointsNow(const AtWork& arm) const {
    if (!arm.plays) return arm.joints;
    if (seconds_ < recordingsBeginAt_) return between(arm.joints, arm.plays->jointsAt(0), seconds_ / recordingsBeginAt_);
    const double at = secondsIn(arm), end = lengthOf(arm);
    const RecordedMoves& moves = movesOf(arm, std::min(at, end));
    if (!arm.loops || at <= end) return moves.jointsAt(at);
    return between(moves.jointsAt(end), moves.jointsAt(0), (at - end) / arm.backToStartSeconds);
}

std::optional<std::vector<double>> ArmJobs::jointsOf(int part) const {
    const auto found = atWork_.find(part);
    if (found == atWork_.end()) return std::nullopt;
    return jointsNow(found->second);
}

RobotJoints ArmJobs::jointsOfOthers() const {
    RobotJoints joints;
    for (const auto& [part, arm] : atWork_) {
        if (part != follower_) joints[part] = jointsNow(arm);
    }
    return joints;
}
