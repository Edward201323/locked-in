#include "tried_move.h"

#include <algorithm>
#include <cmath>
#include <regex>
#include <utility>

#include "../control_part.h"
#include "world_trial.h"

namespace {

const double kStepsPerSecond = physics::World::kStepsPerSecond;
const double kSettlesSeconds = 1;
const double kNearMetres = 0.010, kNearHeightMetres = 0.005, kUprightDegrees = 15, kNearOpening = 0.25, kHardlyOpened = 0.1;

long stepsIn(double seconds) { return std::lround(seconds * kStepsPerSecond); }

std::vector<double> toldValues(std::vector<double> joints) {
    joints.push_back(0);
    return joints;
}

int bodyOf(const WorldTrial& trial, int thing) { return trial.bodies().bodyOfPart.at(thing); }

class GrabPlan {
public:
    GrabPlan(const Arm& arm, const GrabToTry& grab, const std::atomic<bool>& cancelled)
        : asked_(grab), cancelled_(cancelled), trial_(arm, grab.start, nullptr, grab.followerJoints, {}, WorldTrial::ArmStands::AsInScene),
          grab_(arm, grab.start.find(grab.arm)->robot->armPieces.get(), grab.selfDepth) {
        const Part& robot = *grab.start.find(grab.arm);
        lead_ = toldWhereItStands(robot, robot.followsArm ? grab.followerJoints : robot.joints);
        told_->scene.layout = grab.start;
        told_->parts.resize(grab.start.parts.size());
    }

    PlannedMove made() {
        const double kWaitsSeconds = 0.5, kHoldsSeconds = 1, kStandsSeconds = 1;
        const auto cannot = [&](const std::string& why) { return PlannedMove{std::nullopt, nameOfThing() + " " + why}; };
        wait(kWaitsSeconds);
        if (const std::string why = grab_.take(scene(), lead_); !why.empty()) return cannot(why);
        goUntilDone();
        wait(kHoldsSeconds);
        if (cancelled_) return {};
        if (grab_.doing() != Grab::Doing::Holding) return cannot("is not held even when nothing is wrong: it " + grab_.whatWentWrong());
        move_.isHeld = move_.opens = now_;
        if (asked_.place) {
            const GrabPlace place = grab_.lookAtPlace(scene(), lead_, *asked_.place, false);
            if (place.why != GrabPlace::Why::Nothing) return cannot("cannot be put there from where it lies now.");
            move_.wanted = place.thing;
            move_.besideMetres = place.besideMetres;
            grab_.putAt(scene(), lead_, place);
            goUntilDone();
            if (grab_.doing() == Grab::Doing::Holding) return cannot("is not put down even when nothing is wrong: it " + grab_.whatWentWrong());
            wait(kStandsSeconds);
        }
        told_->steps = now_;
        Track& next = told_->parts[told_->indexOf(asked_.arm)].stepsUntilNext;
        next.add(0, {1});
        move_.kind = asked_.place ? TriedMove::Kind::PutDown : TriedMove::Kind::Grab;
        move_.start = asked_.start;
        move_.followerJoints = asked_.followerJoints;
        move_.told = told_;
        move_.steps = now_;
        move_.arm = asked_.arm;
        move_.thing = asked_.thing;
        return {std::move(move_), ""};
    }

private:
    GrabScene scene() const {
        const SceneBodies& bodies = trial_.bodies();
        const int thing = bodyOf(trial_, asked_.thing);
        return {bodies.world, bodies.robots.at(asked_.arm).arm.inWorld(), thing, handleIn(bodies.handleOfBody, thing)};
    }
    std::string nameOfThing() const { return asked_.start.find(asked_.thing)->name; }

    void step() {
        const Grab::Doing before = grab_.doing();
        grab_.step(scene());
        if (grab_.isMoving()) lead_ = grab_.joints();
        if (grab_.doing() != before) noteBegin(grab_.doing());
        told_->parts[told_->indexOf(asked_.arm)].told.add(now_, toldValues(lead_));
        trial_.goOnLeading(asked_.arm, {lead_, false, MadeBy::Grab, 1});
        ++now_;
    }
    void noteBegin(Grab::Doing doing) {
        if (doing == Grab::Doing::ComingClose) move_.closes = now_;
        if (doing == Grab::Doing::Lifting) move_.lifts = now_;
        if (doing == Grab::Doing::Opening) move_.opens = now_;
    }
    void goUntilDone() {
        const double kLongestSeconds = 60;
        for (long i = stepsIn(kLongestSeconds); i > 0 && grab_.isMoving() && !cancelled_; --i) step();
    }
    void wait(double seconds) {
        for (long i = stepsIn(seconds); i > 0 && !cancelled_; --i) step();
    }

    const GrabToTry& asked_;
    const std::atomic<bool>& cancelled_;
    WorldTrial trial_;
    Grab grab_;
    std::vector<double> lead_;
    std::shared_ptr<RecordedWorld> told_ = std::make_shared<RecordedWorld>();
    TriedMove move_;
    long now_ = 0;
};

class GrabWatch {
public:
    GrabWatch(const TriedMove& move, const WorldTrial& trial, const Arm& arm, PlayedMove& seen)
        : move_(move), trial_(trial), seen_(seen), hand_(trial.bodies().robots.at(move.arm).arm.inWorld()), body_(bodyOf(trial, move.thing)),
          jaw_(hand_.bodyOfLink[arm.robot.joints[hand_.jawJoint].child]), fixedFinger_(hand_.bodyOfLink[arm.robot.joints[hand_.jawJoint].parent]),
          began_(place()) {}

    void afterStep(long step) {
        const double kPressesNewtons = 0.5, kFromAbove = 0.7, kAsideMetres = 0.004, kLooseSeconds = 0.05;
        bool isByJaw = false, isByHand = false, isByFinger = false;
        for (const physics::Touch& touch : trial_.bodies().world.touches()) {
            const bool isThing = touch.bodyA == body_ || touch.bodyB == body_;
            const int other = touch.bodyA == body_ ? touch.bodyB : touch.bodyA;
            const bool isArm = std::count(hand_.bodyOfLink.begin(), hand_.bodyOfLink.end(), other) > 0;
            if (!isThing || !isArm || touch.forceNewtons <= 0) continue;
            (other == jaw_ ? isByJaw : isByHand) = true;
            isByFinger |= other == fixedFinger_;
            const bool pressesFromAbove = std::fabs(touch.normal.z) > kFromAbove && touch.point.z > place().z && touch.forceNewtons > kPressesNewtons;
            seen_.wasLandedOn |= pressesFromAbove && step < move_.closes;
        }
        seen_.wasTouched |= isByJaw || isByHand;
        seen_.wasPinched |= isByJaw && isByHand && step >= move_.closes;
        if (step == move_.closes) seen_.wasPushedAside = std::hypot(place().x - began_.x, place().y - began_.y) > kAsideMetres;
        if (isByJaw && isByFinger) inGripperAt_ = step;
        const bool isInGripper = inGripperAt_ && step - *inGripperAt_ <= stepsIn(kLooseSeconds);
        if (step + 1 == move_.isHeld) {
            seen_.liftedMetres = place().z - began_.z;
            seen_.isInGripper = isInGripper;
        }
        if (step >= move_.isHeld && step < move_.opens && !isInGripper) seen_.wasHeldUntilOpened = false;
    }

private:
    Vec3 place() const { return trial_.bodies().world.pose(body_).position; }

    const TriedMove& move_;
    const WorldTrial& trial_;
    PlayedMove& seen_;
    const ArmInWorld& hand_;
    const int body_, jaw_, fixedFinger_;
    const Vec3 began_;
    std::optional<long> inGripperAt_;
};

physics::Pose poseAtStart(const Part& part, const SceneLayout& layout) { return physics::poseOf(worldFromPart(part, layout.floorZ)); }

physics::Pose poseAtEnd(const RecordedWorld& world, size_t part) { return world.placeAt(part, static_cast<double>(world.steps)); }

double openingAtEnd(const RecordedWorld& world, size_t part) { return world.parts[part].opening.last()[7]; }

double leansDegrees(const physics::Pose& a, const physics::Pose& b) {
    const Vec3 upInA = mat3Of(physics::inverseOf(a.turn)) * Vec3{0, 0, 1};
    return std::acos(std::clamp((mat3Of(b.turn) * upInA).z, -1.0, 1.0)) / kRadiansPerDegree;
}

struct Change {
    double metres = 0, leansDegrees = 0, opening = 0;
    bool wasPressed = false;

    bool isAny() const { return wasPressed || metres > kNearMetres || leansDegrees > kUprightDegrees || std::fabs(opening) > kHardlyOpened; }
};

Change changeOf(const PlayedMove& seen, size_t i) {
    const RecordedWorld& world = *seen.world;
    const Part& part = world.scene.layout.parts[i];
    Change change;
    change.wasPressed = seen.pressedButtons.count(part.id) > 0;
    if (!world.parts[i].place.isEmpty()) {
        const physics::Pose start = poseAtStart(part, world.scene.layout), end = poseAtEnd(world, i);
        change.metres = length(end.position - start.position);
        if (part.shape != PartShape::Ball) change.leansDegrees = leansDegrees(start, end);
    }
    if (!world.parts[i].opening.isEmpty()) change.opening = openingAtEnd(world, i) - part.opening.share;
    return change;
}

std::string howItOpened(const Part& part, double wanted, double got) {
    const std::string verb = isControl(part) ? "moved" : wanted > 0 ? "opened" : "closed";
    if (got / wanted > 1) return part.name + " was " + verb + " too far";
    return part.name + " was not " + verb + (std::fabs(got) > kHardlyOpened ? " as far" : "");
}

struct Miss {
    double howFar = 0;
    std::string how;
};

Miss missOf(const PlayedMove& right, const PlayedMove& tried, size_t i) {
    const Part& part = right.world->scene.layout.parts[i];
    const Change wanted = changeOf(right, i), got = changeOf(tried, i);
    if (!wanted.isAny() && !got.isAny()) return {};
    const double changed = got.metres / kNearMetres + got.leansDegrees / kUprightDegrees + std::fabs(got.opening) / kNearOpening;
    if (!wanted.isAny()) return {1 + changed, part.name + " was moved, though it should stay as it was"};
    if (wanted.wasPressed && !got.wasPressed) return {1, part.name + " was not pressed"};
    if (std::fabs(wanted.opening) > kHardlyOpened) {
        const double off = std::fabs(got.opening - wanted.opening) / std::fabs(wanted.opening);
        if (off > kNearOpening) return {off / kNearOpening, howItOpened(part, wanted.opening, got.opening)};
    }
    if (const double unasked = std::fabs(got.opening - wanted.opening); std::fabs(wanted.opening) <= kHardlyOpened && unasked > kHardlyOpened) {
        return {unasked / kHardlyOpened, part.name + " was " + (isControl(part) ? "moved" : got.opening > wanted.opening ? "opened" : "closed") + ", though it should not be"};
    }
    if (right.world->parts[i].place.isEmpty()) return {};
    const physics::Pose there = poseAtEnd(*right.world, i), ended = poseAtEnd(*tried.world, i);
    const double off = length(ended.position - there.position);
    if (part.shape != PartShape::Ball && leansDegrees(there, ended) > kUprightDegrees) return {1 + off / kNearMetres, part.name + " fell over"};
    if (off <= kNearMetres) return {};
    return {off / kNearMetres, part.name + (got.isAny() ? " ended more than 10 mm away" : " stayed where it was")};
}

Outcome outcomeOfGrab(const TriedMove& move, const PlayedMove& right, const PlayedMove& tried) {
    const std::string& thing = move.start.find(move.thing)->name;
    if (tried.isInGripper && tried.liftedMetres > right.liftedMetres / 2) return {};
    const std::string how = !tried.wasTouched ? "the gripper missed " + thing
                            : tried.wasLandedOn ? "a finger landed on " + thing
                            : tried.wasPinched  ? thing + " slipped out of the gripper"
                            : tried.wasPushedAside ? "the gripper pushed " + thing + " aside"
                                                   : "the gripper closed beside " + thing;
    return {Outcome::Is::Failed, how};
}

Outcome outcomeOfPuttingDown(const TriedMove& move, const PlayedMove& right, const PlayedMove& tried) {
    if (const Outcome grabbed = outcomeOfGrab(move, right, tried); grabbed.is != Outcome::Is::AsWanted) return grabbed;
    const std::string& thing = move.start.find(move.thing)->name;
    if (!tried.wasHeldUntilOpened) return {Outcome::Is::Dropped, thing + " was dropped on the way"};
    const physics::Pose ended = poseAtEnd(*tried.world, tried.world->indexOf(move.thing));
    const Vec3 off = ended.position - move.wanted.position;
    const bool isBall = move.start.find(move.thing)->shape == PartShape::Ball;
    if (!isBall && leansDegrees(move.wanted, ended) > kUprightDegrees) return {Outcome::Is::Elsewhere, thing + " fell over"};
    if (std::hypot(off.x, off.y) > kNearMetres) return {Outcome::Is::Elsewhere, thing + " ended more than 10 mm away"};
    if (std::fabs(off.z) > kNearHeightMetres) return {Outcome::Is::Elsewhere, thing + " ended " + (off.z > 0 ? "higher" : "lower") + " than it should"};
    return {};
}

std::string withoutDegrees(const std::string& why) { return std::regex_replace(why, std::regex(" \\d+ degrees "), " too far "); }

}

PlannedMove planned(const Arm& arm, const GrabToTry& grab, const std::atomic<bool>& cancelled) { return GrabPlan(arm, grab, cancelled).made(); }

PlannedMove planned(const Arm& arm, SceneLayout start, const std::vector<double>& followerJoints, const RecordingPaths& pathOf, const std::atomic<bool>& cancelled) {
    for (Part& part : start.parts) {
        if (part.robot && part.job.kind == ArmJob::Kind::Recording && playsAsRealArm(part.job))
            return {std::nullopt, part.name + " shall play as the real arm. Here only the arm that follows the real one can, and only when no other arm plays."};
        part.job.loops = part.job.asRealArm = false;
    }
    ArmJobs jobs;
    const std::vector<std::string> without = jobs.beginUnlessOn(start, followerJoints, arm, pathOf);
    if (!without.empty()) return {std::nullopt, "The recording of " + without[0] + " is not there."};
    if (!jobs.playSomething()) return {std::nullopt, "No arm here plays a recording."};
    auto told = std::make_shared<RecordedWorld>();
    told->scene.layout = start;
    told->parts.resize(start.parts.size());
    for (RecordedWorld::OfPart& part : told->parts) part.stepsUntilNext.add(0, {1});
    for (long rest = stepsIn(kSettlesSeconds); rest > 0 && !cancelled; ++told->steps) {
        jobs.advance(physics::World::kStepSeconds);
        if (!jobs.playSomething()) --rest;
        for (size_t i = 0; i < start.parts.size(); ++i) {
            if (const auto joints = jobs.jointsOf(start.parts[i].id)) told->parts[i].told.add(told->steps, toldValues(*joints));
        }
    }
    TriedMove move;
    move.steps = told->steps;
    move.start = std::move(start);
    move.followerJoints = followerJoints;
    move.told = std::move(told);
    return {std::move(move), ""};
}

PlannedMove planned(const Arm& arm, const RecordingToTry& recording, const std::vector<double>& followerJoints, const std::atomic<bool>& cancelled) {
    std::string error;
    const std::optional<WorldOfRecording> around = worldOf(recording, error);
    if (!around) return {std::nullopt, error};
    TriedMove move;
    move.start = around->start;
    move.followerJoints = followerJoints;
    move.recordingBegins = around->recordingBegins;
    const Part* const follower = move.start.arm();
    if (around->recorded) {
        move.told = around->recorded;
        move.isInOwnWorld = true;
        if (follower) {
            const std::vector<double>& began = move.told->parts[move.told->indexOf(follower->id)].start;
            const std::optional<ArmLead> first = move.told->leadAt(move.told->indexOf(follower->id), 0);
            if (!began.empty() || first) move.followerJoints = began.empty() ? first->joints : began;
        }
    } else {
        const auto moves = RecordedMoves::from(recording.file, arm);
        if (!moves) return {std::nullopt, "Nothing is recorded in it."};
        if (!follower) return {std::nullopt, "There is no arm here that follows the real one."};
        auto told = std::make_shared<RecordedWorld>();
        told->scene.layout = move.start;
        told->parts.resize(move.start.parts.size());
        told->steps = stepsIn(moves->seconds());
        RecordedWorld::OfPart& ofArm = told->parts[told->indexOf(follower->id)];
        for (long step = 0; step <= told->steps && !cancelled; ++step) ofArm.told.add(step, toldValues(moves->jointsAt(step / kStepsPerSecond)));
        ofArm.stepsUntilNext.add(0, {1});
        move.followerJoints = moves->jointsAt(0);
        move.told = told;
    }
    move.steps = move.told->steps + stepsIn(kSettlesSeconds);
    return {std::move(move), ""};
}

PlayedMove played(const TriedMove& move, const WorldErrors& errors, const Arm& arm, Keep keep, const std::atomic<bool>& cancelled) {
    if (move.asRealArm) {
        RealArmTrial trial = move.asRealArm({move.start, move.told, move.recordingBegins}, errors, cancelled);
        PlayedMove seen;
        seen.world = trial.stop ? trial.stop->world : trial.playedToTheEnd;
        seen.stop = std::move(trial.stop);
        seen.trouble = std::move(trial.trouble);
        seen.pressedButtons = std::move(trial.pressedButtons);
        return seen;
    }
    const long kStepsPerNote = 4;
    PlayedMove seen;
    WorldTrial trial(arm, move.start, move.told, move.followerJoints, errors, WorldTrial::ArmStands::AsInScene);
    std::optional<GrabWatch> watch;
    if (move.kind != TriedMove::Kind::Recording) watch.emplace(move, trial, arm, seen);
    for (long step = 0; step < move.steps && !cancelled; ++step) {
        if (keep == Keep::WholeWay && step % kStepsPerNote == 0) trial.noteAt(step);
        trial.goOnAsTold(step);
        if (watch) watch->afterStep(step);
    }
    trial.noteAt(move.steps);
    seen.world = trial.takeWhatHappened();
    seen.pressedButtons = trial.pressedButtons();
    return seen;
}

Outcome outcomeOf(const TriedMove& move, const PlayedMove& right, const PlayedMove& tried) {
    if (tried.stop) return {Outcome::Is::Failed, "the real arm would stop: " + withoutDegrees(tried.stop->why)};
    if (move.kind == TriedMove::Kind::Grab) return outcomeOfGrab(move, right, tried);
    if (move.kind == TriedMove::Kind::PutDown) return outcomeOfPuttingDown(move, right, tried);
    Miss worst;
    for (size_t i = 0; i < move.start.parts.size(); ++i) {
        if (move.start.parts[i].robot) continue;
        Miss miss = missOf(right, tried, i);
        if (miss.howFar > worst.howFar) worst = std::move(miss);
    }
    return worst.how.empty() ? Outcome{} : Outcome{Outcome::Is::Failed, worst.how};
}

std::string whyNothingToTry(const TriedMove& move, const PlayedMove& right) {
    if (!right.trouble.empty()) return right.trouble;
    if (right.stop) return inWords(*right.stop);
    if (move.kind != TriedMove::Kind::Recording) {
        const Outcome outcome = outcomeOf(move, right, right);
        return outcome.is == Outcome::Is::AsWanted ? "" : "It fails even when nothing is wrong: " + outcome.how + ".";
    }
    for (size_t i = 0; i < move.start.parts.size(); ++i) {
        if (!move.start.parts[i].robot && changeOf(right, i).isAny()) return "";
    }
    return "It moves nothing when nothing is wrong, so there is nothing to compare.";
}
