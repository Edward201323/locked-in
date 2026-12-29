#include "arm_in_hand.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "../kinematics.h"

namespace {

const EditId kPoseEdit = 1004;
const double kLongestStepSeconds = 1.0 / 30;
const double kStuckAfterSeconds = 0.4;
const double kBlockedToastSeconds = 1.2;
const double kExtraRoomAtTableMetres = 0.0001;
const double kMostRoomAtTableMetres = 0.0011;

SceneLayout asIfItFollowed(SceneLayout layout, int id) {
    for (Part& part : layout.parts) part.followsArm = part.id == id;
    return layout;
}

}

ArmInHand::ArmInHand(const Arm& arm, const MeshFiles& meshes, const ArmOnScreen& follower, ArmSession& session,
                     const ArmCollision& collisionOfFollower, SceneEditor& editor, ScenePhysics& physics)
    : arm_(arm),
      follower_(follower),
      session_(session),
      collisionOfFollower_(collisionOfFollower),
      editor_(editor),
      physics_(physics),
      layoutBefore_(editor.layout()),
      surroundings_(editor.layout()),
      collision_(arm, meshes, surroundings_),
      penetration_([this](const Pose& pose) {
          const std::vector<Mat4> links = forwardKinematics(arm_.robot, modelJointsFor(arm_, pose));
          const double intoSurface = collision_.surfacePenetrationWithMarginMetres(links) - roomAtTableMetres_;
          return std::max(intoSurface, collision_.selfPenetrationWithMarginMetres(links));
      }) {
    sliders_.ready = true;
}

void ArmInHand::beginFrame() {
    const Part* const picked = editor_.selected();
    const int pickedId = picked && picked->robot ? picked->id : 0;
    if (pickedId != std::exchange(pickedBefore_, pickedId) && pickedId) id_ = pickedId;
    if (!chosen()) {
        const std::vector<Part>& parts = editor_.layout().parts;
        const auto first = std::find_if(parts.begin(), parts.end(), [](const Part& part) { return part.robot != nullptr; });
        id_ = follower() ? follower()->id : first != parts.end() ? first->id : 0;
    }
    const bool isOther = takenId_ != id_ || takenAs_ != movedBy();
    if (isOther || wasPutElsewhere() || !(layoutBefore_ == editor_.layout())) take();
}

bool ArmInHand::wasPutElsewhere() const {
    if (takenAs_ != MovedBy::Placing || !chosen()) return false;
    const bool waits = !isMoving_ && sliders_.goal == moved_.pose;
    return chosen()->joints != jointsOfPart_ || (waits && chosen()->followsArm && follower_.modelJoints != jointsPut_);
}

void ArmInHand::take() {
    const bool goesOn = takenId_ == id_ && takenAs_ == movedBy() && chosen() && !wasPutElsewhere();
    takenId_ = id_;
    takenAs_ = movedBy();
    layoutBefore_ = editor_.layout();
    surroundings_ = asIfItFollowed(layoutBefore_, id_);
    if (goesOn || !chosen()) return;
    jointsPut_ = takenAs_ == MovedBy::Job ? physics_.jointsLedTo(id_).value_or(joints()) : joints();
    jointsOfPart_ = chosen()->joints;
    moved_ = {poseOf(jointsPut_), {}};
    sliders_.goal = moved_.pose;
    isMoving_ = false;
    wayToRest_.clear();
    blockedSince_.reset();
    const std::vector<Mat4> links = forwardKinematics(arm_.robot, jointsPut_);
    collision_.ignoreContactsAlreadyIn(links);
    const double nearerThanAllowed = collision_.surfacePenetrationWithMarginMetres(links);
    roomAtTableMetres_ = nearerThanAllowed > 0 ? std::min(nearerThanAllowed + kExtraRoomAtTableMetres, kMostRoomAtTableMetres) : 0;
}

void ArmInHand::choose(int partId) {
    id_ = partId;
    if (editor_.selected() && editor_.selected()->robot) editor_.select(partId);
}

void ArmInHand::chooseNext() {
    std::vector<int> robots;
    for (const Part& part : editor_.layout().parts) {
        if (part.robot) robots.push_back(part.id);
    }
    if (robots.empty()) return;
    const auto now = std::find(robots.begin(), robots.end(), id_);
    const bool isLast = now == robots.end() || std::next(now) == robots.end();
    choose(isLast ? robots.front() : *std::next(now));
}

ArmInHand::MovedBy ArmInHand::movedBy() const {
    const Part* const robot = chosen();
    if (!robot || editor_.isBorrowed() || physics_.jobs.isPlaying(id_)) return MovedBy::Nothing;
    if (robot->followsArm && (session_.source != Source::None || session_.countingDown())) return MovedBy::Session;
    return editor_.isAsPlaced() ? MovedBy::Placing : MovedBy::Job;
}

bool ArmInHand::slidersUsable() const {
    const MovedBy by = movedBy();
    return by == MovedBy::Session ? session_.slidersUsable() : by != MovedBy::Nothing;
}

void ArmInHand::followGrab() {
    const Grabbing* const grabbing = physics_.grabbingOf(id_);
    const bool isLed = movedBy() == MovedBy::Job && takenAs_ == MovedBy::Job && takenId_ == id_;
    const bool wasTouched = followsGrab_ && isLed && sliders_.goal != moved_.pose;
    if (wasTouched) physics_.stopGrabbing(id_);
    const bool isGrabbing = isLed && grabbing && grabbing->grab.isMoving();
    if (!wasTouched && isLed && (isGrabbing || followsGrab_)) {
        jointsPut_ = physics_.jobs.jointsOf(id_).value_or(jointsPut_);
        moved_ = {poseOf(jointsPut_), {}};
        sliders_.goal = moved_.pose;
    }
    followsGrab_ = isGrabbing;
}

void ArmInHand::goToRest() {
    const MovedBy by = movedBy();
    if (by != MovedBy::Job && by != MovedBy::Placing) return;
    const std::vector<double>& folded = chosen()->robot->foldedJoints;
    const Pose rest = poseOf(folded);
    collision_.ignoreContactsAlreadyIn(forwardKinematics(arm_.robot, folded));
    wayToRest_ = findPathToRest(moved_, rest, penetration_);
    if (wayToRest_.empty()) wayToRest_ = {rest};
    sliders_.goal = wayToRest_.front();
}

void ArmInHand::followWayToRest() {
    if (wayToRest_.empty()) return;
    if (sliders_.goal != wayToRest_.front()) return wayToRest_.clear();
    if (moved_.pose != wayToRest_.front()) return;
    wayToRest_.erase(wayToRest_.begin());
    if (!wayToRest_.empty()) sliders_.goal = wayToRest_.front();
}

void ArmInHand::step(double frameStart, bool targetGrabbed, Toast& toast) {
    const MovedBy by = movedBy();
    const double timeSpeed = by == MovedBy::Job ? physics_.timeSpeed : 1;
    const double seconds = std::clamp(frameStart - steppedAt_, 0.0, kLongestStepSeconds) * timeSpeed;
    const int stepCount = std::max(1, static_cast<int>(std::ceil(seconds / kLongestStepSeconds)));
    steppedAt_ = frameStart;
    isMoving_ = false;
    const bool isTheOneTaken = takenId_ == id_ && takenAs_ == by;
    const bool timeStands = by == MovedBy::Job && physics_.isOn() && !physics_.isPlaying();
    if (!isTheOneTaken || timeStands || (by != MovedBy::Job && by != MovedBy::Placing)) return;

    followWayToRest();
    const Pose before = moved_.pose;
    ArmStep step;
    for (int i = 0; i < stepCount && !step.blocked && !step.arrived; ++i) {
        step = stepToward(moved_, sliders_.goal, seconds / stepCount, penetration_);
    }
    step.moved = moved_.pose != before;
    if (step.moved) put(jointsFor(moved_.pose));
    isMoving_ = !step.arrived || wayToRest_.size() > 1;
    if (step.blocked) {
        const std::vector<Mat4> links = forwardKinematics(arm_.robot, modelJointsFor(arm_, step.blockedPose));
        toast = {blockedWords(collision_, links), frameStart + kBlockedToastSeconds};
    }
    if (step.moved || !step.blocked) blockedSince_.reset();
    if (step.blocked && !blockedSince_) blockedSince_ = frameStart;
    if (!blockedSince_ || frameStart - *blockedSince_ <= kStuckAfterSeconds || targetGrabbed) return;
    sliders_.goal = moved_.pose;
    wayToRest_.clear();
    blockedSince_.reset();
    isMoving_ = false;
}

void ArmInHand::put(const std::vector<double>& joints) {
    jointsPut_ = joints;
    if (movedBy() == MovedBy::Job) {
        physics_.jobs.leadFrom(*chosen(), joints);
        return;
    }
    const bool isThere = editor_.poseArm(id_, joints, kPoseEdit);
    jointsOfPart_ = chosen()->joints;
    if (isThere) return;
    jointsPut_ = editor_.whereItStands(*chosen());
    moved_ = {poseOf(jointsPut_), {}};
    sliders_.goal = moved_.pose;
}

std::vector<double> ArmInHand::joints() const {
    const Part* const robot = chosen();
    if (!robot || robot->followsArm) return follower_.modelJoints;
    const auto now = physics_.robotJoints().find(id_);
    return now != physics_.robotJoints().end() ? now->second : robot->joints;
}

Pose ArmInHand::pose() const {
    const Part* const robot = chosen();
    return !robot || robot->followsArm ? follower_.pose : poseOf(joints());
}

std::vector<double> ArmInHand::jointsFor(const Pose& pose) const {
    const std::vector<double>& folded = chosen()->robot->foldedJoints;
    return pose == poseOf(folded) ? folded : modelJointsFor(arm_, pose);
}

Pose ArmInHand::poseOf(const std::vector<double>& joints) const {
    Pose pose;
    for (int k = 0; k < kJointCount; ++k) pose[k] = poseValueFor(arm_, k, joints);
    return pose;
}

std::optional<Mat4> ArmInHand::roomFromBase() const {
    const Part* const robot = chosen();
    if (!robot) return std::nullopt;
    const auto moved = physics_.moved().find(id_);
    return moved != physics_.moved().end() ? moved->second : worldFromPart(*robot, editor_.layout().floorZ);
}

std::vector<Mat4> ArmInHand::linksInRoom() const {
    const std::optional<Mat4> base = roomFromBase();
    return base ? inWorld(*base, forwardKinematics(arm_.robot, joints())) : std::vector<Mat4>{};
}
