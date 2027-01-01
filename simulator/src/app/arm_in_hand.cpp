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

bool ArmInHand::Led::hasFurtherToGo() const {
    const bool isLedHere = takenAs == MovedBy::Job || takenAs == MovedBy::Placing;
    return isLedHere && (sliders.goal != moved.pose || wayToRest.size() > 1);
}

void ArmInHand::Led::standAt(std::vector<double> joints, const Pose& pose) {
    jointsPut = std::move(joints);
    moved = {pose, {}};
    sliders.goal = pose;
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
          const double intoSurface = collision_.surfacePenetrationWithMarginMetres(links) - led_.roomAtTableMetres;
          return std::max(intoSurface, collision_.selfPenetrationWithMarginMetres(links));
      }) {
    led_.sliders = {arm.lowestTold, arm.highestTold, true};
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
    const bool isOther = led_.id != id_ || led_.takenAs != movedBy();
    if (isOther || wasPutElsewhere() || !(layoutBefore_ == editor_.layout())) take();
}

bool ArmInHand::wasPutElsewhere() const {
    if (led_.takenAs != MovedBy::Placing || !chosen()) return false;
    if (chosen()->joints != led_.jointsOfPart) return true;
    const bool isDone = !led_.isMoving && led_.sliders.goal == led_.moved.pose;
    return isDone && chosen()->followsArm && follower_.modelJoints != led_.jointsPut;
}

void ArmInHand::goOnWhenPhysicsBegins() {
    if (led_.id != id_ || !led_.hasFurtherToGo() || wasPutElsewhere()) return;
    if (led_.takenAs == MovedBy::Placing && movedBy() == MovedBy::Job) led_.takenAs = MovedBy::Job;
}

void ArmInHand::ignoreContactsAt(const std::vector<double>& joints) {
    led_.contactsAt = joints;
    collision_.ignoreContactsAlreadyIn(forwardKinematics(arm_.robot, joints));
}

void ArmInHand::changeHands() {
    if (led_.hasFurtherToGo()) underWay_.push_back(led_);
    const auto known = std::find_if(underWay_.begin(), underWay_.end(), [&](const Led& led) { return led.id == id_; });
    if (known == underWay_.end()) return;
    led_ = *known;
    underWay_.erase(known);
    ignoreContactsAt(led_.contactsAt);
}

void ArmInHand::take() {
    if (led_.id != id_) changeHands();
    goOnWhenPhysicsBegins();
    const bool goesOn = led_.id == id_ && led_.takenAs == movedBy() && chosen() && !wasPutElsewhere();
    led_.id = id_;
    led_.takenAs = movedBy();
    layoutBefore_ = editor_.layout();
    surroundings_ = asIfItFollowed(layoutBefore_, id_);
    if (goesOn || !chosen()) return;
    standAt(led_.takenAs == MovedBy::Job ? physics_.jointsLedTo(id_).value_or(joints()) : joints());
    led_.jointsOfPart = chosen()->joints;
    led_.isMoving = false;
    led_.wayToRest.clear();
    led_.blockedSince.reset();
    ignoreContactsAt(led_.jointsPut);
    const double nearerThanAllowed = collision_.surfacePenetrationWithMarginMetres(forwardKinematics(arm_.robot, led_.jointsPut));
    led_.roomAtTableMetres = nearerThanAllowed > 0 ? std::min(nearerThanAllowed + kExtraRoomAtTableMetres, kMostRoomAtTableMetres) : 0;
}

void ArmInHand::startClearOfTheTable() {
    const bool isTouched = led_.sliders.goal != led_.moved.pose && led_.wayToRest.empty();
    if (!isTouched || !chosen()->followsArm || !editor_.canUseFoldedPose(led_.jointsPut)) return;
    if (collision_.surfacePenetrationWithMarginMetres(forwardKinematics(arm_.robot, led_.jointsPut)) <= 0) return;
    const std::vector<double>& folded = chosen()->robot->foldedJoints;
    const Pose clear = poseOf(folded);
    for (int k = 0; k < kJointCount; ++k) {
        if (led_.sliders.goal[k] == led_.moved.pose[k]) led_.sliders.goal[k] = clear[k];
    }
    led_.moved = {clear, {}};
    led_.roomAtTableMetres = 0;
    ignoreContactsAt(folded);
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
    if (by == MovedBy::Placing && editor_.waitingToSave()) return false;
    return by == MovedBy::Session ? session_.slidersUsable() : by != MovedBy::Nothing;
}

void ArmInHand::followGrab() {
    const Grabbing* const grabbing = physics_.grabbingOf(id_);
    const bool isLed = movedBy() == MovedBy::Job && led_.takenAs == MovedBy::Job && led_.id == id_;
    const bool wasTouched = followsGrab_ && isLed && led_.sliders.goal != led_.moved.pose;
    if (wasTouched) physics_.stopGrabbing(id_);
    const bool isGrabbing = isLed && grabbing && grabbing->grab.isMoving();
    if (!wasTouched && isLed && (isGrabbing || followsGrab_)) {
        standAt(physics_.jobs.jointsOf(id_).value_or(led_.jointsPut));
    }
    followsGrab_ = isGrabbing;
}

void ArmInHand::goToRest() {
    const MovedBy by = movedBy();
    if (by != MovedBy::Job && by != MovedBy::Placing) return;
    const std::vector<double>& folded = chosen()->robot->foldedJoints;
    const Pose rest = poseOf(folded);
    ignoreContactsAt(folded);
    led_.wayToRest = findPathToRest(led_.moved, rest, penetration_);
    if (led_.wayToRest.empty()) led_.wayToRest = {rest};
    led_.sliders.goal = led_.wayToRest.front();
}

void ArmInHand::followWayToRest() {
    if (led_.wayToRest.empty()) return;
    if (led_.sliders.goal != led_.wayToRest.front()) return led_.wayToRest.clear();
    if (led_.moved.pose != led_.wayToRest.front()) return;
    led_.wayToRest.erase(led_.wayToRest.begin());
    if (!led_.wayToRest.empty()) led_.sliders.goal = led_.wayToRest.front();
}

void ArmInHand::step(double frameStart, bool targetGrabbed, Toast& toast) {
    const double frameSeconds = std::clamp(frameStart - steppedAt_, 0.0, kLongestStepSeconds);
    steppedAt_ = frameStart;
    stepTheOthers(frameSeconds, frameStart, toast);
    stepTheOneLed(frameSeconds, frameStart, targetGrabbed, toast);
}

void ArmInHand::stepTheOthers(double frameSeconds, double frameStart, Toast& toast) {
    othersMove_ = false;
    if (underWay_.empty()) return;
    const std::vector<double> contactsOfChosen = led_.contactsAt;
    const auto asIfChosen = [&](Led& other, const auto& doIt) {
        const int chosenId = std::exchange(id_, other.id);
        std::swap(led_, other);
        doIt();
        std::swap(led_, other);
        id_ = chosenId;
    };
    const auto goOnOrStayHere = [&] {
        goOnWhenPhysicsBegins();
        if (led_.takenAs != movedBy() || wasPutElsewhere()) {
            led_.sliders.goal = led_.moved.pose;
            return;
        }
        surroundings_ = asIfItFollowed(editor_.layout(), id_);
        ignoreContactsAt(led_.contactsAt);
        stepTheOneLed(frameSeconds, frameStart, false, toast);
        othersMove_ = othersMove_ || led_.isMoving;
    };
    for (Led& other : underWay_) asIfChosen(other, goOnOrStayHere);
    underWay_.erase(std::remove_if(underWay_.begin(), underWay_.end(), [](const Led& led) { return !led.hasFurtherToGo(); }), underWay_.end());
    surroundings_ = asIfItFollowed(editor_.layout(), id_);
    if (!contactsOfChosen.empty()) ignoreContactsAt(contactsOfChosen);
}

void ArmInHand::stepTheOneLed(double frameSeconds, double frameStart, bool targetGrabbed, Toast& toast) {
    const MovedBy by = movedBy();
    const double seconds = frameSeconds * (by == MovedBy::Job ? physics_.timeSpeed : 1);
    const int stepCount = std::max(1, static_cast<int>(std::ceil(seconds / kLongestStepSeconds)));
    led_.isMoving = false;
    const bool isTheOneTaken = led_.id == id_ && led_.takenAs == by;
    const bool timeStands = by == MovedBy::Job && physics_.isOn() && !physics_.isPlaying();
    if (!isTheOneTaken || timeStands || (by != MovedBy::Job && by != MovedBy::Placing)) return;

    followWayToRest();
    const Pose before = led_.moved.pose;
    startClearOfTheTable();
    ArmStep step;
    for (int i = 0; i < stepCount && !step.blocked && !step.arrived; ++i) {
        step = stepToward(led_.moved, led_.sliders.goal, seconds / stepCount, penetration_, {led_.sliders.low, led_.sliders.high});
    }
    step.moved = led_.moved.pose != before;
    if (step.moved) put(jointsFor(led_.moved.pose));
    led_.isMoving = !step.arrived || led_.wayToRest.size() > 1;
    if (step.blocked) {
        const std::vector<Mat4> links = forwardKinematics(arm_.robot, modelJointsFor(arm_, step.blockedPose));
        toast = {blockedWords(collision_, links), frameStart + kBlockedToastSeconds};
    }
    if (step.moved || !step.blocked) led_.blockedSince.reset();
    if (step.blocked && !led_.blockedSince) led_.blockedSince = frameStart;
    const bool isStuck = led_.blockedSince && frameStart - *led_.blockedSince > kStuckAfterSeconds;
    if (!isStuck || targetGrabbed) return;
    led_.sliders.goal = led_.moved.pose;
    led_.wayToRest.clear();
    led_.blockedSince.reset();
    led_.isMoving = false;
}

void ArmInHand::put(const std::vector<double>& joints) {
    led_.jointsPut = joints;
    if (movedBy() == MovedBy::Job) {
        physics_.jobs.leadFrom(*chosen(), joints);
        return;
    }
    const bool isThere = editor_.poseArm(id_, joints, kPoseEdit);
    led_.jointsOfPart = chosen()->joints;
    if (isThere) return;
    standAt(editor_.whereItStands(*chosen()));
}

void ArmInHand::standAt(std::vector<double> joints) {
    const Pose pose = poseOf(joints);
    led_.standAt(std::move(joints), pose);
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
