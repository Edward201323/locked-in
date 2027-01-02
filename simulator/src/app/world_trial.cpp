#include "world_trial.h"

#include <cmath>
#include <utility>

#include "../control_part.h"

namespace {

bool isSameAngle(double a, double b) {
    const double kSameRadians = 1e-4;
    return std::fabs(a - b) < kSameRadians;
}

SceneLayout withArmClampedDown(SceneLayout layout) {
    for (Part& part : layout.parts) part.isAnchored = part.isAnchored || part.followsArm;
    return layout;
}

std::vector<double> numbersOf(const physics::Pose& pose, const Track& before) {
    physics::Quat turn = pose.turn;
    if (!before.isEmpty()) {
        const std::vector<double>& last = before.last();
        const bool isOtherWayRound = turn.w * last[3] + turn.x * last[4] + turn.y * last[5] + turn.z * last[6] < 0;
        if (isOtherWayRound) turn = {-turn.w, -turn.x, -turn.y, -turn.z};
    }
    return {pose.position.x, pose.position.y, pose.position.z, turn.w, turn.x, turn.y, turn.z};
}

}

std::vector<double> toldWhereItStands(const Part& robot, std::vector<double> joints) {
    if (robot.motorGoals.size() != joints.size() || robot.joints.size() != joints.size()) return joints;
    for (size_t i = 0; i < joints.size(); ++i) {
        if (isSameAngle(joints[i], robot.joints[i])) joints[i] = robot.motorGoals[i];
    }
    return joints;
}

WorldTrial::WorldTrial(const Arm& arm, const SceneLayout& start, std::shared_ptr<const RecordedWorld> othersMoveAsIn,
                       const std::vector<double>& armJoints, WorldErrors errors, ArmStands armStands)
    : model_(arm), errors_(std::move(errors)), othersMoveAsIn_(std::move(othersMoveAsIn)) {
    SceneLayout& wrong = seen_->scene.layout = withErrors(start, errors_);
    bodies_ = bodiesOf(armStands == ArmStands::ClampedDown ? withArmClampedDown(wrong) : wrong, armJoints);
    seen_->parts.resize(wrong.parts.size());
    for (const auto& [part, off] : errors_.arms) {
        const auto robot = bodies_.robots.find(part);
        if (robot == bodies_.robots.end()) continue;
        const ArmInWorld& inWorld = robot->second.arm.inWorld();
        weaken(bodies_.world, inWorld.hingeOfJoint[inWorld.jawJoint], off.squeezeTimes);
    }
    for (auto& [id, robot] : bodies_.robots) {
        if (!robot.leadAsPlaced) armId_ = id;
        const Part& part = *start.find(id);
        ArmLead& still = standStill_[id] = robot.leadAsPlaced.value_or(ArmLead{armJoints});
        if (armStands == ArmStands::ClampedDown || part.motorGoals.empty()) continue;
        std::vector<double> aims = still.joints;
        still.joints = toldWhereItStands(part, aims);
        const ArmLead first = toldOr(still, id, 0);
        for (size_t i = 0; i < aims.size(); ++i) {
            if (isSameAngle(first.joints[i], still.joints[i])) aims[i] = still.joints[i];
        }
        robot.arm.beginAiming(aims);
    }
}

ArmLead WorldTrial::toldOr(const ArmLead& otherwise, int part, long step) const {
    const std::optional<ArmLead> told = othersMoveAsIn_ ? othersMoveAsIn_->leadAt(othersMoveAsIn_->indexOf(part), step) : std::nullopt;
    return told.value_or(otherwise);
}

void WorldTrial::step(const std::function<ArmLead(int part)>& leadOf) {
    for (auto& [part, robot] : bodies_.robots) {
        ArmLead lead = leadOf(part);
        if (const auto off = errors_.arms.find(part); off != errors_.arms.end()) lead.joints = withErrors(std::move(lead.joints), off->second, model_);
        robot.arm.beforeStep(bodies_.world, lead);
    }
    bodies_.world.step();
    for (const Part& part : seen_->scene.layout.parts) {
        if (part.shape == PartShape::Button && isOnAt(part, bodies_.movingPieces.at(part.id).shareIn(bodies_.world))) pressed_.insert(part.id);
    }
}

void WorldTrial::goOn(int steps, const std::vector<double>& armGoal, long stepOfOthers, CollisionWatch* watch) {
    const ArmLead arm{armGoal, false, MadeBy::Recording, steps, true};
    for (int i = 0; i < steps; ++i) {
        step([&](int part) { return part == armId_ ? arm : toldOr(standStill_.at(part), part, stepOfOthers + i); });
        if (watch) watch->afterStep(bodies_.world);
    }
}

void WorldTrial::goOnAsTold(long now) {
    step([&](int part) { return toldOr(standStill_.at(part), part, now); });
}

void WorldTrial::goOnLeading(int arm, const ArmLead& lead) {
    step([&](int part) { return part == arm ? lead : standStill_.at(part); });
}

std::vector<double> WorldTrial::armJoints() const {
    const std::vector<double> joints = bodies_.robots.at(armId_).arm.jointsIn(bodies_.world);
    const auto off = errors_.arms.find(armId_);
    return off != errors_.arms.end() ? withErrors(joints, off->second, model_, -1) : joints;
}

std::shared_ptr<RecordedWorld> WorldTrial::emptyNotes() const {
    const auto notes = std::make_shared<RecordedWorld>();
    notes->parts.resize(seen_->parts.size());
    notes->scene = seen_->scene;
    return notes;
}

void WorldTrial::noteIn(RecordedWorld& notes, long step) const {
    const auto partOf = [&](int id) -> RecordedWorld::OfPart& { return notes.parts[notes.indexOf(id)]; };
    for (const auto& [part, body] : bodies_.bodyOfPart) {
        Track& place = partOf(part).place;
        place.add(step, numbersOf(bodies_.world.pose(body), place));
    }
    for (const auto& [part, piece] : bodies_.movingPieces) {
        Track& opening = partOf(part).opening;
        std::vector<double> opened = numbersOf(bodies_.world.pose(piece.body), opening);
        opened.push_back(piece.shareIn(bodies_.world));
        opening.add(step, std::move(opened));
    }
    for (const auto& [part, robot] : bodies_.robots) partOf(part).joints.add(step, robot.arm.jointsIn(bodies_.world));
    notes.steps = step;
}
