#include "world_trial.h"

#include <utility>

namespace {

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

WorldTrial::WorldTrial(SceneLayout start, std::shared_ptr<const RecordedWorld> othersMoveAsIn, const std::vector<double>& armJoints)
    : othersMoveAsIn_(std::move(othersMoveAsIn)), bodies_(bodiesOf(withArmClampedDown(start), armJoints)) {
    for (const auto& [part, robot] : bodies_.robots) {
        if (!robot.leadAsPlaced) arm_ = &robot.arm;
    }
    seen_->parts.resize(start.parts.size());
    seen_->scene.layout = std::move(start);
}

ArmLead WorldTrial::leadOf(int part, const SceneRobot& robot, const ArmLead& arm, long stepOfOthers) const {
    if (!robot.leadAsPlaced) return arm;
    const std::optional<ArmLead> told = othersMoveAsIn_ ? othersMoveAsIn_->leadAt(othersMoveAsIn_->indexOf(part), stepOfOthers) : std::nullopt;
    return told.value_or(*robot.leadAsPlaced);
}

void WorldTrial::goOn(int steps, const std::vector<double>& armGoal, long stepOfOthers, CollisionWatch* watch) {
    const ArmLead arm{armGoal, false, MadeBy::Recording, steps, true};
    for (int step = 0; step < steps; ++step) {
        for (auto& [part, robot] : bodies_.robots) robot.arm.beforeStep(bodies_.world, leadOf(part, robot, arm, stepOfOthers + step));
        bodies_.world.step();
        if (watch) watch->afterStep(bodies_.world);
    }
}

std::vector<double> WorldTrial::armJoints() const { return arm_->jointsIn(bodies_.world); }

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
