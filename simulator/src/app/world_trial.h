#pragma once

#include <memory>
#include <vector>

#include "collisions.h"
#include "recorded_world.h"
#include "scene_physics.h"

class WorldTrial {
public:
    WorldTrial(SceneLayout start, std::shared_ptr<const RecordedWorld> othersMoveAsIn, const std::vector<double>& armJoints);

    WorldTrial(const WorldTrial&) = delete;
    WorldTrial& operator=(const WorldTrial&) = delete;

    void goOn(int steps, const std::vector<double>& armGoal, long stepOfOthers, CollisionWatch* watch = nullptr);
    std::vector<double> armJoints() const;

    void noteAt(long step) { noteIn(*seen_, step); }
    void noteIn(RecordedWorld& notes, long step) const;
    const SceneBodies& bodies() const { return bodies_; }
    std::shared_ptr<RecordedWorld> emptyNotes() const;
    std::shared_ptr<const RecordedWorld> takeWhatHappened() { return std::move(seen_); }

private:
    ArmLead leadOf(int part, const SceneRobot& robot, const ArmLead& arm, long stepOfOthers) const;

    std::shared_ptr<const RecordedWorld> othersMoveAsIn_;
    SceneBodies bodies_;
    std::shared_ptr<RecordedWorld> seen_ = std::make_shared<RecordedWorld>();
    const LedArm* arm_ = nullptr;
};
