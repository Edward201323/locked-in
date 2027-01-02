#pragma once

#include <functional>
#include <map>
#include <memory>
#include <set>
#include <vector>

#include "collisions.h"
#include "recorded_world.h"
#include "scene_physics.h"
#include "world_errors.h"

// What the motors were told where the arm stands like this: a held arm sags below it.
std::vector<double> toldWhereItStands(const Part& robot, std::vector<double> joints);

class WorldTrial {
public:
    enum class ArmStands { ClampedDown, AsInScene };

    WorldTrial(const Arm& arm, const SceneLayout& start, std::shared_ptr<const RecordedWorld> othersMoveAsIn, const std::vector<double>& armJoints,
               WorldErrors errors = {}, ArmStands armStands = ArmStands::ClampedDown);

    WorldTrial(const WorldTrial&) = delete;
    WorldTrial& operator=(const WorldTrial&) = delete;

    void goOn(int steps, const std::vector<double>& armGoal, long stepOfOthers, CollisionWatch* watch = nullptr);
    void goOnAsTold(long step);
    void goOnLeading(int arm, const ArmLead& lead);
    std::vector<double> armJoints() const;
    const SceneBodies& bodies() const { return bodies_; }
    const std::set<int>& pressedButtons() const { return pressed_; }

    void noteAt(long step) { noteIn(*seen_, step); }
    void noteIn(RecordedWorld& notes, long step) const;
    std::shared_ptr<RecordedWorld> emptyNotes() const;
    std::shared_ptr<const RecordedWorld> takeWhatHappened() { return std::move(seen_); }

private:
    ArmLead toldOr(const ArmLead& otherwise, int part, long step) const;
    void step(const std::function<ArmLead(int part)>& leadOf);

    const Arm& model_;
    const WorldErrors errors_;
    std::shared_ptr<const RecordedWorld> othersMoveAsIn_;
    SceneBodies bodies_;
    std::shared_ptr<RecordedWorld> seen_ = std::make_shared<RecordedWorld>();
    std::map<int, ArmLead> standStill_;
    std::set<int> pressed_;
    int armId_ = 0;
};
