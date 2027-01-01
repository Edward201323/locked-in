#pragma once

#include <atomic>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "grab.h"
#include "real_arm_trial.h"
#include "recorded_world.h"
#include "world_errors.h"

struct GrabToTry {
    SceneLayout start;
    std::vector<double> followerJoints;
    int arm = 0, thing = 0;
    std::optional<PlaceWish> place;
    Grab::SelfDepth selfDepth;
};

struct TriedMove {
    enum class Kind { Grab, PutDown, Recording };
    Kind kind = Kind::Recording;
    SceneLayout start;
    std::vector<double> followerJoints;
    std::shared_ptr<const RecordedWorld> told;
    long steps = 0;

    int arm = 0, thing = 0;
    long closes = 0, lifts = 0, isHeld = 0, opens = 0;
    physics::Pose wanted;
    double besideMetres = 0;

    PlayAsRealArm asRealArm;
    long recordingBegins = 0;
    bool isInOwnWorld = false;
};

struct PlannedMove {
    std::optional<TriedMove> move;
    std::string whyNot;
};
PlannedMove planned(const Arm& arm, const GrabToTry& grab, const std::atomic<bool>& cancelled);
// Plays what the arms of the scene have as their job, each once.
PlannedMove planned(const Arm& arm, SceneLayout start, const std::vector<double>& followerJoints, const RecordingPaths& pathOf, const std::atomic<bool>& cancelled);
// Plays a recording in its own world, or in the one around when it has none.
PlannedMove planned(const Arm& arm, const RecordingToTry& recording, const std::vector<double>& followerJoints, const std::atomic<bool>& cancelled);

struct PlayedMove {
    std::shared_ptr<const RecordedWorld> world;
    std::optional<StopOfRealArm> stop;
    std::string trouble;
    std::set<int> pressedButtons;

    bool wasTouched = false, wasLandedOn = false, wasPushedAside = false, wasPinched = false, isInGripper = false, wasHeldUntilOpened = true;
    double liftedMetres = 0;
};
enum class Keep { Ends, WholeWay };
PlayedMove played(const TriedMove& move, const WorldErrors& errors, const Arm& arm, Keep keep, const std::atomic<bool>& cancelled);

struct Outcome {
    enum class Is { AsWanted, Elsewhere, Dropped, Failed };
    Is is = Is::AsWanted;
    std::string how;
};
Outcome outcomeOf(const TriedMove& move, const PlayedMove& right, const PlayedMove& tried);
std::string whyNothingToTry(const TriedMove& move, const PlayedMove& right);
