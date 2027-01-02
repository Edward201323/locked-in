#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "arm_model.h"
#include "recorded_world.h"

struct StopOfRealArm {
    double seconds = 0;
    std::string why;
    std::shared_ptr<const RecordedWorld> world;
};

struct RealArmTrial {
    std::optional<StopOfRealArm> stop;
    std::string trouble;
};

struct RecordingToTry {
    std::string file;
    SceneLayout around;
    std::shared_ptr<const RobotModel> robot;
    int firstId = 0;
};

using FindStop = std::function<RealArmTrial(const std::atomic<bool>& cancelled)>;
// Call it on the main thread: it sets the environment of the script. What it returns runs on any thread.
FindStop beginRealArmTrial(const std::string& script, const RecordingToTry& recording, const Arm& arm);
