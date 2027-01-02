#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "arm_model.h"
#include "collisions.h"
#include "recorded_world.h"
#include "world_errors.h"

struct StopOfRealArm {
    double seconds = 0;
    std::string why;
    std::shared_ptr<const RecordedWorld> world;
};

std::string inWords(const StopOfRealArm& stop);

struct RealArmTrial {
    std::optional<StopOfRealArm> stop;
    std::string trouble;
    std::vector<Collision> collisions;
    std::shared_ptr<const RecordedWorld> wholeWay;
    std::shared_ptr<const RecordedWorld> playedToTheEnd;
    std::set<int> pressedButtons;
};

struct WorldOfRecording {
    SceneLayout start;
    std::shared_ptr<const RecordedWorld> recorded;
    long recordingBegins = 0;
};

struct RecordingToTry {
    std::string file;
    SceneLayout around;
    std::shared_ptr<const RobotModel> robot;
    int firstId = 0;
};
std::optional<WorldOfRecording> worldOf(const RecordingToTry& recording, std::string& error);

using FindStop = std::function<RealArmTrial(const std::atomic<bool>& cancelled)>;
// Call it on the main thread: it sets the environment of the script. What it returns runs on any thread.
FindStop beginRealArmTrial(const std::string& script, const RecordingToTry& recording, const Arm& arm);

using PlayAsRealArm = std::function<RealArmTrial(const WorldOfRecording& around, const WorldErrors& errors, const std::atomic<bool>& cancelled)>;
// The same goes for this one. It can be called again and again, by one thread at a time.
PlayAsRealArm beginPlayingAsRealArm(const std::string& script, const std::string& file, const Arm& arm);
