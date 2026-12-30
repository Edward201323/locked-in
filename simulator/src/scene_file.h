#pragma once

#include <atomic>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "camera.h"
#include "scene_layout.h"

const size_t kMostPartsInScene = 120;  // With the arm and the tables.
const size_t kMostRobotsInScene = 6;
const size_t kMostTrianglesInScene = 3000000;  // Of its STL parts, copies too.

size_t stlTrianglesIn(const SceneLayout& layout);

const Range kTimeSpeed{0.25, 2};

struct SavedView {
    CameraPose camera;
    // Not in the files from before these were saved.
    std::optional<std::string> light = std::nullopt;  // The name of a LightRig.
    std::optional<double> timeSpeed = std::nullopt;
};

struct SavedScene {
    SceneLayout layout;
    SavedView view;
};

// A scene is a folder with scene.xml and a copy of each STL file in it. The scene that was there before stays whole
// until the new one is.
bool saveScene(const std::filesystem::path& folder, const SavedScene& scene, std::string& error);

// The parts get ids from `firstId` on. If anything in the folder is wrong, nothing is opened, and `error` says what.
bool openScene(const std::filesystem::path& folder, const std::shared_ptr<const RobotModel>& robot, int firstId,
               const std::atomic<bool>& cancelled, SavedScene& scene, std::string& error);

// Changes only the recordings that its arms have as jobs. All else in the file stays as it was.
bool renameRecordingsInScene(const std::filesystem::path& folder, const std::function<std::string(const std::string&)>& nameAfter, std::string& error);

bool isScene(const std::filesystem::path& folder);
const char* const kSceneFile = "scene.xml";
std::filesystem::file_time_type savedAt(const std::filesystem::path& folder);

// What is being written has a name that starts or ends like this until it is whole.
const char* const kUnfinishedStart = ".unfinished ";
const char* const kUnfinishedEnd = ".unfinished";
bool isUnfinished(const std::filesystem::path& path);
