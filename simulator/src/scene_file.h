#pragma once

#include <atomic>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "camera.h"
#include "scene_layout.h"

const size_t kMostPartsInScene = 120;
const size_t kMostRobotsInScene = 6;
const size_t kMostTrianglesInScene = 3000000;

size_t stlTrianglesIn(const SceneLayout& layout);

const Range kTimeSpeed{0.25, 2};

struct SavedView {
    CameraPose camera;
    std::optional<std::string> light = std::nullopt;
    std::optional<double> timeSpeed = std::nullopt;
};

struct SavedScene {
    SceneLayout layout;
    SavedView view;
};

bool saveScene(const std::filesystem::path& folder, const SavedScene& scene, std::string& error);

bool openScene(const std::filesystem::path& folder, const std::shared_ptr<const RobotModel>& robot, int firstPartId,
               const std::atomic<bool>& cancelled, SavedScene& scene, std::string& error);

bool renameRecordingsInScene(const std::filesystem::path& folder, const std::function<std::string(const std::string&)>& nameAfter, std::string& error);

bool isScene(const std::filesystem::path& folder);
const char* const kSceneFile = "scene.xml";
std::filesystem::file_time_type savedAt(const std::filesystem::path& folder);

const char* const kUnfinishedStart = ".unfinished ";
const char* const kUnfinishedEnd = ".unfinished";
bool isUnfinished(const std::filesystem::path& path);
