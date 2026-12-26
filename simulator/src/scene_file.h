#pragma once

#include <atomic>
#include <filesystem>
#include <optional>
#include <string>

#include "camera.h"
#include "scene_layout.h"

const size_t kMostPartsInScene = 100;
const size_t kMostTrianglesInScene = 3000000;  // Of its STL files. Copies of a part share theirs.

size_t trianglesInFilesOf(const SceneLayout& layout);

struct SavedView {
    CameraPose camera;
    bool tableGrid = false;
};

struct SavedScene {
    SceneLayout layout;
    SavedView view;
};

// A scene is a folder with scene.xml and a copy of each STL file in it. The scene that was there before stays whole
// until the new one is.
bool saveScene(const std::filesystem::path& folder, const SavedScene& scene, std::string& error);

// The parts get ids from `firstId` on. If anything in the folder is wrong, nothing is opened, and `error` says what.
bool openScene(const std::filesystem::path& folder, const Footprint& armBase, int firstId,
               const std::atomic<bool>& cancelled, SavedScene& scene, std::string& error);

bool isScene(const std::filesystem::path& folder);
