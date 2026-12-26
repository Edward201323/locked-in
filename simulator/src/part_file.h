#pragma once

#include <atomic>
#include <filesystem>
#include <memory>
#include <string>

#include "ready_mesh.h"

const size_t kMostTrianglesInPart = 1000000;

enum class StlUnits {
    Unknown,  // Somebody's own file: STL files do not say their unit. The part is put in the middle.
    Metres,   // A scene's copy, which is as it should be.
};

struct PartFile {
    std::shared_ptr<const ReadyMesh> mesh;
    std::string remark;
};

// Takes up to some seconds for a big file. `error` says in plain words what is wrong, with the file's name.
bool readPartFile(const std::filesystem::path& path, StlUnits units, const std::atomic<bool>& cancelled,
                  PartFile& file, std::string& error);
