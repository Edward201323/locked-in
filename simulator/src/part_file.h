#pragma once

#include <atomic>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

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

// Several files become one part, and keep the places they have to each other. Takes up to some seconds for big ones.
// `error` says in plain words what is wrong, with the file's name.
bool readPartFiles(const std::vector<std::filesystem::path>& paths, StlUnits units, const std::atomic<bool>& cancelled,
                   PartFile& file, std::string& error);
inline bool readPartFile(const std::filesystem::path& path, StlUnits units, const std::atomic<bool>& cancelled,
                         PartFile& file, std::string& error) {
    return readPartFiles({path}, units, cancelled, file, error);
}
