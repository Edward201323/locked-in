#pragma once

#include <atomic>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "ready_mesh.h"

const size_t kMostTrianglesInPart = 1000000;

enum class StlUnits {
    Unknown,
    Metres,
};

struct PartFile {
    std::shared_ptr<const ReadyMesh> mesh;
    std::string remark;
};

bool readPartFiles(const std::vector<std::filesystem::path>& paths, StlUnits units, const std::atomic<bool>& cancelled,
                   PartFile& file, std::string& error);
inline bool readPartFile(const std::filesystem::path& path, StlUnits units, const std::atomic<bool>& cancelled,
                         PartFile& file, std::string& error) {
    return readPartFiles({path}, units, cancelled, file, error);
}
