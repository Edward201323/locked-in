#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "../world_files.h"

class SceneList {
public:
    SceneList(const std::filesystem::path& directory, const std::filesystem::path& unassignedRecordings,
              const std::filesystem::path& defaultWorlds = {});

    void rescan();
    void rescanIfDue(double now);
    std::filesystem::path pathOf(const std::string& name) const { return directory_ / name; }
    std::filesystem::path pathOfDefault(const std::string& name) const { return defaultWorlds_ / name; }
    std::filesystem::path recordingsOf(const std::string& name) const;
    size_t recordingCount(const std::string& name) const { return recordingsIn(recordingsOf(name)).size(); }
    bool isListed(const std::string& name) const;
    bool isTaken(const std::string& name) const;
    std::string nextFreeName() const;
    std::string nameForCopyOf(const std::string& name) const;

    std::vector<std::string> names;
    std::vector<std::string> defaultNames;

private:
    std::filesystem::path directory_;
    std::filesystem::path unassignedRecordings_;
    std::filesystem::path defaultWorlds_;
    std::optional<double> scannedAt_;
};
