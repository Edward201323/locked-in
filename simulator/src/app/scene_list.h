#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "../world_files.h"

class SceneList {
public:
    // A world that is not saved yet has its recordings in `looseRecordings`.
    SceneList(const std::filesystem::path& directory, const std::filesystem::path& looseRecordings)
        : directory_(directory), looseRecordings_(looseRecordings) {}

    void rescan();
    void rescanIfDue(double now);
    std::filesystem::path pathOf(const std::string& name) const { return directory_ / name; }
    // Without a name it is the one that is not saved yet.
    std::filesystem::path recordingsOf(const std::string& name) const;
    size_t recordingCount(const std::string& name) const { return recordingsIn(recordingsOf(name)).size(); }
    bool isListed(const std::string& name) const;
    bool isTaken(const std::string& name) const;
    std::string nextFreeName() const;
    std::string nameForCopyOf(const std::string& name) const;

    std::vector<std::string> names;  // The one saved last comes first.

private:
    std::filesystem::path directory_;
    std::filesystem::path looseRecordings_;
    std::optional<double> scannedAt_;
};
