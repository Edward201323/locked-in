#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

constexpr size_t kLongestWorldName = 22;

class SceneList {
public:
    explicit SceneList(const std::filesystem::path& directory) : directory_(directory) {}

    void rescan();
    void rescanIfDue(double now);
    std::filesystem::path pathOf(const std::string& name) const { return directory_ / name; }
    bool isListed(const std::string& name) const;
    bool isTaken(const std::string& name) const;
    std::string nextFreeName() const;
    std::string nameForCopyOf(const std::string& name) const;

    std::vector<std::string> names;  // The one saved last comes first.

private:
    std::filesystem::path directory_;
    std::optional<double> scannedAt_;
};
