#pragma once

#include <filesystem>
#include <string>
#include <vector>

class SceneList {
public:
    explicit SceneList(const std::filesystem::path& directory) : directory_(directory) {}

    void rescan();
    std::filesystem::path pathOf(const std::string& name) const { return directory_ / name; }
    bool isTaken(const std::string& name) const;
    std::string nextFreeName() const;

    std::vector<std::string> names;  // The one saved last comes first.

private:
    std::filesystem::path directory_;
};
