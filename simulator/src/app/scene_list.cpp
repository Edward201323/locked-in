#include "scene_list.h"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <system_error>
#include <utility>

#include "../scene_file.h"

void SceneList::rescan() {
    std::vector<std::pair<std::filesystem::file_time_type, std::string>> found;
    std::error_code ignored;
    for (const auto& entry : std::filesystem::directory_iterator(directory_, ignored)) {
        if (!isScene(entry.path())) continue;
        found.push_back({entry.last_write_time(ignored), entry.path().filename().string()});
    }
    std::sort(found.begin(), found.end(), std::greater<>());
    names.clear();
    for (const auto& [writtenAt, name] : found) names.push_back(name);
}

bool SceneList::isTaken(const std::string& name) const {
    std::error_code ignored;
    return std::filesystem::exists(pathOf(name), ignored);
}

std::string SceneList::nextFreeName() const {
    for (int number = 1;; ++number) {
        char name[32];
        std::snprintf(name, sizeof name, "scene-%02d", number);
        if (!isTaken(name)) return name;
    }
}
