#include "scene_list.h"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <iterator>
#include <system_error>
#include <utility>

#include "../scene_file.h"

namespace {

const char* const kFirstDefaultWorlds[] = {"Pick and place", "Stacking", "Open things", "Lifting test",
                                           "Slide test",     "Sorting",  "Big heap"};

std::vector<std::string> defaultWorldsIn(const std::filesystem::path& folder) {
    std::vector<std::string> names;
    std::error_code ignored;
    for (const auto& entry : std::filesystem::directory_iterator(folder, ignored)) {
        if (isScene(entry.path())) names.push_back(entry.path().filename().string());
    }
    const auto place = [](const std::string& name) {
        return std::find(std::begin(kFirstDefaultWorlds), std::end(kFirstDefaultWorlds), name) - std::begin(kFirstDefaultWorlds);
    };
    std::sort(names.begin(), names.end(), [&](const std::string& a, const std::string& b) {
        return std::pair(place(a), a) < std::pair(place(b), b);
    });
    return names;
}

}

SceneList::SceneList(const std::filesystem::path& directory, const std::filesystem::path& unassignedRecordings,
                     const std::filesystem::path& defaultWorlds)
    : defaultNames(defaultWorldsIn(defaultWorlds)),
      directory_(directory),
      unassignedRecordings_(unassignedRecordings),
      defaultWorlds_(defaultWorlds) {}

void SceneList::rescan() {
    std::vector<std::pair<std::filesystem::file_time_type, std::string>> found;
    std::error_code ignored;
    for (const auto& entry : std::filesystem::directory_iterator(directory_, ignored)) {
        if (isUnfinished(entry.path()) || !isScene(entry.path())) continue;
        found.push_back({savedAt(entry.path()), entry.path().filename().string()});
    }
    std::sort(found.begin(), found.end(), std::greater<>());
    names.clear();
    for (const auto& [writtenAt, name] : found) names.push_back(name);
}

void SceneList::rescanIfDue(double now) {
    const double kRescanEverySeconds = 2;
    if (scannedAt_ && now - *scannedAt_ <= kRescanEverySeconds) return;
    scannedAt_ = now;
    rescan();
}

std::filesystem::path SceneList::recordingsOf(const std::string& name) const {
    return name.empty() ? unassignedRecordings_ : ::recordingsOf(pathOf(name));
}

bool SceneList::isListed(const std::string& name) const {
    return std::find(names.begin(), names.end(), name) != names.end();
}

bool SceneList::isTaken(const std::string& name) const {
    return isScene(pathOf(name));
}

std::string SceneList::nextFreeName() const {
    for (int number = 1;; ++number) {
        char name[32];
        std::snprintf(name, sizeof name, "world-%02d", number);
        if (!isTaken(name)) return name;
    }
}

std::string SceneList::nameForCopyOf(const std::string& name) const {
    const std::string kCopy = " copy";
    const size_t at = name.rfind(kCopy);
    const bool isCopyItself = at != std::string::npos && name.find_first_not_of(" 0123456789", at + kCopy.size()) == std::string::npos;
    const std::string original = isCopyItself ? name.substr(0, at) : name;
    for (int number = 1;; ++number) {
        const std::string ending = number == 1 ? kCopy : kCopy + " " + std::to_string(number);
        const std::string copy = original.substr(0, kLongestSavedName - ending.size()) + ending;
        if (!std::filesystem::exists(pathOf(copy))) return copy;
    }
}
