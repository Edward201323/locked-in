#include "recording_list.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <functional>
#include <optional>
#include <system_error>
#include <utility>

namespace {

const std::streamoff kTailBytes = 1024;
const double kRescanEverySeconds = 2;

std::optional<double> sampleTimeIn(const std::string& line) {
    double seconds = 0;
    if (line.empty() || line[0] == '#' || std::sscanf(line.c_str(), "%*s %lf", &seconds) != 1) return std::nullopt;
    return seconds;
}

}

double recordingSeconds(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    std::string line;
    std::optional<double> first;
    while (!first && std::getline(file, line)) first = sampleTimeIn(line);
    if (!first) return 0;

    file.clear();
    file.seekg(0, std::ios::end);
    const std::streamoff size = file.tellg();
    const std::streamoff tailStart = std::max<std::streamoff>(0, size - kTailBytes);
    file.seekg(tailStart);
    if (tailStart > 0) std::getline(file, line);
    double last = *first;
    while (std::getline(file, line)) last = sampleTimeIn(line).value_or(last);
    return std::max(0.0, last - *first);
}

std::string minutesAndSeconds(double seconds) {
    const int whole = static_cast<int>(std::max(0.0, seconds));
    char text[32];
    std::snprintf(text, sizeof text, "%d:%02d", whole / 60, whole % 60);
    return text;
}

RecordingList::RecordingList(const std::string& directory) : directory_(directory) {}

void RecordingList::rescanIfDue(double now) {
    if (scannedAt_ && now - *scannedAt_ <= kRescanEverySeconds) return;
    scannedAt_ = now;
    std::vector<std::pair<std::filesystem::file_time_type, std::string>> found;
    std::error_code ignored;
    for (const auto& entry : std::filesystem::directory_iterator(directory_, ignored)) {
        if (entry.path().extension() != ".txt") continue;
        found.push_back({entry.last_write_time(ignored), entry.path().stem().string()});
    }
    std::sort(found.begin(), found.end(), std::greater<>());
    names.clear();
    for (const auto& [writtenAt, name] : found) {
        names.push_back(name);
        const auto known = lengths_.find(name);
        if (known != lengths_.end() && known->second.writtenAt == writtenAt) continue;
        lengths_[name] = {writtenAt, recordingSeconds(pathOf(name))};
    }
}

void RecordingList::rescanNextFrame() {
    scannedAt_.reset();
}

std::string RecordingList::pathOf(const std::string& name) const {
    return directory_ + "/" + name + ".txt";
}

bool RecordingList::fileExists(const std::string& name) const {
    return std::filesystem::exists(pathOf(name));
}

std::string RecordingList::nextTakeName() const {
    for (int number = 1;; ++number) {
        char name[32];
        std::snprintf(name, sizeof name, "take-%02d", number);
        if (!fileExists(name)) return name;
    }
}

std::string RecordingList::lengthOf(const std::string& name) const {
    return lengths_.count(name) ? minutesAndSeconds(secondsOf(name)) : "-";
}

double RecordingList::secondsOf(const std::string& name) const {
    return lengths_.at(name).seconds;
}
