#include "recording_list.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <functional>
#include <optional>
#include <system_error>
#include <utility>

#include "../scene_file.h"
#include "../world_files.h"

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

std::string recordingsInWords(size_t count) {
    return count == 1 ? "1 recording" : std::to_string(count) + " recordings";
}

RecordingList::RecordingList(const std::filesystem::path& programFolder)
    : ofNoWorld_(programFolder), builtIn_(programFolder / (std::string(kBuiltInRecording) + ".txt")), folder_(programFolder) {}

bool RecordingList::showFolder(const std::filesystem::path& folder) {
    if (folder == folder_) return false;
    folder_ = folder;
    lengths_.clear();
    rescanNextFrame();
    return true;
}

void RecordingList::rescanIfDue(double now) {
    if (scannedAt_ && now - *scannedAt_ <= kRescanEverySeconds) return;
    scannedAt_ = now;
    std::vector<std::pair<std::filesystem::file_time_type, std::string>> found;
    std::error_code ignored;
    for (const std::filesystem::path& file : recordingsIn(folder_)) {
        found.push_back({std::filesystem::last_write_time(file, ignored), file.stem().string()});
    }
    std::sort(found.begin(), found.end(), std::greater<>());
    names.clear();
    for (const auto& [writtenAt, name] : found) add(name);
    if (std::filesystem::exists(builtIn_)) add(kBuiltInRecording);
    // One whose folder was taken away meanwhile would hide them.
    const bool isSavedWorld = folder_ != ofNoWorld_ && isScene(folder_.parent_path());
    countOfNoWorld = isSavedWorld ? recordingsIn(ofNoWorld_).size() : 0;
}

void RecordingList::add(const std::string& name) {
    names.push_back(name);
    std::error_code ignored;
    const std::string path = pathOf(name);
    const std::filesystem::file_time_type writtenAt = std::filesystem::last_write_time(path, ignored);
    const auto known = lengths_.find(name);
    if (known != lengths_.end() && known->second.writtenAt == writtenAt) return;
    lengths_[name] = {writtenAt, recordingSeconds(path)};
}

void RecordingList::rescanNextFrame() {
    scannedAt_.reset();
}

bool RecordingList::addThoseOfNoWorld(std::string& error) {
    rescanNextFrame();
    return moveRecordings(ofNoWorld_, folder_, error);
}

bool RecordingList::comesWithProgram(const std::string& name) const {
    return name == kBuiltInRecording;
}

std::string RecordingList::pathOf(const std::string& name) const {
    const std::filesystem::path path = comesWithProgram(name) ? builtIn_ : folder_ / (name + ".txt");
    return std::filesystem::absolute(path).string();
}

std::string RecordingList::pathToPlay(const std::string& name) const {
    const std::string ofWorld = pathOf(name);
    return std::filesystem::exists(ofWorld) ? ofWorld : std::filesystem::absolute(ofNoWorld_ / (name + ".txt")).string();
}

bool RecordingList::isTaken(const std::string& name) const {
    return comesWithProgram(name) || std::filesystem::exists(pathOf(name));
}

std::string RecordingList::nextTakeName() const {
    for (int number = 1;; ++number) {
        char name[32];
        std::snprintf(name, sizeof name, "take-%02d", number);
        if (!isTaken(name)) return name;
    }
}

std::string RecordingList::lengthOf(const std::string& name) const {
    return lengths_.count(name) ? minutesAndSeconds(secondsOf(name)) : "-";
}

double RecordingList::secondsOf(const std::string& name) const {
    return lengths_.at(name).seconds;
}
