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
#include "recorded_world.h"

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
    bool beginsWithWorld = false;
    while (!first && !beginsWithWorld && std::getline(file, line)) {
        first = sampleTimeIn(line);
        beginsWithWorld = RecordedWorld::isLineOfWorld(line);
    }
    if (!first && !beginsWithWorld) return 0;

    file.clear();
    file.seekg(0, std::ios::end);
    const std::streamoff size = file.tellg();
    const std::streamoff tailStart = std::max<std::streamoff>(0, size - kTailBytes);
    file.seekg(tailStart);
    if (tailStart > 0) std::getline(file, line);
    std::optional<double> last;
    double ofWorld = 0;
    while (std::getline(file, line)) {
        if (const std::optional<double> at = sampleTimeIn(line)) last = at;
        ofWorld = std::max(ofWorld, RecordedWorld::secondsIn(line));
    }
    if (beginsWithWorld) return ofWorld;
    if (!last) {
        file.clear();
        file.seekg(0);
        while (std::getline(file, line) && !RecordedWorld::isLineOfWorld(line)) {
            if (const std::optional<double> at = sampleTimeIn(line)) last = at;
        }
    }
    return std::max(0.0, last.value_or(*first) - *first);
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

RecordingList::RecordingList(const std::filesystem::path& unassignedFolder)
    : unassignedFolder_(unassignedFolder),
      builtIn_(unassignedFolder / (std::string(kBuiltInRecording) + ".txt")),
      folder_(unassignedFolder) {}

bool RecordingList::showFolder(const std::filesystem::path& folder, const std::filesystem::path& cameAlong) {
    if (folder == folder_ && cameAlong == folderThatCameAlong_) return false;
    folder_ = folder;
    folderThatCameAlong_ = cameAlong;
    cameAlong_.clear();
    for (const std::filesystem::path& file : recordingsIn(cameAlong)) cameAlong_[file.stem().string()] = file;
    known_.clear();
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
    for (const auto& [writtenAt, name] : found) {
        if (!cameAlongWithWorld(name)) add(name);
    }
    for (const auto& [name, file] : cameAlong_) add(name);
    if (std::filesystem::exists(builtIn_)) add(kBuiltInRecording);
    const bool isSavedWorldStillThere = folder_ != unassignedFolder_ && isScene(folder_.parent_path());
    unassignedCount = isSavedWorldStillThere ? recordingsIn(unassignedFolder_).size() : 0;
}

void RecordingList::add(const std::string& name) {
    names.push_back(name);
    std::error_code ignored;
    const std::string path = pathOf(name);
    const std::filesystem::file_time_type writtenAt = std::filesystem::last_write_time(path, ignored);
    const auto known = known_.find(name);
    if (known != known_.end() && known->second.writtenAt == writtenAt) return;
    std::ifstream file(path);
    std::string line;
    Known read{writtenAt, recordingSeconds(path), false, RecordedWorld::isAtEndOf(path), std::nullopt};
    while (!read.hasMoves && std::getline(file, line) && !RecordedWorld::isLineOfWorld(line)) read.hasMoves = sampleTimeIn(line).has_value();
    known_[name] = std::move(read);
}

void RecordingList::rescanNextFrame() {
    scannedAt_.reset();
}

bool RecordingList::addUnassigned(std::string& error) {
    rescanNextFrame();
    return moveRecordings(unassignedFolder_, folder_, error);
}

bool RecordingList::comesWithProgram(const std::string& name) const {
    return name == kBuiltInRecording || cameAlongWithWorld(name);
}

std::string RecordingList::pathOf(const std::string& name) const {
    const auto along = cameAlong_.find(name);
    const std::filesystem::path path = along != cameAlong_.end() ? along->second : name == kBuiltInRecording ? builtIn_ : folder_ / (name + ".txt");
    return std::filesystem::absolute(path).string();
}

std::string RecordingList::pathToPlay(const std::string& name) const {
    const std::string ofWorld = pathOf(name);
    if (std::filesystem::exists(ofWorld)) return ofWorld;
    return std::filesystem::absolute(unassignedFolder_ / (name + ".txt")).string();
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
    return known_.count(NameOfMoves(name).recording) ? minutesAndSeconds(secondsOf(name)) : "-";
}

double RecordingList::secondsOf(const std::string& name) const {
    const auto known = known_.find(NameOfMoves(name).recording);
    return known != known_.end() ? known->second.seconds : 0;
}

bool RecordingList::hasMoves(const std::string& name) const {
    const auto known = known_.find(name);
    return known == known_.end() || known->second.hasMoves || !known->second.hasWorld;
}

bool RecordingList::hasWorld(const std::string& name) const {
    const auto known = known_.find(name);
    return known != known_.end() && known->second.hasWorld;
}

const std::vector<RecordingList::MovesOfArm>& RecordingList::movesIn(const std::string& name) const {
    static const std::vector<MovesOfArm> kNone;
    const auto known = known_.find(name);
    if (known == known_.end()) return kNone;
    std::optional<std::vector<MovesOfArm>>& moves = known->second.moves;
    if (moves) return *moves;
    moves.emplace();
    const std::string path = pathOf(name);
    if (hasMoves(name)) moves->push_back({name, hasWorld(name) ? RecordedWorld::armOfSamplesIn(path) : ""});
    if (!hasWorld(name)) return *moves;
    for (const std::string& arm : RecordedWorld::armsLedIn(path)) moves->push_back({name + "/" + arm, arm});
    return *moves;
}
