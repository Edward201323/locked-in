#include "world_files.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <functional>
#include <system_error>

#include "scene_file.h"

namespace fs = std::filesystem;

namespace {

// Lists are sorted by time, and a copy is not newer than what it was made from.
void copyFileWithTime(const fs::path& from, const fs::path& to, std::error_code& failed) {
    fs::copy_file(from, to, fs::copy_options::overwrite_existing, failed);
    if (failed) return;
    const fs::file_time_type writtenAt = fs::last_write_time(from, failed);
    if (!failed) fs::last_write_time(to, writtenAt, failed);
}

// Also takes along what another version of the program may have put there.
bool copyAllIn(const fs::path& from, const fs::path& to, const std::atomic<bool>& cancelled, std::error_code& failed) {
    fs::create_directory(to, failed);
    fs::directory_iterator entry(from, failed);
    for (; !failed && entry != fs::directory_iterator(); entry.increment(failed)) {
        if (cancelled) return false;
        const fs::path name = entry->path().filename();
        if (isUnfinished(name)) continue;
        if (entry->is_directory(failed)) {
            if (!copyAllIn(entry->path(), to / name, cancelled, failed)) return false;
        } else if (!failed) {
            copyFileWithTime(entry->path(), to / name, failed);
        }
        if (failed) return false;
    }
    return !failed;
}

std::string numbered(const std::string& name, int number) {
    if (number == 1) return name;
    const std::string ending = " " + std::to_string(number);
    return name.substr(0, kLongestSavedName - ending.size()) + ending;
}

using Bring = std::function<bool(const fs::path& from, const fs::path& to, std::string& error)>;

// Goes on with the others when one cannot be brought.
bool bringRecordings(const fs::path& from, const fs::path& to, const Bring& bring, std::string& error) {
    const std::vector<fs::path> recordings = recordingsIn(from);
    if (recordings.empty()) return true;
    std::error_code failed;
    fs::create_directories(to, failed);
    if (failed) error = failed.message();
    bool allAreThere = !failed;
    for (const fs::path& recording : recordings) {
        if (failed) break;
        for (int number = 1;; ++number) {
            const fs::path place = to / (numbered(recording.stem().string(), number) + ".txt");
            if (fs::exists(place)) continue;
            allAreThere = bring(recording, place, error) && allAreThere;
            break;
        }
    }
    return allAreThere;
}

bool copyRecording(const fs::path& from, const fs::path& to, std::string& error) {
    const fs::path unfinished = to.parent_path() / (kUnfinishedStart + to.filename().string());
    std::error_code failed, ignored;
    copyFileWithTime(from, unfinished, failed);
    if (failed) error = failed.message();
    if (!failed && renameWithoutReplacing(unfinished, to, error)) return true;
    fs::remove(unfinished, ignored);
    return false;
}

}

bool renameWithoutReplacing(const fs::path& from, const fs::path& to, std::string& error) {
    if (renamex_np(from.c_str(), to.c_str(), RENAME_EXCL) == 0) return true;
    const std::string name = to.filename().string();
    error = errno == EEXIST ? "There is already something called " + name + "." : std::strerror(errno);
    return false;
}

bool copyWorld(const fs::path& from, const fs::path& to, const std::atomic<bool>& cancelled, std::string& error) {
    const fs::path unfinished = to.parent_path() / (kUnfinishedStart + to.filename().string());
    std::error_code failed, ignored;
    fs::remove_all(unfinished, ignored);  // Of a copy that was broken off.
    const bool isCopied = copyAllIn(from, unfinished, cancelled, failed);
    if (failed) error = failed.message();
    fs::last_write_time(unfinished / kSceneFile, fs::file_time_type::clock::now(), ignored);  // The one saved last.
    if (isCopied && renameWithoutReplacing(unfinished, to, error)) return true;
    fs::remove_all(unfinished, ignored);
    return false;
}

fs::path recordingsOf(const fs::path& world) {
    return world / "recordings";
}

std::vector<fs::path> recordingsIn(const fs::path& folder) {
    std::vector<fs::path> recordings;
    std::error_code failed;
    for (fs::directory_iterator file(folder, failed); !failed && file != fs::directory_iterator(); file.increment(failed)) {
        const fs::path& path = file->path();
        const bool isOne = path.extension() == ".txt" && path.stem() != kBuiltInRecording && !isUnfinished(path);
        if (isOne) recordings.push_back(path);
    }
    return recordings;
}

bool moveRecordings(const fs::path& from, const fs::path& to, std::string& error) {
    return bringRecordings(from, to, renameWithoutReplacing, error);
}

bool copyRecordings(const fs::path& from, const fs::path& to, std::string& error) {
    return bringRecordings(from, to, copyRecording, error);
}
