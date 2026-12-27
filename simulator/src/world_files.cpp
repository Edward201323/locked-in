#include "world_files.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <system_error>

#include "scene_file.h"

namespace {

namespace fs = std::filesystem;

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
            fs::copy_file(entry->path(), to / name, failed);
        }
        if (failed) return false;
    }
    return !failed;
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
    if (isCopied && renameWithoutReplacing(unfinished, to, error)) return true;
    fs::remove_all(unfinished, ignored);
    return false;
}
