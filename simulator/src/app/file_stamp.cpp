#include "file_stamp.h"

#include <sys/stat.h>

std::optional<FileStamp> stampOf(const std::string& path) {
    struct stat about;
    if (stat(path.c_str(), &about) != 0 || !S_ISREG(about.st_mode)) return std::nullopt;
    const std::int64_t kInASecond = 1000000000;
    return FileStamp{static_cast<std::uint64_t>(about.st_ino), about.st_ctimespec.tv_sec * kInASecond + about.st_ctimespec.tv_nsec};
}
