#pragma once

#include <cstdint>
#include <optional>
#include <string>

struct FileStamp {
    std::uint64_t file = 0;
    std::int64_t touchedAt = 0;
    bool operator==(const FileStamp& other) const { return file == other.file && touchedAt == other.touchedAt; }
};

std::optional<FileStamp> stampOf(const std::string& path);
