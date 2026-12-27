#pragma once

#include <atomic>
#include <filesystem>
#include <string>

// Whole worlds on the disk, each a folder that saveScene wrote. Each of these does all of it, or leaves what was there
// as it was, also if the program ends in the middle.

// Fails if something is at `to` already.
bool renameWithoutReplacing(const std::filesystem::path& from, const std::filesystem::path& to, std::string& error);

// Until the copy is whole it has a name that is no world's.
bool copyWorld(const std::filesystem::path& from, const std::filesystem::path& to, const std::atomic<bool>& cancelled,
               std::string& error);
