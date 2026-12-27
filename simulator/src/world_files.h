#pragma once

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

// Of a world and of a recording: more does not fit into the lists.
const size_t kLongestSavedName = 22;

// Whole worlds on the disk, each a folder that saveScene wrote. Each of these does all of it, or leaves what was there
// as it was, also if the program ends in the middle.

// Fails if something is at `to` already.
bool renameWithoutReplacing(const std::filesystem::path& from, const std::filesystem::path& to, std::string& error);

// Until the copy is whole it has a name that is no world's.
bool copyWorld(const std::filesystem::path& from, const std::filesystem::path& to, const std::atomic<bool>& cancelled,
               std::string& error);

// Comes with the program, and is in every world without lying in its folder.
const char* const kBuiltInRecording = "demo";

std::filesystem::path recordingsOf(const std::filesystem::path& world);
// The files of the recordings in a folder, but for the one that comes with the program.
std::vector<std::filesystem::path> recordingsIn(const std::filesystem::path& folder);

// From one folder into another. Each recording goes whole or not at all, and none replaces another: it gets a number then.
bool moveRecordings(const std::filesystem::path& from, const std::filesystem::path& to, std::string& error);
bool copyRecordings(const std::filesystem::path& from, const std::filesystem::path& to, std::string& error);
