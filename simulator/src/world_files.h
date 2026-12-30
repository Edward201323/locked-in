#pragma once

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

const size_t kLongestSavedName = 22;

bool renameWithoutReplacing(const std::filesystem::path& from, const std::filesystem::path& to, std::string& error);

bool copyWorld(const std::filesystem::path& from, const std::filesystem::path& to, const std::atomic<bool>& cancelled,
               std::string& error);

const char* const kBuiltInRecording = "demo";

std::filesystem::path recordingsOf(const std::filesystem::path& world);
std::vector<std::filesystem::path> recordingsIn(const std::filesystem::path& folder);

bool moveRecordings(const std::filesystem::path& from, const std::filesystem::path& to, std::string& error);
bool copyRecordings(const std::filesystem::path& from, const std::filesystem::path& to, std::string& error);
