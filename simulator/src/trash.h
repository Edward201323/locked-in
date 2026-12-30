#pragma once

#include <filesystem>
#include <string>

bool moveToTrash(const std::filesystem::path& path, std::string& error);
