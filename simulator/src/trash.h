#pragma once

#include <filesystem>
#include <string>

// Into the Mac's Trash, from where it can be got back.
bool moveToTrash(const std::filesystem::path& path, std::string& error);
