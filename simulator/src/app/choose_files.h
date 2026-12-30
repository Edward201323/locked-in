#pragma once

#include <filesystem>
#include <vector>

struct GLFWwindow;

// `chosen` has to outlive the window: the panel writes to it later.
void askForStlFiles(GLFWwindow* window, std::vector<std::filesystem::path>& chosen);
