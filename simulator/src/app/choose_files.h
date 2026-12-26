#pragma once

#include <filesystem>
#include <vector>

struct GLFWwindow;

// Shows the Mac's own panel for picking files. What is picked goes to the end of `chosen`, which has to outlive the window.
void askForStlFiles(GLFWwindow* window, std::vector<std::filesystem::path>& chosen);
