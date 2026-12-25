#pragma once

#include <optional>
#include <string>
#include <vector>

#include "../ui.h"

struct GLFWwindow;

struct Shortcut {
    int key;
    bool shift;
};

struct InputQueue {
    void addScroll(double notches, double now);

    std::vector<KeyPress> textKeys;
    bool enterPressed = false;
    bool escapePressed = false;
    std::vector<Shortcut> shortcuts;
    bool textFieldFocused = false;

    double scrollNotches = 0;
    double lastScrollAt = -1;
    double scrollGestureBeganAt = -1;
};

void queueKeysAndWheel(GLFWwindow* window, InputQueue& input);

std::vector<KeyPress> textKeysFor(const std::string& testText);
std::optional<Shortcut> shortcutForTestCharacter(char character);
std::optional<Shortcut> shortcutForTestName(const std::string& name);
