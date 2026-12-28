#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "../ui.h"
#include "options.h"
#include "view_camera.h"

struct GLFWwindow;

struct Shortcut {
    int key;
    bool shift;
};

struct InputQueue {
    void addScroll(double notches, double now);
    void addTestText(const std::string& testText);
    void clearTextKeys();

    // A field that has the focus takes every key but those that stop the real arm.
    bool fieldTakes(int key) const;

    std::vector<KeyPress> textKeys;
    bool enterPressed = false;
    bool escapePressed = false;
    bool tabPressed = false;
    std::vector<Shortcut> shortcuts;
    bool textFieldFocused = false;
    bool motorsOn = false;
    std::vector<std::filesystem::path> droppedFiles;
    std::vector<std::filesystem::path> filesFromPanel;

    double scrollNotches = 0;
    double lastScrollAt = -1;
    double scrollGestureBeganAt = -1;
};

struct ScriptedPointer {
    std::optional<Point> dragAt;
    std::optional<Point> clickAt;
    std::optional<Point> wheelAt;
    std::optional<Point> restsAt;
};

struct Pointer {
    double x = 0;
    double y = 0;
    bool down = false;
    bool pressedNow = false;
    bool menuPressedNow = false;
    bool menuHoldsMouse = false;
    bool scriptedDrag = false;
};

struct PointerHistory {
    bool wasDown = false;
    bool pressBeganOnMenu = false;
    bool turningCamera = false;
    double lastX = 0;
    double lastY = 0;
};

void installInputCallbacks(GLFWwindow* window, InputQueue& input);

std::optional<Shortcut> shortcutForTestCharacter(char character);
std::optional<int> keyForTestName(const std::string& name);
std::optional<Shortcut> shortcutFor(int pressedKey, bool shift);

Pointer readPointer(GLFWwindow* window, const ScriptedPointer& scripted, const Ui& ui, PointerHistory& history);
void turnCameraUnlessHolding(GLFWwindow* window, Pointer& pointer, bool holdsSomething, PointerHistory& history,
                             ViewCamera& camera);
