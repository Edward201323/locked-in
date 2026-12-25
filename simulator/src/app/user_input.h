#pragma once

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

    std::vector<KeyPress> textKeys;
    bool enterPressed = false;
    bool escapePressed = false;
    std::vector<Shortcut> shortcuts;
    bool textFieldFocused = false;

    double scrollNotches = 0;
    double lastScrollAt = -1;
    double scrollGestureBeganAt = -1;
};

struct ScriptedPointer {
    std::optional<Point> dragAt;
    std::optional<Point> clickAt;
    std::optional<Point> wheelAt;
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
std::optional<Shortcut> shortcutForTestName(const std::string& name);

Pointer readPointer(GLFWwindow* window, const ScriptedPointer& scripted, const Ui& ui, PointerHistory& history);
void turnCameraUnlessTargetGrabbed(GLFWwindow* window, Pointer& pointer, bool targetGrabbed,
                                   PointerHistory& history, ViewCamera& camera);
