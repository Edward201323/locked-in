#include "user_input.h"

#include <GLFW/glfw3.h>

namespace {

struct ShortcutKey {
    int key;
    char testCharacter;
    const char* testName;
};

const ShortcutKey kShortcutKeys[] = {
    {GLFW_KEY_ESCAPE, '~', "esc"}, {GLFW_KEY_ENTER, '!', "enter"},   {GLFW_KEY_SPACE, ' ', "space"},
    {GLFW_KEY_TAB, '|', "tab"},    {GLFW_KEY_DELETE, '<', "delete"}, {GLFW_KEY_1, '1', "1"},
    {GLFW_KEY_2, '2', "2"},        {GLFW_KEY_3, '3', "3"},           {GLFW_KEY_4, '4', "4"},
    {GLFW_KEY_5, '5', "5"},        {GLFW_KEY_P, 'p', "p"},           {GLFW_KEY_V, 'v', "v"},
    {GLFW_KEY_G, 'g', "g"},        {GLFW_KEY_R, 'r', "r"},
};

struct OtherTestKey {
    int key;
    const char* testName;
};

const OtherTestKey kOtherTestKeys[] = {
    {GLFW_KEY_P, "P"},           {GLFW_KEY_Z, "cmd-z"},       {GLFW_KEY_S, "cmd-s"},
    {GLFW_KEY_KP_1, "keypad-1"}, {GLFW_KEY_KP_2, "keypad-2"}, {GLFW_KEY_KP_3, "keypad-3"}, {GLFW_KEY_KP_4, "keypad-4"},
    {GLFW_KEY_KP_5, "keypad-5"},
};

KeyPress typedKey(char character) {
    KeyPress press;
    press.key = Key::Type;
    press.character = character;
    return press;
}

InputQueue& inputQueueOf(GLFWwindow* window) {
    return *static_cast<InputQueue*>(glfwGetWindowUserPointer(window));
}

void onScroll(GLFWwindow* window, double, double notches) {
    inputQueueOf(window).addScroll(notches, glfwGetTime());
}

void onCharacter(GLFWwindow* window, unsigned int character) {
    const bool printable = character >= 32 && character <= 126;
    if (printable) inputQueueOf(window).textKeys.push_back(typedKey(static_cast<char>(character)));
}

bool commandHeld(int modifiers) {
    return modifiers & (GLFW_MOD_SUPER | GLFW_MOD_CONTROL);
}

std::optional<KeyPress> editingKeyFor(int key, int modifiers) {
    const bool shift = modifiers & GLFW_MOD_SHIFT;
    const bool option = modifiers & GLFW_MOD_ALT;
    const bool command = commandHeld(modifiers);
    switch (key) {
        case GLFW_KEY_LEFT:
            return KeyPress{command ? Key::Home : Key::Left, shift, option};
        case GLFW_KEY_RIGHT:
            return KeyPress{command ? Key::End : Key::Right, shift, option};
        case GLFW_KEY_HOME:
        case GLFW_KEY_UP:
            return KeyPress{Key::Home, shift};
        case GLFW_KEY_END:
        case GLFW_KEY_DOWN:
            return KeyPress{Key::End, shift};
        case GLFW_KEY_BACKSPACE:
            return KeyPress{Key::Backspace, false, option};
        case GLFW_KEY_DELETE:
            return KeyPress{Key::Delete, false, option};
    }
    if (!command) return std::nullopt;
    if (key == GLFW_KEY_A) return KeyPress{Key::SelectAll};
    if (key == GLFW_KEY_C) return KeyPress{Key::Copy};
    if (key == GLFW_KEY_X) return KeyPress{Key::Cut};
    return std::nullopt;
}

void pasteClipboard(GLFWwindow* window, std::vector<KeyPress>& textKeys) {
    const char* const clipboard = glfwGetClipboardString(window);
    if (!clipboard) return;
    for (const char character : std::string(clipboard)) textKeys.push_back(typedKey(character));
}

int shortcutKeyFor(int key) {
    if (key == GLFW_KEY_KP_ENTER) return GLFW_KEY_ENTER;
    if (key == GLFW_KEY_BACKSPACE) return GLFW_KEY_DELETE;
    if (key >= GLFW_KEY_KP_1 && key <= GLFW_KEY_KP_5) return GLFW_KEY_1 + key - GLFW_KEY_KP_1;
    return key;
}

void onKey(GLFWwindow* window, int pressedKey, int, int action, int modifiers) {
    if (action == GLFW_RELEASE) return;
    InputQueue& input = inputQueueOf(window);
    const std::optional<KeyPress> editingKey = editingKeyFor(pressedKey, modifiers);
    if (editingKey) input.textKeys.push_back(*editingKey);
    if (commandHeld(modifiers) && pressedKey == GLFW_KEY_V) pasteClipboard(window, input.textKeys);

    if (action != GLFW_PRESS) return;
    const int key = shortcutKeyFor(pressedKey);
    if (commandHeld(modifiers) && (key == GLFW_KEY_Z || key == GLFW_KEY_S)) {
        input.shortcuts.push_back({key, false});
        return;
    }
    if (key == GLFW_KEY_ENTER) input.enterPressed = true;
    if (input.textFieldFocused) {
        if (key == GLFW_KEY_ESCAPE) input.escapePressed = true;
        if (key == GLFW_KEY_TAB) input.tabPressed = true;
    }
    if (input.fieldTakes(key) || commandHeld(modifiers)) return;
    const std::optional<Shortcut> shortcut = shortcutFor(pressedKey, modifiers & GLFW_MOD_SHIFT);
    if (shortcut) input.shortcuts.push_back(*shortcut);
}

void onDrop(GLFWwindow* window, int count, const char** paths) {
    std::vector<std::filesystem::path>& files = inputQueueOf(window).droppedFiles;
    files.insert(files.end(), paths, paths + count);
}

}

void InputQueue::addScroll(double notches, double now) {
    // macOS goes on sending wheel events for a second after a flick on a trackpad: without a gap they are one gesture.
    if (now - lastScrollAt > 0.1) scrollGestureBeganAt = now;
    lastScrollAt = now;
    scrollNotches += notches;
}

bool InputQueue::fieldTakes(int key) const {
    const bool stopsTheArm = motorsOn && (key == GLFW_KEY_SPACE || key == GLFW_KEY_ESCAPE);
    return textFieldFocused && !stopsTheArm;
}

void InputQueue::clearTextKeys() {
    textKeys.clear();
    enterPressed = false;
    escapePressed = false;
    tabPressed = false;
}

void installInputCallbacks(GLFWwindow* window, InputQueue& input) {
    glfwSetWindowUserPointer(window, &input);
    glfwSetKeyCallback(window, onKey);
    glfwSetScrollCallback(window, onScroll);
    glfwSetCharCallback(window, onCharacter);
    glfwSetDropCallback(window, onDrop);
}

void InputQueue::addTestText(const std::string& testText) {
    for (const char character : testText) {
        switch (character) {
            case '<':
                textKeys.push_back({Key::Backspace});
                break;
            case '^':
                textKeys.push_back({Key::SelectAll});
                break;
            case '[':
                textKeys.push_back({Key::Left});
                break;
            case '{':
                textKeys.push_back({Key::Left, true});
                break;
            default:
                textKeys.push_back(typedKey(character));
        }
    }
}

std::optional<Shortcut> shortcutForTestCharacter(char character) {
    if (character == 'P') return Shortcut{GLFW_KEY_P, true};
    for (const ShortcutKey& shortcut : kShortcutKeys) {
        if (character == shortcut.testCharacter) return Shortcut{shortcut.key, false};
    }
    return std::nullopt;
}

std::optional<Shortcut> shortcutFor(int pressedKey, bool shift) {
    const int key = shortcutKeyFor(pressedKey);
    for (const ShortcutKey& shortcut : kShortcutKeys) {
        if (key == shortcut.key) return Shortcut{key, shift};
    }
    return std::nullopt;
}

std::optional<int> keyForTestName(const std::string& name) {
    for (const ShortcutKey& shortcut : kShortcutKeys) {
        if (name == shortcut.testName) return shortcut.key;
    }
    for (const OtherTestKey& other : kOtherTestKeys) {
        if (name == other.testName) return other.key;
    }
    return std::nullopt;
}

Pointer readPointer(GLFWwindow* window, const ScriptedPointer& scripted, const Ui& ui, PointerHistory& history) {
    Pointer pointer;
    glfwGetCursorPos(window, &pointer.x, &pointer.y);
    pointer.down = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    if (scripted.restsAt) {
        pointer.x = scripted.restsAt->x;
        pointer.y = scripted.restsAt->y;
    }
    if (scripted.dragAt) {
        pointer.x = scripted.dragAt->x;
        pointer.y = scripted.dragAt->y;
        pointer.down = true;
        pointer.scriptedDrag = true;
    }
    pointer.pressedNow = pointer.down && !history.wasDown;
    history.wasDown = pointer.down;
    if (!pointer.down) history.pressBeganOnMenu = false;
    if (pointer.pressedNow && ui.isOnPanel(pointer.x, pointer.y)) {
        pointer.menuPressedNow = true;
        history.pressBeganOnMenu = true;
    }
    pointer.menuHoldsMouse = history.pressBeganOnMenu;

    if (scripted.clickAt) {
        pointer.x = scripted.clickAt->x;
        pointer.y = scripted.clickAt->y;
        pointer.menuPressedNow = ui.isOnPanel(pointer.x, pointer.y);
        if (pointer.menuPressedNow) pointer.menuHoldsMouse = true;
    }
    if (scripted.wheelAt) {
        pointer.x = scripted.wheelAt->x;
        pointer.y = scripted.wheelAt->y;
    }
    return pointer;
}

void turnCameraUnlessHolding(GLFWwindow* window, Pointer& pointer, bool holdsSomething, PointerHistory& history,
                             ViewCamera& camera) {
    const bool turning = pointer.down && !history.pressBeganOnMenu && !holdsSomething;
    if (turning || holdsSomething) camera.stopGlide();
    if (turning != history.turningCamera) {
        glfwSetInputMode(window, GLFW_CURSOR, turning ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
        if (!pointer.scriptedDrag) glfwGetCursorPos(window, &pointer.x, &pointer.y);
    } else if (turning) {
        camera.turn(pointer.x - history.lastX, pointer.y - history.lastY);
    }
    history.turningCamera = turning;
    history.lastX = pointer.x;
    history.lastY = pointer.y;
}
