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
    {GLFW_KEY_TAB, '|', "tab"},    {GLFW_KEY_DELETE, '<', "delete"}, {GLFW_KEY_R, 'r', "r"},
    {GLFW_KEY_1, '1', "1"},        {GLFW_KEY_2, '2', "2"},           {GLFW_KEY_3, '3', "3"},
    {GLFW_KEY_P, 'p', "p"},        {GLFW_KEY_V, 'v', "v"},           {GLFW_KEY_G, 'g', "g"},
};

InputQueue& inputQueueOf(GLFWwindow* window) {
    return *static_cast<InputQueue*>(glfwGetWindowUserPointer(window));
}

void onScroll(GLFWwindow* window, double, double notches) {
    inputQueueOf(window).addScroll(notches, glfwGetTime());
}

void onCharacter(GLFWwindow* window, unsigned int character) {
    const bool printable = character >= 32 && character <= 126;
    if (printable) inputQueueOf(window).textKeys.push_back({Key::Type, false, false, static_cast<char>(character)});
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
    for (const char character : std::string(clipboard)) textKeys.push_back({Key::Type, false, false, character});
}

int shortcutKeyFor(int key) {
    if (key == GLFW_KEY_KP_ENTER) return GLFW_KEY_ENTER;
    if (key == GLFW_KEY_BACKSPACE) return GLFW_KEY_DELETE;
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
    if (key == GLFW_KEY_ENTER) input.enterPressed = true;
    if (input.textFieldFocused) {
        if (key == GLFW_KEY_ESCAPE) input.escapePressed = true;
        return;
    }
    if (commandHeld(modifiers)) return;
    for (const ShortcutKey& shortcut : kShortcutKeys) {
        const bool shift = modifiers & GLFW_MOD_SHIFT;
        if (key == shortcut.key) input.shortcuts.push_back({key, shift});
    }
}

}

void InputQueue::addScroll(double notches, double now) {
    // After a flick on a trackpad macOS goes on sending wheel events for a second or so: without a gap they are one gesture.
    if (now - lastScrollAt > 0.1) scrollGestureBeganAt = now;
    lastScrollAt = now;
    scrollNotches += notches;
}

void queueKeysAndWheel(GLFWwindow* window, InputQueue& input) {
    glfwSetWindowUserPointer(window, &input);
    glfwSetKeyCallback(window, onKey);
    glfwSetScrollCallback(window, onScroll);
    glfwSetCharCallback(window, onCharacter);
}

std::vector<KeyPress> textKeysFor(const std::string& testText) {
    std::vector<KeyPress> keys;
    for (const char character : testText) {
        switch (character) {
            case '<':
                keys.push_back({Key::Backspace});
                break;
            case '^':
                keys.push_back({Key::SelectAll});
                break;
            case '[':
                keys.push_back({Key::Left});
                break;
            case '{':
                keys.push_back({Key::Left, true});
                break;
            default:
                keys.push_back({Key::Type, false, false, character});
        }
    }
    return keys;
}

std::optional<Shortcut> shortcutForTestCharacter(char character) {
    if (character == 'P') return Shortcut{GLFW_KEY_P, true};
    for (const ShortcutKey& shortcut : kShortcutKeys) {
        if (character == shortcut.testCharacter) return Shortcut{shortcut.key, false};
    }
    return std::nullopt;
}

std::optional<Shortcut> shortcutForTestName(const std::string& name) {
    if (name == "P") return Shortcut{GLFW_KEY_P, true};
    for (const ShortcutKey& shortcut : kShortcutKeys) {
        if (name == shortcut.testName) return Shortcut{shortcut.key, false};
    }
    return std::nullopt;
}
