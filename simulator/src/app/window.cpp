#include "window.h"

#include <cstdio>
#include <cstdlib>
#include <optional>

#include <GLFW/glfw3.h>

namespace {

struct ScreenPosition {
    int x = 0;
    int y = 0;
};

std::optional<ScreenPosition> requestedWindowPosition() {
    const char* const text = std::getenv("SO101_WINDOW_POS");
    ScreenPosition position;
    if (!text || std::sscanf(text, "%d,%d", &position.x, &position.y) != 2) return std::nullopt;
    return position;
}

void moveToScreenWithFinestPixels(GLFWwindow* window) {
    int count = 0;
    GLFWmonitor** const monitors = glfwGetMonitors(&count);
    if (count == 0) return;
    float finest = 0;
    ScreenPosition corner;
    for (int i = 0; i < count; ++i) {
        float horizontalScale = 0;
        float verticalScale = 0;
        glfwGetMonitorContentScale(monitors[i], &horizontalScale, &verticalScale);
        if (horizontalScale > finest) {
            finest = horizontalScale;
            glfwGetMonitorPos(monitors[i], &corner.x, &corner.y);
        }
    }
    glfwSetWindowPos(window, corner.x + 40, corner.y + 60);
}

}

GLFWwindow* openWindow(const Options& options) {
    if (!glfwInit()) {
        std::fprintf(stderr, "Could not start GLFW.\n");
        return nullptr;
    }
    const std::optional<ScreenPosition> position = requestedWindowPosition();
    const bool hidden = std::getenv("SO101_HIDDEN") != nullptr || !options.tracedPath.empty();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    if (position || hidden) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    if (hidden) glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);

    GLFWwindow* const window =
        glfwCreateWindow(options.windowWidth, options.windowHeight, "so-101 physics sim", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Could not open an OpenGL 4.1 window.\n");
        glfwTerminate();
        return nullptr;
    }
    if (hidden) {
        moveToScreenWithFinestPixels(window);
    } else if (position) {
        glfwSetWindowPos(window, position->x, position->y);
        glfwShowWindow(window);
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(options.benchFrames > 0 ? 0 : 1);
    return window;
}

WindowSize windowSize(GLFWwindow* window) {
    WindowSize size;
    glfwGetWindowSize(window, &size.width, &size.height);
    return size;
}

WindowSize framebufferSize(GLFWwindow* window) {
    WindowSize size;
    glfwGetFramebufferSize(window, &size.width, &size.height);
    return size;
}

double displayFramePeriodSeconds(GLFWwindow* window) {
    GLFWmonitor* const monitor = monitorUnderCentreOf(window);
    const GLFWvidmode* const mode = monitor ? glfwGetVideoMode(monitor) : nullptr;
    const bool rateKnown = mode && mode->refreshRate > 0;
    return 1.0 / (rateKnown ? mode->refreshRate : 60);
}

GLFWmonitor* monitorUnderCentreOf(GLFWwindow* window) {
    const WindowSize size = windowSize(window);
    ScreenPosition centre;
    glfwGetWindowPos(window, &centre.x, &centre.y);
    centre.x += size.width / 2;
    centre.y += size.height / 2;
    int count = 0;
    GLFWmonitor** const monitors = glfwGetMonitors(&count);
    for (int i = 0; i < count; ++i) {
        ScreenPosition corner;
        glfwGetMonitorPos(monitors[i], &corner.x, &corner.y);
        const GLFWvidmode* const mode = glfwGetVideoMode(monitors[i]);
        if (!mode) continue;
        const bool isWithinWidth = centre.x >= corner.x && centre.x < corner.x + mode->width;
        const bool isWithinHeight = centre.y >= corner.y && centre.y < corner.y + mode->height;
        if (isWithinWidth && isWithinHeight) return monitors[i];
    }
    return glfwGetPrimaryMonitor();
}
