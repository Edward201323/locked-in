#pragma once

#include "options.h"

struct GLFWwindow;
struct GLFWmonitor;

struct WindowSize {
    int width = 1;
    int height = 1;
};

GLFWwindow* openWindow(const Options& options);
WindowSize windowSize(GLFWwindow* window);
WindowSize framebufferSize(GLFWwindow* window);
double displayFramePeriodSeconds(GLFWwindow* window);
GLFWmonitor* monitorUnderCentreOf(GLFWwindow* window);
