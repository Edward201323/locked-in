#pragma once
#define GLFW_FALSE 0
#define GLFW_TRUE 1
#define GLFW_RELEASE 0
#define GLFW_PRESS 1
#define GLFW_KEY_SPACE 32
#define GLFW_KEY_0 48
#define GLFW_KEY_1 49
#define GLFW_KEY_2 50
#define GLFW_KEY_3 51
#define GLFW_KEY_4 52
#define GLFW_KEY_5 53
#define GLFW_KEY_A 65
#define GLFW_KEY_C 67
#define GLFW_KEY_D 68
#define GLFW_KEY_G 71
#define GLFW_KEY_P 80
#define GLFW_KEY_R 82
#define GLFW_KEY_T 84
#define GLFW_KEY_S 83
#define GLFW_KEY_V 86
#define GLFW_KEY_W 87
#define GLFW_KEY_X 88
#define GLFW_KEY_Z 90
#define GLFW_KEY_ESCAPE 256
#define GLFW_KEY_ENTER 257
#define GLFW_KEY_TAB 258
#define GLFW_KEY_BACKSPACE 259
#define GLFW_KEY_DELETE 261
#define GLFW_KEY_RIGHT 262
#define GLFW_KEY_LEFT 263
#define GLFW_KEY_DOWN 264
#define GLFW_KEY_UP 265
#define GLFW_KEY_HOME 268
#define GLFW_KEY_END 269
#define GLFW_KEY_KP_0 320
#define GLFW_KEY_KP_1 321
#define GLFW_KEY_KP_2 322
#define GLFW_KEY_KP_3 323
#define GLFW_KEY_KP_4 324
#define GLFW_KEY_KP_5 325
#define GLFW_KEY_KP_ENTER 335
#define GLFW_KEY_LEFT_SHIFT 340
#define GLFW_KEY_LEFT_CONTROL 341
#define GLFW_KEY_LEFT_SUPER 343
#define GLFW_KEY_RIGHT_SHIFT 344
#define GLFW_KEY_RIGHT_CONTROL 345
#define GLFW_KEY_RIGHT_SUPER 347
#define GLFW_MOD_SHIFT 1
#define GLFW_MOD_CONTROL 2
#define GLFW_MOD_ALT 4
#define GLFW_MOD_SUPER 8
#define GLFW_MOUSE_BUTTON_LEFT 0
#define GLFW_FOCUSED 0x00020001
#define GLFW_ICONIFIED 0x00020002
#define GLFW_VISIBLE 0x00020004
#define GLFW_SAMPLES 0x0002100D
#define GLFW_CONTEXT_VERSION_MAJOR 0x00022002
#define GLFW_CONTEXT_VERSION_MINOR 0x00022003
#define GLFW_OPENGL_FORWARD_COMPAT 0x00022006
#define GLFW_OPENGL_PROFILE 0x00022008
#define GLFW_OPENGL_CORE_PROFILE 0x00032001
#define GLFW_CURSOR 0x00033001
#define GLFW_CURSOR_NORMAL 0x00034001
#define GLFW_CURSOR_DISABLED 0x00034003
struct GLFWwindow; struct GLFWmonitor;
struct GLFWvidmode { int width, height, redBits, greenBits, blueBits, refreshRate; };
using GLFWkeyfun = void (*)(GLFWwindow*, int, int, int, int);
using GLFWscrollfun = void (*)(GLFWwindow*, double, double);
using GLFWcharfun = void (*)(GLFWwindow*, unsigned int);
using GLFWdropfun = void (*)(GLFWwindow*, int, const char**);
GLFWwindow* glfwCreateWindow(int, int, const char*, GLFWmonitor*, GLFWwindow*);
const char* glfwGetClipboardString(GLFWwindow*); void glfwSetClipboardString(GLFWwindow*, const char*);
void glfwGetCursorPos(GLFWwindow*, double*, double*); void glfwGetFramebufferSize(GLFWwindow*, int*, int*);
int glfwGetKey(GLFWwindow*, int); void glfwGetMonitorContentScale(GLFWmonitor*, float*, float*);
void glfwGetMonitorPos(GLFWmonitor*, int*, int*); GLFWmonitor** glfwGetMonitors(int*); int glfwGetMouseButton(GLFWwindow*, int);
GLFWmonitor* glfwGetPrimaryMonitor(); double glfwGetTime(); const GLFWvidmode* glfwGetVideoMode(GLFWmonitor*);
int glfwGetWindowAttrib(GLFWwindow*, int); void glfwGetWindowPos(GLFWwindow*, int*, int*); void glfwGetWindowSize(GLFWwindow*, int*, int*);
void* glfwGetWindowUserPointer(GLFWwindow*); void glfwIconifyWindow(GLFWwindow*); int glfwInit(); void glfwMakeContextCurrent(GLFWwindow*);
void glfwPollEvents(); void glfwRestoreWindow(GLFWwindow*); GLFWcharfun glfwSetCharCallback(GLFWwindow*, GLFWcharfun);
GLFWdropfun glfwSetDropCallback(GLFWwindow*, GLFWdropfun); void glfwSetInputMode(GLFWwindow*, int, int);
GLFWkeyfun glfwSetKeyCallback(GLFWwindow*, GLFWkeyfun); GLFWscrollfun glfwSetScrollCallback(GLFWwindow*, GLFWscrollfun);
void glfwSetWindowPos(GLFWwindow*, int, int); void glfwSetWindowShouldClose(GLFWwindow*, int); void glfwSetWindowSize(GLFWwindow*, int, int);
void glfwSetWindowTitle(GLFWwindow*, const char*); void glfwSetWindowUserPointer(GLFWwindow*, void*); void glfwShowWindow(GLFWwindow*); void glfwHideWindow(GLFWwindow*);
void glfwSwapBuffers(GLFWwindow*); void glfwSwapInterval(int); void glfwTerminate(); void glfwWaitEventsTimeout(double);
void glfwWindowHint(int, int); int glfwWindowShouldClose(GLFWwindow*);
