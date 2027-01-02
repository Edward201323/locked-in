#include <atomic>
#include <chrono>
#include <cstring>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

#include <GLFW/glfw3.h>
#include <winsock2.h>
#include <windows.h>
#include <timeapi.h>

#include "app/choose_files.h"
#include "app/file_stamp.h"
#include "app/refresh_clock.h"
#include "process.h"
#include "trash.h"
#include "udp.h"
#include "video.h"

namespace fs = std::filesystem;

namespace {

using Clock = std::chrono::steady_clock;

// At exactly 60 a second it is chance whether a wait of 0.25 s takes 15 pictures or 16, and tests of two quick clicks need the 15.
const double kPictureSeconds = 1.0 / 59.94;
const double kMostCaughtUpSeconds = 0.5;

struct BinaryFilesAndFineSleep {
    BinaryFilesAndFineSleep() {
        _set_fmode(_O_BINARY);
        _setmode(1, _O_BINARY);
        _setmode(2, _O_BINARY);
        timeBeginPeriod(1);
    }
} beforeAllElse __attribute__((init_priority(101)));

double realSeconds() {
    static const Clock::time_point began = Clock::now();
    return std::chrono::duration<double>(Clock::now() - began).count();
}

void sleepUntil(double real) {
    for (double left; (left = real - realSeconds()) > 0;) {
        if (left > 0.002) std::this_thread::sleep_for(std::chrono::duration<double>(left - 0.0015));
        else std::this_thread::yield();
    }
}

// By real time a busy computer would skip pictures, and tests would fail at random.
class PictureClock {
public:
    // The simulator sleeps when a tenth of a picture has gone by at the start of one, and each such sleep makes the next one longer.
    double now() const { return shownAt_ + std::min(realSeconds() - realShownAt_, kPictureSeconds) / 200; }
    long pictures() const { return pictures_; }
    void showPicture() {
        due_ = std::max(due_ + kPictureSeconds, realSeconds() - kMostCaughtUpSeconds);
        sleepUntil(due_);
        next();
    }
    void showPictureAtOnce() {
        due_ = realSeconds();
        next();
    }

private:
    void next() {
        shownAt_ = ++pictures_ * kPictureSeconds;
        realShownAt_ = realSeconds();
    }

    std::atomic<long> pictures_{0};
    std::atomic<double> shownAt_{0}, realShownAt_{0};
    double due_ = 0;
} pictureClock;

int errnoFor(DWORD failure, const wchar_t* to) {
    std::error_code ignored;
    if (failure == ERROR_ALREADY_EXISTS || failure == ERROR_FILE_EXISTS) return EEXIST;
    if (failure == ERROR_ACCESS_DENIED && fs::exists(to, ignored)) return EEXIST;
    return failure == ERROR_FILE_NOT_FOUND || failure == ERROR_PATH_NOT_FOUND ? ENOENT : EACCES;
}

}

int renamex_np(const wchar_t* from, const wchar_t* to, unsigned) {
    if (MoveFileExW(from, to, 0)) return 0;
    errno = errnoFor(GetLastError(), to);
    return -1;
}

void std::filesystem::resizeFileOfAnySize(const path& file, uintmax_t size) {
    const HANDLE handle = CreateFileW(file.c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    LARGE_INTEGER end;
    end.QuadPart = static_cast<LONGLONG>(size);
    const bool done = SetFilePointerEx(handle, end, nullptr, FILE_BEGIN) && SetEndOfFile(handle);
    CloseHandle(handle);
    if (!done) throw filesystem_error("cannot resize", file, std::make_error_code(std::errc::io_error));
}

struct GLFWmonitor {};
struct GLFWwindow {
    int width, height, x = 40, y = 60, shouldClose = 0, isMinimized = 0;
    void* user = nullptr;
};

namespace {

GLFWmonitor onlyMonitor;
GLFWmonitor* monitors[] = {&onlyMonitor};
GLFWwindow onlyWindow;
std::string clipboard;
bool waitsForRefresh = true;

}

int glfwInit() { return 1; }
void glfwTerminate() {}
double glfwGetTime() { return pictureClock.now(); }
void glfwSwapInterval(int interval) { waitsForRefresh = interval != 0; }
void glfwSwapBuffers(GLFWwindow*) { waitsForRefresh ? pictureClock.showPicture() : pictureClock.showPictureAtOnce(); }
void glfwPollEvents() {}
void glfwWaitEventsTimeout(double seconds) {
    for (double waited = 0; waited < seconds; waited += kPictureSeconds) pictureClock.showPicture();
}
GLFWwindow* glfwCreateWindow(int width, int height, const char*, GLFWmonitor*, GLFWwindow*) {
    onlyWindow.width = width;
    onlyWindow.height = height;
    return &onlyWindow;
}
void glfwWindowHint(int, int) {}
void glfwMakeContextCurrent(GLFWwindow*) {}
void glfwShowWindow(GLFWwindow*) {}
void glfwHideWindow(GLFWwindow*) {}
int glfwWindowShouldClose(GLFWwindow* window) { return window->shouldClose; }
void glfwSetWindowShouldClose(GLFWwindow* window, int value) { window->shouldClose = value; }
void glfwSetWindowTitle(GLFWwindow*, const char*) {}
int glfwGetWindowAttrib(GLFWwindow* window, int attribute) { return attribute == GLFW_ICONIFIED ? window->isMinimized : 0; }
void glfwIconifyWindow(GLFWwindow* window) { window->isMinimized = 1; }
void glfwRestoreWindow(GLFWwindow* window) { window->isMinimized = 0; }
void glfwGetWindowPos(GLFWwindow* window, int* x, int* y) { *x = window->x, *y = window->y; }
void glfwSetWindowPos(GLFWwindow* window, int x, int y) { window->x = x, window->y = y; }
void glfwGetWindowSize(GLFWwindow* window, int* width, int* height) { *width = window->width, *height = window->height; }
void glfwSetWindowSize(GLFWwindow* window, int width, int height) { window->width = width, window->height = height; }
void glfwGetFramebufferSize(GLFWwindow* window, int* width, int* height) { *width = 2 * window->width, *height = 2 * window->height; }
void* glfwGetWindowUserPointer(GLFWwindow* window) { return window->user; }
void glfwSetWindowUserPointer(GLFWwindow* window, void* user) { window->user = user; }
GLFWmonitor** glfwGetMonitors(int* count) { return *count = 1, monitors; }
GLFWmonitor* glfwGetPrimaryMonitor() { return &onlyMonitor; }
void glfwGetMonitorPos(GLFWmonitor*, int* x, int* y) { *x = *y = 0; }
void glfwGetMonitorContentScale(GLFWmonitor*, float* x, float* y) { *x = *y = 2; }
const GLFWvidmode* glfwGetVideoMode(GLFWmonitor*) {
    static const GLFWvidmode mode{1920, 1200, 8, 8, 8, 60};
    return &mode;
}
void glfwGetCursorPos(GLFWwindow*, double* x, double* y) { *x = *y = -100; }
void glfwSetInputMode(GLFWwindow*, int, int) {}
int glfwGetKey(GLFWwindow*, int) { return 0; }
int glfwGetMouseButton(GLFWwindow*, int) { return 0; }
const char* glfwGetClipboardString(GLFWwindow*) { return clipboard.c_str(); }
void glfwSetClipboardString(GLFWwindow*, const char* text) { clipboard = text; }
GLFWcharfun glfwSetCharCallback(GLFWwindow*, GLFWcharfun) { return nullptr; }
GLFWdropfun glfwSetDropCallback(GLFWwindow*, GLFWdropfun) { return nullptr; }
GLFWkeyfun glfwSetKeyCallback(GLFWwindow*, GLFWkeyfun) { return nullptr; }
GLFWscrollfun glfwSetScrollCallback(GLFWwindow*, GLFWscrollfun) { return nullptr; }

struct RefreshClock::Counter {};
RefreshClock::RefreshClock() {}
RefreshClock::~RefreshClock() {}
void RefreshClock::follow(GLFWmonitor*) {}
long RefreshClock::refreshes() const { return pictureClock.pictures(); }
void RefreshClock::waitForRefresh(long refresh, double longestSeconds) {
    const long last = pictureClock.pictures() + static_cast<long>(longestSeconds / kPictureSeconds) + 1;
    while (pictureClock.pictures() < std::min(refresh, last)) pictureClock.showPicture();
}

struct VideoWriter::State {};
VideoWriter::~VideoWriter() {}
bool VideoWriter::start(const std::string&, int, int, std::string& error) { return error = "no video on Windows", false; }
bool VideoWriter::add(const unsigned char*, double) { return false; }
bool VideoWriter::finish(std::string&) { return false; }

void askForStlFiles(GLFWwindow*, std::vector<fs::path>&) {}

bool moveToTrash(const fs::path& path, std::string& error) {
    const char* const folder = std::getenv("SO101_TRASH");
    if (!folder) return error = "SO101_TRASH names no folder", false;
    std::error_code failure;
    fs::create_directories(folder, failure);
    fs::path to = fs::path(folder) / path.filename();
    for (int number = 2; fs::exists(to, failure); ++number) {
        to.replace_filename(path.stem().string() + " " + std::to_string(number) + path.extension().string());
    }
    fs::rename(path, to, failure);
    if (failure) error = failure.message();
    return !failure;
}

UdpReceiver::~UdpReceiver() {
    if (socket_ >= 0) closesocket(socket_);
}

bool UdpReceiver::open(int port, std::string& error) {
    WSADATA ignored;
    WSAStartup(MAKEWORD(2, 2), &ignored);
    const SOCKET made = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<u_short>(port));
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    u_long doesNotBlock = 1;
    if (bind(made, reinterpret_cast<sockaddr*>(&address), sizeof address) || ioctlsocket(made, FIONBIO, &doesNotBlock)) {
        closesocket(made);
        socket_ = -1;
        error = "cannot listen on 127.0.0.1:" + std::to_string(port) + " (Address already in use)";
        return false;
    }
    SetHandleInformation(reinterpret_cast<HANDLE>(made), HANDLE_FLAG_INHERIT, 0);
    socket_ = static_cast<int>(made);
    return true;
}

template <class AnySample>
auto readSession(const char* text, AnySample& sample, int) -> decltype(sample.session, void()) {
    std::sscanf(text, "%*s %*s %*s %*s %*s %*s %*s %*s %lld", &sample.session);
}

template <class AnySample>
void readSession(const char*, AnySample&, long) {}

int UdpReceiver::drain(Sample& latest) {
    int count = 0;
    char text[512];
    while (socket_ >= 0) {
        const int size = recv(socket_, text, sizeof text - 1, 0);
        if (size < 0 && WSAGetLastError() == WSAECONNRESET) continue;
        if (size < 0) break;
        text[size] = '\0';
        Sample sample;
        Pose& measured = sample.measured;
        const int fields = std::sscanf(text, "%lld %lf %lf %lf %lf %lf %lf %lf", &sample.seq, &sample.sentAtUnixSeconds,
                                       &measured[0], &measured[1], &measured[2], &measured[3], &measured[4], &measured[5]);
        if (fields != 8) {
            ++malformed;
            continue;
        }
        readSession(text, sample, 0);
        if (expectedSeq_ >= 0 && sample.seq > expectedSeq_) lost += sample.seq - expectedSeq_;
        expectedSeq_ = sample.seq + 1;
        latest = sample;
        ++received;
        ++count;
    }
    return count;
}

namespace {

struct Child {
    HANDLE process, input, output, stopEvent;
};
std::vector<Child> children;
std::mutex childrenInUse;

int keep(const Child& child) {
    const std::lock_guard<std::mutex> alone(childrenInUse);
    children.push_back(child);
    return static_cast<int>(children.size()) - 1;
}

Child child(int number) {
    const std::lock_guard<std::mutex> alone(childrenInUse);
    return children[number];
}

std::string quoted(const std::string& argument) {
    std::string out = "\"";
    int backslashes = 0;
    for (const char c : argument) {
        if (c == '"') out += std::string(backslashes + 1, '\\');
        backslashes = c == '\\' ? backslashes + 1 : 0;
        out += c;
    }
    return out + std::string(backslashes, '\\') + "\"";
}

std::string interpreterOf(const std::string& script) {
    std::ifstream file(script);
    std::string line;
    std::getline(file, line);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const bool namesPython = line.rfind("#!", 0) == 0 && line[2] != '/';
    const std::string forShell = line == "#!/bin/sh" ? quoted(PRETEND_PYTHON "/sh.py") : "";
    return quoted(namesPython ? line.substr(2) : PYTHON) + " " + forShell;
}

HANDLE makeStopEvent() {
    static std::atomic<int> made{0};
    const std::string name = "so101-stop-" + std::to_string(GetCurrentProcessId()) + "-" + std::to_string(++made);
    _putenv_s("SO101_STOP_EVENT", name.c_str());
    return CreateEventA(nullptr, FALSE, FALSE, name.c_str());
}

int exitCodeOf(HANDLE process) {
    DWORD code = 0;
    GetExitCodeProcess(process, &code);
    return static_cast<int>(code);
}

}

std::optional<FileStamp> stampOf(const std::string& path) {
    const DWORD whoeverElseUsesIt = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;
    const HANDLE file = CreateFileA(path.c_str(), FILE_READ_ATTRIBUTES, whoeverElseUsesIt, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (file == INVALID_HANDLE_VALUE) return std::nullopt;
    FILE_BASIC_INFO times{};
    BY_HANDLE_FILE_INFORMATION about{};
    const bool isKnown = GetFileType(file) == FILE_TYPE_DISK && GetFileInformationByHandleEx(file, FileBasicInfo, &times, sizeof times) && GetFileInformationByHandle(file, &about);
    CloseHandle(file);
    if (!isKnown) return std::nullopt;
    return FileStamp{static_cast<std::uint64_t>(about.nFileIndexHigh) << 32 | about.nFileIndexLow, times.ChangeTime.QuadPart};
}

ChildProcess::~ChildProcess() { stop(); }

bool ChildProcess::start(const std::vector<std::string>& command, std::string& error, OnStop onStop) {
    stop();
    lastLine_.clear();
    partial_.clear();
    lines_.clear();
    exitCode_ = 0;
    if (!fs::exists(command[0])) {
        error = "cannot start " + command[0] + ": No such file or directory";
        return false;
    }
    std::string line = interpreterOf(command[0]);
    for (const std::string& argument : command) line += " " + quoted(argument);

    SECURITY_ATTRIBUTES inherited{sizeof inherited, nullptr, TRUE};
    HANDLE inputRead, inputWrite, outputRead, outputWrite;
    CreatePipe(&inputRead, &inputWrite, &inherited, 1 << 16);
    CreatePipe(&outputRead, &outputWrite, &inherited, 1 << 16);
    SetHandleInformation(inputWrite, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(outputRead, HANDLE_FLAG_INHERIT, 0);
    const HANDLE stopEvent = makeStopEvent();
    _putenv_s("PYTHONUNBUFFERED", "1");
    _putenv_s("PYTHONIOENCODING", "utf-8");
    std::string pythonPath = PYTHON_PATH;
    std::replace(pythonPath.begin(), pythonPath.end(), '|', ';');
    _putenv_s("PYTHONPATH", pythonPath.c_str());
    STARTUPINFOA startup{};
    startup.cb = sizeof startup;
    startup.dwFlags = STARTF_USESTDHANDLES;
    startup.hStdInput = inputRead;
    startup.hStdOutput = startup.hStdError = outputWrite;
    PROCESS_INFORMATION made{};
    const bool started = CreateProcessA(nullptr, line.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW | GetPriorityClass(GetCurrentProcess()), nullptr, nullptr, &startup, &made);
    CloseHandle(inputRead);
    CloseHandle(outputWrite);
    if (!started) {
        for (const HANDLE handle : {inputWrite, outputRead, stopEvent}) CloseHandle(handle);
        error = "cannot start " + command[0];
        return false;
    }
    CloseHandle(made.hThread);
    pid_ = output_ = input_ = keep({made.hProcess, inputWrite, outputRead, stopEvent});
    onStop_ = onStop;
    return true;
}

void ChildProcess::send(const std::string& text) {
    DWORD written;
    if (input_ >= 0 && !WriteFile(child(input_).input, text.data(), static_cast<DWORD>(text.size()), &written, nullptr)) closeInput();
}

void ChildProcess::closeInput() {
    if (input_ >= 0) CloseHandle(child(input_).input);
    input_ = -1;
}

void ChildProcess::interrupt() {
    if (pid_ >= 0) SetEvent(child(pid_).stopEvent);
}

std::vector<std::string> ChildProcess::takeLines() {
    std::vector<std::string> lines;
    lines.swap(lines_);
    return lines;
}

void ChildProcess::closePipesAndForget() {
    closeInput();
    if (output_ >= 0) CloseHandle(child(output_).output);
    output_ = -1;
    pid_ = -1;
    onStop_ = OnStop::Interrupt;
}

void ChildProcess::endLine() {
    if (partial_.empty()) return;
    lastLine_ = partial_;
    lines_.push_back(partial_);
    partial_.clear();
}

void ChildProcess::readOutput() {
    if (output_ < 0) return;
    const HANDLE output = child(output_).output;
    char buffer[1024];
    DWORD waiting = 0, size = 0;
    while (PeekNamedPipe(output, nullptr, 0, nullptr, &waiting, nullptr) && waiting &&
           ReadFile(output, buffer, sizeof buffer, &size, nullptr) && size) {
        for (DWORD i = 0; i < size; ++i) {
            if (buffer[i] == '\n' || buffer[i] == '\r') endLine();
            else partial_ += buffer[i];
        }
    }
}

void ChildProcess::finish(int status) {
    readOutput();
    endLine();
    closePipesAndForget();
    exitCode_ = status;
}

bool ChildProcess::pollRunning() {
    if (pid_ < 0) return false;
    const HANDLE process = child(pid_).process;
    const bool hasEnded = WaitForSingleObject(process, 0) == WAIT_OBJECT_0;
    readOutput();
    if (!hasEnded) return true;
    finish(exitCodeOf(process));
    return false;
}

void ChildProcess::stop() {
    if (pid_ < 0) return;
    if (onStop_ == OnStop::LetFinish) {
        closePipesAndForget();
        return;
    }
    interrupt();
    const HANDLE process = child(pid_).process;
    const DWORD kPatienceMs = 2000;
    if (WaitForSingleObject(process, kPatienceMs) != WAIT_OBJECT_0) {
        const int kKilled = 128 + 9;
        TerminateProcess(process, kKilled);
        WaitForSingleObject(process, kPatienceMs);
    }
    finish(exitCodeOf(process));
}
