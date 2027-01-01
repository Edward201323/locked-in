#include <chrono>

#include <GLFW/glfw3.h>

#include "process.h"
#include "udp.h"

double glfwGetTime() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

ChildProcess::~ChildProcess() {}
bool ChildProcess::start(const std::vector<std::string>&, std::string& error, OnStop) {
    error = "this program starts no other, so it can't move the real arm";
    return false;
}
void ChildProcess::send(const std::string&) {}
void ChildProcess::closeInput() {}
void ChildProcess::interrupt() {}
void ChildProcess::stop() {}
bool ChildProcess::pollRunning() { return false; }
std::vector<std::string> ChildProcess::takeLines() { return {}; }

UdpReceiver::~UdpReceiver() {}
bool UdpReceiver::open(int, std::string& error) {
    error = "this program listens to nothing";
    return false;
}
int UdpReceiver::drain(Sample&) { return 0; }

#ifdef _WIN32
int renamex_np(const wchar_t* from, const wchar_t* to, unsigned) {
    return _wrename(from, to);
}
#endif
