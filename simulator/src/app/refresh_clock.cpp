#include "refresh_clock.h"

#include <chrono>
#include <condition_variable>
#include <mutex>

#include <CoreVideo/CoreVideo.h>
#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

struct RefreshClock::Counter {
    std::mutex mutex;
    std::condition_variable refreshed;
    long refreshes = 0;
    CVDisplayLinkRef link = nullptr;
    CGDirectDisplayID display = 0;

    static CVReturn count(CVDisplayLinkRef, const CVTimeStamp*, const CVTimeStamp*, CVOptionFlags, CVOptionFlags*,
                          void* counter) {
        Counter& self = *static_cast<Counter*>(counter);
        {
            const std::lock_guard<std::mutex> lock(self.mutex);
            ++self.refreshes;
        }
        self.refreshed.notify_all();
        return kCVReturnSuccess;
    }
    void stop() {
        if (!link) return;
        CVDisplayLinkStop(link);
        CVDisplayLinkRelease(link);
        link = nullptr;
    }
};

RefreshClock::RefreshClock() : counter_(std::make_unique<Counter>()) {}
RefreshClock::~RefreshClock() { counter_->stop(); }

void RefreshClock::follow(GLFWmonitor* monitor) {
    if (!monitor) return;
    const CGDirectDisplayID display = glfwGetCocoaMonitor(monitor);
    if (counter_->link && display == counter_->display) return;
    counter_->stop();
    counter_->display = display;
    if (CVDisplayLinkCreateWithCGDisplay(display, &counter_->link) != kCVReturnSuccess) {
        counter_->link = nullptr;
        return;
    }
    CVDisplayLinkSetOutputCallback(counter_->link, Counter::count, counter_.get());
    CVDisplayLinkStart(counter_->link);
}

long RefreshClock::refreshes() const {
    const std::lock_guard<std::mutex> lock(counter_->mutex);
    return counter_->refreshes;
}

void RefreshClock::waitForRefresh(long refresh, double longestSeconds) {
    if (!counter_->link) return;
    std::unique_lock<std::mutex> lock(counter_->mutex);
    counter_->refreshed.wait_for(lock, std::chrono::duration<double>(longestSeconds),
                                 [&] { return counter_->refreshes >= refresh; });
}
