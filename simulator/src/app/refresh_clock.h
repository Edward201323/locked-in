#pragma once

#include <memory>

struct GLFWmonitor;

// Counts the refreshes of the monitor that the window is on.
class RefreshClock {
public:
    RefreshClock();
    ~RefreshClock();
    void follow(GLFWmonitor* monitor);
    long refreshes() const;
    void waitForRefresh(long refresh, double longestSeconds);

private:
    struct Counter;
    const std::unique_ptr<Counter> counter_;
};
