#pragma once

#include <memory>

struct GLFWmonitor;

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
