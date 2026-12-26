#pragma once

#include <atomic>
#include <functional>
#include <future>
#include <string>

// Does one piece of work beside the window's thread, so that a big file does not stop the picture.
class BackgroundWork {
public:
    using Finish = std::function<void()>;
    using Work = std::function<Finish(const std::atomic<bool>& cancelled)>;

    ~BackgroundWork() { cancelled_ = true; }

    bool isBusy() const { return running_.valid(); }
    const std::string& whatItDoes() const { return whatItDoes_; }

    // Only while it is not busy. What the work returns runs on the window's thread, in finishIfDone.
    void start(const std::string& whatItDoes, Work work);
    // Returns what went wrong, or nothing.
    std::string finishIfDone();

private:
    std::string whatItDoes_;
    std::atomic<bool> cancelled_{false};
    std::future<Finish> running_;  // Declared last: it waits for the work to end before the rest is destroyed.
};
