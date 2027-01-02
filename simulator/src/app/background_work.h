#pragma once

#include <atomic>
#include <functional>
#include <future>
#include <string>

class BackgroundWork {
public:
    using Finish = std::function<void()>;
    using Work = std::function<Finish(const std::atomic<bool>& cancelled)>;

    ~BackgroundWork() { cancelled_ = true; }

    bool isBusy() const { return running_.valid(); }
    const std::string& whatItDoes() const { return whatItDoes_; }

    void start(const std::string& whatItDoes, Work work);
    void cancel() { cancelled_ = true; }
    std::string finishIfDone();

private:
    std::string whatItDoes_;
    std::atomic<bool> cancelled_{false};
    std::future<Finish> running_;  // Stays last: it waits for the work, which uses the members above.
};
