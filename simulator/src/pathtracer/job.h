#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "exposure.h"

namespace pathtracer {

// A picture that is taken in the background, while the window goes on being drawn, and handed out again and again as it
// gets better.
class Job {
public:
    struct Print {
        int width = 0, height = 0;
        std::vector<unsigned char> pixels;  // as from develop()
        double samples = 0;                 // for each pixel, on average
        double doneAt = 0;                  // seconds since start()
        bool clean = false;                 // the last one: it does not get better any more
    };

    ~Job() { stop(); }

    // Ends the picture being taken, if there is one, and begins another.
    void start(std::shared_ptr<const World> world, const View& view, const Settings& settings);
    // Comes back when the last thread has let go, which takes a few milliseconds.
    void stop();
    bool running() const { return running_; }

    // The newest print, unless that was handed out before. False if there is nothing new.
    bool take(Print& print);

private:
    void run(std::shared_ptr<const World> world, View view, Settings settings);

    std::thread thread_;
    std::atomic<bool> stop_{false}, running_{false};
    std::mutex mutex_;
    Print newest_;
    bool isNew_ = false;
};

}
