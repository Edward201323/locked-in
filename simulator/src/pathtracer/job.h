#pragma once

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "engine.h"

namespace pathtracer {

// A picture that is taken in the background, while the window goes on being drawn: a small rough preview at once, and then, if
// nobody has stopped it by then, the real one, handed out again and again as it gets better. On the graphics chip, and on the
// processor where that cannot do it or gives up. Either way the window comes first, see kPiece in metal_exposure.mm and
// kThreadsAtMost in job.cpp.
class Job {
public:
    struct Print {
        int width = 0, height = 0;
        std::vector<unsigned char> pixels;     // as from develop()
        std::vector<unsigned char> forScreen;  // the same as the window's driver likes it best: blue, green, red and one byte more
        double samples = 0;                    // for each pixel of the real picture's size, on average
        double doneAt = 0;                     // seconds since start()
        bool preview = false;
        bool clean = false;   // the last one: it does not get better any more
        bool onChip = false;  // who took it
        std::string trouble;  // why the graphics chip did not, if it was asked to
    };

    ~Job() { stop(); }

    using Setup = std::function<std::shared_ptr<const World>()>;

    // Ends the picture being taken, if there is one, and begins another, of what `setup` returns, which is called in the background
    // as well. The real picture is begun `restFor` seconds after the preview.
    void start(Setup setup, const View& view, const Settings& settings, bool onChip, double restFor);
    // Comes back when the last thread has let go, which takes a few milliseconds. Prints nobody took are thrown away.
    void stop();

    // The newest print, unless that was handed out before. If there is nothing new, waits for it for at most `patience` seconds.
    bool take(Print& print, double patience = 0);

private:
    void run(Setup setup, View view, Settings settings, bool onChip, double restFor);

    std::thread thread_;
    std::atomic<bool> stop_{false};
    std::mutex mutex_;
    std::condition_variable news_;  // there is a new print, or stop_ was set
    Print newest_;
    bool isNew_ = false;
};

}
