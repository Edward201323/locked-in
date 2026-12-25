#include "job.h"

#include <algorithm>

#include <pthread/qos.h>

namespace pathtracer {

void Job::start(std::shared_ptr<const World> world, const View& view, const Settings& settings) {
    stop();
    stop_ = false, running_ = true, isNew_ = false;
    thread_ = std::thread(&Job::run, this, std::move(world), view, settings);
}

void Job::stop() {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    running_ = false;
}

bool Job::take(Print& print) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!isNew_) return false;
    std::swap(print, newest_);
    isNew_ = false;
    return true;
}

void Job::run(std::shared_ptr<const World> world, View view, Settings settings) {
    // The window comes first: this, and the threads it starts, get what the window leaves over.
    pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
    const auto started = std::chrono::steady_clock::now();
    auto seconds = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(); };
    Exposure exposure(world, view, settings);
    double shownAt = 0;
    // Short steps at first, so that something can be seen soon. Developing takes time as well, so prints come ever less often.
    for (int pass = 0; !stop_; ++pass) {
        const bool more = exposure.expose(pass < 4 ? 1 : pass < 7 ? 4 : 16, &stop_);
        if (stop_) break;
        const double now = seconds();
        if (more && exposure.samplesPerPixel() > 1.5 && now - shownAt < 0.3 + 0.05 * now) continue;
        Print print{view.width, view.height, develop(exposure.picture(), settings.threads), exposure.samplesPerPixel(), 0, !more};
        print.doneAt = shownAt = seconds();
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            std::swap(newest_, print);
            isNew_ = true;
        }
        if (!more) break;
    }
    running_ = false;
}

}
