#include "job.h"

#include <algorithm>
#include <chrono>

#include <pthread/qos.h>

#include "film.h"

namespace pathtracer {

namespace {

const int kPreviewPart = 4;  // the preview has a quarter of the pixels each way
const int kPreviewSamples = 2;

}

void Job::start(Setup setup, const View& view, const Settings& settings, double restFor) {
    stop();
    stop_ = false;
    thread_ = std::thread(&Job::run, this, std::move(setup), view, settings, restFor);
}

void Job::stop() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    news_.notify_all();
    if (thread_.joinable()) thread_.join();
    isNew_ = false;
}

bool Job::take(Print& print, double patience) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!isNew_ && patience > 0) news_.wait_for(lock, std::chrono::duration<double>(patience), [this] { return isNew_; });
    if (!isNew_) return false;
    std::swap(print, newest_);
    isNew_ = false;
    return true;
}

void Job::run(Setup setup, View view, Settings settings, double restFor) {
    const auto started = std::chrono::steady_clock::now();
    auto seconds = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(); };
    auto handOut = [&](Print print) {
        const std::lock_guard<std::mutex> lock(mutex_);
        print.doneAt = seconds();
        std::swap(newest_, print);
        isNew_ = true;
        news_.notify_all();
    };

    // Somebody is waiting for the preview.
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
    const std::shared_ptr<const World> world = setup();
    {
        View small = view;
        small.width = std::max(view.width / kPreviewPart, 1), small.height = std::max(view.height / kPreviewPart, 1);
        Settings rough = settings;
        rough.samples = kPreviewSamples, rough.threads = 0;
        Exposure exposure(world, small, rough);
        exposure.expose(rough.samples, &stop_);
        if (stop_) return;
        const double samples = static_cast<double>(kPreviewSamples) * small.width * small.height / (static_cast<double>(view.width) * view.height);
        handOut({small.width, small.height, develop(exposure.picture()), samples, 0, true, false});
        std::unique_lock<std::mutex> lock(mutex_);
        if (news_.wait_for(lock, std::chrono::duration<double>(restFor), [this] { return stop_.load(); })) return;
    }

    // From here on the window comes first. Any less urgent than this, and on a busy machine nothing would ever get done.
    pthread_set_qos_class_self_np(QOS_CLASS_DEFAULT, 0);
    Exposure exposure(world, view, settings);
    double shownAt = 0;
    // Short steps at first, so that something can be seen soon. Developing takes time as well, so prints come ever less often.
    for (int pass = 0; !stop_; ++pass) {
        const bool more = exposure.expose(pass < 4 ? 1 : pass < 7 ? 4 : 16, &stop_);
        if (stop_) return;
        const double now = seconds();
        if (more && exposure.samplesPerPixel() > 1.5 && now - shownAt < 0.3 + 0.05 * now) continue;
        handOut({view.width, view.height, develop(exposure.picture(), settings.threads), exposure.samplesPerPixel(), 0, false, !more});
        shownAt = seconds();
        if (!more) return;
    }
}

}
