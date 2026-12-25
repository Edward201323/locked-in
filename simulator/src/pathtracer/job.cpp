#include "job.h"

#include <algorithm>
#include <chrono>

#include <pthread/qos.h>

#include "exposure.h"
#include "metal_exposure.h"
#include "parallel.h"

namespace pathtracer {

namespace {

// The preview: a part of the pixels each way, and so many samples for each of those.
struct Rough {
    int part, samples;
};
const Rough kOnChip{2, 4}, kOnProcessor{4, 2};

// On the processor. The rest is for the window, and for whatever else the Mac is being used for.
const int kThreadsAtMost = 6;

}

void Job::start(Setup setup, const View& view, const Settings& settings, bool onChip, double restFor) {
    stop();
    stop_ = false;
    thread_ = std::thread(&Job::run, this, std::move(setup), view, settings, onChip, restFor);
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

void Job::run(Setup setup, View view, Settings settings, bool onChip, double restFor) {
    const auto started = std::chrono::steady_clock::now();
    auto seconds = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(); };

    // Somebody is waiting for the preview.
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
    const std::shared_ptr<const World> world = setup();
    std::string trouble;
    if (onChip) onChip = MetalExposure::available(&trouble);
    settings.threads = std::min({threadsFor(settings.threads), kThreadsAtMost, std::max(1, threadsFor(0) / 2)});

    auto engineFor = [&](const View& size, const Settings& how) -> std::unique_ptr<Engine> {
        if (onChip) return std::make_unique<MetalExposure>(world, size, how);
        return std::make_unique<Exposure>(world, size, how);
    };
    // False if the engine gave up, and there is nothing to hand out.
    auto handOut = [&](Engine& engine, const View& size, bool preview, bool clean) {
        Print print;
        print.pixels = engine.print();
        if (print.pixels.empty()) return false;
        const size_t pixels = static_cast<size_t>(size.width) * size.height;
        print.forScreen.resize(pixels * 4);
        for (size_t i = 0; i < pixels; ++i) {
            const unsigned char* from = &print.pixels[i * 3];
            unsigned char* to = &print.forScreen[i * 4];
            to[0] = from[2], to[1] = from[1], to[2] = from[0], to[3] = 255;
        }
        print.width = size.width, print.height = size.height;
        print.samples = engine.samplesPerPixel() * pixels / (static_cast<double>(view.width) * view.height);
        print.preview = preview, print.clean = clean, print.onChip = onChip, print.trouble = trouble;
        const std::lock_guard<std::mutex> lock(mutex_);
        print.doneAt = seconds();
        std::swap(newest_, print);
        isNew_ = true;
        news_.notify_all();
        return true;
    };
    // Whether the picture was taken, or stopped. If not, the chip gave up, and the processor has to do it over.
    auto takePreview = [&] {
        const Rough rough = onChip ? kOnChip : kOnProcessor;
        View small = view;
        small.width = std::max(view.width / rough.part, 1), small.height = std::max(view.height / rough.part, 1);
        Settings quick = settings;
        quick.samples = rough.samples;
        const std::unique_ptr<Engine> engine = engineFor(small, quick);
        while (!stop_ && engine->expose(rough.samples, &stop_)) {}
        if (stop_ || (engine->failure().empty() && handOut(*engine, small, true, false))) return true;
        trouble = engine->failure();
        return false;
    };
    auto takeReal = [&] {
        // On the processor the work itself is as urgent as anything that nobody waits for; on the chip it is only handed over.
        pthread_set_qos_class_self_np(onChip ? QOS_CLASS_DEFAULT : QOS_CLASS_UTILITY, 0);
        const std::unique_ptr<Engine> engine = engineFor(view, settings);
        double shownAt = 0;
        // Short steps at first, so that something can be seen soon. Developing takes time as well, so prints come ever less often.
        for (int pass = 0; !stop_; ++pass) {
            const bool more = onChip ? engine->expose(pass < 1 ? 4 : 12, &stop_) : engine->expose(pass < 4 ? 1 : pass < 7 ? 4 : 16, &stop_);
            if (stop_) return true;
            const double now = seconds();
            if (more && !onChip && engine->samplesPerPixel() > 1.5 && now - shownAt < 0.3 + 0.05 * now) continue;
            if (more && onChip && now - shownAt < 0.12 + 0.05 * now) continue;
            if (!engine->failure().empty() || !handOut(*engine, view, false, !more)) {
                trouble = engine->failure();
                return false;
            }
            shownAt = seconds();
            if (!more) return true;
        }
        return true;
    };

    if (!takePreview()) onChip = false, takePreview();
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (news_.wait_for(lock, std::chrono::duration<double>(restFor), [this] { return stop_.load(); })) return;
    }
    if (!takeReal()) onChip = false, takeReal();
}

}
