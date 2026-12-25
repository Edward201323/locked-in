#include "job.h"

#include <algorithm>

#include <pthread/qos.h>

#include "metal_exposure.h"

namespace pathtracer {

namespace {

// The preview: a part of the pixels each way, and so many samples for each of those.
const int kPart = 2, kRoughSamples = 4;
const std::chrono::milliseconds kStillFor(100);  // without an ask() before the picture is refined
const std::chrono::seconds kTryAgainAfter(2);

}

Job::Job(const Settings& settings) : settings_(settings), thread_(&Job::run, this) {}

Job::~Job() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        quit_ = moved_ = unwanted_ = true;
    }
    news_.notify_all();
    thread_.join();
}

void Job::getReady(Setup setup) {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        ahead_ = std::move(setup);
    }
    news_.notify_all();
}

long Job::ask(Setup setup, const View& view) {
    const Clock::time_point now = Clock::now();
    long moment;
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        moment = ++moments_;
        lastAsked_ = now;
        if (!newest_.preview) isNew_ = false;  // a fine picture of what is not there any more would look like going back
        if (!trouble_.empty() && (forGood_ || now - gaveUpAt_ < kTryAgainAfter)) return moment;
        moved_ = true;
        if (view.width != askedWidth_ || view.height != askedHeight_) unwanted_ = true;
        askedWidth_ = view.width, askedHeight_ = view.height;
        wish_ = Wish{std::move(setup), view, moment, now};
    }
    news_.notify_all();
    return moment;
}

void Job::rest() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        wish_.reset();
        moved_ = unwanted_ = true;
        isNew_ = false;
    }
    news_.notify_all();
}

bool Job::take(Print& print) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!isNew_) return false;
    std::swap(print, newest_);
    isNew_ = false;
    return true;
}

std::string Job::trouble() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return trouble_;
}

void Job::run() {
    // Somebody is waiting for the previews. The work is the chip's; this only hands it over.
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
    std::unique_lock<std::mutex> lock(mutex_);
    while (!quit_) {
        if (ahead_) {
            const Setup setup = std::move(*ahead_);
            ahead_.reset();
            lock.unlock();
            getReadyNow(setup);
            lock.lock();
            continue;
        }
        if (!wish_) {
            news_.wait(lock);
            continue;
        }
        const Wish wish = std::move(*wish_);
        wish_.reset();
        moved_ = unwanted_ = false;
        lock.unlock();
        const std::shared_ptr<const World> world = takePreview(wish);
        lock.lock();
        if (!world) continue;
        while (!moved_ && Clock::now() < lastAsked_ + kStillFor) news_.wait_until(lock, lastAsked_ + kStillFor);
        if (moved_) continue;
        lock.unlock();
        refine(wish, world);
        lock.lock();
    }
}

void Job::getReadyNow(const Setup& setup) {
    std::string why;
    if (!MetalExposure::available(&why)) {
        const std::lock_guard<std::mutex> lock(mutex_);
        trouble_ = why, forGood_ = true;
        return;
    }
    if (setup) MetalExposure::prepare(*setup());
}

void Job::giveUp(const std::string& why) {
    const std::lock_guard<std::mutex> lock(mutex_);
    trouble_ = why;
    gaveUpAt_ = Clock::now();
}

bool Job::handOut(Engine& engine, const Wish& wish, const View& size, bool preview, bool clean) {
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
    if (preview) print.pixels.clear();
    print.moment = wish.moment;
    print.width = size.width, print.height = size.height;
    print.samples = engine.samplesPerPixel() * pixels / (static_cast<double>(wish.view.width) * wish.view.height);
    print.preview = preview, print.clean = clean;
    print.doneAt = std::chrono::duration<double>(Clock::now() - wish.askedAt).count();
    const std::lock_guard<std::mutex> lock(mutex_);
    if (preview ? unwanted_ : moved_) return true;  // told while it was being developed
    trouble_.clear();
    std::swap(newest_, print);
    isNew_ = true;
    return true;
}

std::shared_ptr<const World> Job::takePreview(const Wish& wish) {
    std::string why;
    if (!MetalExposure::available(&why)) {
        const std::lock_guard<std::mutex> lock(mutex_);
        trouble_ = why, forGood_ = true;
        return nullptr;
    }
    const std::shared_ptr<const World> world = wish.setup();
    View small = wish.view;
    small.width = std::max(small.width / kPart, 1), small.height = std::max(small.height / kPart, 1);
    Settings quick = settings_;
    quick.samples = kRoughSamples, quick.raw = false;
    MetalExposure engine(world, small, quick);
    while (!unwanted_ && engine.expose(kRoughSamples, &unwanted_)) {}
    if (unwanted_) return nullptr;
    if (engine.failure().empty() && handOut(engine, wish, small, true, false)) return world;
    giveUp(engine.failure());
    return nullptr;
}

void Job::refine(const Wish& wish, const std::shared_ptr<const World>& world) {
    MetalExposure engine(world, wish.view, settings_);
    Clock::time_point began = Clock::now(), shownAt = began - std::chrono::hours(1);
    for (int pass = 0; !moved_; ++pass) {
        const bool more = engine.expose(pass < 1 ? 8 : 12, &moved_);
        if (moved_) return;
        // Developing takes time as well, so prints come ever less often.
        const Clock::time_point now = Clock::now();
        if (more && now - shownAt < std::chrono::milliseconds(120) + 0.05 * (now - began)) continue;
        if (!engine.failure().empty() || !handOut(engine, wish, wish.view, false, !more)) return giveUp(engine.failure());
        shownAt = Clock::now();
        if (!more) return;
    }
}

}
