#include "job.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <pthread/qos.h>

#include "metal_exposure.h"
#include "metal_preview.h"

namespace pathtracer {

namespace {

// While things move: milliseconds for a picture, and from the beginning of one to that of the next. That makes sixty a second, and more
// would hardly be seen. What is left of the time is for what the window itself draws.
const double kMoving = 12;
const std::chrono::microseconds kPace(16500);
// And for the first one when they have stopped. The window asks at least every 17 ms while something moves, also when a movement ends
// slowly, so after a little longer than that it is worth beginning; if it moves again after all, that is stopped.
const double kStopped = 45;
const std::chrono::milliseconds kStillFor(30);
// But a thing that moves slowly gives a new wish only every now and then, as it has to have moved by a little for that. Hurried pictures
// with sharp ones between them would make it flicker. So there are only sharp ones if the wishes come far apart, and only hurried ones if
// they come close. The last three gaps together say which: under the first limit it is quick, over the second slow, and between them it
// stays as it was, so that uneven gaps do not turn it over and over. One long gap counts only for so much, or it would take too long until
// a hand that suddenly goes fast gets its hurried pictures. And two very short ones are enough.
const std::chrono::milliseconds kQuick(150), kQuickTwo(70), kSlow(300), kMostOfGap(110);
// After so long without a wish the next one begins another movement. Its first gaps are taken to be such that one more under 40 ms, as
// from frame to frame, is enough to call it quick.
const std::chrono::milliseconds kNewMovement(300), kFirstGaps(55);
const std::chrono::seconds kTryAgainAfter(2), kTryAgainAtLeast(30);
const std::chrono::seconds kLetGoAfter(10);  // of rest: whoever only had a quick look at something else finds all as it was
const double kNewsAfter = 1000;  // milliseconds without a better picture, at most, about
// With so many samples in each pixel a refined picture is about as far from the finished one as the preview is.
const double kAsGood = 8;

// A picture made as large as another, four bytes for each pixel.
std::vector<unsigned char> enlarged(const unsigned char* from, int width, int height, int toWidth, int toHeight) {
    struct Place {
        int first, second, part;  // of the second, in 256ths
    };
    const auto placesOf = [](int size, int toSize) {
        std::vector<Place> places(toSize);
        for (int i = 0; i < toSize; ++i) {
            const double at = std::max((i + 0.5) * size / toSize - 0.5, 0.0);
            const int first = std::min(static_cast<int>(at), size - 1);
            places[i] = {first, std::min(first + 1, size - 1), static_cast<int>((at - first) * 256)};
        }
        return places;
    };
    const std::vector<Place> across = placesOf(width, toWidth), down = placesOf(height, toHeight);
    std::vector<unsigned char> to(static_cast<size_t>(toWidth) * toHeight * 4);
    unsigned char* out = to.data();
    for (const Place& y : down) {
        const unsigned char *upper = from + static_cast<size_t>(y.first) * width * 4, *lower = from + static_cast<size_t>(y.second) * width * 4;
        for (const Place& x : across) {
            for (int c = 0; c < 4; ++c) {
                const int above = upper[x.first * 4 + c] * (256 - x.part) + upper[x.second * 4 + c] * x.part;
                const int below = lower[x.first * 4 + c] * (256 - x.part) + lower[x.second * 4 + c] * x.part;
                *out++ = static_cast<unsigned char>((above * (256 - y.part) + below * y.part + 32768) >> 16);
            }
        }
    }
    return to;
}

}

Job::Job(const Settings& settings) : settings_(settings), thread_(&Job::run, this) {}

Job::~Job() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        quit_ = moved_ = tooLate_ = unwanted_ = true;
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
        restsSince_.reset();
        const Clock::duration gap = now - lastAsked_;
        const bool begins = gap > kNewMovement;
        if (begins) gaps_.fill(kFirstGaps), slow_ = true;
        else gaps_ = {gaps_[1], gaps_[2], std::min<Clock::duration>(gap, kMostOfGap)};
        const Clock::duration together = gaps_[0] + gaps_[1] + gaps_[2];
        if (together < kQuick || gaps_[1] + gaps_[2] < kQuickTwo) slow_ = false;
        if (together > kSlow) slow_ = true;
        lastAsked_ = now;
        if (!newest_.preview) isNew_ = false;  // a fine picture of what is not there any more would look like going back
        if (forGood_) return moment;
        moved_ = true;
        if (!slow_) tooLate_ = true;
        if (view.width != askedWidth_ || view.height != askedHeight_) unwanted_ = tooLate_ = true, isNew_ = fresh_ = false;
        askedWidth_ = view.width, askedHeight_ = view.height;
        failures_ = 0;
        wish_ = Wish{std::move(setup), view, moment, now, begins};
    }
    news_.notify_all();
    return moment;
}

void Job::rest() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (restsSince_) return;  // a window that is put away says so again and again
        restsSince_ = Clock::now();
        wish_.reset();
        moved_ = tooLate_ = unwanted_ = true;
        isNew_ = fresh_ = false;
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

bool Job::stuck() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return trouble_.empty() && failures_ >= 2;
}

void Job::run() {
    // Somebody is waiting for the previews. The work is the chip's; this only hands it over.
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
    Clock::time_point began;  // the last preview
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
            if (!holds_ || !restsSince_) {
                news_.wait(lock);
            } else if (Clock::now() < *restsSince_ + kLetGoAfter) {
                news_.wait_until(lock, *restsSince_ + kLetGoAfter);
            } else {
                holds_ = false;
                newest_ = {};  // rest() has seen to it that nobody gets it
                lock.unlock();
                print_ = {};
                if (preview_) preview_->letGo();
                MetalExposure::letGo();
                lock.lock();
            }
            continue;
        }
        // Not yet, and then what is the newest by that time. A chip that gave up is left alone for longer.
        const Clock::time_point due = trouble_.empty() ? began + kPace : std::max(began + kPace, nextTry());
        if (Clock::now() < due) {
            news_.wait_until(lock, due);
            continue;
        }
        began = Clock::now();
        const Wish wish = std::move(*wish_);
        wish_.reset();
        moved_ = tooLate_ = unwanted_ = false;
        holds_ = true;
        const bool hurries = !slow_ || !fresh_ || wish.begins;
        lock.unlock();
        const std::shared_ptr<const World> world = takeWorld(wish);
        const bool good = world && (!hurries || takePreview(wish, world, true));
        lock.lock();
        if (!good) continue;
        if (hurries) {
            // One and a half times as long as the longest of the last gaps: until then the next wish may well come.
            const Clock::time_point still = lastAsked_ + (slow_ ? kStillFor : std::max<Clock::duration>(kStillFor, *std::max_element(gaps_.begin(), gaps_.end()) * 3 / 2));
            while (!moved_ && Clock::now() < still) news_.wait_until(lock, still);
            if (moved_) continue;
        }
        lock.unlock();
        finish(wish, world);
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
    if (!preview_) preview_ = std::make_unique<MetalPreview>();
    if (setup) MetalExposure::prepare(*setup());
}

Job::Clock::time_point Job::nextTry() const {
    return gaveUpAt_ + std::min<Clock::duration>(kTryAgainAfter * (1 << std::clamp(failures_ - 1, 0, 4)), kTryAgainAtLeast);
}

void Job::giveUp(const Wish& wish, const std::string& why) {
    const std::lock_guard<std::mutex> lock(mutex_);
    gaveUpAt_ = Clock::now();
    if (!moved_) ++failures_;  // else it says nothing about what is wanted now
    if (shown_ == wish.moment) return;  // there is a picture of it, and finish() sees to a better one
    trouble_ = why;
    fresh_ = false;
    if (!moved_) wish_ = wish;  // it is still what the window shows, and nobody will ask for it once more
}

bool Job::handOut(const Wish& wish, bool preview) {
    print_.moment = wish.moment, print_.preview = preview;
    print_.doneAt = std::chrono::duration<double>(Clock::now() - wish.askedAt).count();
    const std::lock_guard<std::mutex> lock(mutex_);
    if (moved_ && (unwanted_ || !preview)) return false;
    trouble_.clear(), failures_ = 0;
    std::swap(newest_, print_);
    isNew_ = fresh_ = true, shown_ = wish.moment;
    return true;
}

bool Job::movesSlowly() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!slow_ || !fresh_) return false;
    while (!moved_ && Clock::now() < lastAsked_ + kStillFor) news_.wait_until(lock, lastAsked_ + kStillFor);
    return slow_;
}

std::shared_ptr<const World> Job::takeWorld(const Wish& wish) {
    std::string why;
    if (MetalExposure::available(&why)) {
        if (!preview_) preview_ = std::make_unique<MetalPreview>();
        return wish.setup();
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    trouble_ = why, forGood_ = true;
    return nullptr;
}

bool Job::takePreview(const Wish& wish, const std::shared_ptr<const World>& world, bool moving) {
    if (!preview_->take(world, wish.view, settings_, moving ? kMoving : kStopped, moving, &tooLate_)) {
        if (!preview_->failure().empty()) giveUp(wish, preview_->failure());
        return false;
    }
    if (moving && movesSlowly()) return true;
    print_.width = preview_->width(), print_.height = preview_->height();
    const size_t pixels = static_cast<size_t>(print_.width) * print_.height;
    print_.forScreen.resize(pixels * 4);
    std::memcpy(print_.forScreen.data(), preview_->forScreen(), pixels * 4);
    print_.samples = preview_->samples() * pixels / 4 / (static_cast<double>(wish.view.width) * wish.view.height);
    print_.clean = false;
    if (!moving && tooLate_) return false;
    return handOut(wish, true);
}

void Job::finish(const Wish& wish, const std::shared_ptr<const World>& world) {
    bool sharp = false;
    double samples = 0;
    while (true) {
        if (!sharp) sharp = takePreview(wish, world, false);
        {
            // Stopped, or the chip gave up a moment ago, on this or on what was wanted before. Then it is left alone, and what is on screen stays.
            std::unique_lock<std::mutex> lock(mutex_);
            while (!moved_ && !wish_ && Clock::now() < nextTry()) news_.wait_until(lock, nextTry());
            if (moved_ || wish_) return;
        }
        if (sharp && refine(wish, world, samples)) return;
    }
}

bool Job::refine(const Wish& wish, const std::shared_ptr<const World>& world, double& shown) {
    MetalExposure engine(world, wish.view, settings_);
    engine.comeBackAfter(kNewsAfter);
    std::vector<unsigned char> larger;
    // The preview has no grain. The first refined pictures have, though their edges and all that is fine are better, and where light has
    // to find its way deep into the arm they would look like a step back. So the preview stays in them, less and less.
    const auto previewInFull = [&] {
        const unsigned char* const preview = preview_->forScreen();
        if (preview_->width() == wish.view.width && preview_->height() == wish.view.height) return preview;
        if (larger.empty()) larger = enlarged(preview, preview_->width(), preview_->height(), wish.view.width, wish.view.height);
        return static_cast<const unsigned char*>(larger.data());
    };
    const auto mixIn = [&](const unsigned char* preview) {
        const double samples = engine.samplesPerPixel() / kAsGood;
        const int part = static_cast<int>(std::lround(256 * samples * samples / (samples * samples + 1)));
        for (size_t i = 0; i < print_.forScreen.size(); ++i) print_.forScreen[i] = static_cast<unsigned char>((print_.forScreen[i] * part + preview[i] * (256 - part) + 128) >> 8);
    };
    const Clock::time_point began = Clock::now();
    Clock::time_point shownAt = began;
    while (!moved_) {
        const bool more = engine.expose(16, &moved_);
        if (moved_ && engine.failure().empty()) return true;
        // Developing takes time as well, so prints come ever less often. One that was begun afresh first has to be as far as it was.
        const Clock::time_point now = Clock::now();
        if (more && (engine.samplesPerPixel() <= shown || now - shownAt < std::chrono::milliseconds(120) + 0.05 * (now - began))) continue;
        if (!engine.failure().empty() || !engine.print(print_.forScreen)) {
            giveUp(wish, engine.failure());
            return false;
        }
        if (moved_) return true;  // each of these steps takes a few milliseconds, and somebody may be waiting for the next preview
        print_.width = wish.view.width, print_.height = wish.view.height;
        print_.samples = engine.samplesPerPixel(), print_.clean = !more;
        if (more) {
            const unsigned char* const preview = previewInFull();
            if (moved_) return true;
            mixIn(preview);
        }
        shown = print_.samples;
        if (!handOut(wish, false) || !more) return true;
        shownAt = Clock::now();
    }
    return true;
}

}
