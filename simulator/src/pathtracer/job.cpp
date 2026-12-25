#include "job.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <pthread/qos.h>

#include "metal_exposure.h"
#include "metal_preview.h"

namespace pathtracer {

namespace {

const double kMovingPreviewBudgetMs = 12;
const std::chrono::microseconds kMovingPreviewInterval(16500);
const double kStandingStillPreviewBudgetMs = 45;
const std::chrono::seconds kFirstRetryDelay(2);
const std::chrono::seconds kLongestRetryDelay(30);
const std::chrono::seconds kRestBeforeReleasingMemory(10);
const double kLongestExposeMs = 1000;
const double kSamplesAsGoodAsPreview = 8;

struct InterpolatedPosition {
    int before, after;
    int weightOfAfter256;
};

std::vector<InterpolatedPosition> positionsForResize(int size, int newSize) {
    std::vector<InterpolatedPosition> positions(newSize);
    for (int i = 0; i < newSize; ++i) {
        const double at = std::max((i + 0.5) * size / newSize - 0.5, 0.0);
        const int before = std::min(static_cast<int>(at), size - 1);
        const int after = std::min(before + 1, size - 1);
        positions[i] = {before, after, static_cast<int>((at - before) * 256)};
    }
    return positions;
}

std::vector<unsigned char> enlarged(const unsigned char* pixels, int width, int height, int newWidth, int newHeight) {
    const std::vector<InterpolatedPosition> columns = positionsForResize(width, newWidth);
    const std::vector<InterpolatedPosition> rows = positionsForResize(height, newHeight);
    std::vector<unsigned char> result(static_cast<size_t>(newWidth) * newHeight * 4);
    unsigned char* out = result.data();
    for (const InterpolatedPosition& row : rows) {
        const unsigned char* upper = pixels + static_cast<size_t>(row.before) * width * 4;
        const unsigned char* lower = pixels + static_cast<size_t>(row.after) * width * 4;
        const int lowerWeight = row.weightOfAfter256;
        for (const InterpolatedPosition& column : columns) {
            const int left = column.before * 4;
            const int right = column.after * 4;
            const int rightWeight = column.weightOfAfter256;
            for (int i = 0; i < 4; ++i) {
                const int above = upper[left + i] * (256 - rightWeight) + upper[right + i] * rightWeight;
                const int below = lower[left + i] * (256 - rightWeight) + lower[right + i] * rightWeight;
                const int rounded = above * (256 - lowerWeight) + below * lowerWeight + 32768;
                out[i] = static_cast<unsigned char>(rounded >> 16);
            }
            out += 4;
        }
    }
    return result;
}

void blendInPreview(std::vector<unsigned char>& refined, const unsigned char* preview, double samplesPerPixel) {
    const double quality = samplesPerPixel / kSamplesAsGoodAsPreview;
    const int refinedWeight = static_cast<int>(std::lround(256 * quality * quality / (quality * quality + 1)));
    for (size_t i = 0; i < refined.size(); ++i) {
        const int blended = refined[i] * refinedWeight + preview[i] * (256 - refinedWeight) + 128;
        refined[i] = static_cast<unsigned char>(blended >> 8);
    }
}

}

Job::Job(const Settings& settings) : settings_(settings), worker_(&Job::run, this) {}

Job::~Job() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        quitting_ = true;
        setCancelled(Cancelled::AllPictures);
    }
    wakeWorker_.notify_all();
    worker_.join();
}

void Job::getReady(Setup setup) {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        shapesToPrepare_ = std::move(setup);
    }
    wakeWorker_.notify_all();
}

long Job::ask(Setup setup, const View& view) {
    const Clock::time_point now = Clock::now();
    long moment;
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        ++lastMomentAsked_;
        moment = lastMomentAsked_;
        restingSince_.reset();
        const bool startsMovement = pace_.addRequestAndSayWhetherMovementStarts(now);
        if (!newestPrint_.preview) newestPrintNotTaken_ = false;
        if (chipIsUnavailable_) return moment;
        const bool sizeChanged = view.width != askedWidth_ || view.height != askedHeight_;
        askedWidth_ = view.width;
        askedHeight_ = view.height;
        if (sizeChanged) {
            setCancelled(Cancelled::AllPictures);
            newestPrintNotTaken_ = false;
            lastPrintStillUseful_ = false;
        } else {
            setCancelled(std::max(cancelled_, pace_.isSlow() ? Cancelled::Refining : Cancelled::StandingStillPreview));
        }
        failuresInARow_ = 0;
        pendingRequest_ = Request{std::move(setup), view, moment, now, startsMovement, true};
    }
    wakeWorker_.notify_all();
    return moment;
}

void Job::rest() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (restingSince_) return;
        restingSince_ = Clock::now();
        pendingRequest_.reset();
        setCancelled(Cancelled::AllPictures);
        newestPrintNotTaken_ = false;
        lastPrintStillUseful_ = false;
    }
    wakeWorker_.notify_all();
}

bool Job::take(Print& print) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!newestPrintNotTaken_) return false;
    std::swap(print, newestPrint_);
    newestPrintNotTaken_ = false;
    return true;
}

std::string Job::trouble() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return trouble_;
}

bool Job::stuck() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return trouble_.empty() && failuresInARow_ >= 2;
}

void Job::setCancelled(Cancelled cancelled) {
    cancelled_ = cancelled;
    stopRefining_ = cancelled >= Cancelled::Refining;
    stopStandingStillPreview_ = cancelled >= Cancelled::StandingStillPreview;
}

void Job::run() {
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
    while (const std::optional<Request> request = waitForRequest()) makePictures(*request);
}

std::optional<Job::Request> Job::waitForRequest() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!quitting_) {
        if (shapesToPrepare_) {
            const Setup setup = std::move(*shapesToPrepare_);
            shapesToPrepare_.reset();
            lock.unlock();
            prepareShapes(setup);
            lock.lock();
            continue;
        }
        if (!pendingRequest_) {
            waitWithoutRequest(lock);
            continue;
        }
        Clock::time_point start = workersLastStart_ + kMovingPreviewInterval;
        if (!trouble_.empty()) start = std::max(start, nextTry());
        if (Clock::now() < start) {
            wakeWorker_.wait_until(lock, start);
            continue;
        }
        workersLastStart_ = Clock::now();
        Request request = std::move(*pendingRequest_);
        pendingRequest_.reset();
        request.needsMovingPreview = !pace_.isSlow() || !lastPrintStillUseful_ || request.startsMovement;
        setCancelled(Cancelled::Nothing);
        holdsPictureMemory_ = true;
        return request;
    }
    return std::nullopt;
}

void Job::waitWithoutRequest(std::unique_lock<std::mutex>& lock) {
    if (!holdsPictureMemory_ || !restingSince_) {
        wakeWorker_.wait(lock);
        return;
    }
    const Clock::time_point release = *restingSince_ + kRestBeforeReleasingMemory;
    if (Clock::now() < release) {
        wakeWorker_.wait_until(lock, release);
        return;
    }
    holdsPictureMemory_ = false;
    newestPrint_ = {};
    lock.unlock();
    workersPrint_ = {};
    if (workersPreview_) workersPreview_->releaseMemory();
    MetalExposure::releaseMemory();
    lock.lock();
}

bool Job::chipIsAvailable() {
    std::string reason;
    if (MetalExposure::available(&reason)) {
        if (!workersPreview_) workersPreview_ = std::make_unique<MetalPreview>();
        return true;
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    trouble_ = reason;
    chipIsUnavailable_ = true;
    return false;
}

void Job::prepareShapes(const Setup& setup) {
    if (chipIsAvailable() && setup) MetalExposure::prepare(*setup());
}

void Job::makePictures(const Request& request) {
    if (!chipIsAvailable()) return;
    const std::shared_ptr<const World> world = request.setup();
    if (!world) return;
    if (request.needsMovingPreview) {
        if (!makePreview(request, world, PreviewKind::WhileMoving)) return;
        if (!waitUntilStandstill()) return;
    }
    refineUntilClean(request, world);
}

bool Job::makePreview(const Request& request, const std::shared_ptr<const World>& world, PreviewKind kind) {
    const bool moving = kind == PreviewKind::WhileMoving;
    const double budgetMs = moving ? kMovingPreviewBudgetMs : kStandingStillPreviewBudgetMs;
    MetalPreview& preview = *workersPreview_;
    if (!preview.take(world, request.view, settings_, budgetMs, moving, &stopStandingStillPreview_)) {
        if (!preview.failure().empty()) reportFailure(request, preview.failure());
        return false;
    }
    if (moving && holdBackMovingPreview()) return true;
    const size_t pixels = static_cast<size_t>(preview.width()) * preview.height();
    const double viewPixels = static_cast<double>(request.view.width) * request.view.height;
    workersPrint_.width = preview.width();
    workersPrint_.height = preview.height();
    workersPrint_.forScreen.resize(pixels * 4);
    std::memcpy(workersPrint_.forScreen.data(), preview.forScreen(), pixels * 4);
    workersPrint_.samples = preview.samples() * pixels / 4 / viewPixels;
    workersPrint_.clean = false;
    if (!moving && stopStandingStillPreview_) return false;
    return publish(request, true);
}

bool Job::holdBackMovingPreview() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!pace_.isSlow() || !lastPrintStillUseful_) return false;
    while (cancelled_ == Cancelled::Nothing && Clock::now() < pace_.earliestStandstill()) {
        wakeWorker_.wait_until(lock, pace_.earliestStandstill());
    }
    return pace_.isSlow();
}

bool Job::waitUntilStandstill() {
    std::unique_lock<std::mutex> lock(mutex_);
    const Clock::time_point standstill = pace_.likelyStandstill();
    while (cancelled_ == Cancelled::Nothing && Clock::now() < standstill) wakeWorker_.wait_until(lock, standstill);
    return cancelled_ == Cancelled::Nothing;
}

bool Job::waitUntilRetryAllowed() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (cancelled_ == Cancelled::Nothing && !pendingRequest_ && Clock::now() < nextTry()) {
        wakeWorker_.wait_until(lock, nextTry());
    }
    return cancelled_ == Cancelled::Nothing && !pendingRequest_;
}

void Job::refineUntilClean(const Request& request, const std::shared_ptr<const World>& world) {
    double samplesShown = 0;
    bool hasSharpPreview = false;
    bool finished = false;
    while (!finished) {
        if (!hasSharpPreview) hasSharpPreview = makePreview(request, world, PreviewKind::StandingStill);
        if (!waitUntilRetryAllowed()) return;
        if (hasSharpPreview) finished = refine(request, world, samplesShown);
    }
}

bool Job::refine(const Request& request, const std::shared_ptr<const World>& world, double& samplesShown) {
    const int width = request.view.width;
    const int height = request.view.height;
    MetalExposure engine(world, request.view, settings_);
    engine.comeBackAfter(kLongestExposeMs);
    std::vector<unsigned char> enlargedPreview;
    const auto fullSizePreview = [&]() -> const unsigned char* {
        const MetalPreview& preview = *workersPreview_;
        if (preview.width() == width && preview.height() == height) return preview.forScreen();
        if (enlargedPreview.empty()) {
            enlargedPreview = enlarged(preview.forScreen(), preview.width(), preview.height(), width, height);
        }
        return enlargedPreview.data();
    };
    const auto isTimeForNextPrint = [&](Clock::time_point started, Clock::time_point lastPrint) {
        const Clock::time_point now = Clock::now();
        const bool betterThanShown = engine.samplesPerPixel() > samplesShown;
        return betterThanShown && now - lastPrint >= std::chrono::milliseconds(120) + 0.05 * (now - started);
    };
    const Clock::time_point started = Clock::now();
    Clock::time_point lastPrint = started;
    while (!stopRefining_) {
        const bool hasMoreToDo = engine.expose(16, &stopRefining_);
        const bool failed = !engine.failure().empty();
        if (stopRefining_ && !failed) return true;
        if (hasMoreToDo && !isTimeForNextPrint(started, lastPrint)) continue;
        if (failed || !engine.print(workersPrint_.forScreen)) {
            reportFailure(request, engine.failure());
            return false;
        }
        if (stopRefining_) return true;
        workersPrint_.width = width;
        workersPrint_.height = height;
        workersPrint_.samples = engine.samplesPerPixel();
        workersPrint_.clean = !hasMoreToDo;
        if (hasMoreToDo) {
            const unsigned char* const preview = fullSizePreview();
            if (stopRefining_) return true;
            blendInPreview(workersPrint_.forScreen, preview, engine.samplesPerPixel());
        }
        samplesShown = workersPrint_.samples;
        if (!publish(request, false)) return true;
        if (!hasMoreToDo) return true;
        lastPrint = Clock::now();
    }
    return true;
}

bool Job::publish(const Request& request, bool isPreview) {
    workersPrint_.moment = request.moment;
    workersPrint_.preview = isPreview;
    workersPrint_.secondsSinceAsked = std::chrono::duration<double>(Clock::now() - request.askedAt).count();
    const std::lock_guard<std::mutex> lock(mutex_);
    const Cancelled firstLevelThatForbidsIt = isPreview ? Cancelled::AllPictures : Cancelled::Refining;
    if (cancelled_ >= firstLevelThatForbidsIt) return false;
    trouble_.clear();
    failuresInARow_ = 0;
    std::swap(newestPrint_, workersPrint_);
    newestPrintNotTaken_ = true;
    lastPrintStillUseful_ = true;
    lastMomentPublished_ = request.moment;
    return true;
}

Clock::time_point Job::nextTry() const {
    const int doublings = std::clamp(failuresInARow_ - 1, 0, 4);
    return lastFailure_ + std::min<Clock::duration>(kFirstRetryDelay * (1 << doublings), kLongestRetryDelay);
}

void Job::reportFailure(const Request& request, const std::string& reason) {
    const std::lock_guard<std::mutex> lock(mutex_);
    lastFailure_ = Clock::now();
    const bool stillWanted = cancelled_ == Cancelled::Nothing;
    if (stillWanted) ++failuresInARow_;
    const bool hasPictureOfThisMoment = lastMomentPublished_ == request.moment;
    if (hasPictureOfThisMoment) return;
    trouble_ = reason;
    lastPrintStillUseful_ = false;
    if (stillWanted) pendingRequest_ = request;
}

}
