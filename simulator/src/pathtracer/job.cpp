#include "job.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <optional>

#include <pthread/qos.h>

#include "metal_exposure.h"
#include "metal_preview.h"
#include "request_pace.h"

namespace pathtracer {

namespace {

const double kMovingPreviewBudgetMs = 12;
const double kStandingStillPreviewBudgetMs = 45;
const std::chrono::seconds kFirstRetryDelay(2);
const std::chrono::seconds kLongestRetryDelay(30);
const std::chrono::seconds kPauseBeforeReleasingMemory(10);
const double kLongestExposeMs = 1000;
const int kSamplesPerExpose = 16;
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
    const double timesAsGood = samplesPerPixel / kSamplesAsGoodAsPreview;
    const int refinedWeight =
        static_cast<int>(std::lround(256 * timesAsGood * timesAsGood / (timesAsGood * timesAsGood + 1)));
    for (size_t i = 0; i < refined.size(); ++i) {
        const int blended = refined[i] * refinedWeight + preview[i] * (256 - refinedWeight) + 128;
        refined[i] = static_cast<unsigned char>(blended >> 8);
    }
}

struct Request {
    Job::Setup setup;
    View view;
    long requestNumber;
    Clock::time_point requestedAt;
};

enum class Cancelled { Nothing, Refining, RefiningAndStandstillPreview, AllPictures };

struct GuardedByMutex {
    bool quitting = false;
    std::optional<Job::Setup> shapesToLoad;
    std::optional<Request> pendingRequest;
    long lastRequestNumber = 0;
    int requestedWidth = 0, requestedHeight = 0;
    RequestPace pace;
    std::optional<Clock::time_point> pausedSince;
    Cancelled cancelled = Cancelled::Nothing;

    Job::Print newestPrint;
    bool newestPrintNotTaken = false;
    bool lastPrintCanStayOnScreen = false;
    std::string failureReason;
    bool chipIsUnavailable = false;
    int failuresInARow = 0;
};

}

struct Job::SharedWithWorker {
    std::mutex mutex;
    GuardedByMutex guarded;
    std::condition_variable wakeWorker;
    std::condition_variable pictureIsReady;
    std::atomic<bool> stopRefining{false};
    std::atomic<bool> stopStandstillPreview{false};

    void setCancelledWhileLocked(Cancelled cancelled) {
        guarded.cancelled = cancelled;
        stopRefining = cancelled >= Cancelled::Refining;
        stopStandstillPreview = cancelled >= Cancelled::RefiningAndStandstillPreview;
    }
};

class Job::Worker {
public:
    Worker(const Settings& settings, SharedWithWorker& shared) : settings_(settings), shared_(shared) {}

    void run();

private:
    struct Task {
        Request request;
        bool needsMovingPreview;
    };

    std::optional<Task> waitForTask();
    void waitWithoutRequest(std::unique_lock<std::mutex>& lock);
    bool prepareChip();
    void loadShapes(const Setup& setup);
    void makePictures(const Task& task);
    bool makePreview(const Request& request, const std::shared_ptr<const World>& world, PreviewKind kind);
    bool waitAndDecideToPublishMovingPreview();
    bool waitUntilStandstill();
    bool waitUntilRetryAllowed();
    void refineUntilClean(const Request& request, const std::shared_ptr<const World>& world);
    bool refine(const Request& request, const std::shared_ptr<const World>& world, double& samplesShown);
    bool publish(const Request& request);
    void reportFailure(const Request& request, const std::string& reason);
    Clock::time_point nextTryWhileLocked() const;

    const Settings settings_;
    SharedWithWorker& shared_;

    std::unique_ptr<MetalPreview> preview_;
    Print print_;
    Clock::time_point lastFailure_;
    long lastPublishedRequestNumber_ = 0;
    bool holdsPictureMemory_ = false;
};

Job::Job(const Settings& settings)
    : shared_(std::make_unique<SharedWithWorker>()),
      worker_(std::make_unique<Worker>(settings, *shared_)),
      workerThread_(&Worker::run, worker_.get()) {}

Job::~Job() {
    {
        const std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->guarded.quitting = true;
        shared_->setCancelledWhileLocked(Cancelled::AllPictures);
    }
    shared_->wakeWorker.notify_all();
    workerThread_.join();
}

void Job::loadShapesInBackground(Setup setup) {
    {
        const std::lock_guard<std::mutex> lock(shared_->mutex);
        shared_->guarded.shapesToLoad = std::move(setup);
    }
    shared_->wakeWorker.notify_all();
}

long Job::requestPicture(Setup setup, const View& view) {
    const Clock::time_point now = Clock::now();
    long requestNumber;
    {
        const std::lock_guard<std::mutex> lock(shared_->mutex);
        GuardedByMutex& guarded = shared_->guarded;
        ++guarded.lastRequestNumber;
        requestNumber = guarded.lastRequestNumber;
        guarded.pausedSince.reset();
        guarded.pace.addRequest(now);
        const bool newestIsRefined = guarded.newestPrint.quality != Quality::Preview;
        if (newestIsRefined) guarded.newestPrintNotTaken = false;
        if (guarded.chipIsUnavailable) return requestNumber;
        const bool sizeChanged = view.width != guarded.requestedWidth || view.height != guarded.requestedHeight;
        guarded.requestedWidth = view.width;
        guarded.requestedHeight = view.height;
        if (sizeChanged) {
            shared_->setCancelledWhileLocked(Cancelled::AllPictures);
            guarded.newestPrintNotTaken = false;
            guarded.lastPrintCanStayOnScreen = false;
        } else {
            const Cancelled atLeast = guarded.pace.requestsAreSparse() ? Cancelled::Refining
                                                                       : Cancelled::RefiningAndStandstillPreview;
            shared_->setCancelledWhileLocked(std::max(guarded.cancelled, atLeast));
        }
        guarded.failuresInARow = 0;
        guarded.pendingRequest = Request{std::move(setup), view, requestNumber, now};
    }
    shared_->wakeWorker.notify_all();
    return requestNumber;
}

void Job::pauseWhileHidden() {
    {
        const std::lock_guard<std::mutex> lock(shared_->mutex);
        GuardedByMutex& guarded = shared_->guarded;
        if (guarded.pausedSince) return;
        guarded.pausedSince = Clock::now();
        guarded.pendingRequest.reset();
        shared_->setCancelledWhileLocked(Cancelled::AllPictures);
        guarded.newestPrintNotTaken = false;
        guarded.lastPrintCanStayOnScreen = false;
    }
    shared_->wakeWorker.notify_all();
}

bool Job::takeNewestPicture(Print& print) {
    const std::lock_guard<std::mutex> lock(shared_->mutex);
    GuardedByMutex& guarded = shared_->guarded;
    if (!guarded.newestPrintNotTaken) return false;
    std::swap(print, guarded.newestPrint);
    guarded.newestPrintNotTaken = false;
    return true;
}

bool Job::waitForPicture(long requestNumber, double longestSeconds) {
    std::unique_lock<std::mutex> lock(shared_->mutex);
    const GuardedByMutex& guarded = shared_->guarded;
    const auto isReady = [&] { return guarded.newestPrintNotTaken && guarded.newestPrint.requestNumber >= requestNumber; };
    return shared_->pictureIsReady.wait_for(lock, std::chrono::duration<double>(longestSeconds), isReady);
}

std::string Job::failureReason() const {
    const std::lock_guard<std::mutex> lock(shared_->mutex);
    return shared_->guarded.failureReason;
}

bool Job::refiningFailed() const {
    const std::lock_guard<std::mutex> lock(shared_->mutex);
    return shared_->guarded.failureReason.empty() && shared_->guarded.failuresInARow >= 2;
}

void Job::Worker::run() {
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
    while (const std::optional<Task> task = waitForTask()) makePictures(*task);
}

std::optional<Job::Worker::Task> Job::Worker::waitForTask() {
    std::unique_lock<std::mutex> lock(shared_.mutex);
    GuardedByMutex& guarded = shared_.guarded;
    while (!guarded.quitting) {
        if (guarded.shapesToLoad) {
            const Setup setup = std::move(*guarded.shapesToLoad);
            guarded.shapesToLoad.reset();
            lock.unlock();
            loadShapes(setup);
            lock.lock();
            continue;
        }
        if (!guarded.pendingRequest) {
            waitWithoutRequest(lock);
            continue;
        }
        if (!guarded.failureReason.empty() && Clock::now() < nextTryWhileLocked()) {
            shared_.wakeWorker.wait_until(lock, nextTryWhileLocked());
            continue;
        }
        const bool needsMovingPreview = !guarded.pace.requestsAreSparse() || !guarded.lastPrintCanStayOnScreen ||
                                        guarded.pace.lastRequestStartedMovement();
        Task task{std::move(*guarded.pendingRequest), needsMovingPreview};
        guarded.pendingRequest.reset();
        shared_.setCancelledWhileLocked(Cancelled::Nothing);
        holdsPictureMemory_ = true;
        return task;
    }
    return std::nullopt;
}

void Job::Worker::waitWithoutRequest(std::unique_lock<std::mutex>& lock) {
    GuardedByMutex& guarded = shared_.guarded;
    if (!holdsPictureMemory_ || !guarded.pausedSince) {
        shared_.wakeWorker.wait(lock);
        return;
    }
    const Clock::time_point release = *guarded.pausedSince + kPauseBeforeReleasingMemory;
    if (Clock::now() < release) {
        shared_.wakeWorker.wait_until(lock, release);
        return;
    }
    holdsPictureMemory_ = false;
    guarded.newestPrint = {};
    lock.unlock();
    print_ = {};
    if (preview_) preview_->releaseMemory();
    MetalExposure::releaseMemory();
    lock.lock();
}

bool Job::Worker::prepareChip() {
    std::string reason;
    if (MetalExposure::available(&reason)) {
        if (!preview_) preview_ = std::make_unique<MetalPreview>();
        return true;
    }
    const std::lock_guard<std::mutex> lock(shared_.mutex);
    shared_.guarded.failureReason = reason;
    shared_.guarded.chipIsUnavailable = true;
    return false;
}

void Job::Worker::loadShapes(const Setup& setup) {
    if (prepareChip()) MetalExposure::loadShapes(*setup());
}

void Job::Worker::makePictures(const Task& task) {
    if (!prepareChip()) return;
    const std::shared_ptr<const World> world = task.request.setup();
    if (task.needsMovingPreview) {
        if (!makePreview(task.request, world, PreviewKind::WhileMoving)) return;
        if (!waitUntilStandstill()) return;
    }
    refineUntilClean(task.request, world);
}

bool Job::Worker::makePreview(const Request& request, const std::shared_ptr<const World>& world, PreviewKind kind) {
    const bool moving = kind == PreviewKind::WhileMoving;
    const double budgetMs = moving ? kMovingPreviewBudgetMs : kStandingStillPreviewBudgetMs;
    const std::atomic<bool>* const stop = moving ? nullptr : &shared_.stopStandstillPreview;
    if (!preview_->render(world, request.view, settings_, budgetMs, kind, stop)) {
        if (!preview_->failure().empty()) reportFailure(request, preview_->failure());
        return false;
    }
    if (moving && !waitAndDecideToPublishMovingPreview()) return true;
    print_.width = preview_->width();
    print_.height = preview_->height();
    print_.bgra.resize(static_cast<size_t>(print_.width) * print_.height * 4);
    std::memcpy(print_.bgra.data(), preview_->bgra(), print_.bgra.size());
    print_.samplesPerPixel =
        preview_->tracedSamples() / (static_cast<double>(request.view.width) * request.view.height);
    print_.quality = Quality::Preview;
    if (stop && *stop) return false;
    return publish(request);
}

bool Job::Worker::waitAndDecideToPublishMovingPreview() {
    std::unique_lock<std::mutex> lock(shared_.mutex);
    const GuardedByMutex& guarded = shared_.guarded;
    if (!guarded.pace.requestsAreSparse() || !guarded.lastPrintCanStayOnScreen) return true;
    while (guarded.cancelled == Cancelled::Nothing && Clock::now() < guarded.pace.earliestStandstill()) {
        shared_.wakeWorker.wait_until(lock, guarded.pace.earliestStandstill());
    }
    return !guarded.pace.requestsAreSparse();
}

bool Job::Worker::waitUntilStandstill() {
    std::unique_lock<std::mutex> lock(shared_.mutex);
    const GuardedByMutex& guarded = shared_.guarded;
    const Clock::time_point standstill = guarded.pace.likelyStandstill();
    while (guarded.cancelled == Cancelled::Nothing && Clock::now() < standstill) {
        shared_.wakeWorker.wait_until(lock, standstill);
    }
    return guarded.cancelled == Cancelled::Nothing;
}

bool Job::Worker::waitUntilRetryAllowed() {
    std::unique_lock<std::mutex> lock(shared_.mutex);
    const GuardedByMutex& guarded = shared_.guarded;
    const auto isStillWanted = [&] { return guarded.cancelled == Cancelled::Nothing && !guarded.pendingRequest; };
    while (isStillWanted() && Clock::now() < nextTryWhileLocked()) {
        shared_.wakeWorker.wait_until(lock, nextTryWhileLocked());
    }
    return isStillWanted();
}

void Job::Worker::refineUntilClean(const Request& request, const std::shared_ptr<const World>& world) {
    while (!makePreview(request, world, PreviewKind::StandingStill)) {
        if (!waitUntilRetryAllowed()) return;
    }
    double samplesShown = 0;
    while (waitUntilRetryAllowed()) {
        const bool chipWorked = refine(request, world, samplesShown);
        if (chipWorked) return;
    }
}

bool Job::Worker::refine(const Request& request, const std::shared_ptr<const World>& world, double& samplesShown) {
    const int width = request.view.width;
    const int height = request.view.height;
    const std::atomic<bool>& stop = shared_.stopRefining;
    MetalExposure engine(world, preview_->asLastExposed(request.view), settings_);
    engine.setMaxExposeMilliseconds(kLongestExposeMs);
    std::vector<unsigned char> enlargedPreview;
    const auto fullSizePreview = [&]() -> const unsigned char* {
        if (preview_->width() == width && preview_->height() == height) return preview_->bgra();
        if (enlargedPreview.empty()) {
            enlargedPreview = enlarged(preview_->bgra(), preview_->width(), preview_->height(), width, height);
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
    while (!stop) {
        const bool hasMoreToDo = engine.expose(kSamplesPerExpose, &stop);
        const bool failed = !engine.failure().empty();
        if (stop && !failed) return true;
        if (hasMoreToDo && !isTimeForNextPrint(started, lastPrint)) continue;
        if (failed || !engine.developBgra(print_.bgra)) {
            reportFailure(request, engine.failure());
            return false;
        }
        if (stop) return true;
        print_.width = width;
        print_.height = height;
        print_.samplesPerPixel = engine.samplesPerPixel();
        print_.quality = hasMoreToDo ? Quality::Unfinished : Quality::Clean;
        if (hasMoreToDo) {
            const unsigned char* const preview = fullSizePreview();
            if (stop) return true;
            blendInPreview(print_.bgra, preview, engine.samplesPerPixel());
        }
        samplesShown = print_.samplesPerPixel;
        if (!publish(request)) return true;
        if (!hasMoreToDo) return true;
        lastPrint = Clock::now();
    }
    return true;
}

bool Job::Worker::publish(const Request& request) {
    print_.requestNumber = request.requestNumber;
    print_.exposureStillChanges = preview_->exposureStillChanges();
    print_.secondsSinceRequest = std::chrono::duration<double>(Clock::now() - request.requestedAt).count();
    const std::lock_guard<std::mutex> lock(shared_.mutex);
    GuardedByMutex& guarded = shared_.guarded;
    const bool isCancelled = print_.quality == Quality::Preview ? guarded.cancelled == Cancelled::AllPictures
                                                                : guarded.cancelled != Cancelled::Nothing;
    if (isCancelled) return false;
    guarded.failureReason.clear();
    guarded.failuresInARow = 0;
    std::swap(guarded.newestPrint, print_);
    guarded.newestPrintNotTaken = true;
    guarded.lastPrintCanStayOnScreen = true;
    lastPublishedRequestNumber_ = request.requestNumber;
    shared_.pictureIsReady.notify_all();
    return true;
}

Clock::time_point Job::Worker::nextTryWhileLocked() const {
    const int doublings = std::clamp(shared_.guarded.failuresInARow - 1, 0, 4);
    return lastFailure_ + std::min<Clock::duration>(kFirstRetryDelay * (1 << doublings), kLongestRetryDelay);
}

void Job::Worker::reportFailure(const Request& request, const std::string& reason) {
    const std::lock_guard<std::mutex> lock(shared_.mutex);
    GuardedByMutex& guarded = shared_.guarded;
    lastFailure_ = Clock::now();
    const bool shouldTryAgain = guarded.cancelled == Cancelled::Nothing;
    if (shouldTryAgain) ++guarded.failuresInARow;
    const bool onlyRefiningFailed = lastPublishedRequestNumber_ == request.requestNumber;
    if (onlyRefiningFailed) return;
    guarded.failureReason = reason;
    guarded.lastPrintCanStayOnScreen = false;
    if (shouldTryAgain) guarded.pendingRequest = request;
}

}
