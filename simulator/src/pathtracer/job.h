#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "engine.h"
#include "request_pace.h"

namespace pathtracer {

class MetalPreview;

class Job {
public:
    struct Print {
        long moment = 0;
        int width = 0, height = 0;
        std::vector<unsigned char> forScreen;
        double samples = 0;
        double secondsSinceAsked = 0;
        bool preview = false;
        bool clean = false;
    };
    using Setup = std::function<std::shared_ptr<const World>()>;

    explicit Job(const Settings& settings);
    ~Job();

    void getReady(Setup setup);
    long ask(Setup setup, const View& view);
    void rest();
    bool take(Print& print);
    std::string trouble() const;
    bool stuck() const;

private:
    struct Request {
        Setup setup;
        View view;
        long moment;
        Clock::time_point askedAt;
        bool startsMovement;
        bool needsMovingPreview;
    };
    enum class PreviewKind { WhileMoving, StandingStill };
    enum class Cancelled { Nothing, Refining, StandingStillPreview, AllPictures };

    void run();
    std::optional<Request> waitForRequest();
    void waitWithoutRequest(std::unique_lock<std::mutex>& lock);
    void prepareShapes(const Setup& setup);
    void makePictures(const Request& request);
    bool chipIsAvailable();
    bool makePreview(const Request& request, const std::shared_ptr<const World>& world, PreviewKind kind);
    bool holdBackMovingPreview();
    bool waitUntilStandstill();
    bool waitUntilRetryAllowed();
    void refineUntilClean(const Request& request, const std::shared_ptr<const World>& world);
    bool refine(const Request& request, const std::shared_ptr<const World>& world, double& samplesShown);
    bool publish(const Request& request, bool isPreview);
    void reportFailure(const Request& request, const std::string& reason);
    void setCancelled(Cancelled cancelled);
    Clock::time_point nextTry() const;

    const Settings settings_;

    std::unique_ptr<MetalPreview> workersPreview_;
    Print workersPrint_;
    Clock::time_point workersLastStart_;

    mutable std::mutex mutex_;
    std::condition_variable wakeWorker_;
    bool quitting_ = false;
    std::optional<Setup> shapesToPrepare_;
    std::optional<Request> pendingRequest_;
    long lastMomentAsked_ = 0;
    long lastMomentPublished_ = 0;
    int askedWidth_ = 0, askedHeight_ = 0;
    RequestPace pace_;
    Print newestPrint_;
    bool newestPrintNotTaken_ = false;
    bool lastPrintStillUseful_ = false;
    std::string trouble_;
    bool chipIsUnavailable_ = false;
    int failuresInARow_ = 0;
    Clock::time_point lastFailure_;
    std::optional<Clock::time_point> restingSince_;
    bool holdsPictureMemory_ = false;
    Cancelled cancelled_ = Cancelled::Nothing;
    std::atomic<bool> stopRefining_{false};
    std::atomic<bool> stopStandingStillPreview_{false};

    std::thread worker_;
};

}
