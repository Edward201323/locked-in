#pragma once

#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "engine.h"

namespace pathtracer {

class Job {
public:
    enum class Quality { Preview, Unfinished, Clean };
    struct Print {
        long requestNumber = 0;
        int width = 0, height = 0;
        std::vector<unsigned char> bgra;
        double samplesPerPixel = 0;
        double secondsSinceRequest = 0;
        Quality quality = Quality::Unfinished;
        bool exposureStillChanges = false;
    };
    using Setup = std::function<std::shared_ptr<const World>()>;

    explicit Job(const Settings& settings);
    ~Job();

    void loadShapesInBackground(Setup setup);
    long requestPicture(Setup setup, const View& view);
    void pauseWhileHidden();
    bool takeNewestPicture(Print& print);
    bool waitForPicture(long requestNumber, double longestSeconds);
    std::string failureReason() const;
    bool refiningFailed() const;

private:
    struct SharedWithWorker;
    class Worker;

    const std::unique_ptr<SharedWithWorker> shared_;
    const std::unique_ptr<Worker> worker_;
    std::thread workerThread_;
};

}
