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
    struct SharedWithWorker;
    class Worker;

    const std::unique_ptr<SharedWithWorker> shared_;
    const std::unique_ptr<Worker> worker_;
    std::thread workerThread_;
};

}
