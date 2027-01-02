#pragma once

#include <shared_mutex>

namespace pathtracer {

class EnlargingAtWork {
public:
    static void holdUpEndingSignals();

    EnlargingAtWork();

private:
    std::shared_lock<std::shared_timed_mutex> lock_;
};

}
