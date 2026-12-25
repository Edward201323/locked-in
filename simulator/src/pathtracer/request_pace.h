#pragma once

#include <array>
#include <chrono>

namespace pathtracer {

using Clock = std::chrono::steady_clock;

class RequestPace {
public:
    void addRequest(Clock::time_point now);
    bool lastRequestStartedMovement() const { return lastRequestStartedMovement_; }
    bool requestsAreSparse() const { return requestsAreSparse_; }
    Clock::time_point earliestStandstill() const;
    Clock::time_point likelyStandstill() const;

private:
    Clock::time_point lastRequest_;
    std::array<Clock::duration, 3> recentGaps_{};
    bool lastRequestStartedMovement_ = false;
    bool requestsAreSparse_ = false;
};

}
