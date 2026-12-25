#pragma once

#include <array>
#include <chrono>

namespace pathtracer {

using Clock = std::chrono::steady_clock;

class RequestPace {
public:
    bool addRequestAndSayWhetherMovementStarts(Clock::time_point now);
    bool isSlow() const { return slow_; }
    Clock::time_point earliestStandstill() const;
    Clock::time_point likelyStandstill() const;

private:
    Clock::time_point lastRequest_;
    std::array<Clock::duration, 3> recentGaps_{};
    bool slow_ = false;
};

}
