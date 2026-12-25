#include "request_pace.h"

#include <algorithm>

namespace pathtracer {

namespace {

using std::chrono::milliseconds;

const milliseconds kPauseBetweenMovements(300);
const milliseconds kAssumedGapsAtMovementStart(55);
const milliseconds kLongestGapCounted(110);
const milliseconds kDenseIfLastThreeGapsBelow(150);
const milliseconds kDenseIfLastTwoGapsBelow(70);
const milliseconds kSparseIfLastThreeGapsAbove(300);
const milliseconds kMinStandstill(30);

}

void RequestPace::addRequest(Clock::time_point now) {
    const Clock::duration gap = now - lastRequest_;
    lastRequest_ = now;
    lastRequestStartedMovement_ = gap > kPauseBetweenMovements;
    if (lastRequestStartedMovement_) {
        recentGaps_.fill(kAssumedGapsAtMovementStart);
        requestsAreSparse_ = true;
    } else {
        recentGaps_ = {recentGaps_[1], recentGaps_[2], std::min<Clock::duration>(gap, kLongestGapCounted)};
    }
    const Clock::duration lastTwo = recentGaps_[1] + recentGaps_[2];
    const Clock::duration lastThree = recentGaps_[0] + lastTwo;
    if (lastThree < kDenseIfLastThreeGapsBelow || lastTwo < kDenseIfLastTwoGapsBelow) requestsAreSparse_ = false;
    if (lastThree > kSparseIfLastThreeGapsAbove) requestsAreSparse_ = true;
}

Clock::time_point RequestPace::earliestStandstill() const { return lastRequest_ + kMinStandstill; }

Clock::time_point RequestPace::likelyStandstill() const {
    if (requestsAreSparse_) return earliestStandstill();
    const Clock::duration longestGap = *std::max_element(recentGaps_.begin(), recentGaps_.end());
    return lastRequest_ + std::max<Clock::duration>(kMinStandstill, longestGap * 3 / 2);
}

}
