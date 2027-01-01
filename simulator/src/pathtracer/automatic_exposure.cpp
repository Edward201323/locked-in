#include "automatic_exposure.h"

#include <cmath>

#include "film_curve.h"

namespace pathtracer {

float exposureFor(const float4* coarseLightAndCounts, size_t cells, const ExposureRange& range) {
    const auto greyAt = [&](float stops) {
        const float times = std::exp2(stops);
        double sum = 0, count = 0;
        for (size_t i = 0; i < cells; ++i) {
            const float4& cell = coarseLightAndCounts[i];
            sum += cell.w * filmBrightnessOf(luminance(cell.xyz) * times);
            count += cell.w;
        }
        return 255 * sum / count;
    };
    const int kHalvings = 14;
    float darker = std::log2(range.leastTimes), brighter = std::log2(range.mostTimes);
    for (int i = 0; i < kHalvings; ++i) {
        const float middle = (darker + brighter) / 2;
        (greyAt(middle) < range.aimsAtGrey ? darker : brighter) = middle;
    }
    return std::exp2((darker + brighter) / 2);
}

bool AutomaticExposure::isOfSameCamera(const View& view) const {
    const ExposureRange &now = view.automatic, &before = last_->automatic;
    return view.cameraNumber == last_->cameraNumber && now.leastTimes == before.leastTimes && now.mostTimes == before.mostTimes &&
           now.aimsAtGrey == before.aimsAtGrey && now.settlesInSeconds == before.settlesInSeconds;
}

std::optional<float> AutomaticExposure::forPicture(const View& view) {
    if (!last_ || !isOfSameCamera(view)) {
        last_.reset();
        follows_ = false;
        return std::nullopt;
    }
    const float kShareLeftWhenSettled = 0.1f;
    const float seconds = 1e-6f * static_cast<float>(view.cameraMicroseconds - last_->cameraMicroseconds);
    last_ = view;
    if (follows_) stops_ = wantedStops_ + (stops_ - wantedStops_) * std::pow(kShareLeftWhenSettled, seconds / view.automatic.settlesInSeconds);
    decideWhetherToFollow();
    return times();
}

void AutomaticExposure::hasSeen(const View& view, const float4* coarseLightAndCounts, size_t cells) {
    wantedStops_ = std::log2(exposureFor(coarseLightAndCounts, cells, view.automatic));
    if (!last_) stops_ = wantedStops_;
    last_ = view;
    decideWhetherToFollow();
}

void AutomaticExposure::decideWhetherToFollow() {
    const float kStopsUntilItFollows = 0.1f, kStopsWhenItRests = 0.02f;
    const float off = std::fabs(wantedStops_ - stops_);
    follows_ = off > (follows_ ? kStopsWhenItRests : kStopsUntilItFollows);
}

float AutomaticExposure::times() const { return std::exp2(stops_); }

}
