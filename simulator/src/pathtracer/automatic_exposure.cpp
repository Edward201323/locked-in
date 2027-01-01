#include "automatic_exposure.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "film.h"
#include "film_curve.h"

namespace pathtracer {

namespace {

struct Cell {
    float light;
    double count;
};

float middleOfCell(int cell, int cellPixels, int pixels) {
    return 0.5f * static_cast<float>(cell * cellPixels + std::min((cell + 1) * cellPixels, pixels)) / static_cast<float>(pixels) - 0.5f;
}

std::vector<Cell> cellsWithDarkCorners(const CoarseLight& seen) {
    const int across = cellsToCover(seen.width, seen.cellPixels), down = cellsToCover(seen.height, seen.cellPixels);
    const float widthPerHeight = static_cast<float>(seen.width) / static_cast<float>(seen.height);
    std::vector<Cell> cells;
    for (int row = 0; row < down; ++row) {
        for (int column = 0; column < across; ++column) {
            const float4& cell = seen.averagesAndCounts[static_cast<size_t>(row) * across + column];
            const float darkening = cornerDarkening(middleOfCell(column, seen.cellPixels, seen.width) * widthPerHeight, middleOfCell(row, seen.cellPixels, seen.height));
            cells.push_back({luminance(cell.xyz) / darkening, cell.w});
        }
    }
    return cells;
}

}

float exposureFor(const CoarseLight& seen, const ExposureRange& range) {
    const std::vector<Cell> cells = cellsWithDarkCorners(seen);
    const auto greyAt = [&](float stops) {
        const float times = std::exp2(stops);
        double sum = 0, count = 0;
        for (const Cell& cell : cells) {
            sum += cell.count * filmBrightnessOf(cell.light * times);
            count += cell.count;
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
    const int microseconds = static_cast<int>(view.cameraMicroseconds - last_->cameraMicroseconds);
    const float seconds = 1e-6f * static_cast<float>(std::max(microseconds, 0));
    last_ = view;
    if (follows_) stops_ = wantedStops_ + (stops_ - wantedStops_) * std::pow(kShareLeftWhenSettled, seconds / view.automatic.settlesInSeconds);
    decideWhetherToFollow();
    return times();
}

void AutomaticExposure::hasSeen(const View& view, const CoarseLight& seen) {
    wantedStops_ = std::log2(exposureFor(seen, view.automatic));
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
