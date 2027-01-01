#pragma once

#include <cstddef>
#include <optional>

#include "scene_types.h"

namespace pathtracer {

inline bool isAutomatic(const ExposureRange& range) { return range.mostTimes > range.leastTimes; }

float exposureFor(const float4* coarseLightAndCounts, size_t cells, const ExposureRange& range);

class AutomaticExposure {
public:
    std::optional<float> forPicture(const View& view);
    void hasSeen(const View& view, const float4* coarseLightAndCounts, size_t cells);

    float times() const;
    bool stillChanges() const { return follows_; }

private:
    bool isOfSameCamera(const View& view) const;
    void decideWhetherToFollow();

    std::optional<View> last_;
    float stops_ = 0, wantedStops_ = 0;
    bool follows_ = false;
};

}
