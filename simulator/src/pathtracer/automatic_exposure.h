#pragma once

#include <optional>

#include "scene_types.h"

namespace pathtracer {

inline bool isAutomatic(const ExposureRange& range) { return range.mostTimes > range.leastTimes; }

struct CoarseLight {
    const float4* averagesAndCounts;
    int width, height, cellPixels;
};

float exposureFor(const CoarseLight& seen, const ExposureRange& range);

class AutomaticExposure {
public:
    std::optional<float> forPicture(const View& view);
    void hasSeen(const View& view, const CoarseLight& seen);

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
