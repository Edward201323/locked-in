#pragma once

#include <cstdint>
#include <vector>

#include "drawing/scatter.h"

namespace drawing {

constexpr int kPadWidthMm = 148, kPadHeightMm = 210;
constexpr int kCellsPerMm = 20;
constexpr int kPadColumns = kPadWidthMm * kCellsPerMm, kPadRows = kPadHeightMm * kCellsPerMm;
constexpr double kCellMm = 1.0 / kCellsPerMm;

class Grain {
public:
    explicit Grain(uint32_t pad);

    static constexpr float kHighest = 65535;
    const uint16_t* row(int row) const { return &heights_[static_cast<size_t>(row) * kPadColumns]; }
    float holdOfSpot(int row, int column) const {
        const float share = scatteredShare(static_cast<uint32_t>(column), static_cast<uint32_t>(row), pad_);
        return 0.7f + 0.6f * share;
    }

private:
    uint32_t pad_;
    std::vector<uint16_t> heights_;
};

}
