#pragma once

#include <cstdint>
#include <vector>

#include "drawing/pencil_numbers.h"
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
        return 1 + static_cast<float>(guessed::kSpotsHoldUnevenly) * (2 * share - 1);
    }

private:
    uint32_t pad_;
    std::vector<uint16_t> heights_;
};

}
