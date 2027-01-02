#include "drawing/grain.h"

#include <algorithm>
#include <cmath>

#include "drawing/scatter.h"

namespace drawing {

namespace {

struct Bumps {
    double acrossMm, cos, sin, share = 1;
};
constexpr Bumps kBumps[] = {
    {guessed::kCloudMm, 7.0 / 25, 24.0 / 25, guessed::kCloudShare},
    {guessed::kToothMm, 12.0 / 37, 35.0 / 37, guessed::kToothShare},
    {guessed::kLongestGrainMm, 4.0 / 5, 3.0 / 5},
    {guessed::kLongestGrainMm / 2, 5.0 / 13, 12.0 / 13},
    {guessed::kLongestGrainMm / 4, 15.0 / 17, 8.0 / 17},
};
static_assert(measured::kRoughnessExponent == 0.5);

void addBumps(std::vector<float>& heights, const Bumps& bumps, uint32_t seed) {
    const double felt = std::min(1.0, guessed::kGrainFollowedByTipMm / bumps.acrossMm);
    const float high = static_cast<float>(bumps.share * felt * std::sqrt(bumps.acrossMm / guessed::kGrainFollowedByTipMm));
    const float perCell = static_cast<float>(kCellMm / bumps.acrossMm);
    const float cos = static_cast<float>(bumps.cos) * perCell, sin = static_cast<float>(bumps.sin) * perCell;
    for (int row = 0; row < kPadRows; ++row) {
        float* const line = &heights[static_cast<size_t>(row) * kPadColumns];
        for (int column = 0; column < kPadColumns; ++column) {
            const float u = column * cos - row * sin + 20000, v = column * sin + row * cos + 20000;
            const uint32_t left = static_cast<uint32_t>(u), top = static_cast<uint32_t>(v);
            const float x = eased(u - left), y = eased(v - top);
            const float above = scatteredShare(left, top, seed) * (1 - x) + scatteredShare(left + 1, top, seed) * x;
            const float below = scatteredShare(left, top + 1, seed) * (1 - x) + scatteredShare(left + 1, top + 1, seed) * x;
            line[column] += high * (above * (1 - y) + below * y);
        }
    }
}

void addFibres(std::vector<float>& heights, uint32_t seed) {
    const int fibres = static_cast<int>(guessed::kFibresPerMm2 * kPadWidthMm * kPadHeightMm);
    for (int fibre = 0; fibre < fibres; ++fibre) {
        const auto share = [&](uint32_t which) { return scatteredShare(fibre, which, seed); };
        float x = share(0) * kPadColumns, y = share(1) * kPadRows;
        float towardX = share(2) - 0.5f, towardY = share(3) - 0.5f;
        const float bend = (2 * share(4) - 1) * static_cast<float>(guessed::kFibreBend);
        constexpr float lowest = static_cast<float>(guessed::kLowestFibreShare);
        const float high = static_cast<float>(guessed::kFibreHeight) * (lowest + (1 - lowest) * share(5));
        const int cells = static_cast<int>((guessed::kShortestFibreMm + share(6) * (guessed::kLongestFibreMm - guessed::kShortestFibreMm)) * kCellsPerMm);
        for (int cell = 0; cell < cells; ++cell) {
            const float length = std::sqrt(towardX * towardX + towardY * towardY) + 1e-6f;
            towardX /= length, towardY /= length;
            const int left = static_cast<int>(std::floor(x)), top = static_cast<int>(std::floor(y));
            const float shareX = x - left, shareY = y - top;
            for (int corner = 0; corner < 4; ++corner) {
                const int column = left + (corner & 1), row = top + (corner >> 1);
                if (column < 0 || column >= kPadColumns || row < 0 || row >= kPadRows) continue;
                const float near = (corner & 1 ? shareX : 1 - shareX) * (corner >> 1 ? shareY : 1 - shareY);
                heights[static_cast<size_t>(row) * kPadColumns + column] += high * near;
            }
            x += towardX, y += towardY;
            const float turnedX = towardX - bend * towardY;
            towardY += bend * towardX, towardX = turnedX;
        }
    }
}

std::vector<uint16_t> evenlySpread(const std::vector<float>& heights) {
    const auto [lowest, highest] = std::minmax_element(heights.begin(), heights.end());
    const int kSteps = 1 << 14;
    const float low = *lowest, steps = (kSteps - 1) / (*highest - *lowest);
    std::vector<uint32_t> atOrBelow(kSteps, 0);
    for (float height : heights) ++atOrBelow[static_cast<int>((height - low) * steps)];
    for (int step = 1; step < kSteps; ++step) atOrBelow[step] += atOrBelow[step - 1];
    std::vector<uint16_t> spread(heights.size());
    for (size_t cell = 0; cell < heights.size(); ++cell) {
        const double share = static_cast<double>(atOrBelow[static_cast<int>((heights[cell] - low) * steps)]) / heights.size();
        spread[cell] = static_cast<uint16_t>(share * Grain::kHighest);
    }
    return spread;
}

}

Grain::Grain(uint32_t pad) : pad_(pad) {
    std::vector<float> heights(static_cast<size_t>(kPadColumns) * kPadRows, 0.0f);
    uint32_t seed = pad * 16 + 1000;
    for (const Bumps& bumps : kBumps) addBumps(heights, bumps, seed++);
    addFibres(heights, seed);
    heights_ = evenlySpread(heights);
}

}
