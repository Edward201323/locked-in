#pragma once

#include <algorithm>

#include "world.h"

namespace physics {

inline constexpr int kSubsteps = 4;
inline constexpr double kSubstepSeconds = World::kStepSeconds / kSubsteps;
inline constexpr double kMaxSeparationSpeed = 0.2;
inline constexpr double kInterlockedMetres = 0.002;
inline constexpr double kMinBounceSpeed = 0.05;

inline double touchingGap(const Shape& a, const Shape& b) {
    return std::min(0.01 * std::min(a.smallestSide, b.smallestSide), 0.0001);
}

inline double allowedDepth(double smallestSide) { return std::min(0.001, 0.1 * smallestSide); }

inline uint64_t pairOf(int pieceA, int pieceB) {
    return static_cast<uint64_t>(std::min(pieceA, pieceB)) << 32 | static_cast<uint64_t>(std::max(pieceA, pieceB));
}

}
