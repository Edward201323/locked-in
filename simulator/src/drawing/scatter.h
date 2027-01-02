#pragma once

#include <cstdint>

namespace drawing {

inline uint32_t scattered(uint32_t a, uint32_t b, uint32_t c) {
    uint32_t h = a * 0x9E3779B1u ^ b * 0x85EBCA77u ^ c * 0xC2B2AE3Du;
    h = (h ^ (h >> 15)) * 0x2C1B3C6Du;
    h = (h ^ (h >> 12)) * 0x297A2D39u;
    return h ^ (h >> 15);
}

inline float scatteredShare(uint32_t a, uint32_t b, uint32_t c) { return static_cast<float>(scattered(a, b, c) >> 8) * (1.0f / 16777216.0f); }

inline float eased(float t) { return t * t * t * (t * (t * 6 - 15) + 10); }

}
