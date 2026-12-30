#pragma once

#include <algorithm>
#include <cmath>

#include "heap_scene.h"

struct Random {
    unsigned long long state;

    static Random ofSeed(unsigned long long seed) {
        Random random{seed * 7919 + 13};
        for (int i = 0; i < 8; ++i) random.next();
        return random;
    }
    double next() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(state >> 11) / 9007199254740992.0;
    }
    double between(double low, double high) { return low + next() * (high - low); }
    int below(int count) { return std::min(count - 1, static_cast<int>(next() * count)); }
    Vec3 direction() {
        const double z = between(-1, 1), turn = between(0, 2 * M_PI), r = std::sqrt(1 - z * z);
        return {r * std::cos(turn), r * std::sin(turn), z};
    }
};

unsigned long long scatteredSeed(unsigned long long number);
HeapScene heapOf(unsigned long long seed, bool isMixed);
