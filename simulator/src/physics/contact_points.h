#pragma once

#include <algorithm>
#include <cstdint>

#include "nearest.h"

namespace physics {

template <typename T, int kRoom>
struct InlineList {
    static constexpr int kMost = kRoom;
    union {
        T items[kMost];
    };
    int count = 0;

    InlineList() {}
    InlineList(const InlineList& other) { *this = other; }
    InlineList& operator=(const InlineList& other) {
        count = other.count;
        std::copy(other.begin(), other.end(), items);
        return *this;
    }
    void add(const T& item) {
        if (count < kMost) items[count++] = item;
    }
    T& operator[](int i) { return items[i]; }
    const T& operator[](int i) const { return items[i]; }
    const T* begin() const { return items; }
    const T* end() const { return items + count; }
};

struct ContactPoint {
    uint32_t feature = 0;
    Vec3 onA, onB;
    double gap = 0;
};

struct ContactPoints {
    static constexpr int kMost = 8;

    Vec3 normal;
    ContactPoint points[kMost];
    int count = 0;
};

ContactPoints contactPoints(const Placed& a, const Placed& b, const Nearest& nearest, double farthestGap);

bool touchesWithRoundSide(const Placed& placed, Vec3 normal);

}
