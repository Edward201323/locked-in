#pragma once

#include <algorithm>
#include <cstdint>

#include "nearest.h"

namespace physics {

// A list with room for a few. Only the first `count` are there: to clear and copy all would take longer than what is done with
// them.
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
    uint32_t feature = 0;  // Which corner or edge makes it, so that it is known again in the next step.
    Vec3 onA, onB;
    double gap = 0;  // Along the normal. Negative inside each other.
};

struct ContactPoints {
    static constexpr int kMost = 8;

    Vec3 normal;  // From A to B.
    ContactPoint points[kMost];
    int count = 0;
};

// Where two shapes touch, or would touch if they came nearer by up to `farthestGap`. One point holds a ball, a flat side
// needs its corners.
ContactPoints contactPoints(const Placed& a, const Placed& b, const Nearest& nearest, double farthestGap);

// Whether a cylinder lies on its round side or stands on its rim there, rather than on an end.
bool touchesWithRoundSide(const Placed& placed, Vec3 normal);

}
