#pragma once

#include <algorithm>
#include <cmath>

#include "math3d.h"

namespace normals {

struct Vec3f {
    float x = 0, y = 0, z = 0;
};

inline Vec3f operator+(Vec3f a, Vec3f b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3f operator-(Vec3f a, Vec3f b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3f operator*(Vec3f a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(Vec3f a, Vec3f b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3f cross(Vec3f a, Vec3f b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(Vec3f a) { return std::sqrt(dot(a, a)); }
inline Vec3f normalize(Vec3f a) {
    const float l = length(a);
    return l > 0 ? a * (1 / l) : a;
}
inline Vec3f normalizeNearlyUnit(Vec3f a) { return a * (1.5f - 0.5f * dot(a, a)); }
inline Vec3f minPerAxis(Vec3f a, Vec3f b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline Vec3f maxPerAxis(Vec3f a, Vec3f b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }

inline float radians(float degrees) { return degrees * static_cast<float>(kRadiansPerDegree); }

inline float squaredChord(Vec3f unitA, Vec3f unitB) {
    const Vec3f chord = unitA - unitB;
    return dot(chord, chord);
}
inline float squaredChordOfDegrees(float degrees) {
    const float half = radians(degrees) / 2;
    return 4 * std::sin(half) * std::sin(half);
}

}
