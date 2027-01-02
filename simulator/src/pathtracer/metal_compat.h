#pragma once

#ifdef __METAL_VERSION__
#include <metal_raytracing>
#include <metal_stdlib>
using namespace metal;
#define METAL_THREAD thread
#define METAL_DEVICE device
#define METAL_CONSTANT constant
#define SHARED_CONSTANT constant
#define VIEW_IS_BENT(view) BENT_VIEW
#else
#include <cmath>
#include <cstdint>

#include <simd/simd.h>
#define METAL_THREAD
#define METAL_DEVICE
#define METAL_CONSTANT
#define SHARED_CONSTANT inline constexpr
#define VIEW_IS_BENT(view) (view).isBent
#endif

namespace pathtracer {

#ifndef __METAL_VERSION__
using uint = uint32_t;
using uchar = uint8_t;
using simd::float2;
using simd::float3;
using simd::float4;
using simd::uint2;
using simd::uint4;
using simd::cross;
using simd::dot;
using simd::length;
using simd::normalize;
using std::abs;
using std::atan2;
using std::cos;
using std::exp;
using std::floor;
using std::fmod;
using std::isfinite;
using std::ldexp;
using std::log;
using std::pow;
using std::sin;
using std::sqrt;

inline float min(float a, float b) { return a < b ? a : b; }
inline float max(float a, float b) { return a > b ? a : b; }
inline float clamp(float x, float low, float high) { return min(max(x, low), high); }
inline float saturate(float x) { return clamp(x, 0.0f, 1.0f); }
inline float fract(float x) { return x - floor(x); }
inline float round(float x) { return std::nearbyint(x); }
inline float mix(float a, float b, float t) { return a + (b - a) * t; }
inline float3 mix(float3 a, float3 b, float t) { return a + (b - a) * t; }
inline float smoothstep(float low, float high, float x) {
    const float t = saturate((x - low) / (high - low));
    return t * t * (3.0f - 2.0f * t);
}
inline float2 floor(float2 v) { return simd::floor(v); }
inline float3 floor(float3 v) { return simd::floor(v); }
inline float3 fract(float3 v) { return v - simd::floor(v); }
inline float2 fract(float2 v) { return v - simd::floor(v); }
inline float2 abs(float2 v) { return simd::fabs(v); }
inline float3 abs(float3 v) { return simd::fabs(v); }
inline float2 max(float2 a, float2 b) { return simd::max(a, b); }
inline float3 max(float3 a, float3 b) { return simd::max(a, b); }
#endif

inline float preciseSin(float x) {
#ifdef __METAL_VERSION__
    return precise::sin(x);
#else
    return sin(x);
#endif
}

inline uint reverseBits(uint v) {
#ifdef __METAL_VERSION__
    return reverse_bits(v);
#else
    return __builtin_bitreverse32(v);
#endif
}

inline float2 vec2(float x, float y) {
    float2 v;
    v.x = x;
    v.y = y;
    return v;
}
inline float3 vec3(float x, float y, float z) {
    float3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}
inline float3 vec3(float all) { return vec3(all, all, all); }

SHARED_CONSTANT float kPi = 3.14159265358979f;
SHARED_CONSTANT float kPracticallyInfinite = 1e20f;
SHARED_CONSTANT float kNoHitDistanceMetres = 1e20f;

inline float square(float x) { return x * x; }
inline float brightest(float3 c) { return max(c.x, max(c.y, c.z)); }
inline float luminance(float3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

struct TangentAxes {
    float3 side, over;
};

inline TangentAxes tangentAxesByDuffsMethod(float3 n) {
    const float sign = n.z >= 0.0f ? 1.0f : -1.0f;
    const float a = -1.0f / (sign + n.z);
    const float b = n.x * n.y * a;
    TangentAxes axes;
    axes.side = vec3(1.0f + sign * n.x * n.x * a, sign * b, -sign * n.x);
    axes.over = vec3(b, sign + n.y * n.y * a, -n.y);
    return axes;
}

inline float3 cosineWeightedDirection(float2 random) {
    const float r = sqrt(random.x);
    const float angle = 2.0f * kPi * random.y;
    return vec3(r * cos(angle), r * sin(angle), sqrt(max(1.0f - random.x, 0.0f)));
}

}
