#pragma once

#include <cmath>
#include <cstdint>

namespace simd {

using float2 = float __attribute__((ext_vector_type(2)));
using float3 = float __attribute__((ext_vector_type(3)));
using float4 = float __attribute__((ext_vector_type(4)));
using uint2 = uint32_t __attribute__((ext_vector_type(2)));
using uint3 = uint32_t __attribute__((ext_vector_type(3)));
using uint4 = uint32_t __attribute__((ext_vector_type(4)));

template <typename V>
V fabs(V v) { return __builtin_elementwise_abs(v); }
template <typename V>
V floor(V v) { return __builtin_elementwise_floor(v); }
template <typename V>
V min(V a, V b) { return a < b ? a : b; }
template <typename V>
V max(V a, V b) { return a > b ? a : b; }
inline float dot(float2 a, float2 b) { return a.x * b.x + a.y * b.y; }
inline float dot(float3 a, float3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float dot(float4 a, float4 b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
template <typename V>
float length(V v) { return std::sqrt(dot(v, v)); }
template <typename V>
V normalize(V v) { return v / length(v); }
inline float3 cross(float3 a, float3 b) { return a.yzx * b.zxy - a.zxy * b.yzx; }

}

template <typename V>
V simd_min(V a, V b) { return simd::min(a, b); }
template <typename V>
V simd_max(V a, V b) { return simd::max(a, b); }
inline float simd_reduce_min(simd::float3 v) { return __builtin_reduce_min(v); }
inline float simd_reduce_max(simd::float3 v) { return __builtin_reduce_max(v); }
