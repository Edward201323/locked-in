#pragma once
#include <cmath>
#include <cstdint>
namespace simd {
typedef float float2 __attribute__((ext_vector_type(2)));
typedef float float3 __attribute__((ext_vector_type(3)));
typedef float float4 __attribute__((ext_vector_type(4)));
typedef uint32_t uint2 __attribute__((ext_vector_type(2)));
typedef uint32_t uint3 __attribute__((ext_vector_type(3)));
typedef uint32_t uint4 __attribute__((ext_vector_type(4)));
#define SO_EACH(V) \
inline V floor(V v) { return __builtin_elementwise_floor(v); } \
inline V fabs(V v) { return __builtin_elementwise_abs(v); } \
inline V abs(V v) { return __builtin_elementwise_abs(v); } \
inline V min(V a, V b) { return __builtin_elementwise_min(a, b); } \
inline V max(V a, V b) { return __builtin_elementwise_max(a, b); } \
inline V clamp(V v, V least, V most) { return min(max(v, least), most); }
SO_EACH(float2) SO_EACH(float3) SO_EACH(float4)
inline float dot(float2 a, float2 b) { return a.x * b.x + a.y * b.y; }
inline float dot(float3 a, float3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float dot(float4 a, float4 b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
template <class V> inline float length(V v) { return std::sqrt(dot(v, v)); }
template <class V> inline V normalize(V v) { return v / length(v); }
template <class V> inline V reflect(V v, V normal) { return v - 2 * dot(v, normal) * normal; }
template <class V> inline float reduce_min(V v) { return __builtin_reduce_min(v); }
template <class V> inline bool all(V v) { return __builtin_reduce_and(v) < 0; }
template <class V> inline bool any(V v) { return __builtin_reduce_or(v) < 0; }
inline float3 cross(float3 a, float3 b) { return a.yzx * b.zxy - a.zxy * b.yzx; }
inline float4 make_float4(float3 xyz, float w) { return {xyz.x, xyz.y, xyz.z, w}; }
}
using simd_float2 = simd::float2; using simd_float3 = simd::float3; using simd_float4 = simd::float4;
template <class V> inline V simd_min(V a, V b) { return simd::min(a, b); }
template <class V> inline V simd_max(V a, V b) { return simd::max(a, b); }
inline float simd_reduce_min(simd::float3 v) { return __builtin_reduce_min(v); }
inline float simd_reduce_max(simd::float3 v) { return __builtin_reduce_max(v); }
