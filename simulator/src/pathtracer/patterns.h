#pragma once

#include "metal_compat.h"

// The patterns in materials. This is C++, Metal and, for Studio, GLSL at once (CMakeLists.txt puts it into the program
// for both), so it may only use what all three have.

namespace pathtracer {

inline float randomFromPoint(float3 p) {
    float3 q = fract(p * 0.1031f);
    q += dot(q, q.zyx + 31.32f);
    return fract((q.x + q.y) * q.z);
}

inline float blotchesAtLevel(float2 whole, float2 part, float level) {
    const float below = mix(randomFromPoint(vec3(whole.x, whole.y, level)),
                            randomFromPoint(vec3(whole.x + 1.0f, whole.y, level)), part.x);
    const float above = mix(randomFromPoint(vec3(whole.x, whole.y + 1.0f, level)),
                            randomFromPoint(vec3(whole.x + 1.0f, whole.y + 1.0f, level)), part.x);
    return mix(below, above, part.y);
}

// From -1 to 1, with about one blotch in each unit cube.
inline float smoothBlotches(float3 p) {
    const float3 whole = floor(p);
    float3 part = p - whole;
    part = part * part * (3.0f - 2.0f * part);
    return mix(blotchesAtLevel(whole.xy, part.xy, whole.z), blotchesAtLevel(whole.xy, part.xy, whole.z + 1.0f), part.z) *
               2.0f - 1.0f;
}

// How much is left to see of something of that size.
inline float seenInPixel(float pixelMetres, float sizeMetres) {
    return 1.0f - smoothstep(0.35f, 0.9f, pixelMetres / sizeMetres);
}

// Two ways across the pattern, then along it.
inline float3 inAxesOfPattern(float3 inPartMetres, float3 along) {
    return vec3(dot(inPartMetres, along.zxy), dot(inPartMetres, along.yzx), dot(inPartMetres, along));
}

// The scratches of brushed metal: how far the surface leans over at a point, as a share of the most.
inline float leanOfScratches(float3 at, float pixelMetres) {
    const float kFineMetres = 0.0003f;
    const float kCoarseMetres = 0.0012f;
    return 0.6f * smoothBlotches(at / vec3(kFineMetres, kFineMetres, 100.0f * kFineMetres)) *
               seenInPixel(pixelMetres, kFineMetres) +
           0.4f * smoothBlotches(at / vec3(kCoarseMetres, kCoarseMetres, 60.0f * kCoarseMetres)) *
               seenInPixel(pixelMetres, kCoarseMetres);
}

}
