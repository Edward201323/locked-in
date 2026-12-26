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

// Two ways across the grain, then along it.
inline float3 inAxesOfPattern(float3 inPartMetres, float3 along) {
    return vec3(dot(inPartMetres, along.zxy), dot(inPartMetres, along.yzx), dot(inPartMetres, along));
}

// The yearly rings of a tree, whose middle runs a little aslant beside the part, and its fibres.
inline float3 woodColor(float3 color, float3 at, float pixelMetres) {
    const float kRingMetres = 0.0040f;
    const float kFibreMetres = 0.0005f;
    const float kAverageLateWood = 0.20f;
    const float3 kEarlyWoodTint = vec3(1.12f, 1.14f, 1.16f);
    const float3 kLateWoodTint = vec3(0.58f, 0.46f, 0.37f);
    const float2 fromMiddleOfTree = vec2(at.x + 0.034f - 0.10f * at.z, at.y - 0.052f + 0.06f * at.z);
    const float bend = 0.0032f * smoothBlotches(at / vec3(0.028f, 0.028f, 0.09f)) +
                       0.0007f * smoothBlotches(at / vec3(0.006f, 0.006f, 0.05f));
    const float years = (length(fromMiddleOfTree) + bend) / kRingMetres;
    const float rings = years + 0.35f * sin(1.1f * years) + 0.15f * sin(2.7f * years);
    const float ring = floor(rings);
    const float inRing = rings - ring;
    const float darkness = 0.25f + 0.75f * randomFromPoint(vec3(ring, 7.0f, 3.0f));
    const float lateWood = darkness * smoothstep(0.35f, 0.88f, inRing) * (1.0f - smoothstep(0.88f, 1.0f, inRing));
    const float fibres = smoothBlotches(at / vec3(kFibreMetres, kFibreMetres, 40.0f * kFibreMetres));
    return color * mix(kEarlyWoodTint, kLateWoodTint,
                       mix(kAverageLateWood, lateWood, seenInPixel(pixelMetres, kRingMetres))) *
           (0.96f + 0.04f * fibres * seenInPixel(pixelMetres, kFibreMetres));
}

// The scratches of brushed metal: how far the surface leans over at a point, as a share of the most.
inline float leanOfScratches(float3 at, float pixelMetres) {
    const float kFineMetres = 0.0004f;
    const float kCoarseMetres = 0.0010f;
    const float kLengthMetres = 0.09f;
    return 0.6f * smoothBlotches(at / vec3(kFineMetres, kFineMetres, kLengthMetres)) *
               seenInPixel(pixelMetres, kFineMetres) +
           0.4f * smoothBlotches(at / vec3(kCoarseMetres, kCoarseMetres, kLengthMetres)) *
               seenInPixel(pixelMetres, kCoarseMetres);
}

// At right angles to the scratches, at their ends, there is nothing of them.
inline float3 normalOnScratches(float3 normal, float3 along, float lean) {
    return normalize(normal + cross(normal, along) * (0.035f * lean));
}

inline float brightnessOfScratches(float3 normal, float3 along, float lean) {
    return 1.0f + 0.17f * lean * length(cross(normal, along));
}

}
