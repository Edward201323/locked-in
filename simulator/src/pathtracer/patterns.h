#pragma once

#include "metal_compat.h"

namespace pathtracer {

inline float randomFromPoint(float3 p) {
    float3 q = fract(p * 0.1031f);
    q += dot(q, q.zyx + 31.32f);
    return fract((q.x + q.y) * q.z);
}

inline float valueNoiseAtLevel(float2 whole, float2 part, float level) {
    const float below = mix(randomFromPoint(vec3(whole.x, whole.y, level)),
                            randomFromPoint(vec3(whole.x + 1.0f, whole.y, level)), part.x);
    const float above = mix(randomFromPoint(vec3(whole.x, whole.y + 1.0f, level)),
                            randomFromPoint(vec3(whole.x + 1.0f, whole.y + 1.0f, level)), part.x);
    return mix(below, above, part.y);
}

inline float signedValueNoise(float3 p) {
    const float3 whole = floor(p);
    float3 part = p - whole;
    part = part * part * (3.0f - 2.0f * part);
    return mix(valueNoiseAtLevel(whole.xy, part.xy, whole.z), valueNoiseAtLevel(whole.xy, part.xy, whole.z + 1.0f), part.z) *
               2.0f - 1.0f;
}

inline float metresToPlane(float along) {
    const float kSpacingMetres = 0.1f;
    return abs(fract(along / kSpacingMetres - 0.5f) - 0.5f) * kSpacingMetres;
}

inline float halfWidthOnPlane(float alongNormal, float halfLineMetres) {
    const float kLiesInPlane = 0.001f;
    const float lean = 1.0f - alongNormal * alongNormal;
    return lean < kLiesInPlane ? 0.0f : halfLineMetres * sqrt(lean);
}

inline float shareOfPixelInLine(float toLine, float halfLine, float pixelMetres) {
    return halfLine == 0.0f ? 0.0f
                            : (clamp(toLine + 0.5f * pixelMetres, -halfLine, halfLine) -
                               clamp(toLine - 0.5f * pixelMetres, -halfLine, halfLine)) / pixelMetres;
}

inline float shareOfPixelInGrid(float3 fromCrossing, float3 normal, float halfLineMetres, float3 pixelMetres) {
    const float x = shareOfPixelInLine(metresToPlane(fromCrossing.x), halfWidthOnPlane(normal.x, halfLineMetres), pixelMetres.x);
    const float y = shareOfPixelInLine(metresToPlane(fromCrossing.y), halfWidthOnPlane(normal.y, halfLineMetres), pixelMetres.y);
    const float z = shareOfPixelInLine(metresToPlane(fromCrossing.z), halfWidthOnPlane(normal.z, halfLineMetres), pixelMetres.z);
    return max(x, max(y, z));
}

inline bool isDarkUnderGrid(float3 color) {
    return dot(color, vec3(0.2126f, 0.7152f, 0.0722f)) < 0.2f;
}

inline float3 gridInkOn(bool isDark) {
    return isDark ? vec3(0.46f, 0.47f, 0.47f) : vec3(0.05f, 0.05f, 0.05f);
}

inline float gridStrengthOn(bool isDark) {
    return isDark ? 0.42f : 0.85f;
}

inline float halfOfGridLineOn(bool isDark) {
    return isDark ? 0.00035f : 0.0005f;
}

inline float visibleShareOfDetail(float pixelMetres, float sizeMetres) {
    return 1.0f - smoothstep(0.35f, 0.9f, pixelMetres / sizeMetres);
}

inline float leanOfArmsPrintLines() { return 0.50f; }

inline float leanOfThingsPrintLines() { return 0.25f; }

inline float3 inAxesWithZAlongPattern(float3 inPartMetres, float3 along) {
    return vec3(dot(inPartMetres, along.zxy), dot(inPartMetres, along.yzx), dot(inPartMetres, along));
}

inline float3 woodColor(float3 color, float3 at, float pixelMetres) {
    const float kRingMetres = 0.0040f;
    const float kFibreMetres = 0.0005f;
    const float kAverageLateWood = 0.20f;
    const float3 kEarlyWoodTint = vec3(1.12f, 1.14f, 1.16f);
    const float3 kLateWoodTint = vec3(0.58f, 0.46f, 0.37f);
    const float2 fromMiddleOfTree = vec2(at.x + 0.034f - 0.10f * at.z, at.y - 0.052f + 0.06f * at.z);
    const float bend = 0.0032f * signedValueNoise(at / vec3(0.028f, 0.028f, 0.09f)) +
                       0.0007f * signedValueNoise(at / vec3(0.006f, 0.006f, 0.05f));
    const float years = (length(fromMiddleOfTree) + bend) / kRingMetres;
    const float rings = years + 0.35f * sin(1.1f * years) + 0.15f * sin(2.7f * years);
    const float ring = floor(rings);
    const float inRing = rings - ring;
    const float darkness = 0.25f + 0.75f * randomFromPoint(vec3(ring, 7.0f, 3.0f));
    const float lateWood = darkness * smoothstep(0.35f, 0.88f, inRing) * (1.0f - smoothstep(0.88f, 1.0f, inRing));
    const float fibres = signedValueNoise(at / vec3(kFibreMetres, kFibreMetres, 40.0f * kFibreMetres));
    return color * mix(kEarlyWoodTint, kLateWoodTint,
                       mix(kAverageLateWood, lateWood, visibleShareOfDetail(pixelMetres, kRingMetres))) *
           (0.96f + 0.04f * fibres * visibleShareOfDetail(pixelMetres, kFibreMetres));
}

inline float3 sharpenedWoodColor(float3 color, float3 at, float pixelMetres) {
    const float kFibreMetres = 0.00011f, kBundleMetres = 0.0005f, kRingMetres = 0.0016f;
    const float kPoreMetres = 0.00016f, kPoreLengthMetres = 0.0021f;
    const float fibres = signedValueNoise(at / vec3(kFibreMetres, kFibreMetres, 30.0f * kFibreMetres)) * visibleShareOfDetail(pixelMetres, 2.0f * kFibreMetres);
    const float bundles = signedValueNoise(at / vec3(kBundleMetres, kBundleMetres, 14.0f * kBundleMetres)) * visibleShareOfDetail(pixelMetres, 2.0f * kBundleMetres);
    const float rings = sin(6.2832f * (at.x + 0.25f * at.y) / kRingMetres + 1.3f * bundles) * visibleShareOfDetail(pixelMetres, kRingMetres);
    const float pores = smoothstep(0.45f, 0.75f, signedValueNoise(at / vec3(kPoreMetres, kPoreMetres, kPoreLengthMetres) + vec3(31.0f, 17.0f, 5.0f))) * visibleShareOfDetail(pixelMetres, 2.0f * kPoreMetres);
    const float3 kDarkTint = vec3(0.80f, 0.70f, 0.60f);
    return color * mix(vec3(1.0f), kDarkTint, clamp(0.30f + 0.22f * rings + 0.22f * bundles + 0.8f * pores, 0.0f, 1.0f)) * (1.03f + 0.10f * fibres);
}

inline float3 oakColor(float3 color, float3 at, float pixelMetres) {
    const float kStaveMetres = 0.10f;
    const float kRingMetres = 0.0034f;
    const float kPoreMetres = 0.0005f;
    const float kThinnestRingMetres = 0.6f * kRingMetres;
    const float kAverageSpringWood = 0.35f, kAveragePores = 0.16f;
    const float3 kSpringWoodTint = vec3(0.89f, 0.86f, 0.82f);
    const float3 kSummerWoodTint = vec3(1.060f, 1.076f, 1.097f);
    const float2 stave = floor(at.xy / kStaveMetres + 0.5f);
    const float2 inStave = at.xy - stave * kStaveMetres;
    const float chance = randomFromPoint(vec3(stave.x, stave.y, 5.0f)), other = randomFromPoint(vec3(stave.x, stave.y, 11.0f));
    const float third = randomFromPoint(vec3(stave.x, stave.y, 23.0f));
    const float3 inTree = vec3(inStave.x, inStave.y, at.z + 3.0f * chance);

    const float aslant = (0.012f + 0.03f * chance) * at.z;
    const float2 fromMiddleOfTree = vec2(inStave.x - 0.045f - 0.05f * chance - 0.5f * aslant,
                                         inStave.y + (third < 0.5f ? -1.0f : 1.0f) * (0.03f + 0.13f * other) + aslant);
    const float bend = 0.0034f * signedValueNoise(inTree / vec3(0.05f, 0.05f, 0.30f)) +
                       0.0008f * signedValueNoise(inTree / vec3(0.010f, 0.010f, 0.08f));
    const float years = (length(fromMiddleOfTree) + bend) / kRingMetres;
    const float rings = years + 0.45f * sin(0.9f * years) + 0.2f * sin(2.3f * years);
    const float ring = floor(rings);
    const float inRing = rings - ring;
    const float strength = 0.35f + 1.3f * randomFromPoint(vec3(ring, 7.0f, 3.0f + stave.x + 5.0f * stave.y));
    const float springWood = strength * smoothstep(0.0f, 0.18f, inRing) * (1.0f - smoothstep(0.18f, 0.55f, inRing));

    const float strokes = signedValueNoise(inTree / vec3(kPoreMetres, kPoreMetres, 0.012f));
    const float pores = smoothstep(0.10f, 0.60f, strokes) * (0.30f + 0.70f * springWood);
    const float clouds = signedValueNoise(inTree / vec3(0.035f, 0.035f, 0.40f));
    const float tone = 1.0f + 0.12f * (third - 0.5f) + 0.03f * clouds;
    const float3 warmth = vec3(1.0f + 0.01f * (other - 0.5f), 1.0f, 1.0f - 0.03f * (other - 0.5f));
    return color * warmth * tone *
           mix(kSummerWoodTint, kSpringWoodTint,
               mix(kAverageSpringWood, springWood, visibleShareOfDetail(pixelMetres, kThinnestRingMetres))) *
           (1.0f + 0.22f * kAveragePores - 0.22f * mix(kAveragePores, pores, visibleShareOfDetail(pixelMetres, kPoreMetres)));
}

inline float3 cableColor(float acrossMetres) {
    const float kHalfOfMiddleWireMetres = 0.00065f;
    if (acrossMetres < -kHalfOfMiddleWireMetres) return vec3(0.42f, 0.018f, 0.014f);
    return acrossMetres < kHalfOfMiddleWireMetres ? vec3(0.62f, 0.61f, 0.58f) : vec3(0.012f, 0.012f, 0.013f);
}

inline float paperReflects() { return 0.88f; }

inline float reflectedOfShownGrey(float grey) {
    return grey <= 0.04045f ? grey / 12.92f : pow((grey + 0.055f) / 1.055f, 2.4f);
}

inline float2 cellsOfPaper(float3 onPad) {
    const float kCellsPerMetre = 20000.0f;
    return vec2((onPad.x + 0.074f) * kCellsPerMetre, (0.105f - onPad.y) * kCellsPerMetre);
}

inline float graphiteOnPaper(float reflected) {
    return smoothstep(0.10f, 0.75f, 1.0f - reflected / paperReflects());
}
inline float roughnessWithGraphite(float roughness, float graphite) { return mix(roughness, 0.55f, graphite); }
inline float mirroredWithGraphite(float graphite) { return mix(0.04f, 0.06f, graphite); }

inline float brightnessOfSheetEdges(float3 onPad, float pixelMetres) {
    const float kSheetMetres = 0.00011f, kBundleMetres = 0.0009f, kLengthMetres = 0.03f, kWavesMetres = 0.022f, kGapMetres = 0.005f, kFibreMetres = 0.00007f;
    const float kAverageOfGaps = 0.022f;
    const float around = onPad.x + onPad.y;
    const float sheets = onPad.z / kSheetMetres + 0.7f * signedValueNoise(vec3(around / kWavesMetres, 5.0f, onPad.z / (1.5f * kBundleMetres)));
    const float sheet = floor(sheets);
    const float tone = randomFromPoint(vec3(sheet, 3.0f, 1.0f)) - 0.5f;
    const float gap = smoothstep(0.26f, 0.48f, abs(sheets - sheet - 0.5f)) * smoothstep(-0.1f, 0.5f, signedValueNoise(vec3(around / kGapMetres, 1.7f * sheet, 4.0f)));
    const float fibres = signedValueNoise(vec3(around / kFibreMetres, 2.0f, onPad.z / kFibreMetres));
    return 0.90f - kAverageOfGaps + (0.11f * tone - 0.20f * gap + kAverageOfGaps) * visibleShareOfDetail(pixelMetres, 2.0f * kSheetMetres) +
           0.03f * fibres * visibleShareOfDetail(pixelMetres, 2.0f * kFibreMetres) +
           0.035f * signedValueNoise(vec3(around / kLengthMetres, 9.0f, onPad.z / kBundleMetres)) * visibleShareOfDetail(pixelMetres, 2.0f * kBundleMetres);
}

inline float leanOfScratches(float3 at, float pixelMetres) {
    const float kFineMetres = 0.0004f;
    const float kCoarseMetres = 0.0010f;
    const float kLengthMetres = 0.09f;
    return 0.6f * signedValueNoise(at / vec3(kFineMetres, kFineMetres, kLengthMetres)) *
               visibleShareOfDetail(pixelMetres, kFineMetres) +
           0.4f * signedValueNoise(at / vec3(kCoarseMetres, kCoarseMetres, kLengthMetres)) *
               visibleShareOfDetail(pixelMetres, kCoarseMetres);
}

inline float3 normalOnScratches(float3 normal, float3 along, float lean) {
    return normalize(normal + cross(normal, along) * (0.035f * lean));
}

inline float brightnessOfScratches(float3 normal, float3 along, float lean) {
    return 1.0f + 0.17f * lean * length(cross(normal, along));
}

}
