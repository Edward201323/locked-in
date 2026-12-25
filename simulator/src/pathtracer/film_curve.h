#pragma once

#include "metal_compat.h"

namespace pathtracer {

SHARED_CONSTANT uint kNearCellsPerFarCell = 4u;

inline float srgbEncoded(float linear) {
    return linear > 0.0031308f ? 1.055f * pow(linear, 1.0f / 2.4f) - 0.055f : 12.92f * linear;
}

inline float filmBrightnessOf(float light) {
    const float kExposure = 1.12f;
    const float kContrast = 1.45f;
    const float kLightAtHalfBrightness = 0.60f;
    const float exposed = pow(max(light * kExposure, 0.0f), kContrast);
    return srgbEncoded(exposed / (exposed + kLightAtHalfBrightness));
}

inline float3 filmBrightnessPerChannel(float3 light) {
    return vec3(filmBrightnessOf(light.x), filmBrightnessOf(light.y), filmBrightnessOf(light.z));
}

inline float filmSlopeOutOf255(float light) {
    const float step = max(light * 0.01f, 1e-4f);
    return (filmBrightnessOf(light + step) - filmBrightnessOf(light)) / step * 255.0f;
}

inline float3 filmGrainAt(uint x, uint y) {
    uint a = x * 1664525u + 1013904223u;
    uint b = y * 1013904223u + 1013904223u;
    uint c = 7u * 2654435761u + 1013904223u;
    a += b * c;
    b += c * a;
    c += a * b;
    a ^= a >> 16;
    b ^= b >> 16;
    c ^= c >> 16;
    a += b * c;
    b += c * a;
    c += a * b;
    const float3 fromHighBits = vec3(float(a >> 16), float(b >> 16), float(c >> 16));
    const float3 fromLowBits = vec3(float(a & 65535u), float(b & 65535u), float(c & 65535u));
    return (fromHighBits + fromLowBits) / 65536.0f - 1.0f;
}

inline float3 developPixel(float3 light, float3 bloom, uint x, uint y, int width, int height) {
    const float kBloomShare = 0.025f;
    const float kCornerDarkening = 0.16f;
    light = mix(light, bloom, kBloomShare);
    const float fromMiddleX = ((float(x) + 0.5f) / float(width) - 0.5f) * float(width) / float(height);
    const float fromMiddleY = (float(y) + 0.5f) / float(height) - 0.5f;
    light /= square(1.0f + kCornerDarkening * (fromMiddleX * fromMiddleX + fromMiddleY * fromMiddleY));
    const float3 random = filmGrainAt(x, uint(height) - 1u - y);
    const float3 grain = vec3(random.x) * 0.8f + random.yzx * 0.45f;
    return filmBrightnessPerChannel(light) * 255.0f + grain * 0.9f;
}

}
