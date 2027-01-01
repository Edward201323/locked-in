#pragma once

#include "metal_compat.h"
#include "scene_types.h"

namespace pathtracer {

inline float srgbEncoded(float linear) {
    return linear > 0.0031308f ? 1.055f * pow(linear, 1.0f / 2.4f) - 0.055f : 12.92f * linear;
}

inline float shareOfWhite(float light) {
    const float kExposure = 1.12f;
    const float kContrast = 1.45f;
    const float kLightAtHalfBrightness = 0.60f;
    const float exposed = pow(max(light * kExposure, 0.0f), kContrast);
    return exposed / (exposed + kLightAtHalfBrightness);
}

inline float filmBrightnessOf(float light) { return srgbEncoded(shareOfWhite(light)); }

inline float3 filmBrightnessPerChannel(float3 light) {
    return vec3(filmBrightnessOf(light.x), filmBrightnessOf(light.y), filmBrightnessOf(light.z));
}

inline float filmSlopeOutOf255(float light) {
    const float step = max(light * 0.01f, 1e-4f);
    return (filmBrightnessOf(light + step) - filmBrightnessOf(light)) / step * 255.0f;
}

inline float noiseOnFilmOutOf255(float noise, float light, float times) {
    if (times == 1.0f) return noise * filmSlopeOutOf255(light);
    return noise * filmSlopeOutOf255(light * times) * times;
}

inline float squaredNoiseOnFilmOutOf255(float variance, float light, float times) {
    if (times == 1.0f) return variance * square(filmSlopeOutOf255(light));
    return variance * square(filmSlopeOutOf255(light * times) * times);
}

struct RandomBits {
    uint a, b, c;
};

inline RandomBits randomBitsAt(uint x, uint y, uint number) {
    uint a = x * 1664525u + 1013904223u;
    uint b = y * 1013904223u + 1013904223u;
    uint c = number * 2654435761u + 1013904223u;
    a += b * c;
    b += c * a;
    c += a * b;
    a ^= a >> 16;
    b ^= b >> 16;
    c ^= c >> 16;
    a += b * c;
    b += c * a;
    c += a * b;
    return {a, b, c};
}

inline float3 filmGrainAt(uint x, uint y) {
    const RandomBits bits = randomBitsAt(x, y, 7u);
    const float3 fromHighBits = vec3(float(bits.a >> 16), float(bits.b >> 16), float(bits.c >> 16));
    const float3 fromLowBits = vec3(float(bits.a & 65535u), float(bits.b & 65535u), float(bits.c & 65535u));
    return (fromHighBits + fromLowBits) / 65536.0f - 1.0f;
}

inline float bellCurveOf(uint bits) {
    const float distance = sqrt(-2.0f * log((float(bits >> 16) + 0.5f) / 65536.0f));
    return distance * cos(2.0f * kPi * float(bits & 65535u) / 65536.0f);
}

inline float seenBySensor(float light, uint bits, float electronsPerWhite, float ownElectrons, float shareOfNoiseLeft) {
    const float electrons = shareOfWhite(light) * electronsPerWhite;
    const float noise = sqrt(electrons + ownElectrons * ownElectrons) * shareOfNoiseLeft * bellCurveOf(bits);
    return srgbEncoded(max(electrons + noise, 0.0f) / electronsPerWhite);
}

inline float3 seenBySensor(float3 light, uint x, uint y, int width, METAL_CONSTANT const Sensor& sensor) {
    const float electronsPerWhite = sensor.electronsAtWhite / max(sensor.gain * sensor.exposure, 1.0f);
    const float sensorPixelsPerPixel = sensor.pixelsAcross / float(width);
    const float finer = min(sensorPixelsPerPixel, 1.0f);
    const float shareOfNoiseLeft = 1.0f / max(sensorPixelsPerPixel, 1.0f);
    const RandomBits bits = randomBitsAt(uint((float(x) + 0.5f) * finer), uint((float(y) + 0.5f) * finer), sensor.noiseNumber);
    return vec3(seenBySensor(light.x, bits.a, electronsPerWhite, sensor.ownElectrons, shareOfNoiseLeft),
                seenBySensor(light.y, bits.b, electronsPerWhite, sensor.ownElectrons, shareOfNoiseLeft),
                seenBySensor(light.z, bits.c, electronsPerWhite, sensor.ownElectrons, shareOfNoiseLeft));
}

inline float cornerDarkening(float fromMiddleX, float fromMiddleY) {
    const float kCornerDarkening = 0.16f;
    return square(1.0f + kCornerDarkening * (fromMiddleX * fromMiddleX + fromMiddleY * fromMiddleY));
}

inline float3 withGlowAndDarkCorners(float3 light, float3 bloom, float times, uint x, uint y, int width, int height) {
    const float kBloomShare = 0.025f;
    light = mix(light, bloom, kBloomShare) * times;
    const float fromMiddleX = ((float(x) + 0.5f) / float(width) - 0.5f) * float(width) / float(height);
    const float fromMiddleY = (float(y) + 0.5f) / float(height) - 0.5f;
    return light / cornerDarkening(fromMiddleX, fromMiddleY);
}

inline float3 onFilm(float3 light, uint x, uint y, int height) {
    const float3 random = filmGrainAt(x, uint(height) - 1u - y);
    const float3 grain = vec3(random.x) * 0.8f + random.yzx * 0.45f;
    return filmBrightnessPerChannel(light) * 255.0f + grain * 0.9f;
}

inline float3 developPixel(float3 light, float3 bloom, uint x, uint y, int width, int height) {
    return onFilm(withGlowAndDarkCorners(light, bloom, 1.0f, x, y, width, height), x, y, height);
}

inline float3 developPixelOfSensor(float3 light, float3 bloom, uint x, uint y, int width, int height, METAL_CONSTANT const Sensor& sensor) {
    const float3 exposed = withGlowAndDarkCorners(light, bloom, sensor.exposure, x, y, width, height);
    return sensor.electronsAtWhite > 0.0f ? seenBySensor(exposed, x, y, width, sensor) * 255.0f : onFilm(exposed, x, y, height);
}

inline bool changesPicture(METAL_CONSTANT const Sensor& sensor) { return sensor.exposure != 1.0f || sensor.electronsAtWhite > 0.0f; }

}
