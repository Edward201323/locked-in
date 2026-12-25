#pragma once

#include "random.h"
#include "scene_types.h"

namespace pathtracer {

struct ClothPoint {
    float probabilityDensity;
    float brightnessOverAverage;
};

inline ClothPoint clothPointAt(METAL_CONSTANT const Softbox& box, float u, float v) {
    const float spot = exp(-0.5f * (u * u + v * v) / square(box.spread)) / (2.0f * kPi * square(box.spread));
    const float even = (1.0f - box.lamp) * 0.25f;
    ClothPoint point;
    point.probabilityDensity = even + box.lamp * spot;
    point.brightnessOverAverage = 4.0f * (even + box.lamp * spot / box.spotInside);
    return point;
}

inline float quarterAreaOf(METAL_CONSTANT const Softbox& box) { return length(box.across) * length(box.up); }

struct LampLight {
    float3 radiance;
    float3 toward;
    float distance;
    float chance;
};

inline LampLight noLampLight(float3 toward, float distance) {
    LampLight light;
    light.radiance = vec3(0.0f);
    light.toward = toward;
    light.distance = distance;
    light.chance = 0.0f;
    return light;
}

inline float2 randomPointOnCloth(METAL_CONSTANT const Softbox& box, METAL_THREAD Random& random) {
    float2 pair = nextRandomPair(random);
    if (chooseAndReuse(pair, box.lamp)) {
        const float r = box.spread * sqrt(-2.0f * log(max(1.0f - pair.x, 1e-12f)));
        return vec2(r * cos(2.0f * kPi * pair.y), r * sin(2.0f * kPi * pair.y));
    }
    return vec2(2.0f * pair.x - 1.0f, 2.0f * pair.y - 1.0f);
}

inline LampLight softboxSample(METAL_CONSTANT const Softbox& box, float3 from, METAL_THREAD Random& random) {
    const float2 onCloth = randomPointOnCloth(box, random);
    const float u = onCloth.x;
    const float v = onCloth.y;
    LampLight light = noLampLight(box.front, 0.0f);
    if (max(abs(u), abs(v)) > 1.0f) return light;
    const float3 toLamp = box.centre + box.across * u + box.up * v - from;
    const float distance2 = dot(toLamp, toLamp);
    light.distance = sqrt(distance2);
    light.toward = toLamp / light.distance;
    const float facing = -dot(light.toward, box.front);
    if (facing <= 0.0f) return light;
    const ClothPoint point = clothPointAt(box, u, v);
    light.radiance = box.radiance * point.brightnessOverAverage;
    light.chance = point.probabilityDensity / quarterAreaOf(box) * distance2 / facing;
    return light;
}

inline LampLight softboxSeen(METAL_CONSTANT const Softbox& box, Ray ray) {
    LampLight light = noLampLight(ray.direction, kFar);
    const float facing = -dot(ray.direction, box.front);
    if (facing <= 1e-6f) return light;
    const float distance = dot(ray.origin - box.centre, box.front) / facing;
    if (distance <= 0.0f) return light;
    const float3 fromCentre = ray.origin + ray.direction * distance - box.centre;
    const float u = dot(fromCentre, box.across) / dot(box.across, box.across);
    const float v = dot(fromCentre, box.up) / dot(box.up, box.up);
    if (max(abs(u), abs(v)) > 1.0f) return light;
    const ClothPoint point = clothPointAt(box, u, v);
    light.radiance = box.radiance * point.brightnessOverAverage;
    light.distance = distance;
    light.chance = point.probabilityDensity / quarterAreaOf(box) * distance * distance / facing;
    return light;
}

inline float estimatedLight(METAL_CONSTANT const Softbox& box, float3 from, float3 normal) {
    const float kSmallestCosine = 0.05f;
    const float3 toLamp = box.centre - from;
    const float distance2 = dot(toLamp, toLamp);
    const float distance = sqrt(distance2);
    return luminance(box.radiance) * length(box.across) * length(box.up) / distance2 *
           max(dot(toLamp, normal) / distance, kSmallestCosine) * max(-dot(toLamp, box.front) / distance, kSmallestCosine);
}

struct LampChoice {
    float probability[kMostBoxes];
    int first, end;
};

inline LampChoice chooseAllLamps(METAL_CONSTANT const Room& room) {
    LampChoice choice;
    choice.first = 0;
    choice.end = room.boxCount;
    for (int i = 0; i < kMostBoxes; ++i) choice.probability[i] = i < room.boxCount ? 1.0f : 0.0f;
    return choice;
}

inline LampChoice chooseOneLamp(METAL_CONSTANT const Room& room, float3 from, float3 normal,
                                METAL_THREAD Random& random) {
    LampChoice choice = chooseAllLamps(room);
    if (room.boxCount == 0) return choice;
    float sum = 0.0f;
    for (int i = 0; i < room.boxCount; ++i) {
        choice.probability[i] = estimatedLight(room.boxes[i], from, normal);
        sum += choice.probability[i];
    }
    float remaining = nextRandom(random) * sum;
    int chosen = 0;
    while (chosen + 1 < room.boxCount && remaining >= choice.probability[chosen]) {
        remaining -= choice.probability[chosen];
        ++chosen;
    }
    choice.first = chosen;
    choice.end = chosen + 1;
    for (int i = 0; i < room.boxCount; ++i) choice.probability[i] /= sum;
    return choice;
}

inline float3 domeRadianceToward(METAL_CONSTANT const Room& room, float3 direction) {
    return room.domeColor * (room.domeLevel + room.domeRise * max(direction.z, 0.0f));
}

inline float powerHeuristic(float ownDensity, float otherDensity) {
    const float own2 = ownDensity * ownDensity;
    const float other2 = otherDensity * otherDensity;
    return own2 > 0.0f ? own2 / (own2 + other2) : 0.0f;
}

}
