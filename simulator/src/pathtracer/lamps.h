#pragma once

#include "random.h"
#include "scene_types.h"

namespace pathtracer {

struct ClothPoint {
    float probabilityDensity;
    float brightnessOverAverage;
};

inline ClothPoint clothPointAt(METAL_CONSTANT const Softbox& softbox, float u, float v) {
    const float kAreaInUv = 4.0f;
    ClothPoint point;
    if (softbox.isRound > 0.0f) {
        const bool isOnDisc = u * u + v * v <= 1.0f;
        point.probabilityDensity = isOnDisc ? 1.0f / kPi : 0.0f;
        point.brightnessOverAverage = isOnDisc ? kAreaInUv / kPi : 0.0f;
        return point;
    }
    const float spotDensity = exp(-0.5f * (u * u + v * v) / square(softbox.spotSigmaOverHalfSize)) /
                              (2.0f * kPi * square(softbox.spotSigmaOverHalfSize));
    const float evenDensity = (1.0f - softbox.spotShareOfPower) * (1.0f / kAreaInUv);
    point.probabilityDensity = evenDensity + softbox.spotShareOfPower * spotDensity;
    point.brightnessOverAverage =
        kAreaInUv * (evenDensity + softbox.spotShareOfPower * spotDensity / softbox.shareOfSpotOnCloth);
    return point;
}

inline float quarterAreaOf(METAL_CONSTANT const Softbox& softbox) {
    return length(softbox.halfAcross) * length(softbox.halfUp);
}

inline float lampWidthForShadowEdgesMetres(METAL_CONSTANT const Softbox& softbox) {
    if (softbox.isRound > 0.0f) return 0.5f * sqrt(quarterAreaOf(softbox));
    const float share = softbox.spotShareOfPower;
    return sqrt(quarterAreaOf(softbox) / (share / square(softbox.spotSigmaOverHalfSize) + (1.0f - share) * 3.0f));
}

struct LampLight {
    float3 radiance;
    float3 direction;
    float distance;
    float probabilityDensity;
};

inline LampLight noLampLight(float3 direction, float distance) {
    LampLight light;
    light.radiance = vec3(0.0f);
    light.direction = direction;
    light.distance = distance;
    light.probabilityDensity = 0.0f;
    return light;
}

inline LampLight sampleSoftbox(METAL_CONSTANT const Softbox& softbox, float3 from, METAL_THREAD Random& random) {
    float2 pair = nextRandomPair(random);
    float u, v;
    if (softbox.isRound > 0.0f) {
        const float r = sqrt(pair.x);
        u = r * cos(2.0f * kPi * pair.y);
        v = r * sin(2.0f * kPi * pair.y);
    } else if (chooseAndReuse(pair, softbox.spotShareOfPower)) {
        const float r = softbox.spotSigmaOverHalfSize * sqrt(-2.0f * log(max(1.0f - pair.x, 1e-12f)));
        u = r * cos(2.0f * kPi * pair.y);
        v = r * sin(2.0f * kPi * pair.y);
    } else {
        u = 2.0f * pair.x - 1.0f;
        v = 2.0f * pair.y - 1.0f;
    }
    LampLight light = noLampLight(softbox.front, 0.0f);
    if (max(abs(u), abs(v)) > 1.0f) return light;
    const float3 toLamp = softbox.centre + softbox.halfAcross * u + softbox.halfUp * v - from;
    const float distance2 = dot(toLamp, toLamp);
    light.distance = sqrt(distance2);
    light.direction = toLamp / light.distance;
    const float facing = -dot(light.direction, softbox.front);
    if (facing <= 0.0f) return light;
    const ClothPoint point = clothPointAt(softbox, u, v);
    light.radiance = softbox.radiance * point.brightnessOverAverage;
    light.probabilityDensity = point.probabilityDensity / quarterAreaOf(softbox) * distance2 / facing;
    return light;
}

inline LampLight softboxHitBy(METAL_CONSTANT const Softbox& softbox, Ray ray) {
    LampLight light = noLampLight(ray.direction, kNoHitDistanceMetres);
    const float facing = -dot(ray.direction, softbox.front);
    if (facing <= 1e-6f) return light;
    const float distance = dot(ray.origin - softbox.centre, softbox.front) / facing;
    if (distance <= 0.0f) return light;
    const float3 fromCentre = ray.origin + ray.direction * distance - softbox.centre;
    const float u = dot(fromCentre, softbox.halfAcross) / dot(softbox.halfAcross, softbox.halfAcross);
    const float v = dot(fromCentre, softbox.halfUp) / dot(softbox.halfUp, softbox.halfUp);
    if (max(abs(u), abs(v)) > 1.0f) return light;
    const ClothPoint point = clothPointAt(softbox, u, v);
    if (point.probabilityDensity <= 0.0f) return light;
    light.radiance = softbox.radiance * point.brightnessOverAverage;
    light.distance = distance;
    light.probabilityDensity = point.probabilityDensity / quarterAreaOf(softbox) * distance * distance / facing;
    return light;
}

inline float estimatedLight(METAL_CONSTANT const Softbox& softbox, float3 from, float3 normal) {
    const float kSmallestCosine = 0.05f;
    const float3 toLamp = softbox.centre - from;
    const float distance2 = dot(toLamp, toLamp);
    const float distance = sqrt(distance2);
    return luminance(softbox.radiance) * length(softbox.halfAcross) * length(softbox.halfUp) / distance2 *
           max(dot(toLamp, normal) / distance, kSmallestCosine) *
           max(-dot(toLamp, softbox.front) / distance, kSmallestCosine);
}

struct LampChoice {
    float probability[kMostSoftboxes];
    int first, end;
};

inline LampChoice chooseAllLamps(METAL_CONSTANT const Room& room) {
    LampChoice choice;
    choice.first = 0;
    choice.end = room.softboxCount;
    for (int i = 0; i < kMostSoftboxes; ++i) choice.probability[i] = i < room.softboxCount ? 1.0f : 0.0f;
    return choice;
}

inline LampChoice chooseOneLamp(METAL_CONSTANT const Room& room, float3 from, float3 normal,
                                METAL_THREAD Random& random) {
    LampChoice choice = chooseAllLamps(room);
    if (room.softboxCount == 0) return choice;
    float sum = 0.0f;
    for (int i = 0; i < room.softboxCount; ++i) {
        choice.probability[i] = estimatedLight(room.softboxes[i], from, normal);
        sum += choice.probability[i];
    }
    float remaining = nextRandom(random) * sum;
    int chosen = 0;
    while (chosen + 1 < room.softboxCount && remaining >= choice.probability[chosen]) {
        remaining -= choice.probability[chosen];
        ++chosen;
    }
    choice.first = chosen;
    choice.end = chosen + 1;
    for (int i = 0; i < room.softboxCount; ++i) choice.probability[i] /= sum;
    return choice;
}

inline float3 skyRadianceToward(METAL_CONSTANT const Room& room, float3 direction) {
    return room.skyColor * (room.skyBrightnessAtHorizon + room.skyBrightnessAddedOverhead * max(direction.z, 0.0f));
}

inline float powerHeuristic(float ownProbabilityDensity, float otherProbabilityDensity) {
    const float own2 = ownProbabilityDensity * ownProbabilityDensity;
    const float other2 = otherProbabilityDensity * otherProbabilityDensity;
    return own2 > 0.0f ? own2 / (own2 + other2) : 0.0f;
}

}
