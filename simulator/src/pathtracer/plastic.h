#pragma once

#include "random.h"
#include "scene_types.h"

namespace pathtracer {

// Chiang et al., "Practical and Controllable Subsurface Scattering for Production Path Tracing"
inline float3 goesOnFor(float3 color) {
    const float3 exponent = color * (-5.09406f) + color * color * 2.61188f - color * color * color * 4.31805f;
    return vec3(1.0f - exp(exponent.x), 1.0f - exp(exponent.y), 1.0f - exp(exponent.z));
}

inline float sinhRatio(float attenuation, float toThisEnd, float toOtherEnd) {
    const float bothWays = attenuation * (-2.0f * (toThisEnd + toOtherEnd));
    const float otherWay = attenuation * (-2.0f * toOtherEnd);
    const float thisWay = attenuation * (-toThisEnd);
    return exp(thisWay) * (1.0f - exp(otherWay)) / (1.0f - exp(bothWays));
}

inline float3 fractionDiffusingToEnd(float3 attenuation, float toThisEnd, float toOtherEnd) {
    return vec3(sinhRatio(attenuation.x, toThisEnd, toOtherEnd), sinhRatio(attenuation.y, toThisEnd, toOtherEnd),
                sinhRatio(attenuation.z, toThisEnd, toOtherEnd));
}

inline float3 randomDirectionOnSphere(float2 random) {
    const float z = 1.0f - 2.0f * random.x;
    const float r = sqrt(max(1.0f - z * z, 0.0f));
    return vec3(r * cos(2.0f * kPi * random.y), r * sin(2.0f * kPi * random.y), z);
}

inline Ray refractedIntoPlastic(METAL_THREAD const Found& entry, METAL_THREAD Random& random) {
    const float3 inward = -entry.localFacet;
    const TangentAxes axes = tangentAxesOf(inward);
    const float3 direction = cosineWeightedDirection(nextRandomPair(random));
    Ray ray;
    ray.origin = entry.localPosition + inward * selfHitMargin(entry.localPosition);
    ray.direction = axes.side * direction.x + axes.over * direction.y + inward * direction.z;
    return ray;
}

struct PlasticExit {
    bool exists;
    Found point;
    float3 lightLeft;
};

template <class Tracer>
inline PlasticExit exitAfterDiffusingAlong(METAL_THREAD const Tracer& tracer, METAL_DEVICE const Look& look, int thing,
                                           Ray ray, METAL_THREAD Random& random, float3 lightLeft) {
    PlasticExit exit;
    exit.lightLeft = lightLeft;
    Found behind;
    const bool foundAhead = tracer.nearestOnThing(ray, kFar, thing, exit.point);
    ray.direction = -ray.direction;
    const bool foundBehind = tracer.nearestOnThing(ray, kFar, thing, behind);
    exit.exists = foundAhead && foundBehind;
    if (!exit.exists) return exit;

    const float kStepsBeyondSurface = 0.71f;
    const float kSlantFactor = 0.4f;
    const float stepsAhead = exit.point.distance / look.step + kStepsBeyondSurface;
    const float stepsBehind = behind.distance / look.step + kStepsBeyondSurface;
    const float3 absorbed = max(vec3(1.0f) - look.goesOn, vec3(1e-6f));
    const float3 attenuation =
        vec3(sqrt(absorbed.x), sqrt(absorbed.y), sqrt(absorbed.z)) * (kSlantFactor * sqrt(3.0f));
    const float3 leavingAhead = fractionDiffusingToEnd(attenuation, stepsAhead, stepsBehind);
    const float3 leavingBehind = fractionDiffusingToEnd(attenuation, stepsBehind, stepsAhead);
    const float aheadProbability =
        luminance(leavingAhead) / max(luminance(leavingAhead + leavingBehind), 1e-30f);
    if (nextRandom(random) < aheadProbability) {
        exit.lightLeft *= leavingAhead / aheadProbability;
    } else {
        exit.point = behind;
        exit.lightLeft *= leavingBehind / (1.0f - aheadProbability);
    }
    return exit;
}

template <class Tracer>
inline PlasticExit scatterInsidePlastic(METAL_THREAD const Tracer& tracer, METAL_DEVICE const Look& look,
                                        METAL_THREAD const Found& entry, METAL_THREAD Random& random) {
    const int kMaxScatterings = 4;
    PlasticExit exit;
    exit.exists = true;
    exit.lightLeft = vec3(1.0f);
    Ray ray = refractedIntoPlastic(entry, random);
    for (int i = 0; i < kMaxScatterings; ++i) {
        const float distance = -log(max(1.0f - nextRandom(random), 1e-12f)) * look.step;
        if (tracer.nearestOnThing(ray, distance, entry.thing, exit.point)) return exit;
        exit.lightLeft *= look.goesOn;
        ray.origin += ray.direction * distance;
        ray.direction = randomDirectionOnSphere(nextRandomPair(random));
    }
    return exitAfterDiffusingAlong(tracer, look, entry.thing, ray, random, exit.lightLeft);
}

}
