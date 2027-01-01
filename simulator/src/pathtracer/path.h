#pragma once

#include "lamps.h"
#include "paper.h"
#include "photo_room.h"
#include "plastic.h"
#include "reflection.h"
#include "surfaces.h"

namespace pathtracer {

SHARED_CONSTANT uint kRandomPairsPerBounce = 64u;
SHARED_CONSTANT uint kFirstPairAtSurface = 4u;
SHARED_CONSTANT uint kFirstPairInsidePlastic = 24u;
SHARED_CONSTANT uint kFirstPairAtPlasticExit = 48u;
SHARED_CONSTANT float kAddedByPreviewWithinMetres = 0.0015f;

struct FirstSurface {
    float3 matte, normal;
    float distance;
    bool isTranslucent;
    float roughness;
};

enum class FirstReflection { Both, Matte, Shine };

struct Path {
    Ray ray;
    Random random;
    float3 light, lightViaFirstSurfaceMatte;
    FirstSurface firstSurface;
    float3 throughput, throughputViaFirstSurfaceMatte;
    float directionProbabilityDensity;
    LampChoice lamps;
    int surfacesMet;
    float distanceToSecondSurface;
    FirstReflection firstReflection;
    bool skipsLampGlint;
    float2 lampLightFromAfar;
    float shareLeavingNearby;
    float pixelWidthOverDistance;
};

inline bool hasSatinShine(METAL_THREAD const Surface& surface) {
    const float kLeastAlpha = 0.16f, kLeastMatte = 0.002f;
    const bool isSatin = surface.isTranslucent || ggxAlpha(surface.roughness) >= kLeastAlpha;
    return surface.coat > 0.0f && isSatin && brightest(surface.matte) >= kLeastMatte;
}

inline Path startPath(Ray ray, Random random) {
    Path path;
    path.ray = ray;
    path.random = random;
    path.light = vec3(0.0f);
    path.lightViaFirstSurfaceMatte = vec3(0.0f);
    path.firstSurface.matte = vec3(0.0f);
    path.firstSurface.normal = vec3(0.0f);
    path.firstSurface.distance = kNoHitDistanceMetres;
    path.firstSurface.isTranslucent = false;
    path.firstSurface.roughness = 1.0f;
    path.throughput = vec3(1.0f);
    path.throughputViaFirstSurfaceMatte = vec3(0.0f);
    path.directionProbabilityDensity = 0.0f;
    path.lamps.first = 0;
    path.lamps.end = 0;
    for (int i = 0; i < kMostSoftboxes; ++i) path.lamps.probability[i] = 1.0f;
    path.surfacesMet = 0;
    path.distanceToSecondSurface = kNoHitDistanceMetres;
    path.firstReflection = FirstReflection::Both;
    path.skipsLampGlint = false;
    path.lampLightFromAfar = vec2(0.0f, 0.0f);
    path.shareLeavingNearby = 0.0f;
    path.pixelWidthOverDistance = 0.0f;
    return path;
}

inline void addLight(METAL_THREAD Path& path, float3 throughput, float3 throughputViaFirstSurfaceMatte, float3 light) {
    path.light += throughput * light;
    path.lightViaFirstSurfaceMatte += throughputViaFirstSurfaceMatte * light;
}

inline void useRandomPairsFrom(METAL_THREAD Path& path, int bounce, uint pair) {
    continueAtPair(path.random, uint(bounce) * kRandomPairsPerBounce + pair);
}

inline bool isSeenSharply(METAL_THREAD const Path& path, int bounce) {
    const float kMinProbabilityDensityOffMirror = 2.0f;
    return bounce == 0 || path.directionProbabilityDensity >= kMinProbabilityDensityOffMirror;
}

inline void addLampsHit(METAL_CONSTANT const Room& room, float distanceToSurface, METAL_THREAD Path& path) {
    const bool comesFromFirstSurface = path.surfacesMet == 2;
    if (comesFromFirstSurface && (path.firstReflection == FirstReflection::Matte || path.skipsLampGlint)) return;
    for (int i = 0; i < room.softboxCount; ++i) {
        const LampLight lamp = softboxHitBy(room.softboxes[i], path.ray);
        if (lamp.probabilityDensity <= 0.0f || lamp.distance >= distanceToSurface) continue;
        const float share =
            powerHeuristic(path.directionProbabilityDensity, lamp.probabilityDensity * path.lamps.probability[i]);
        const float3 radiance =
            room.hasPhoto ? photoWindowLightAt(room, path.ray.origin + path.ray.direction * lamp.distance) : lamp.radiance;
        addLight(path, path.throughput, path.throughputViaFirstSurfaceMatte, radiance * share);
    }
}

template <class Tracer>
inline bool isLampVisible(METAL_THREAD const Tracer& tracer, float3 from, METAL_THREAD const LampLight& lamp) {
    Ray ray;
    ray.origin = from;
    ray.direction = lamp.direction;
    return !tracer.blocked(ray, lamp.distance * 0.9999f);
}

template <class Tracer>
inline void addLampLightAtSurface(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room,
                                  METAL_DEVICE const float2* coatReflectance, METAL_THREAD const Surface& surface,
                                  METAL_THREAD const Reflection& reflection, int bounce, METAL_THREAD Path& path) {
    if (bounce == 0 && (path.firstReflection == FirstReflection::Matte || path.skipsLampGlint)) return;
    for (int i = path.lamps.first; i < path.lamps.end; ++i) {
        LampLight lamp = sampleSoftbox(room.softboxes[i], surface.rayStart, path.random);
        lamp.probabilityDensity *= path.lamps.probability[i];
        if (lamp.probabilityDensity <= 0.0f || dot(lamp.direction, surface.facetNormal) <= 0.0f) continue;
        ReflectedLight reflected = reflectedTowardEye(reflection, lamp.direction, coatReflectance);
        if (bounce == 0 && path.firstReflection == FirstReflection::Shine) {
            reflected.all = max(reflected.all - reflected.matte, vec3(0.0f));
            reflected.matte = vec3(0.0f);
        }
        if (brightest(reflected.all) <= 0.0f) continue;
        if (!isLampVisible(tracer, surface.rayStart, lamp)) continue;
        const float share = powerHeuristic(lamp.probabilityDensity, reflected.probabilityDensity);
        const float3 viaFirstSurfaceMatte =
            bounce == 0 ? reflected.matte : path.throughputViaFirstSurfaceMatte * reflected.all;
        addLight(path, path.throughput * reflected.all, viaFirstSurfaceMatte,
                 lamp.radiance * (share / lamp.probabilityDensity));
    }
}

template <class Tracer>
inline void addLampLightAtPlasticExit(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room,
                                      METAL_DEVICE const float2* coatReflectance, METAL_THREAD const Found& entry,
                                      METAL_THREAD const Found& exit,
                                      float3 rayStart, METAL_THREAD const Reflection& reflection,
                                      METAL_THREAD Path& path) {
    const bool onlyFromAfar = path.surfacesMet == 1 && path.firstReflection == FirstReflection::Matte;
    if (onlyFromAfar && length(entry.position - exit.position) < kAddedByPreviewWithinMetres &&
        dot(exit.facetNormal, reflection.toEye) > 0.0f) {
        path.shareLeavingNearby = luminance(path.throughput) / luminance(reflection.coatTransmissionToEye);
        return;
    }
    for (int i = path.lamps.first; i < path.lamps.end; ++i) {
        LampLight lamp = sampleSoftbox(room.softboxes[i], rayStart, path.random);
        lamp.probabilityDensity *= path.lamps.probability[i];
        const float cosine = dot(lamp.direction, exit.normal);
        if (lamp.probabilityDensity <= 0.0f || cosine <= 0.0f || dot(lamp.direction, exit.facetNormal) <= 0.0f) {
            continue;
        }
        if (!isLampVisible(tracer, rayStart, lamp)) continue;
        const float3 transmission = passageThroughCoat(reflection, cosine, coatReflectance).transmission;
        if (onlyFromAfar) {
            path.lampLightFromAfar[i] += luminance(path.throughput * transmission * lamp.radiance) *
                                         (cosine / kPi / lamp.probabilityDensity);
            continue;
        }
        const float share = powerHeuristic(lamp.probabilityDensity, cosine / kPi);
        addLight(path, path.throughput, path.throughputViaFirstSurfaceMatte,
                 transmission * lamp.radiance * (cosine / kPi * share / lamp.probabilityDensity));
    }
}

inline LampChoice chooseLamps(METAL_CONSTANT const Room& room, float3 from, float3 normal, int bounce,
                              METAL_THREAD Random& random) {
    return bounce == 0 ? chooseAllLamps(room) : chooseOneLamp(room, from, normal, random);
}

template <class Tracer>
inline bool continueThroughPlastic(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room,
                                   METAL_DEVICE const float2* coatReflectance, METAL_DEVICE const Look& look,
                                   METAL_THREAD const Found& entry, METAL_THREAD const Surface& surface,
                                   METAL_THREAD const Reflection& reflection, int bounce, METAL_THREAD Path& path) {
    useRandomPairsFrom(path, bounce, kFirstPairInsidePlastic);
    const PlasticExit exit = scatterInsidePlastic(tracer, look, entry, path.random);
    if (!exit.exists) return false;
    useRandomPairsFrom(path, bounce, kFirstPairAtPlasticExit);
    const float3 patternOverPlainColor = surface.matte / look.color;
    const float3 lightLeft = exit.lightLeft * (patternOverPlainColor * reflection.coatTransmissionToEye /
                                               (1.0f - reflection.mirrorProbability));
    path.throughput *= lightLeft;
    path.throughputViaFirstSurfaceMatte =
        bounce == 0 ? path.throughput : path.throughputViaFirstSurfaceMatte * lightLeft;

    const float3 normal = exit.point.normal;
    const float3 rayStart =
        exit.point.positionOnRoundSurface + exit.point.facetNormal * selfHitMargin(exit.point.position);
    path.lamps = chooseLamps(room, rayStart, normal, bounce, path.random);
    addLampLightAtPlasticExit(tracer, room, coatReflectance, entry, exit.point, rayStart, reflection, path);

    const TangentAxes axes = tangentAxesByDuffsMethod(normal);
    const float3 direction = cosineWeightedDirection(nextRandomPair(path.random));
    path.ray.origin = rayStart;
    path.ray.direction = normalize(axes.side * direction.x + axes.over * direction.y + normal * direction.z);
    if (dot(path.ray.direction, exit.point.facetNormal) <= 0.0f) return false;
    path.directionProbabilityDensity = direction.z / kPi;
    const float3 transmission = passageThroughCoat(reflection, direction.z, coatReflectance).transmission;
    path.throughput *= transmission;
    path.throughputViaFirstSurfaceMatte *= transmission;
    return true;
}

inline bool continueByReflection(METAL_DEVICE const float2* coatReflectance, METAL_THREAD const Surface& surface,
                                 METAL_THREAD const Reflection& reflection, int bounce, METAL_THREAD Path& path) {
    path.ray.origin = surface.rayStart;
    path.ray.direction = randomReflectedDirection(reflection, path.random);
    if (dot(path.ray.direction, surface.facetNormal) <= 0.0f) return false;
    ReflectedLight reflected = reflectedTowardEye(reflection, path.ray.direction, coatReflectance);
    if (bounce == 0 && path.firstReflection == FirstReflection::Matte) reflected.all = reflected.matte;
    if (bounce == 0 && path.firstReflection == FirstReflection::Shine) {
        reflected.all = max(reflected.all - reflected.matte, vec3(0.0f));
        reflected.matte = vec3(0.0f);
    }
    path.directionProbabilityDensity = reflected.probabilityDensity;
    if (path.directionProbabilityDensity <= 0.0f) return false;
    path.throughput *= reflected.all / path.directionProbabilityDensity;
    path.throughputViaFirstSurfaceMatte =
        bounce == 0 ? reflected.matte / path.directionProbabilityDensity
                    : path.throughputViaFirstSurfaceMatte * reflected.all / path.directionProbabilityDensity;
    return true;
}

inline bool survivesRussianRoulette(METAL_THREAD Path& path) {
    const float probability = min(0.7f * brightest(path.throughput), 0.95f);
    if (nextRandom(path.random) >= probability) return false;
    path.throughput /= probability;
    path.throughputViaFirstSurfaceMatte /= probability;
    return true;
}

template <class Tracer>
inline bool continuePathFrom(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room,
                             METAL_DEVICE const float2* coatReflectance, int mostBounces, bool hitsThing,
                             METAL_THREAD const Found& found, METAL_DEVICE const Placement* placement,
                             METAL_THREAD Path& path) {
    const int bounce = path.surfacesMet;
    ++path.surfacesMet;
    useRandomPairsFrom(path, bounce, kFirstPairAtSurface);
    float distance = hitsThing ? found.distance : kNoHitDistanceMetres;
    if (bounce > 0) addLampsHit(room, distance, path);

    const float3 toEye = -path.ray.direction;
    Surface surface;
    bool onlyGlows = false;
    if (hitsThing) {
        const bool isPreviewsMirrorImage = bounce > 0 && path.firstReflection != FirstReflection::Both;
        surface = surfaceOf(found, *placement, room, toEye, isSeenSharply(path, bounce) && !isPreviewsMirrorImage, 0.0f,
                            bounce == 0 ? path.pixelWidthOverDistance * found.distance : 0.0f);
    } else {
        if (room.hasPaper) distance = distanceToBackground(room, path.ray);
        const float3 position = path.ray.origin + path.ray.direction * min(distance, 1e6f);
        if (distance >= kNoHitDistanceMetres ||
            (!room.hasPhoto && bounce > 0 && position.z - room.paperFloorZMetres > room.paperWallHeightMetres)) {
            const bool isAddedByPreview =
                room.hasPhoto && bounce == 0 && path.firstReflection != FirstReflection::Both;
            if (!isAddedByPreview) {
                addLight(path, path.throughput, path.throughputViaFirstSurfaceMatte,
                         lightBesideBackground(room, path.ray.direction));
            }
            return false;
        }
        surface = backgroundAt(room, position, bounce > 0);
        onlyGlows = isPictureOnWall(room, surface);
    }
    if (bounce == 0) {
        path.skipsLampGlint = path.firstReflection == FirstReflection::Shine && hasSatinShine(surface);
        path.firstSurface.matte = surface.matte;
        path.firstSurface.normal = surface.normal;
        path.firstSurface.distance = distance;
        path.firstSurface.isTranslucent = surface.isTranslucent;
        path.firstSurface.roughness = surface.coat == 0.0f ? 1.0f : surface.roughness;
    }
    if (bounce == 1) path.distanceToSecondSurface = distance;
    if (bounce == 0 && path.firstReflection == FirstReflection::Shine && surface.coat == 0.0f) return false;
    if (bounce > 0 || path.firstReflection == FirstReflection::Both) {
        addLight(path, path.throughput, path.throughputViaFirstSurfaceMatte, surface.glow);
    }
    if (bounce >= mostBounces || onlyGlows) return false;

    Reflection reflection = reflectionOf(surface, toEye, coatReflectance);
    if (bounce == 0 && path.firstReflection != FirstReflection::Both) {
        reflection.mirrorProbability = path.firstReflection == FirstReflection::Shine ? 1.0f : 0.0f;
    }
    path.lamps = chooseLamps(room, surface.rayStart, surface.normal, bounce, path.random);
    addLampLightAtSurface(tracer, room, coatReflectance, surface, reflection, bounce, path);

    const bool entersPlastic = surface.isTranslucent && nextRandom(path.random) >= reflection.mirrorProbability;
    const bool continues =
        entersPlastic
            ? continueThroughPlastic(tracer, room, coatReflectance, placement->look, found, surface, reflection,
                                     bounce, path)
            : continueByReflection(coatReflectance, surface, reflection, bounce, path);
    if (!continues) return false;
    return bounce < 2 || survivesRussianRoulette(path);
}

template <class Tracer>
inline bool continuePathToNextSurface(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room,
                                      METAL_DEVICE const float2* coatReflectance, int mostBounces,
                                      METAL_THREAD Path& path) {
    Found found;
    METAL_DEVICE const Placement* placement = nullptr;
    const bool hitsThing = tracer.nearestPoint(path.ray, found, placement);
    return continuePathFrom(tracer, room, coatReflectance, mostBounces, hitsThing, found, placement, path);
}

template <class Tracer>
inline Path tracePath(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room,
                      METAL_DEVICE const float2* coatReflectance, Ray ray, Random random, int mostBounces) {
    Path path = startPath(ray, random);
    while (continuePathToNextSurface(tracer, room, coatReflectance, mostBounces, path)) {
    }
    return path;
}

}
