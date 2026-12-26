#pragma once

#include "lamps.h"
#include "paper.h"
#include "plastic.h"
#include "reflection.h"
#include "surfaces.h"

namespace pathtracer {

SHARED_CONSTANT uint kRandomPairsPerBounce = 64u;
SHARED_CONSTANT uint kFirstPairAtSurface = 4u;
SHARED_CONSTANT uint kFirstPairInsidePlastic = 24u;
SHARED_CONSTANT uint kFirstPairAtPlasticExit = 48u;

struct FirstSurface {
    float3 matte, normal;
    float distance;
    bool isTranslucent;
    float roughness;
};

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
    float2 firstLampLight;
    float3 firstLampMatte;
    int lobe;
    bool mirroredPlasticIsPlain;
    bool lampGlintsAreSummed, skipsLampGlint;
    bool skipsGlowSeenDirectly;
    int bouncesBeforeRoulette;
    float rouletteShare;
    float2 lampLightFromAfar;
    float2 blockedInverseWidth, blockedCount;
};

// Satin enough that a few points on a lamp give its glint. The preview then sums it for every pixel instead of tracing it.
inline bool hasSatinShine(METAL_THREAD const Surface& surface) {
    const float kLeastAlpha = 0.16f, kLeastMatte = 0.002f;
    return surface.coat > 0.0f && ggxAlpha(surface.roughness) >= kLeastAlpha && brightest(surface.matte) >= kLeastMatte;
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
    path.firstLampLight = vec2(0.0f, 0.0f);
    path.firstLampMatte = vec3(0.0f);
    path.lobe = 0;
    path.mirroredPlasticIsPlain = false;
    path.lampGlintsAreSummed = false;
    path.skipsLampGlint = false;
    path.skipsGlowSeenDirectly = false;
    path.bouncesBeforeRoulette = 2;
    path.rouletteShare = 0.7f;
    path.lampLightFromAfar = vec2(0.0f, 0.0f);
    path.blockedInverseWidth = vec2(0.0f, 0.0f);
    path.blockedCount = vec2(0.0f, 0.0f);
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
    if (path.lobe == 1 && path.surfacesMet == 2) return;
    if (path.skipsLampGlint && path.surfacesMet == 2) return;
    for (int i = 0; i < room.softboxCount; ++i) {
        const LampLight lamp = softboxHitBy(room.softboxes[i], path.ray);
        if (lamp.probabilityDensity <= 0.0f || lamp.distance >= distanceToSurface) continue;
        const float share =
            powerHeuristic(path.directionProbabilityDensity, lamp.probabilityDensity * path.lamps.probability[i]);
        addLight(path, path.throughput, path.throughputViaFirstSurfaceMatte, lamp.radiance * share);
        if (path.surfacesMet == 2) path.firstLampMatte += path.throughputViaFirstSurfaceMatte * lamp.radiance * share;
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
inline bool isLampVisibleFromFirst(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room, float3 from,
                                   METAL_THREAD const LampLight& lamp, int i, METAL_THREAD Path& path) {
#if defined(__METAL_VERSION__)
    Ray ray;
    ray.origin = from;
    ray.direction = lamp.direction;
    const float distance = tracer.blockerDistance(ray, lamp.distance * 0.9999f);
    if (distance >= kNoHitDistanceMetres) return true;
    const float lampWidth = 2.0f * sqrt(length(room.softboxes[i].halfAcross) * length(room.softboxes[i].halfUp));
    const float width = lampWidth * distance / max(lamp.distance - distance, 0.01f);
    path.blockedInverseWidth[i] += 1.0f / max(width, 1e-4f);
    path.blockedCount[i] += 1.0f;
    return false;
#else
    return isLampVisible(tracer, from, lamp);
#endif
}

template <class Tracer>
inline void addLampLightAtSurface(METAL_THREAD const Tracer& tracer, METAL_CONSTANT const Room& room,
                                  METAL_DEVICE const float2* coatReflectance, METAL_THREAD const Surface& surface,
                                  METAL_THREAD const Reflection& reflection, int bounce, METAL_THREAD Path& path) {
    if (bounce == 0 && (path.lobe == 1 || path.skipsLampGlint)) return;
    for (int i = path.lamps.first; i < path.lamps.end; ++i) {
        LampLight lamp = sampleSoftbox(room.softboxes[i], surface.rayStart, path.random);
        lamp.probabilityDensity *= path.lamps.probability[i];
        if (lamp.probabilityDensity <= 0.0f || dot(lamp.direction, surface.facetNormal) <= 0.0f) continue;
        ReflectedLight reflected = reflectedTowardEye(reflection, lamp.direction, coatReflectance);
        if (bounce == 0 && path.lobe == 2) {
            reflected.all = max(reflected.all - reflected.matte, vec3(0.0f));
            reflected.matte = vec3(0.0f);
        }
        if (brightest(reflected.all) <= 0.0f) continue;
        if (bounce == 0 ? !isLampVisibleFromFirst(tracer, room, surface.rayStart, lamp, i, path)
                        : !isLampVisible(tracer, surface.rayStart, lamp)) continue;
        const float share = powerHeuristic(lamp.probabilityDensity, reflected.probabilityDensity);
        if (bounce == 0) {
            const float3 fromLamp = reflected.matte * lamp.radiance * (share / lamp.probabilityDensity);
            path.firstLampLight[i] += luminance(fromLamp);
            path.firstLampMatte += fromLamp;
        }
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
    // The preview works out the lamps' light that leaves near where it entered at full size. Here is the rest.
    const float kNearMetres = 0.0015f;
    const bool onlyFromAfar = path.surfacesMet == 1 && path.lobe == 1;
    if (onlyFromAfar && length(entry.position - exit.position) < kNearMetres &&
        dot(entry.facetNormal, exit.facetNormal) > -0.2f) {
        return;
    }
    for (int i = path.lamps.first; i < path.lamps.end; ++i) {
        LampLight lamp = sampleSoftbox(room.softboxes[i], rayStart, path.random);
        lamp.probabilityDensity *= path.lamps.probability[i];
        const float cosine = dot(lamp.direction, exit.normal);
        if (lamp.probabilityDensity <= 0.0f || cosine <= 0.0f || dot(lamp.direction, exit.facetNormal) <= 0.0f) {
            continue;
        }
        if (path.surfacesMet == 1 ? !isLampVisibleFromFirst(tracer, room, rayStart, lamp, i, path)
                                  : !isLampVisible(tracer, rayStart, lamp)) continue;
        const float3 transmission = passageThroughCoat(reflection, cosine, coatReflectance).transmission;
        if (onlyFromAfar) {
            path.lampLightFromAfar[i] += luminance(path.throughput * transmission * lamp.radiance) * (cosine / kPi / lamp.probabilityDensity);
            continue;
        }
        const float share = powerHeuristic(lamp.probabilityDensity, cosine / kPi);
        if (path.surfacesMet == 1) {
            path.firstLampMatte += path.throughputViaFirstSurfaceMatte * transmission * lamp.radiance *
                                   (cosine / kPi * share / lamp.probabilityDensity);
        }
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
    if (bounce == 0 && path.lobe == 1) reflected.all = reflected.matte;
    if (bounce == 0 && path.lobe == 2) {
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
    const float probability = min(path.rouletteShare * brightest(path.throughput), 0.95f);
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
    if (hitsThing) {
        surface = surfaceOf(found, *placement, room, toEye,
                            isSeenSharply(path, bounce) && !(bounce > 0 && path.mirroredPlasticIsPlain));
    } else {
        if (room.hasPaper) distance = distanceToPaper(room, path.ray);
        const float3 position = path.ray.origin + path.ray.direction * min(distance, 1e6f);
        if (distance >= kNoHitDistanceMetres ||
            (bounce > 0 && position.z - room.paperFloorZMetres > room.paperWallHeightMetres)) {
            addLight(path, path.throughput, path.throughputViaFirstSurfaceMatte,
                     skyRadianceToward(room, path.ray.direction));
            return false;
        }
        surface = paperSurfaceAt(room, position);
    }
    if (bounce == 0) {
        path.skipsLampGlint = path.lampGlintsAreSummed && path.lobe == 2 && hasSatinShine(surface);
        path.firstSurface.matte = surface.matte;
        path.firstSurface.normal = surface.normal;
        path.firstSurface.distance = distance;
        path.firstSurface.isTranslucent = surface.isTranslucent;
        path.firstSurface.roughness = surface.coat == 0.0f ? 1.0f : surface.roughness;
    }
    if (bounce == 1) path.distanceToSecondSurface = distance;
    if (bounce == 0 && path.lobe == 2 && surface.coat == 0.0f) return false;
    if (bounce > 0 || (path.lobe != 2 && !path.skipsGlowSeenDirectly)) addLight(path, path.throughput, path.throughputViaFirstSurfaceMatte, surface.glow);
    if (bounce >= mostBounces) return false;

    Reflection reflection = reflectionOf(surface, toEye, coatReflectance);
    if (bounce == 0 && path.lobe != 0) reflection.mirrorProbability = path.lobe == 2 ? 1.0f : 0.0f;
    path.lamps = chooseLamps(room, surface.rayStart, surface.normal, bounce, path.random);
    addLampLightAtSurface(tracer, room, coatReflectance, surface, reflection, bounce, path);

    const bool entersPlastic = surface.isTranslucent && nextRandom(path.random) >= reflection.mirrorProbability;
    const bool continues =
        entersPlastic
            ? continueThroughPlastic(tracer, room, coatReflectance, placement->look, found, surface, reflection,
                                     bounce, path)
            : continueByReflection(coatReflectance, surface, reflection, bounce, path);
    if (!continues) return false;
    return bounce < path.bouncesBeforeRoulette || survivesRussianRoulette(path);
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
