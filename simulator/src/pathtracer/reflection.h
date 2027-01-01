#pragma once

#include "random.h"
#include "scene_types.h"

namespace pathtracer {

SHARED_CONSTANT int kCoatReflectanceAngles = 64;
SHARED_CONSTANT int kCoatReflectanceRoughnesses = 32;

inline float2 averageCoatReflectanceAt(METAL_DEVICE const float2* coatReflectance, float roughness) {
    METAL_DEVICE const float2* averages = coatReflectance + kCoatReflectanceRoughnesses * kCoatReflectanceAngles;
    const float r = saturate(roughness) * float(kCoatReflectanceRoughnesses - 1);
    const int row = int(min(r, float(kCoatReflectanceRoughnesses - 2)));
    return averages[row] + (averages[row + 1] - averages[row]) * (r - float(row));
}

inline float2 coatReflectanceAt(METAL_DEVICE const float2* coatReflectance, float cosine, float roughness) {
    const float r = saturate(roughness) * float(kCoatReflectanceRoughnesses - 1);
    const float a = sqrt(saturate(cosine)) * float(kCoatReflectanceAngles - 1);
    const int row = int(min(r, float(kCoatReflectanceRoughnesses - 2)));
    const int column = int(min(a, float(kCoatReflectanceAngles - 2)));
    METAL_DEVICE const float2* cell = coatReflectance + row * kCoatReflectanceAngles + column;
    const float2 inRow = cell[0] + (cell[1] - cell[0]) * (a - float(column));
    const float2 inNextRow =
        cell[kCoatReflectanceAngles] +
        (cell[kCoatReflectanceAngles + 1] - cell[kCoatReflectanceAngles]) * (a - float(column));
    return inRow + (inNextRow - inRow) * (r - float(row));
}

inline float3 singleHitReflection(float2 mirrorScaleAndOffset, float3 mirror) {
    return mirror * mirrorScaleAndOffset.x + mirrorScaleAndOffset.y;
}
inline float perfectMirrorReflection(float2 mirrorScaleAndOffset) {
    return mirrorScaleAndOffset.x + mirrorScaleAndOffset.y;
}

inline float3 multipleHitColorByKullaConty(float3 fresnelAverage, float perfectMirrorAverage) {
    return fresnelAverage * fresnelAverage * perfectMirrorAverage /
           (vec3(1.0f) - fresnelAverage * (1.0f - perfectMirrorAverage));
}

inline float ggxAlpha(float roughness) { return max(roughness * roughness, 0.001f); }

inline float ggxDistribution(float nh, float alpha2) {
    const float d = (nh * alpha2 - nh) * nh + 1.0f;
    return alpha2 / (kPi * d * d);
}
inline float smithMasking(float nv, float alpha2) {
    return 2.0f * nv / (nv + sqrt(alpha2 + (1.0f - alpha2) * nv * nv));
}
inline float smithMaskingShadowingOver4NlNv(float nl, float nv, float alpha2) {
    return 0.5f / (nv * sqrt(alpha2 + (1.0f - alpha2) * nl * nl) + nl * sqrt(alpha2 + (1.0f - alpha2) * nv * nv));
}

inline float3 randomVisibleFacetNormal(float3 toEyeInTangentAxes, float alpha, float2 random) {
    const float3 v = toEyeInTangentAxes;
    const float3 stretched = normalize(vec3(alpha * v.x, alpha * v.y, v.z));
    const float flat = stretched.x * stretched.x + stretched.y * stretched.y;
    const float3 side =
        flat > 1e-12f ? vec3(-stretched.y, stretched.x, 0.0f) / sqrt(flat) : vec3(1.0f, 0.0f, 0.0f);
    const float3 over = cross(stretched, side);
    const float r = sqrt(random.x);
    const float angle = 2.0f * kPi * random.y;
    const float s = 0.5f * (1.0f + stretched.z);
    const float x = r * cos(angle);
    const float y = (1.0f - s) * sqrt(max(1.0f - x * x, 0.0f)) + s * r * sin(angle);
    const float3 h = side * x + over * y + stretched * sqrt(max(1.0f - x * x - y * y, 0.0f));
    return normalize(vec3(alpha * h.x, alpha * h.y, max(h.z, 1e-6f)));
}

struct Reflection {
    float3 normal, facetNormal, toEye;
    TangentAxes axes;
    float3 mirror;
    float3 multipleHitsTowardEye;
    float3 matteThroughCoat;
    float3 multipleHitColor;
    float3 coatTransmissionToEye;
    float roughness, alpha, nv;
    float mirrorProbability;
    float coat;
    float hasPrintLines;
    bool isTranslucent;
};

inline Reflection reflectionOf(METAL_THREAD const Surface& surface, float3 toEye,
                               METAL_DEVICE const float2* coatReflectance) {
    Reflection r;
    r.normal = surface.normal;
    r.facetNormal = surface.facetNormal;
    r.hasPrintLines = surface.hasPrintLines;
    r.axes = tangentAxesByDuffsMethod(surface.normal);
    r.toEye = toEye;
    r.mirror = surface.mirror;
    r.coat = surface.coat;
    r.roughness = surface.roughness;
    r.alpha = ggxAlpha(surface.roughness);
    r.nv = max(dot(r.normal, toEye), 1e-4f);
    r.isTranslucent = surface.isTranslucent;
    r.coatTransmissionToEye = vec3(1.0f);
    r.multipleHitsTowardEye = vec3(0.0f);
    r.multipleHitColor = vec3(0.0f);
    r.matteThroughCoat = surface.matte / kPi;
    r.mirrorProbability = 0.0f;
    if (r.coat == 0.0f) return r;

    const float2 mirrorScaleAndOffset = coatReflectanceAt(coatReflectance, r.nv, r.roughness);
    const float2 averageMirrorScaleAndOffset = averageCoatReflectanceAt(coatReflectance, r.roughness);
    const float perfectMirrorAtAngle = perfectMirrorReflection(mirrorScaleAndOffset);
    const float perfectMirrorAverage = perfectMirrorReflection(averageMirrorScaleAndOffset);
    const float3 fresnelAverage = r.mirror * (20.0f / 21.0f) + 1.0f / 21.0f;
    if (!r.isTranslucent) r.multipleHitColor = multipleHitColorByKullaConty(fresnelAverage, perfectMirrorAverage);
    r.multipleHitsTowardEye =
        r.multipleHitColor * (1.0f - perfectMirrorAtAngle) / (kPi * max(1.0f - perfectMirrorAverage, 1e-6f));
    const float3 singleHit = singleHitReflection(mirrorScaleAndOffset, r.mirror);
    const float3 coatAtAngle = singleHit + r.multipleHitColor * (1.0f - perfectMirrorAtAngle);
    const float3 coatAverage =
        singleHitReflection(averageMirrorScaleAndOffset, r.mirror) + r.multipleHitColor * (1.0f - perfectMirrorAverage);
    r.coatTransmissionToEye = (vec3(1.0f) - coatAtAngle) / max(vec3(1.0f) - coatAverage, vec3(1e-6f));
    r.matteThroughCoat = surface.isTranslucent ? vec3(0.0f) : surface.matte / kPi * r.coatTransmissionToEye;
    const float mirrorLuminance = luminance(singleHit);
    const float diffuseLuminance = luminance(r.multipleHitColor) * (1.0f - perfectMirrorAtAngle) +
                                   luminance(surface.matte * (vec3(1.0f) - coatAtAngle));
    r.mirrorProbability = clamp(mirrorLuminance / max(mirrorLuminance + diffuseLuminance, 1e-6f), 0.05f, 0.95f);
    return r;
}

struct CoatPassage {
    float3 transmission;
    float perfectMirrorReflection;
};

inline CoatPassage passageThroughCoat(METAL_THREAD const Reflection& r, float cosine,
                                      METAL_DEVICE const float2* coatReflectance) {
    const float2 mirrorScaleAndOffset = coatReflectanceAt(coatReflectance, cosine, r.roughness);
    CoatPassage passage;
    passage.perfectMirrorReflection = perfectMirrorReflection(mirrorScaleAndOffset);
    passage.transmission =
        vec3(1.0f) - (singleHitReflection(mirrorScaleAndOffset, r.mirror) +
                      r.multipleHitColor * (1.0f - passage.perfectMirrorReflection));
    return passage;
}

struct ReflectedLight {
    float3 all;
    float3 matte;
    float probabilityDensity;
};

struct SingleHit {
    float3 light;
    float probabilityDensity;
};

inline SingleHit singleHitTowardEye(METAL_THREAD const Reflection& r, float3 toLight, float nl) {
    const float3 halfway = normalize(toLight + r.toEye);
    const float nh = saturate(dot(r.normal, halfway));
    const float vh = saturate(dot(r.toEye, halfway));
    const float alpha2 = r.alpha * r.alpha;
    const float facets = ggxDistribution(nh, alpha2);
    const float grazing = 1.0f - vh;
    const float grazing2 = grazing * grazing;
    const float3 fresnel = r.mirror + (vec3(1.0f) - r.mirror) * (grazing2 * grazing2 * grazing);
    SingleHit hit;
    hit.light = fresnel * (facets * smithMaskingShadowingOver4NlNv(nl, r.nv, alpha2));
    hit.probabilityDensity = r.mirrorProbability * facets * smithMasking(r.nv, alpha2) / (4.0f * r.nv);
    return hit;
}

inline float3 mirroredAcrossFacet(METAL_THREAD const Reflection& r, float3 direction) {
    return direction - r.facetNormal * (2.0f * dot(direction, r.facetNormal));
}

inline void addShineOffNextPrintLine(METAL_THREAD const Reflection& r, float3 toLight,
                                     METAL_THREAD ReflectedLight& reflected) {
    const float3 beforeNextLine = mirroredAcrossFacet(r, toLight);
    const float nl = dot(r.normal, beforeNextLine);
    if (nl <= 0.0f || dot(toLight, r.facetNormal) <= 0.0f) return;
    const SingleHit hit = singleHitTowardEye(r, beforeNextLine, nl);
    reflected.all += hit.light * nl;
    reflected.probabilityDensity += hit.probabilityDensity;
}

inline ReflectedLight reflectedTowardEye(METAL_THREAD const Reflection& r, float3 toLight,
                                         METAL_DEVICE const float2* coatReflectance) {
    ReflectedLight reflected;
    reflected.all = vec3(0.0f);
    reflected.matte = vec3(0.0f);
    reflected.probabilityDensity = 0.0f;
    if (r.hasPrintLines > 0.0f) addShineOffNextPrintLine(r, toLight, reflected);
    const float nl = dot(r.normal, toLight);
    if (nl <= 0.0f) return reflected;
    reflected.probabilityDensity += r.isTranslucent ? 0.0f : (1.0f - r.mirrorProbability) * nl / kPi;
    if (r.coat == 0.0f) {
        reflected.matte = r.matteThroughCoat * nl;
        reflected.all = reflected.matte;
        return reflected;
    }
    const SingleHit hit = singleHitTowardEye(r, toLight, nl);
    reflected.probabilityDensity += hit.probabilityDensity;
    const CoatPassage passage = passageThroughCoat(r, nl, coatReflectance);
    reflected.matte = r.matteThroughCoat * passage.transmission * nl;
    reflected.all += (hit.light + r.multipleHitsTowardEye * (1.0f - passage.perfectMirrorReflection)) * nl + reflected.matte;
    return reflected;
}

inline float3 randomReflectedDirection(METAL_THREAD const Reflection& r, METAL_THREAD Random& random) {
    float2 pair = nextRandomPair(random);
    float3 inTangentAxes;
    const bool isShine = r.isTranslucent || chooseAndReuse(pair, r.mirrorProbability);
    if (isShine) {
        const float3 eye = vec3(dot(r.toEye, r.axes.side), dot(r.toEye, r.axes.over), r.nv);
        const float3 h = randomVisibleFacetNormal(normalize(eye), r.alpha, pair);
        inTangentAxes = h * (2.0f * dot(eye, h)) - eye;
    } else {
        inTangentAxes = cosineWeightedDirection(pair);
    }
    const float3 direction =
        normalize(r.axes.side * inTangentAxes.x + r.axes.over * inTangentAxes.y + r.normal * inTangentAxes.z);
    if (r.hasPrintLines == 0.0f || !isShine) return direction;
    if (inTangentAxes.z <= 0.0f) return -r.facetNormal;
    return dot(direction, r.facetNormal) < 0.0f ? mirroredAcrossFacet(r, direction) : direction;
}

}
