#pragma once

#include "metal_compat.h"

namespace pathtracer {

struct Ray {
    float3 origin, direction;
};

enum LookKind { kPlain, kPrinted, kServo, kLinoleumOnPlywood, kWood, kBrushedMetal, kOakBoard, kPrintedThing, kCable };

enum GridOn { kNoGrid, kGridOnTop, kGridOnAllFaces };

struct Look {
    float3 color;
    float3 patternAlong;
    float roughness;
    float metallic;
    int kind;
    float scatterDistanceMetres = 0.0f;
    float3 scatterAlbedo = vec3(0.0f);
    int gridOn = kNoGrid;
    float2 halfOfGridMetres = vec2(0.0f, 0.0f);
    float3 gridCrossing = vec3(0.0f);
};

struct Corner {
    float3 position, normal;
};

struct Placement {
    float4 toWorld[3];
    float4 toLocal[3];
    Look look;
};

inline float3 transformDirection(METAL_DEVICE const float4* rows, float3 v) {
    return vec3(dot(rows[0].xyz, v), dot(rows[1].xyz, v), dot(rows[2].xyz, v));
}
inline float3 transformPoint(METAL_DEVICE const float4* rows, float3 p) {
    return transformDirection(rows, p) + vec3(rows[0].w, rows[1].w, rows[2].w);
}
inline float3 stretchOf(METAL_DEVICE const float4* rows) {
    return vec3(length(vec3(rows[0].x, rows[1].x, rows[2].x)), length(vec3(rows[0].y, rows[1].y, rows[2].y)),
                length(vec3(rows[0].z, rows[1].z, rows[2].z)));
}
inline float3 turnedNormal(METAL_DEVICE const float4* inverseRows, float3 n) {
    return normalize(inverseRows[0].xyz * n.x + inverseRows[1].xyz * n.y + inverseRows[2].xyz * n.z);
}

struct Softbox {
    float3 centre, halfAcross, halfUp;
    float3 front;
    float3 radiance;
    float spotShareOfPower, spotSigmaOverHalfSize;
    float shareOfSpotOnCloth;
    float isRound;
};

SHARED_CONSTANT int kMostSoftboxes = 4;

struct Room {
    Softbox softboxes[kMostSoftboxes];
    int softboxCount;
    float3 skyColor;
    float skyBrightnessAtHorizon, skyBrightnessAddedOverhead;
    int hasPaper;
    float3 paperColor;
    float2 tableCentreMetres, tableHalfSizeMetres;
    float paperFloorZMetres, tableTopZMetres;
    float paperFlatRadiusMetres, paperCurveRadiusMetres, paperWallHeightMetres;
    float wallLampBrightness;
    float3 wallLight;
    int lightRigIndex;
    int hasPhoto;
    int photoTexelsAcross[3];
    METAL_DEVICE const uint* photoTexels;
    float3 photoLow, photoHigh;
    float2 photoWindowLow, photoWindowHigh;
    float photoBrightness;
};

struct View {
    float3 eye, forward;
    float3 right, up;
    int width, height;
    float lensRadiusMetres = 0.0f, focusMetres = 1.0f;
};

struct Surface {
    float3 position;
    float3 rayStart;
    float3 facetNormal;
    float3 normal;
    float3 matte, mirror, glow;
    float roughness;
    float coat;  // 0 or 1. As a bool or an int it makes Metal's compiler put random blue blocks into the previews.
    bool isTranslucent = false;
    float hasPrintLines = 0.0f;
};

struct Found {
    float distance;
    int thing;
    float3 position, positionOnRoundSurface, facetNormal, normal;
    float3 localPosition, localFacetNormal;
};

inline float selfHitMargin(float3 p) { return 4e-6f * (1.0f + brightest(abs(p))); }

inline float3 pointOnRoundSurfaceByHanikasMethod(float3 p, METAL_DEVICE const Corner& a, METAL_DEVICE const Corner& b,
                                  METAL_DEVICE const Corner& c, float u, float v) {
    const float3 fromA = p - a.position;
    const float3 fromB = p - b.position;
    const float3 fromC = p - c.position;
    return p - (a.normal * (min(dot(fromA, a.normal), 0.0f) * (1.0f - u - v)) +
                b.normal * (min(dot(fromB, b.normal), 0.0f) * u) + c.normal * (min(dot(fromC, c.normal), 0.0f) * v));
}

inline void describeTrianglePoint(METAL_DEVICE const Corner& a, METAL_DEVICE const Corner& b,
                                  METAL_DEVICE const Corner& c, float u, float v,
                                  METAL_DEVICE const Placement& placement, METAL_THREAD Found& found) {
    const float w = 1.0f - u - v;
    const float3 normal = a.normal * w + b.normal * u + c.normal * v;
    const float3 across = cross(b.position - a.position, c.position - a.position);
    const float3 local = a.position * w + b.position * u + c.position * v;
    found.localPosition = local;
    found.localFacetNormal = normalize(dot(across, normal) < 0.0f ? -across : across);
    found.position = transformPoint(placement.toWorld, local);
    found.positionOnRoundSurface =
        transformPoint(placement.toWorld, pointOnRoundSurfaceByHanikasMethod(local, a, b, c, u, v));
    found.facetNormal = turnedNormal(placement.toLocal, found.localFacetNormal);
    found.normal = dot(normal, normal) > 0.0f ? turnedNormal(placement.toLocal, normal) : found.facetNormal;
}

}
