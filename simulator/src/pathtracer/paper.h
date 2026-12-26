#pragma once

#include "scene_types.h"

namespace pathtracer {

struct PaperSide {
    float distanceOutside;
    float3 outward;
};

inline float3 paperOrigin(METAL_CONSTANT const Room& room) {
    return vec3(room.tableCentreMetres.x, room.tableCentreMetres.y, room.paperFloorZMetres);
}

inline PaperSide paperSideAt(METAL_CONSTANT const Room& room, float3 fromPaperOrigin) {
    const float3 p = fromPaperOrigin;
    const float radius = length(p.xy);
    const float2 out = radius > 1e-6f ? p.xy / radius : vec2(1.0f, 0.0f);
    const float intoCurve = radius - room.paperFlatRadiusMetres;
    const float belowCurveTop = room.paperCurveRadiusMetres - p.z;
    PaperSide side;
    if (intoCurve > 0.0f && belowCurveTop > 0.0f) {
        const float fromCurveCentre = sqrt(intoCurve * intoCurve + belowCurveTop * belowCurveTop);
        side.outward = vec3(out.x * intoCurve, out.y * intoCurve, -belowCurveTop) / max(fromCurveCentre, 1e-6f);
        side.distanceOutside = fromCurveCentre - room.paperCurveRadiusMetres;
        return side;
    }
    const float behindWall = radius - room.paperFlatRadiusMetres - room.paperCurveRadiusMetres;
    const float belowFloor = -p.z;
    if (behindWall > belowFloor) {
        side.outward = vec3(out.x, out.y, 0.0f);
        side.distanceOutside = behindWall;
        return side;
    }
    side.outward = vec3(0.0f, 0.0f, -1.0f);
    side.distanceOutside = belowFloor;
    return side;
}

inline float distanceToPaper(METAL_CONSTANT const Room& room, Ray ray) {
    const float3 from = ray.origin - paperOrigin(room);
    const float radius = room.paperFlatRadiusMetres + room.paperCurveRadiusMetres;
    const bool startsInside = dot(from.xy, from.xy) <= radius * radius && from.z >= 0.0f;
    if (!startsInside) return kNoHitDistanceMetres;

    float distance = ray.direction.z < 0.0f ? -from.z / ray.direction.z : kNoHitDistanceMetres;
    const float a = dot(ray.direction.xy, ray.direction.xy);
    if (a > 1e-12f) {
        const float b = dot(from.xy, ray.direction.xy);
        const float c = dot(from.xy, from.xy) - radius * radius;
        distance = min(distance, (sqrt(max(b * b - a * c, 0.0f)) - b) / a);
    }
    if (distance >= kNoHitDistanceMetres) return kNoHitDistanceMetres;

    const int kMaxStepsBack = 12;
    for (int i = 0; i < kMaxStepsBack; ++i) {
        const PaperSide side = paperSideAt(room, from + ray.direction * distance);
        const float slope = dot(side.outward, ray.direction);
        if (side.distanceOutside < 1e-6f || slope < 1e-6f) break;
        distance -= side.distanceOutside / slope;
    }
    return max(distance, 0.0f);
}

inline float distanceAlongPaperFromMiddle(METAL_CONSTANT const Room& room, float3 fromPaperOrigin) {
    const float3 p = fromPaperOrigin;
    const float radius = length(p.xy);
    const float curveAngle =
        atan2(max(radius - room.paperFlatRadiusMetres, 0.0f), max(room.paperCurveRadiusMetres - p.z, 1e-6f));
    return min(radius, room.paperFlatRadiusMetres) +
           (radius > room.paperFlatRadiusMetres ? room.paperCurveRadiusMetres * curveAngle : 0.0f) +
           max(p.z - room.paperCurveRadiusMetres, 0.0f);
}

inline float3 lightFromWallLamps(METAL_CONSTANT const Room& room, float3 position, float3 normal,
                                 float distanceAlongPaper) {
    if (room.wallLampBrightness <= 0.0f) return vec3(0.0f);
    const float kFadeStartMetres = 0.35f;
    const float kFullWallLampsMetres = 3.2f;
    const float kFullFillLightMetres = 1.8f;
    const float3 wallLampColor = vec3(0.98f, 0.99f, 1.02f) * room.wallLight;
    float3 light = wallLampColor *
                   (room.wallLampBrightness * smoothstep(kFadeStartMetres, kFullWallLampsMetres, distanceAlongPaper));
    const float fillLightShare = smoothstep(kFadeStartMetres, kFullFillLightMetres, distanceAlongPaper);
    for (int i = 0; i < room.softboxCount; ++i) {
        METAL_CONSTANT const Softbox& softbox = room.softboxes[i];
        const float3 toLamp = softbox.centre - position;
        const float distance2 = dot(toLamp, toLamp);
        const float3 toward = toLamp / sqrt(distance2);
        const float missingBehindLamp = 1.0f - max(-dot(toward, softbox.front), 0.0f);
        light += softbox.radiance * (fillLightShare * 4.0f * length(softbox.halfAcross) * length(softbox.halfUp) *
                                 missingBehindLamp * max(dot(normal, toward), 0.0f) / distance2);
    }
    return light;
}

inline Surface paperSurfaceAt(METAL_CONSTANT const Room& room, float3 position) {
    const float3 fromPaperOrigin = position - paperOrigin(room);
    const float3 normal = -paperSideAt(room, fromPaperOrigin).outward;
    const float distanceAlongPaper = distanceAlongPaperFromMiddle(room, fromPaperOrigin);
    Surface surface;
    surface.position = position;
    surface.facetNormal = normal;
    surface.normal = normal;
    surface.rayStart = position + surface.facetNormal * 1e-5f;
    surface.matte = room.paperColor;
    surface.mirror = vec3(0.0f);
    surface.glow = room.paperColor / kPi * lightFromWallLamps(room, position, normal, distanceAlongPaper);
    surface.roughness = 1.0f;
    surface.coat = 0.0f;
    return surface;
}

}
