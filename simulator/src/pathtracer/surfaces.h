#pragma once

#include "patterns.h"
#include "scene_types.h"

namespace pathtracer {

inline float randomFromNumber(float n) { return fract(preciseSin(n * 12.9898f) * 43758.5453f); }

inline float smoothNoise(float x) {
    const float whole = floor(x);
    const float part = x - whole;
    const float smoothPart = part * part * (3.0f - 2.0f * part);
    return mix(randomFromNumber(whole), randomFromNumber(whole + 1.0f), smoothPart) * 2.0f - 1.0f;
}

inline float randomFromPoint(float2 p) {
    float3 q = fract(vec3(p.x, p.y, p.x) * 0.1031f);
    q += dot(q, q.yzx + 33.33f);
    return fract((q.x + q.y) * q.z);
}

inline float smoothBlotches(float2 at, float size) {
    const float2 p = at / size;
    const float2 whole = floor(p);
    float2 part = p - whole;
    part = part * part * (3.0f - 2.0f * part);
    const float below = mix(randomFromPoint(whole), randomFromPoint(whole + vec2(1.0f, 0.0f)), part.x);
    const float above =
        mix(randomFromPoint(whole + vec2(0.0f, 1.0f)), randomFromPoint(whole + vec2(1.0f, 1.0f)), part.x);
    return mix(below, above, part.y) * 2.0f - 1.0f;
}

SHARED_CONSTANT float kTableCornerRadiusOnChipMetres = 0.03f;

inline float distanceOutsideTable(float2 halfSize, float2 fromCentre) {
    const float2 q = abs(fromCentre) - halfSize + kTableCornerRadiusOnChipMetres;
    return length(max(q, vec2(0.0f, 0.0f))) + min(max(q.x, q.y), 0.0f) - kTableCornerRadiusOnChipMetres;
}

inline bool isOnGridLine(float2 at, float2 fromCentre, float2 halfSize, float halfLineWidth) {
    const float kSpacing = 0.1f;
    const float kMarginAtTableEdge = 0.012f;
    const float2 toLine = abs(fract(at / kSpacing - 0.5f) - 0.5f) * kSpacing;
    return min(toLine.x, toLine.y) < halfLineWidth &&
           -distanceOutsideTable(halfSize, fromCentre) > kMarginAtTableEdge;
}

// The lines are light and thin on a dark top. On a light one they are dark, wider and stronger, as the grain of wood has lines too.
struct GridInk {
    float3 color;
    float opacity;
    float halfLineWidth;
};

inline GridInk gridInkOn(float3 colorOfTop) {
    if (luminance(colorOfTop) < 0.2f) return GridInk{vec3(0.46f, 0.47f, 0.47f), 0.42f, 0.00035f};
    return GridInk{vec3(0.05f, 0.05f, 0.05f), 0.85f, 0.0005f};
}

inline float3 withGridInk(float3 color, GridInk ink, float2 at) {
    return mix(color, ink.color, ink.opacity * (0.9f + 0.1f * smoothBlotches(at + 2.3f, 0.004f)));
}

struct Linoleum {
    float3 color;
    float shine;
};

inline Linoleum linoleumAt(METAL_CONSTANT const Room& room, float2 at) {
    const float mottling = 0.045f * smoothBlotches(at, 0.0009f) + 0.035f * smoothBlotches(at + 0.3f, 0.0027f) +
                           0.02f * smoothBlotches(at + 0.7f, 0.06f);
    const float2 turnedAt = vec2(0.8f * at.x + 0.6f * at.y, -0.6f * at.x + 0.8f * at.y);
    Linoleum linoleum;
    linoleum.shine = 1.0f + 0.16f * smoothBlotches(at + 1.7f, 0.038f) + 0.10f * smoothBlotches(turnedAt, 0.011f);
    linoleum.color = vec3(0.115f, 0.118f, 0.122f) * (1.0f + mottling);
    const float kCellSize = 0.012f;
    const float2 cell = floor(at / kCellSize);
    const float2 inCell = at / kCellSize - cell;
    const float random = randomFromPoint(cell);
    if (random > 0.62f) {
        const float2 centre =
            vec2(0.15f + 0.7f * randomFromPoint(cell + 17.0f), 0.15f + 0.7f * randomFromPoint(cell + 31.0f));
        const float size = mix(0.00035f, 0.00080f, fract(random * 37.0f));
        const float distance = length(inCell - centre) * kCellSize;
        linoleum.color += 0.035f * (1.0f - smoothstep(0.5f * size, 1.2f * size, distance));
    }
    const GridInk ink = gridInkOn(linoleum.color);
    if (room.showsTableGrid && isOnGridLine(at, at - room.tableCentreMetres, room.tableHalfSizeMetres, ink.halfLineWidth)) {
        linoleum.color = withGridInk(linoleum.color, ink, at);
    }
    return linoleum;
}

inline float3 plywoodColor(METAL_CONSTANT const Room& room, float3 position, float3 normal) {
    const float kPlyThickness = 0.00139f;
    const float along = position.x + position.y;
    const float height =
        position.z - room.paperFloorZMetres + 0.00012f * smoothBlotches(vec2(along, position.z * 0.5f), 0.02f);
    const float layer = height / kPlyThickness;
    const float nearestJoint = round(layer);
    const float fromJoint = layer - nearestJoint;
    const float ply = fromJoint > 0.0f ? nearestJoint : nearestJoint - 1.0f;
    const bool isEvenPly = ply - 2.0f * floor(ply / 2.0f) < 0.5f;
    const float facesX = square(normal.y) / max(dot(normal.xy, normal.xy), 1e-6f);
    const float endGrain = isEvenPly ? facesX : 1.0f - facesX;
    const float grain = mix(smoothBlotches(vec2(along * 0.08f, position.z), 0.0003f),
                            smoothBlotches(vec2(along, position.z), 0.00035f), endGrain);
    const float3 wood = mix(vec3(0.620f, 0.480f, 0.325f), vec3(0.450f, 0.325f, 0.205f), endGrain) *
                        (1.0f + 0.10f * grain + 0.14f * (randomFromPoint(vec2(ply, 3.0f)) - 0.5f) +
                         0.08f * smoothBlotches(vec2(along, 20.0f * position.z), 0.045f));
    const bool isGlueLine = abs(fromJoint) < 0.075f;
    return isGlueLine ? wood * 0.55f : wood;
}

inline void applyLinoleumOnPlywood(METAL_CONSTANT const Room& room, METAL_THREAD Surface& surface) {
    const bool onTop = room.tableTopZMetres - surface.position.z < 0.0021f;
    if (onTop) {
        const Linoleum linoleum = linoleumAt(room, surface.position.xy);
        surface.matte = linoleum.color;
        surface.mirror = vec3(0.04f * linoleum.shine);
        surface.roughness = 0.15f;
    } else {
        surface.matte = plywoodColor(room, surface.position, surface.normal);
        surface.mirror = vec3(0.04f * 0.5f);
        surface.roughness = 0.27f;
    }
}

inline float3 diagonalAcrossFlatTop(float3 up) { return normalize(vec3(up.y + up.z, up.z + up.x, up.x + up.y)); }

inline void applyPrintLines(METAL_THREAD const Found& found, METAL_DEVICE const Placement& placement,
                            METAL_THREAD Surface& surface) {
    const float kLayerHeightMetres = 0.0002f;
    const float kNozzleStrokeWidthMetres = 0.00042f;
    const float3 up = placement.look.patternAlong;
    const bool onFlatTop = abs(dot(found.localFacetNormal, up)) > 0.95f;
    const float3 acrossLines = onFlatTop ? diagonalAcrossFlatTop(up) : up;
    const float lines =
        dot(found.localPosition, acrossLines) / (onFlatTop ? kNozzleStrokeWidthMetres : kLayerHeightMetres);
    const float unevenness =
        smoothNoise(lines) + smoothNoise(lines / 5.0f + 7.0f) + smoothNoise(lines / 23.0f + 14.0f);
    float3 tilt = transformDirection(placement.toWorld, acrossLines);
    tilt -= surface.normal * dot(tilt, surface.normal);
    surface.normal =
        normalize(surface.normal + tilt * (0.16f * sin(2.0f * kPi * fract(lines)) + 0.03f * unevenness));
    surface.matte *= 1.0f + 0.008f * unevenness;
    surface.roughness = clamp(surface.roughness + (onFlatTop ? -0.08f : 0.06f * unevenness), 0.3f, 0.7f);
}

inline float3 placeInPattern(METAL_THREAD const Found& found, METAL_DEVICE const Placement& placement) {
    return inAxesOfPattern(found.localPosition * stretchOf(placement.toWorld), placement.look.patternAlong);
}

inline void applyScratches(METAL_THREAD const Found& found, METAL_DEVICE const Placement& placement,
                           METAL_THREAD Surface& surface) {
    const float3 along = normalize(transformDirection(placement.toWorld, placement.look.patternAlong));
    const float lean = leanOfScratches(placeInPattern(found, placement), 0.0f);
    surface.mirror *= brightnessOfScratches(surface.normal, along, lean);
    surface.normal = normalOnScratches(surface.normal, along, lean);
}

struct ServoEdge {
    bool isRounded;
    float3 normal;
    float wear;
};

struct ServoSide {
    float distanceMm;
    float3 outward;
};

inline ServoSide nearestServoSide(float2 atMm, float signX, float signY) {
    const float kDiagonal = 0.70711f;
    const float kHalfWidthMm = 12.4f;
    const float kHalfLengthMm = 22.7f;
    const float kCentreToSlantedSideMm = 22.7f;
    const float toYSide = kHalfWidthMm - atMm.y;
    const float toXSide = kHalfLengthMm - abs(atMm.x);
    const float toSlantedSide = kCentreToSlantedSideMm - (atMm.x + atMm.y) * kDiagonal;
    ServoSide side;
    side.distanceMm = min(min(toYSide, toXSide), toSlantedSide);
    side.outward = vec3(kDiagonal, kDiagonal * signY, 0.0f);
    if (side.distanceMm == toXSide) side.outward = vec3(signX, 0.0f, 0.0f);
    if (side.distanceMm == toYSide) side.outward = vec3(0.0f, signY, 0.0f);
    return side;
}

inline ServoEdge servoEdgeAt(float3 pMm, float3 facetNormal) {
    const float kRimWidthMm = 0.7f;
    const float kLongEdgeRadiusMm = 2.0f;
    const float2 longEdgeCentre1Mm = vec2(18.87f, 10.40f);
    const float2 longEdgeCentre2Mm = vec2(20.70f, 8.57f);
    const float kLowerEndStartMm = 7.2f;
    const float kHalfHeightMm = 15.9f;
    const float kHalfHeightOfLowerEndMm = 14.4f;
    const float2 atMm = vec2(pMm.x, abs(pMm.y));
    const float signX = pMm.x < 0.0f ? -1.0f : 1.0f;
    const float signY = pMm.y < 0.0f ? -1.0f : 1.0f;
    const float signZ = pMm.z < 0.0f ? -1.0f : 1.0f;
    const float halfHeightMm = pMm.x < kLowerEndStartMm ? kHalfHeightMm : kHalfHeightOfLowerEndMm;
    float3 normal = facetNormal;
    float toEdgeMm = kRimWidthMm;
    if (abs(facetNormal.z) < 0.5f) {
        const float2 from1 = atMm - longEdgeCentre1Mm;
        const float2 from2 = atMm - longEdgeCentre2Mm;
        const bool onEdge1 = from1.x > 0.0f && from1.y > from1.x;
        const bool onEdge2 = from2.y > 0.0f && from2.x > from2.y;
        const float2 fromCentre = onEdge1 ? from1 : from2;
        const float radiusMm = length(fromCentre);
        if ((onEdge1 || onEdge2) && abs(radiusMm - kLongEdgeRadiusMm) < 0.3f) {
            normal = vec3(fromCentre.x, pMm.y < 0.0f ? -fromCentre.y : fromCentre.y, 0.0f) / radiusMm;
        }
        toEdgeMm = halfHeightMm - abs(pMm.z);
        if (toEdgeMm >= 0.0f && toEdgeMm < kRimWidthMm) {
            normal = normalize(normal + vec3(0.0f, 0.0f, signZ * (1.0f - toEdgeMm / kRimWidthMm)));
        }
    } else if (abs(abs(pMm.z) - halfHeightMm) < 0.1f) {
        const ServoSide side = nearestServoSide(atMm, signX, signY);
        toEdgeMm = side.distanceMm;
        if (toEdgeMm >= 0.0f && toEdgeMm < kRimWidthMm) {
            normal = normalize(normal + side.outward * (1.0f - toEdgeMm / kRimWidthMm));
        }
    }
    ServoEdge edge;
    edge.normal = normal;
    edge.isRounded = dot(normal, facetNormal) <= 0.99999f;
    edge.wear = toEdgeMm >= 0.0f ? saturate(1.0f - toEdgeMm / kRimWidthMm) : 0.0f;
    return edge;
}

inline float nearestCableContactMm(float distanceFromMiddleMm) {
    if (distanceFromMiddleMm < 3.85f) return 2.73f;
    if (distanceFromMiddleMm < 6.3f) return 5.0f;
    return 7.6f;
}

inline void applyServoCableHole(float3 pMm, METAL_THREAD Surface& surface) {
    const float along = abs(pMm.y);
    const float fromContactMm = length(vec2(pMm.x + 1.55f, along - nearestCableContactMm(along)));
    if (fromContactMm < 0.32f) {
        surface.matte = vec3(0.0f);
        surface.mirror = vec3(0.70f, 0.60f, 0.40f);
        surface.roughness = 0.40f;
    } else if (fromContactMm < 0.80f) {
        surface.matte = vec3(0.002f);
        surface.mirror = vec3(0.004f);
    }
}

inline void applyServoCase(float3 pMm, float3 localFacetNormal, bool seenFromBehind,
                           METAL_DEVICE const Placement& placement, METAL_THREAD Surface& surface) {
    const float toGrooveMm = min(abs(pMm.z - 8.4f), abs(pMm.z + 4.4f));
    surface.matte *= 1.0f - 0.2f * (1.0f - smoothstep(0.07f, 0.13f, toGrooveMm));
    const bool onLabel = pMm.z > 16.9f && abs(pMm.x + 9.9f) < 7.95f && abs(pMm.y) < 5.5f;
    if (onLabel) {
        surface.mirror = vec3(0.04f);
        surface.roughness = 0.30f;
    }
    const ServoEdge edge = servoEdgeAt(pMm, localFacetNormal);
    surface.mirror = mix(surface.mirror, vec3(0.04f), edge.wear);
    surface.roughness = mix(surface.roughness, 0.35f, edge.wear);
    const float blotches = smoothBlotches(vec2(pMm.x + pMm.z, pMm.y - pMm.z), 4.0f);
    surface.matte += vec3(0.03f) * (edge.wear * edge.wear * saturate(0.5f + blotches));
    if (edge.isRounded) {
        surface.normal = turnedNormal(placement.toLocal, seenFromBehind ? -edge.normal : edge.normal);
    }
}

// Sizes in millimetres, from the maker's drawing (Feetech ST-3215-C044).
inline void applyServo(METAL_THREAD const Found& found, bool seenFromBehind, METAL_DEVICE const Placement& placement,
                       METAL_THREAD Surface& surface) {
    const float3 pMm = found.localPosition * 1000.0f;
    const float2 discCentreMm = vec2(12.4f, 0.0f);
    const float kDiscRadiusMm = 10.15f;
    const bool onMetalDisc = length(pMm.xy - discCentreMm) < kDiscRadiusMm && (pMm.z > 16.15f || pMm.z < -15.55f);
    const bool onCablePlug = abs(pMm.x + 1.6f) < 1.1f && pMm.z < -15.95f;
    surface.mirror = vec3(0.010f);
    if (onMetalDisc) {
        surface.matte = vec3(0.0f);
        surface.mirror = vec3(0.80f);
        surface.roughness = abs(found.localFacetNormal.z) > 0.5f ? 0.35f : 0.20f;
    } else if (onCablePlug) {
        if (pMm.z < -19.3f) applyServoCableHole(pMm, surface);
    } else {
        applyServoCase(pMm, found.localFacetNormal, seenFromBehind, placement, surface);
    }
}

// How wide a pixel is there tells how much of a fine pattern it can show. It is 0 where many rays in each pixel find that out.
inline Surface surfaceOf(METAL_THREAD const Found& found, METAL_DEVICE const Placement& placement,
                         METAL_CONSTANT const Room& room, float3 toEye, bool isSeenSharply, float pixelMetres = 0.0f) {
    METAL_DEVICE const Look& look = placement.look;
    const bool seenFromBehind = dot(found.facetNormal, toEye) < 0.0f;
    Surface surface;
    surface.position = found.position;
    surface.facetNormal = seenFromBehind ? -found.facetNormal : found.facetNormal;
    surface.normal = seenFromBehind ? -found.normal : found.normal;
    surface.glow = vec3(0.0f);
    surface.coat = 1.0f;
    surface.isTranslucent = look.scatterDistanceMetres > 0.0f && isSeenSharply;
    surface.matte = look.color * (1.0f - look.metallic);
    surface.mirror = mix(vec3(0.04f), look.color, look.metallic);
    surface.roughness = clamp(look.roughness, 0.03f, 1.0f);
    if (look.kind == kPrinted && isSeenSharply) {
        applyPrintLines(found, placement, surface);
    } else if (look.kind == kServo) {
        applyServo(found, seenFromBehind, placement, surface);
    } else if (look.kind == kLinoleumOnPlywood) {
        applyLinoleumOnPlywood(room, surface);
    } else if (look.kind == kWood && isSeenSharply) {
        surface.matte = woodColor(look.color, placeInPattern(found, placement), 0.0f);
    } else if (look.kind == kBrushedMetal && isSeenSharply) {
        applyScratches(found, placement, surface);
    } else if (look.kind == kOakBoard && isSeenSharply) {
        surface.matte = oakColor(look.color, placeInPattern(found, placement), pixelMetres);
    }
    if (room.showsTableGrid && look.halfOfGridMetres.x > 0.0f && found.localFacetNormal.z > 0.99f && isSeenSharply) {
        const GridInk ink = gridInkOn(look.color);
        const float2 at = found.localPosition.xy;
        if (isOnGridLine(at, at, look.halfOfGridMetres, ink.halfLineWidth)) surface.matte = withGridInk(surface.matte, ink, at);
    }

    const float kMinRoughnessWhenBlurred = 0.45f;
    if (!isSeenSharply) surface.roughness = max(surface.roughness, kMinRoughnessWhenBlurred);
    const float kMinCosineToEye = 0.01f;
    const float cosineToEye = dot(surface.normal, toEye);
    if (cosineToEye < kMinCosineToEye) {
        surface.normal = normalize(surface.normal + toEye * (kMinCosineToEye - cosineToEye));
    }
    surface.rayStart = (seenFromBehind ? found.position : found.positionOnRoundSurface) +
                       surface.facetNormal * selfHitMargin(found.position);
    return surface;
}

}
