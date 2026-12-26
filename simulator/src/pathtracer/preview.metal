#include "denoise.metal"
#include "develop.metal"
#include "path.h"
#include "shader_types.h"
#include "trace.metal"

namespace pathtracer {

constant uint kFinePixelsAcrossPixel = 2u;
constant float kFinePixelSizeInPixels = 0.5f;

constant uint kNoOwner = 0u;
constant uint kPaperOwner = 1u;
constant uint kFirstThingOwner = 2u;
constant uint kOwnerOfAllFurtherThings = kFirstThingOwner + kMaxFollowedThings;
constant uint kOwnerMask = 127u;
constant uint kBareMetalFlag = 128u;
constant uint kOwnerAndFlagBits = 255u;

constant float kNearestDepth = 0.01f;
constant float kInverseDepthOfEmptiness = 0.01f;

constant int2 kNeighbours[8] = {int2(-1, -1), int2(0, -1), int2(1, -1), int2(-1, 0),
                                int2(1, 0),   int2(-1, 1), int2(0, 1),  int2(1, 1)};

struct SeenSurface {
    float3 normal;
    float inverseDepth;
    uint ownerAndFlag;
};

inline bool isEmpty(SeenSurface surface) { return surface.inverseDepth <= 0.0f; }
inline uint ownerOf(SeenSurface surface) { return surface.ownerAndFlag & kOwnerMask; }

inline uint2 packed(SeenSurface surface) {
    const float3 n = surface.normal / max(abs(surface.normal.x) + abs(surface.normal.y) + abs(surface.normal.z), 1e-9f);
    const float2 folded = (1.0f - abs(n.yx)) * select(float2(-1.0f), float2(1.0f), n.xy >= 0.0f);
    const uint octahedralNormal = pack_float_to_snorm2x16(n.z < 0.0f ? folded : n.xy);
    return uint2(octahedralNormal, (as_type<uint>(surface.inverseDepth) & ~kOwnerAndFlagBits) | surface.ownerAndFlag);
}

inline SeenSurface unpacked(uint2 bits) {
    const float2 p = unpack_snorm2x16_to_float(bits.x);
    float3 n = float3(p, 1.0f - abs(p.x) - abs(p.y));
    const float folded = max(-n.z, 0.0f);
    n.xy -= select(float2(-folded), float2(folded), n.xy >= 0.0f);
    return {normalize(n), as_type<float>(bits.y & ~kOwnerAndFlagBits), bits.y & kOwnerAndFlagBits};
}

inline uint2 sizeInFinePixels(constant Preview& preview) {
    return kFinePixelsAcrossPixel * uint2(preview.width, preview.height);
}
inline float3 directionThroughFinePixel(constant Preview& preview, constant View& view, uint2 finePixel) {
    return directionThrough(view, (float2(finePixel) + 0.5f + preview.jitter) / float2(sizeInFinePixels(preview)));
}
inline float3 directionThroughPixel(constant Preview& preview, constant View& view, uint2 pixel) {
    return directionThroughFinePixel(preview, view, pixel * kFinePixelsAcrossPixel + preview.tracedFinePixel);
}

inline SurfacePlane planeOf(constant Preview& preview, constant View& view, SeenSurface surface, float3 direction) {
    return {surface.normal, direction / surface.inverseDepth,
            2.0f * length(view.up) / float(preview.height) / surface.inverseDepth};
}

inline float likeness(thread const SurfacePlane& own, SeenSurface other, float3 otherDirection) {
    const float cosine = max(dot(own.normal, other.normal), 0.0f);
    const float cosine2 = cosine * cosine;
    const float cosine4 = cosine2 * cosine2;
    const float cosine8 = cosine4 * cosine4;
    const float cosine16 = cosine8 * cosine8;
    return cosine16 * cosine16 * likenessByPlane(own, other.normal, otherDirection / other.inverseDepth);
}

inline float distanceWeight(int2 toNeighbour) { return toNeighbour.x != 0 && toNeighbour.y != 0 ? 0.25f : 0.5f; }

inline float bilinearWeight(int2 corner, float2 fraction) {
    return (corner.x ? fraction.x : 1.0f - fraction.x) * (corner.y ? fraction.y : 1.0f - fraction.y);
}

inline float4 cubicWeights(float fraction) {
    const float t = fraction;
    const float4 weightsTimes2 = float4(((2.0f - t) * t - 1.0f) * t, (3.0f * t - 5.0f) * t * t + 2.0f,
                                        ((4.0f - 3.0f * t) * t + 1.0f) * t, (t - 1.0f) * t * t);
    return 0.5f * weightsTimes2;
}

inline float4 withSquaredNoises(float4 guide) { return float4(guide.x, guide.y * guide.y, guide.z, guide.w * guide.w); }
inline float4 withNoises(float4 guide) { return float4(guide.x, sqrt(guide.y), guide.z, sqrt(guide.w)); }
inline float2 brightnessOfMatteAndRest(float4 guide) { return guide.xz; }
inline float2 squaredNoiseOfMatteAndRest(float4 guide) { return guide.yw; }
inline float4 guideWeight(float weight) { return float2(weight, weight * weight).xyxy; }

struct ReusableLight {
    float4 matte, rest;
    float4 guide;
    float2 historyFrames;
};

struct ReprojectedPlace {
    bool exists;
    float2 inPicture;
    float inverseDepth;
    float directionChange;
    float3 point, normal;
};

constant ReprojectedPlace kNoPlaceBefore = {false, float2(-1.0f), 0.0f, 1.0f, float3(0.0f), float3(0.0f)};

inline ReprojectedPlace reprojectedIntoPictureBefore(SeenSurface surface, float3 direction, constant View& view,
                                                     device const Placement* placements, constant View& viewBefore,
                                                     device const Placement* placementsBefore) {
    ReprojectedPlace before = kNoPlaceBefore;
    const uint owner = ownerOf(surface);
    if (isEmpty(surface) || owner == kOwnerOfAllFurtherThings) return before;
    const bool isOnThing = owner >= kFirstThingOwner;
    const uint thing = isOnThing ? owner - kFirstThingOwner : 0u;
    const float3 point = view.eye + direction / surface.inverseDepth;
    const float3 pointBefore =
        isOnThing ? transformPoint(placementsBefore[thing].toWorld, transformPoint(placements[thing].toLocal, point))
                  : point;
    before.point = pointBefore;
    before.normal =
        isOnThing ? normalize(transformDirection(placementsBefore[thing].toWorld,
                                                 transformDirection(placements[thing].toLocal, surface.normal)))
                  : surface.normal;
    const float3 fromEye = pointBefore - viewBefore.eye;
    const float depth = dot(fromEye, viewBefore.forward);
    if (depth <= 1e-6f) return before;
    before.inPicture.x =
        0.5f + 0.5f * dot(fromEye, viewBefore.right) / (depth * dot(viewBefore.right, viewBefore.right));
    before.inPicture.y = 0.5f - 0.5f * dot(fromEye, viewBefore.up) / (depth * dot(viewBefore.up, viewBefore.up));
    before.inverseDepth = 1.0f / depth;
    const float3 seenBefore = normalize(fromEye);
    const float3 seenBeforeOnThingNow =
        isOnThing ? transformDirection(placements[thing].toWorld,
                                       transformDirection(placementsBefore[thing].toLocal, seenBefore))
                  : seenBefore;
    before.directionChange = length(seenBeforeOnThingNow - normalize(point - view.eye));
    before.exists = all(before.inPicture >= 0.0f) && all(before.inPicture <= 1.0f);
    return before;
}

inline bool wasThere(ReprojectedPlace place, SeenSurface other, uint2 pixelBefore, constant Preview& preview,
                     constant View& viewBefore) {
    if (abs(other.inverseDepth - place.inverseDepth) > 0.03f * place.inverseDepth) return false;
    const float2 finePixel = float2(pixelBefore * kFinePixelsAcrossPixel + preview.tracedFinePixelBefore);
    const float2 inPicture = (finePixel + 0.5f + preview.jitterBefore) /
                             float2(kFinePixelsAcrossPixel * preview.sizeBefore);
    const float3 toOther =
        viewBefore.eye + directionThrough(viewBefore, inPicture) / other.inverseDepth - place.point;
    const float pixelWidth = 2.0f * length(viewBefore.up) / float(preview.sizeBefore.y) / place.inverseDepth;
    const float distanceFromPlane = max(abs(dot(toOther, place.normal)), abs(dot(toOther, other.normal)));
    return distanceFromPlane < 0.12f * length(toOther) + 0.5f * pixelWidth && dot(other.normal, place.normal) > 0.9f;
}

inline float2 usableHistoryFramesOfMatteAndRest(float4 guide, float4 guideBefore, float2 historyFramesBefore,
                                                float directionChange, float maxHistoryFrames) {
    const float kToleratedShareOfBrightness = 0.03f;
    const float kSquaredChangeWithinNoise = 2.0f;
    const float kSquaredChangeBeyondNoise = 9.0f;
    const float kMaxDirectionChangeOverHistory = 0.1f;
    const float2 brightness = brightnessOfMatteAndRest(guide);
    const float2 brightnessBefore = brightnessOfMatteAndRest(guideBefore);
    const float2 squaredNoiseBefore = squaredNoiseOfMatteAndRest(guideBefore);
    const float2 squaredNoiseOfOneFrameBefore = squaredNoiseBefore * (historyFramesBefore + 1.0f);
    const float2 squaredNoiseNow = max(squaredNoiseOfMatteAndRest(guide), squaredNoiseOfOneFrameBefore);
    const float2 tolerance = kToleratedShareOfBrightness * max(brightness, brightnessBefore);
    const float2 squaredChangeByNoise = squaredNoiseNow + squaredNoiseBefore + tolerance * tolerance + 1e-8f;
    const float2 change = brightness - brightnessBefore;
    const float2 squaredChangeOverNoise = change * change / squaredChangeByNoise;
    const float2 unchangedShare =
        1.0f - smoothstep(kSquaredChangeWithinNoise, kSquaredChangeBeyondNoise, squaredChangeOverNoise);
    float2 usableFrames = min(historyFramesBefore * unchangedShare, maxHistoryFrames);
    usableFrames.y = min(usableFrames.y, kMaxDirectionChangeOverHistory / max(directionChange, 1e-4f));
    return usableFrames;
}

inline ReusableLight blended(ReusableLight now, ReusableLight before, float2 usableHistoryFrames) {
    const float2 newShare = 1.0f / (usableHistoryFrames + 1.0f);
    const float2 oldShare = 1.0f - newShare;
    ReusableLight light;
    light.matte = now.matte * newShare.x + before.matte * oldShare.x;
    light.rest = now.rest * newShare.y + before.rest * oldShare.y;
    light.guide = now.guide * float4(newShare.x, newShare.x * newShare.x, newShare.y, newShare.y * newShare.y) +
                  before.guide * float4(oldShare.x, oldShare.x * oldShare.x, oldShare.y, oldShare.y * oldShare.y);
    light.historyFrames = usableHistoryFrames;
    return light;
}

}

kernel void previewSurfaces(uint2 at [[thread_position_in_grid]],
                            constant Preview& preview [[buffer(kPreviewBuffer)]],
                            constant Room& room [[buffer(kRoomBuffer)]],
                            constant View& view [[buffer(kViewBuffer)]],
                            raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                            device const Placement* placements [[buffer(kPlacementsBuffer)]],
                            device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                            texture2d<uint, access::write> fineSurfaces [[texture(kFineSurfacesTexture)]],
                            texture2d<float, access::write> matteColorOut [[texture(kMatteColorTexture)]],
                            texture2d<uint, access::write> surfaces [[texture(kSurfacesTexture)]]) {
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughFinePixel(preview, view, at));
    SeenSurface surface{float3(0.0f), 0.0f, kNoOwner};
    float3 matteColor = float3(1.0f);
    float distance = kNoHitDistanceMetres;
    Found found;
    device const Placement* placement = nullptr;
    if (tracer.nearestPoint(ray, found, placement)) {
        distance = found.distance;
        surface.normal = dot(found.normal, ray.direction) > 0.0f ? -found.normal : found.normal;
        matteColor = surfaceOf(found, *placement, room, -ray.direction, true).matte;
        const bool isBareMetal = all(matteColor < 0.002f);
        surface.ownerAndFlag = min(kFirstThingOwner + uint(found.thing), kOwnerOfAllFurtherThings);
        if (isBareMetal) surface.ownerAndFlag |= kBareMetalFlag;
    } else if (room.hasPaper) {
        distance = distanceToPaper(room, ray);
        if (distance < kNoHitDistanceMetres) {
            const Surface paper = paperSurfaceAt(room, ray.origin + ray.direction * distance);
            surface.normal = paper.normal;
            surface.ownerAndFlag = kPaperOwner;
            matteColor = paper.matte;
        }
    }
    if (distance < kNoHitDistanceMetres) surface.inverseDepth = 1.0f / (distance * dot(ray.direction, view.forward));
    const uint4 packedSurface = uint4(packed(surface), 0u, 0u);
    fineSurfaces.write(packedSurface, at);
    matteColorOut.write(float4(max(matteColor, kMinMatteColor), 0.0f), at);
    const uint2 pixel = at / kFinePixelsAcrossPixel;
    if (all(at % kFinePixelsAcrossPixel == preview.tracedFinePixel)) surfaces.write(packedSurface, pixel);
}

kernel void previewExpose(uint2 inRows [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant Room& room [[buffer(kRoomBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                          raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                          device const Placement* placements [[buffer(kPlacementsBuffer)]],
                          device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                          texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                          texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                          texture2d<float, access::write> nearnessOut [[texture(kNearnessOutTexture)]]) {
    const uint2 at = uint2(inRows.x, inRows.y + preview.firstRow);
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughPixel(preview, view, at));
    float3 lightSum = float3(0.0f);
    float3 matteLightSum = float3(0.0f);
    float3 firstMatteColor = float3(0.0f);
    float squaredMatteLightSum = 0.0f;
    float squaredRestSum = 0.0f;
    float nearnessSum = 0.0f;
    Path path;
    bool pathEnded = true;
    uint finished = 0;
    while (finished < preview.samples) {
        if (pathEnded) {
            const uint sample = preview.firstSample + finished;
            path = startPath(ray, zOrderBlueNoiseRandomFor(at.x, at.y, sample, preview.seed,
                                                           kLog2OfOpenEndedSequenceLength));
        }
        pathEnded = !continuePathToNextSurface(tracer, room, coatReflectance, preview.mostBounces, path);
        if (!pathEnded) continue;
        ++finished;
        const float luminanceOfAll = luminance(path.light);
        const float luminanceOfMatte = luminance(path.lightViaFirstSurfaceMatte);
        const bool isFinite = isfinite(luminanceOfAll);
        lightSum += select(float3(0.0f), path.light, isFinite);
        matteLightSum += select(float3(0.0f), path.lightViaFirstSurfaceMatte, isFinite);
        firstMatteColor = path.firstSurface.matte;
        // Plastic that lets light in spreads it, so it has no thin shadows to keep.
        const float pixelWidth = 2.0f * length(view.up) / float(preview.height) * path.firstSurface.distance;
        if (!path.firstSurface.isTranslucent) nearnessSum += 1.0f / max(path.distanceToSecondSurface, pixelWidth);
        squaredMatteLightSum += select(0.0f, luminanceOfMatte * luminanceOfMatte, isFinite);
        squaredRestSum += select(0.0f, square(luminanceOfAll - luminanceOfMatte), isFinite);
    }
    const float count = float(preview.samples);
    const float countMinusOne = max(count - 1.0f, 1.0f);
    const float3 matteColor = max(firstMatteColor, kMinMatteColor);
    const float3 matteLight = matteLightSum / count;
    const float3 rest = max(lightSum / count - matteLight, 0.0f);
    const float matteLightNoise =
        sqrt(max(squaredMatteLightSum / count - square(luminance(matteLight)), 0.0f) / countMinusOne);
    const float restNoise = sqrt(max(squaredRestSum / count - square(luminance(rest)), 0.0f) / countMinusOne);
    matteLightOut.write(toNearestHalf4(float4(matteLight / matteColor, matteLightNoise / luminance(matteColor))), at);
    restOut.write(toNearestHalf4(float4(rest, restNoise)), at);
    nearnessOut.write(float4(nearnessSum / count), at);
}

kernel void previewGuide(uint2 at [[thread_position_in_grid]],
                         constant Preview& preview [[buffer(kPreviewBuffer)]],
                         constant int& spacing [[buffer(kSpacingBuffer)]],
                         constant View& view [[buffer(kViewBuffer)]],
                         texture2d<float, access::read> matteLight [[texture(kMatteLightTexture)]],
                         texture2d<float, access::read> rest [[texture(kRestTexture)]],
                         texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                         texture2d<float, access::read> guideIn [[texture(kGuideTexture)]],
                         texture2d<float, access::write> guideOut [[texture(kGuideOutTexture)]]) {
    const auto brightnessAndSquaredNoiseAt = [&](uint2 pixel) {
        if (spacing > 1) return withSquaredNoises(guideIn.read(pixel));
        const float4 matteLightHere = matteLight.read(pixel);
        const float4 restHere = rest.read(pixel);
        return withSquaredNoises(
            float4(luminance(matteLightHere.xyz), matteLightHere.w, luminance(restHere.xyz), restHere.w));
    };
    float4 sum = brightnessAndSquaredNoiseAt(at);
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    if (!isEmpty(own)) {
        const SurfacePlane plane = planeOf(preview, view, own, directionThroughPixel(preview, view, at));
        float weightSum = 1.0f;
        for (int i = 0; i < 8; ++i) {
            const int2 neighbour = int2(at) + kNeighbours[i] * spacing;
            if (any(neighbour < 0) || any(neighbour >= int2(preview.width, preview.height))) continue;
            const SeenSurface other = unpacked(surfaces.read(uint2(neighbour)).xy);
            if (isEmpty(other) || other.ownerAndFlag != own.ownerAndFlag) continue;
            const float weight = distanceWeight(kNeighbours[i]) *
                                 likeness(plane, other, directionThroughPixel(preview, view, uint2(neighbour)));
            sum += brightnessAndSquaredNoiseAt(uint2(neighbour)) * guideWeight(weight);
            weightSum += weight;
        }
        sum /= guideWeight(weightSum);
    }
    guideOut.write(toNearestHalf4(withNoises(sum)), at);
}

kernel void previewReuseLight(uint2 at [[thread_position_in_grid]],
                              constant Preview& preview [[buffer(kPreviewBuffer)]],
                              constant View& view [[buffer(kViewBuffer)]],
                              device const Placement* placements [[buffer(kPlacementsBuffer)]],
                              constant View& viewBefore [[buffer(kViewBeforeBuffer)]],
                              device const Placement* placementsBefore [[buffer(kPlacementsBeforeBuffer)]],
                              texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                              texture2d<float, access::read> restIn [[texture(kRestTexture)]],
                              texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                              texture2d<float, access::read> guideIn [[texture(kGuideTexture)]],
                              texture2d<float, access::write> guideOut [[texture(kGuideOutTexture)]],
                              texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                              texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                              texture2d<float, access::read> nearnessIn [[texture(kNearnessTexture)]],
                              texture2d<float, access::write> historyOut [[texture(kHistoryOutTexture)]],
                              texture2d<float, access::read> matteLightBefore [[texture(kMatteLightBeforeTexture)]],
                              texture2d<float, access::read> restBefore [[texture(kRestBeforeTexture)]],
                              texture2d<uint, access::read> surfacesBefore [[texture(kSurfacesBeforeTexture)]],
                              texture2d<float, access::read> guideBefore [[texture(kGuideBeforeTexture)]],
                              texture2d<float, access::read> historyBefore [[texture(kHistoryBeforeTexture)]]) {
    float nearness = nearnessIn.read(at).x;
    ReusableLight light = {matteLightIn.read(at), restIn.read(at), withSquaredNoises(guideIn.read(at)), float2(0.0f)};
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    ReprojectedPlace place = kNoPlaceBefore;
    if (preview.hasPictureBefore) {
        place = reprojectedIntoPictureBefore(own, directionThroughPixel(preview, view, at), view, placements,
                                             viewBefore, placementsBefore);
    }
    if (place.exists) {
        const int2 sizeBefore = int2(preview.sizeBefore);
        const float2 tracedPointInPixelBefore =
            kFinePixelSizeInPixels * (float2(preview.tracedFinePixelBefore) + 0.5f + preview.jitterBefore);
        const float2 pixelBefore = place.inPicture * float2(sizeBefore) - tracedPointInPixelBefore;
        const float2 lowCorner = floor(pixelBefore);
        const float2 fraction = pixelBefore - lowCorner;
        const float4 across = cubicWeights(fraction.x);
        const float4 down = cubicWeights(fraction.y);
        float4 matteLightSum = float4(0.0f), sharpMatteLight = float4(0.0f);
        float4 restSum = float4(0.0f), sharpRest = float4(0.0f);
        float4 guideSum = float4(0.0f);
        float3 historySum = float3(0.0f);
        float weightSum = 0.0f;
        bool allWereThere = true;
        for (int y = -1; y <= 2; ++y) {
            for (int x = -1; x <= 2; ++x) {
                const int2 corner = int2(x, y);
                const bool isNear = all(corner >= 0) && all(corner <= 1);
                if (!isNear && !allWereThere) continue;
                const int2 neighbour = int2(lowCorner) + corner;
                const bool isInside = all(neighbour >= 0) && all(neighbour < sizeBefore);
                const uint2 pixel = uint2(clamp(neighbour, int2(0), sizeBefore - 1));
                const SeenSurface other = unpacked(surfacesBefore.read(pixel).xy);
                if (!isInside || other.ownerAndFlag != own.ownerAndFlag ||
                    !wasThere(place, other, pixel, preview, viewBefore)) {
                    allWereThere = false;
                    continue;
                }
                const float4 otherMatteLight = matteLightBefore.read(pixel);
                const float4 otherRest = restBefore.read(pixel);
                sharpMatteLight += otherMatteLight * across[x + 1] * down[y + 1];
                sharpRest += otherRest * across[x + 1] * down[y + 1];
                if (!isNear) continue;
                const float weight = bilinearWeight(corner, fraction);
                matteLightSum += otherMatteLight * weight;
                restSum += otherRest * weight;
                guideSum += withSquaredNoises(guideBefore.read(pixel)) * weight;
                historySum += historyBefore.read(pixel).xyz * weight;
                weightSum += weight;
            }
        }
        if (weightSum > 0.01f) {
            const ReusableLight before = {allWereThere ? max(sharpMatteLight, 0.0f) : matteLightSum / weightSum,
                                          allWereThere ? max(sharpRest, 0.0f) : restSum / weightSum,
                                          guideSum / weightSum, historySum.xy / weightSum};
            const float2 usableHistoryFrames =
                usableHistoryFramesOfMatteAndRest(light.guide, before.guide, before.historyFrames,
                                                  place.directionChange, preview.maxHistoryFrames);
            light = blended(light, before, usableHistoryFrames);
            nearness = mix(historySum.z / weightSum, nearness, 1.0f / (before.historyFrames.x + 1.0f));
        }
    }
    matteLightOut.write(toNearestHalf4(light.matte), at);
    restOut.write(toNearestHalf4(light.rest), at);
    guideOut.write(toNearestHalf4(withNoises(light.guide)), at);
    historyOut.write(float4(light.historyFrames + 1.0f, nearness, 0.0f), at);
}

namespace pathtracer {

struct NeighbourBrightness {
    float2 darkest, secondDarkest;
    float2 brightest, secondBrightest;
    int count;
};

inline void addNeighbour(float2 brightness, thread NeighbourBrightness& all) {
    all.secondDarkest = min(all.secondDarkest, max(all.darkest, brightness));
    all.darkest = min(all.darkest, brightness);
    all.secondBrightest = max(all.secondBrightest, min(all.brightest, brightness));
    all.brightest = max(all.brightest, brightness);
    ++all.count;
}

inline float2 limitedBySecondExtremes(float2 brightness, thread const NeighbourBrightness& neighbours) {
    return min(max(brightness, neighbours.secondDarkest), neighbours.secondBrightest);
}

}

kernel void previewSmooth(uint2 at [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant int& spacing [[buffer(kSpacingBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                          texture2d<float, access::read> restIn [[texture(kRestTexture)]],
                          texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                          texture2d<float, access::read> guide [[texture(kGuideTexture)]],
                          texture2d<float, access::read> history [[texture(kHistoryTexture)]],
                          texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                          texture2d<float, access::write> restOut [[texture(kRestOutTexture)]]) {
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    if (isEmpty(own)) {
        matteLightOut.write(toNearestHalf4(float4(matteLightIn.read(at).xyz, 0.0f)), at);
        restOut.write(toNearestHalf4(float4(restIn.read(at).xyz, 0.0f)), at);
        return;
    }
    const float kReachOverDistanceToThings = 0.1f;
    const SurfacePlane plane = planeOf(preview, view, own, directionThroughPixel(preview, view, at));
    const float4 ownGuide = withSquaredNoises(guide.read(at));
    const float2 brightness = brightnessOfMatteAndRest(ownGuide);
    const float ownNearness = history.read(at).z;
    const bool isLastStep = spacing == 1;
    float3 matteLight = matteLightIn.read(at).xyz;
    float3 rest = restIn.read(at).xyz;
    float2 weightSum = float2(1.0f);
    NeighbourBrightness neighbours = {float2(kPracticallyInfinite), float2(kPracticallyInfinite), float2(0.0f),
                                      float2(0.0f), 0};
    for (int i = 0; i < 8; ++i) {
        int2 neighbour = int2(at) + kNeighbours[i] * spacing;
        if (!isLastStep) neighbour += randomShift(at, i, spacing);
        if (any(neighbour < 0) || any(neighbour >= int2(preview.width, preview.height))) continue;
        const uint2 pixel = uint2(neighbour);
        const SeenSurface other = unpacked(surfaces.read(pixel).xy);
        if (isEmpty(other) || other.ownerAndFlag != own.ownerAndFlag) continue;
        if (isLastStep) {
            const float2 otherLight =
                float2(luminance(matteLightIn.read(pixel).xyz), luminance(restIn.read(pixel).xyz));
            addNeighbour(otherLight, neighbours);
        }
        const float surfaceWeight =
            distanceWeight(kNeighbours[i]) * likeness(plane, other, directionThroughPixel(preview, view, pixel));
        if (surfaceWeight < 1e-3f) continue;
        const float4 otherGuide = withSquaredNoises(guide.read(pixel));
        const float2 allowed =
            3.0f * sqrt(squaredNoiseOfMatteAndRest(ownGuide) + squaredNoiseOfMatteAndRest(otherGuide)) +
            0.01f * brightness + 1e-6f;
        const float2 change = abs(brightnessOfMatteAndRest(otherGuide) - brightness);
        // Smoothing that reaches further than the things around would wipe out the thin shadows where things touch.
        const float3 way = directionThroughPixel(preview, view, pixel) / other.inverseDepth - plane.point;
        const float wayOverReach = length(way) * max(ownNearness, history.read(pixel).z) / kReachOverDistanceToThings;
        const float2 weight = surfaceWeight * exp(-change / allowed - wayOverReach);
        matteLight += matteLightIn.read(pixel).xyz * weight.x;
        rest += restIn.read(pixel).xyz * weight.y;
        weightSum += weight;
    }
    matteLight /= weightSum.x;
    rest /= weightSum.y;
    const bool canHaveThinShadow = ownNearness * plane.pixelWidth > 0.1f;
    if (neighbours.count >= 4 && !canHaveThinShadow) {
        const float2 smoothed = float2(luminance(matteLight), luminance(rest));
        const float2 factor = limitedBySecondExtremes(smoothed, neighbours) / max(smoothed, 1e-6f);
        matteLight *= factor.x;
        rest *= factor.y;
    }
    matteLightOut.write(toNearestHalf4(float4(matteLight, 0.0f)), at);
    restOut.write(toNearestHalf4(float4(rest, 0.0f)), at);
}

kernel void previewCompose(uint2 at [[thread_position_in_grid]],
                           constant Preview& preview [[buffer(kPreviewBuffer)]],
                           constant View& view [[buffer(kViewBuffer)]],
                           texture2d<float, access::read> matteLight [[texture(kMatteLightTexture)]],
                           texture2d<float, access::read> rest [[texture(kRestTexture)]],
                           texture2d<float, access::read> matteColor [[texture(kMatteColorTexture)]],
                           texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                           texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                           texture2d<float, access::write> lightOut [[texture(kFineLightTexture)]]) {
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    const SurfacePlane plane = planeOf(preview, view, own, directionThroughFinePixel(preview, view, at));
    const int2 size = int2(int(preview.width), int(preview.height));
    float3 matteLightSum = float3(0.0f);
    float3 restSum = float3(0.0f);
    float weightSum = 0.0f;
    const auto surfaceWeight = [&](uint2 pixel) {
        if (isEmpty(own)) return 1.0f;
        const SeenSurface other = unpacked(surfaces.read(pixel).xy);
        if (isEmpty(other)) return 1e-9f;
        if (other.ownerAndFlag != own.ownerAndFlag) return 1e-6f;
        return likeness(plane, other, directionThroughPixel(preview, view, pixel)) + 1e-4f;
    };
    const auto addNeighbourLight = [&](int2 neighbour, float positionWeight) {
        const uint2 pixel = uint2(clamp(neighbour, int2(0), size - 1));
        const float weight = positionWeight * surfaceWeight(pixel);
        matteLightSum += matteLight.read(pixel).xyz * weight;
        restSum += rest.read(pixel).xyz * weight;
        weightSum += weight;
    };
    const float2 inPreview = kFinePixelSizeInPixels * (float2(at) - float2(preview.tracedFinePixel));
    const float2 lowCorner = floor(inPreview);
    const float2 fraction = inPreview - lowCorner;
    for (int i = 0; i < 4; ++i) {
        const int2 corner = int2(i & 1, i >> 1);
        addNeighbourLight(int2(lowCorner) + corner, bilinearWeight(corner, fraction) + 1e-3f);
    }
    const bool noneShowsThisSurface = weightSum < 0.02f;
    if (noneShowsThisSurface) {
        for (int y = -1; y <= 2; ++y) {
            for (int x = -1; x <= 2; ++x) {
                const bool wasAddedAbove = x >= 0 && x <= 1 && y >= 0 && y <= 1;
                if (!wasAddedAbove) addNeighbourLight(int2(lowCorner) + int2(x, y), 0.1f);
            }
        }
    }
    const float3 light = matteLightSum / weightSum * matteColor.read(at).xyz + restSum / weightSum;
    lightOut.write(toNearestHalf4(float4(light, 1.0f)), at);
}

namespace pathtracer {

inline bool isSmallBitOfBareMetal(uint2 at, int2 size, texture2d<uint, access::read> fineSurfaces) {
    const int kDistance = 16;
    const int kMostOfTheSame = 2;
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    if (isEmpty(own) || (own.ownerAndFlag & kBareMetalFlag) == 0u) return false;
    int same = 0;
    for (int i = 0; i < 8; ++i) {
        const int2 pixel = clamp(int2(at) + kNeighbours[i] * kDistance, int2(0), size - 1);
        same += unpacked(fineSurfaces.read(uint2(pixel)).xy).ownerAndFlag == own.ownerAndFlag;
    }
    return same <= kMostOfTheSame;
}

}

kernel void previewTraceSmallMetal(uint2 at [[thread_position_in_grid]],
                                   constant Preview& preview [[buffer(kPreviewBuffer)]],
                                   constant Room& room [[buffer(kRoomBuffer)]],
                                   constant View& view [[buffer(kViewBuffer)]],
                                   device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                                   raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                                   device const Placement* placements [[buffer(kPlacementsBuffer)]],
                                   device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                                   texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                                   texture2d<float, access::write> metalLightOut [[texture(kLightTexture)]]) {
    const uint kSamples = 4u;
    const float kBrightestSample = 8.0f;
    if (!isSmallBitOfBareMetal(at, int2(sizeInFinePixels(preview)), fineSurfaces)) return;
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughFinePixel(preview, view, at));
    const uint firstSample = preview.firstSample / preview.samples * kSamples;
    float3 sum = float3(0.0f);
    for (uint i = 0; i < kSamples; ++i) {
        const Random random = zOrderBlueNoiseRandomFor(at.x, at.y, firstSample + i, preview.seed,
                                                       kLog2OfOpenEndedSequenceLength);
        const float3 light = tracePath(tracer, room, coatReflectance, ray, random, preview.mostBounces).light;
        const float brightness = luminance(light);
        if (isfinite(brightness)) sum += light * min(1.0f, kBrightestSample / max(brightness, 1e-6f));
    }
    metalLightOut.write(toNearestHalf4(float4(sum / float(kSamples), 1.0f)), at);
}

kernel void previewSmoothSmallMetal(uint2 at [[thread_position_in_grid]],
                                    constant Preview& preview [[buffer(kPreviewBuffer)]],
                                    texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                                    texture2d<float, access::read> metalLight [[texture(kLightTexture)]],
                                    texture2d<float, access::write> lightOut [[texture(kFineLightTexture)]]) {
    const int kReach = 2;
    const int2 size = int2(sizeInFinePixels(preview));
    if (!isSmallBitOfBareMetal(at, size, fineSurfaces)) return;
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    float3 sum = float3(0.0f);
    float weightSum = 0.0f;
    for (int y = -kReach; y <= kReach; ++y) {
        for (int x = -kReach; x <= kReach; ++x) {
            const int2 neighbour = int2(at) + int2(x, y);
            if (any(neighbour < 0) || any(neighbour >= size)) continue;
            const SeenSurface other = unpacked(fineSurfaces.read(uint2(neighbour)).xy);
            if (other.ownerAndFlag != own.ownerAndFlag) continue;
            if (!isSmallBitOfBareMetal(uint2(neighbour), size, fineSurfaces)) continue;
            const float3 light = metalLight.read(uint2(neighbour)).xyz;
            const float weight = exp(-float(x * x + y * y) / 4.5f) *
                                 pow(max(dot(own.normal, other.normal), 0.0f), 24.0f) / (2.0f + luminance(light));
            sum += light * weight;
            weightSum += weight;
        }
    }
    lightOut.write(toNearestHalf4(float4(sum / max(weightSum, 1e-6f), 1.0f)), at);
}

namespace pathtracer {

inline uint ownerAndFlagOrNone(SeenSurface surface) { return isEmpty(surface) ? ~0u : surface.ownerAndFlag; }

struct SurfacesAround {
    uint ownersAndFlags[9];
    uint2 nearestPixel;
    SeenSurface nearest;
};

inline SurfacesAround surfacesAround(uint2 at, int2 size, texture2d<uint, access::read> fineSurfaces) {
    SurfacesAround around;
    around.nearestPixel = at;
    around.nearest = unpacked(fineSurfaces.read(at).xy);
    for (int i = 0; i < 9; ++i) {
        const uint2 pixel = uint2(clamp(int2(at) + int2(i % 3, i / 3) - 1, int2(0), size - 1));
        const SeenSurface surface = unpacked(fineSurfaces.read(pixel).xy);
        around.ownersAndFlags[i] = ownerAndFlagOrNone(surface);
        if (!isEmpty(surface) && surface.inverseDepth > around.nearest.inverseDepth) {
            around.nearestPixel = pixel;
            around.nearest = surface;
        }
    }
    return around;
}

inline bool has(thread const SurfacesAround& around, uint ownerAndFlag) {
    for (int i = 0; i < 9; ++i) {
        if (around.ownersAndFlags[i] == ownerAndFlag) return true;
    }
    return false;
}

}

kernel void previewFollow(uint2 at [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          device const Placement* placements [[buffer(kPlacementsBuffer)]],
                          constant View& viewBefore [[buffer(kViewBeforeBuffer)]],
                          device const Placement* placementsBefore [[buffer(kPlacementsBeforeBuffer)]],
                          texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                          texture2d<uint, access::read> fineSurfacesBefore [[texture(kSurfacesBeforeTexture)]],
                          texture2d<float, access::write> depthOut [[texture(kFineDepthTexture)]],
                          texture2d<float, access::write> motionOut [[texture(kFineMotionTexture)]],
                          texture2d<float, access::write> forgetOut [[texture(kFineForgetTexture)]]) {
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    const float inverseDepth = isEmpty(own) ? kInverseDepthOfEmptiness : own.inverseDepth;
    const float2 size = float2(sizeInFinePixels(preview));
    const auto placeBefore = [&](SeenSurface surface, uint2 pixel) {
        if (isEmpty(surface)) {
            surface.inverseDepth = kInverseDepthOfEmptiness;
            surface.ownerAndFlag = kPaperOwner;
        }
        return reprojectedIntoPictureBefore(surface, directionThroughFinePixel(preview, view, pixel), view, placements,
                                            viewBefore, placementsBefore).inPicture;
    };
    float2 motion = float2(0.0f);
    bool mustForget = false;
    if (preview.hasPictureBefore) {
        motion = placeBefore(own, at) * size - (float2(at) + 0.5f + preview.jitter);

        // The scaler looks for a pixel's past where the nearest surface beside it came from. What it finds there may be
        // something that has moved away since. That would leave a trail.
        const SurfacesAround around = surfacesAround(at, int2(size), fineSurfaces);
        const float2 sizeBefore = float2(kFinePixelsAcrossPixel * preview.sizeBefore);
        const float2 pastOfNearest = placeBefore(around.nearest, around.nearestPixel) * sizeBefore +
                                     float2(at) - float2(around.nearestPixel);
        const int2 lowCorner = int2(floor(pastOfNearest - preview.jitterBefore - 0.5f));
        for (int i = 0; i < 4; ++i) {
            const int2 pixel = clamp(lowCorner + int2(i & 1, i >> 1), int2(0), int2(sizeBefore) - 1);
            const SeenSurface before = unpacked(fineSurfacesBefore.read(uint2(pixel)).xy);
            mustForget = mustForget || !has(around, ownerAndFlagOrNone(before));
        }
    }
    depthOut.write(float4(min(kNearestDepth * inverseDepth, 1.0f)), at);
    motionOut.write(float4(motion, 0.0f, 0.0f), at);
    forgetOut.write(float4(mustForget ? 1.0f : 0.0f), at);
}

kernel void previewAverageNearCells(uint2 at [[thread_position_in_grid]],
                                    constant Preview& preview [[buffer(kPreviewBuffer)]],
                                    constant BloomGrid& grid [[buffer(kNearGridBuffer)]],
                                    device float4* averagesAndCounts [[buffer(kNearBloomBuffer)]],
                                    texture2d<float, access::read> light [[texture(kFineLightTexture)]]) {
    const uint kStep = 2u;
    const uint2 size = sizeInFinePixels(preview);
    const float2 finePixelsAcrossCell = float(grid.cellPixels) * float2(size) / float2(preview.printSize);
    const uint2 from = uint2(float2(at) * finePixelsAcrossCell);
    const uint2 to = max(min(uint2(float2(at + 1u) * finePixelsAcrossCell), size), from + 1u);
    float3 sum = float3(0.0f);
    float count = 0.0f;
    for (uint y = from.y; y < to.y; y += kStep) {
        for (uint x = from.x; x < to.x; x += kStep) {
            sum += light.read(uint2(x, y)).xyz;
            count += 1.0f;
        }
    }
    averagesAndCounts[at.y * grid.cells.x + at.x] = float4(sum / count, count);
}

namespace pathtracer {

inline float3 sharpened(texture2d<float, access::read> light, uint2 at, uint2 size, uint lightPixelsAcross) {
    const float kSharpening = 0.3f;
    const auto compressed = [&](uint2 pixel) {
        const uint lightPixels = lightPixelsAcross * lightPixelsAcross;
        float3 sum = float3(0.0f);
        for (uint i = 0; i < lightPixels; ++i) {
            const uint2 inPixel = uint2(i % lightPixelsAcross, i / lightPixelsAcross);
            const float3 color = max(light.read(pixel * lightPixelsAcross + inPixel).xyz, 0.0f);
            sum += color / (1.0f + luminance(color));
        }
        return sum / float(lightPixels);
    };
    const auto uncompressed = [](float3 color) { return color / max(1.0f - luminance(color), 1e-3f); };
    const float3 own = compressed(at);
    if (any(at == 0u) || any(at + 1u >= size)) return uncompressed(own);
    const float3 above = compressed(at - uint2(0, 1)), below = compressed(at + uint2(0, 1));
    const float3 left = compressed(at - uint2(1, 0)), right = compressed(at + uint2(1, 0));
    const float3 darkest = min(own, min(min(above, below), min(left, right)));
    const float3 brightest = max(own, max(max(above, below), max(left, right)));
    const float3 sharp =
        clamp(own + kSharpening * (own - 0.25f * (above + below + left + right)), darkest, brightest);
    return uncompressed(sharp);
}

}

kernel void previewDevelop(uint2 at [[thread_position_in_grid]],
                           constant Preview& preview [[buffer(kPreviewBuffer)]],
                           constant BloomGrid& nearGrid [[buffer(kNearGridBuffer)]],
                           device const float4* nearBloom [[buffer(kNearBloomBuffer)]],
                           constant BloomGrid& farGrid [[buffer(kFarGridBuffer)]],
                           device const float4* farBloom [[buffer(kFarBloomBuffer)]],
                           device uchar4* print [[buffer(kPrintBuffer)]],
                           texture2d<float, access::read> light [[texture(kLightTexture)]]) {
    const float2 pixelCentre = float2(at) + 0.5f;
    const float3 bloom = 0.5f * (interpolatedBloom(nearBloom, nearGrid, pixelCentre) +
                                interpolatedBloom(farBloom, farGrid, pixelCentre));
    const uint2 size = preview.printSize;
    const float3 color = sharpened(light, at, size, preview.enlargedPixelsAcrossPrintPixel);
    const uchar3 rgb = developedColor(color, bloom, at, size.x, size.y);
    print[at.y * size.x + at.x] = uchar4(rgb.zyx, 255);
}
