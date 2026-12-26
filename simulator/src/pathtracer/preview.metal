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
                                                           preview.knobs[0] > 0.0f ? uint(preview.knobs[0]) : kLog2OfOpenEndedSequenceLength));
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
        const float2 tracedPointInPixelNow = kFinePixelSizeInPixels * (float2(preview.tracedFinePixel) + 0.5f + preview.jitter);
        const float2 pixelBefore = place.inPicture * float2(sizeBefore) -
                                   (tracedPointInPixelNow);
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
        if (!isLastStep && preview.knobs[1] == 0.0f) neighbour += randomShift(at, i, spacing);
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


// ---------------------------------------------------------------------------------------------------------------------
// Each lamp's light by itself, smoothed no wider than the half-shadow there is.
// knobs: 0 log2 of random sequence, 1 no shifts, 2 share of a half-shadow's width to smooth over, 3 share of the distance
// to the next surface to smooth over, 4 allowed lag, 5 most pictures of lamp light reused
namespace pathtracer {
constant float kNoReachLimit = 0.0f;
inline float knobOr(constant Preview& preview, int i, float usual) { return preview.knobs[i] != 0.0f ? preview.knobs[i] : usual; }
}

kernel void previewExposeLamps(uint2 inRows [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant Room& room [[buffer(kRoomBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                          raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                          device const Placement* placements [[buffer(kPlacementsBuffer)]],
                          device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                          texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                          texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                          texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]],
                          texture2d<float, access::write> penumbraOut [[texture(kPenumbraOutTexture)]],
                          texture2d<float, access::write> reachOut [[texture(kReachOutTexture)]]) {
    const uint2 at = uint2(inRows.x, inRows.y + preview.firstRow);
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughPixel(preview, view, at));
    float3 lightSum = float3(0.0f), matteLightSum = float3(0.0f), lampMatteSum = float3(0.0f);
    float3 firstMatteColor = float3(0.0f);
    float2 lampSum = float2(0.0f), inverseWidthSum = float2(0.0f), blockedSum = float2(0.0f);
    float squaredMatteLightSum = 0.0f, squaredRestSum = 0.0f, nearnessSum = 0.0f;
    bool isTranslucent = false;
    Path path;
    bool pathEnded = true;
    uint finished = 0;
    while (finished < preview.samples) {
        if (pathEnded) {
            const uint sample = preview.firstSample + finished;
            path = startPath(ray, zOrderBlueNoiseRandomFor(at.x, at.y, sample, preview.seed,
                                                           uint(knobOr(preview, 0, 1.0f))));
        }
        pathEnded = !continuePathToNextSurface(tracer, room, coatReflectance, preview.mostBounces, path);
        if (!pathEnded) continue;
        ++finished;
        const float luminanceOfAll = luminance(path.light);
        const float3 scattered = max(path.lightViaFirstSurfaceMatte - path.firstLampMatte, 0.0f);
        const float luminanceOfMatte = luminance(path.lightViaFirstSurfaceMatte);
        const float luminanceOfScattered = luminance(scattered);
        const bool isFinite = isfinite(luminanceOfAll);
        lightSum += select(float3(0.0f), path.light, isFinite);
        matteLightSum += select(float3(0.0f), path.lightViaFirstSurfaceMatte, isFinite);
        lampMatteSum += select(float3(0.0f), path.firstLampMatte, isFinite);
        lampSum += path.firstLampLight;
        inverseWidthSum += path.blockedInverseWidth;
        blockedSum += path.blockedCount;
        firstMatteColor = path.firstSurface.matte;
        isTranslucent = path.firstSurface.isTranslucent;
        const float pixelWidth = 2.0f * length(view.up) / float(preview.height) * path.firstSurface.distance;
        nearnessSum += 1.0f / max(path.distanceToSecondSurface, pixelWidth);
        squaredMatteLightSum += select(0.0f, luminanceOfScattered * luminanceOfScattered, isFinite);
        squaredRestSum += select(0.0f, square(luminanceOfAll - luminanceOfMatte), isFinite);
    }
    const float count = float(preview.samples);
    const float countMinusOne = max(count - 1.0f, 1.0f);
    const float3 matteColor = max(firstMatteColor, kMinMatteColor);
    const float3 matteLight = matteLightSum / count;
    const float3 scattered = max(matteLight - lampMatteSum / count, 0.0f);
    const float3 rest = max(lightSum / count - matteLight, 0.0f);
    const float noise = sqrt(max(squaredMatteLightSum / count - square(luminance(scattered)), 0.0f) / countMinusOne);
    const float restNoise = sqrt(max(squaredRestSum / count - square(luminance(rest)), 0.0f) / countMinusOne);
    const float2 lamps = lampSum / count / luminance(matteColor);
    matteLightOut.write(toNearestHalf4(float4(scattered / matteColor, noise / luminance(matteColor))), at);
    restOut.write(toNearestHalf4(float4(rest, restNoise)), at);
    lampOut.write(toNearestHalf4(float4(lamps, 0.0f, 0.0f)), at);
    penumbraOut.write(toNearestHalf4(float4(inverseWidthSum.x, blockedSum.x, inverseWidthSum.y, blockedSum.y) / count), at);
    reachOut.write(toNearestHalf4(float4(min(nearnessSum / count, 60000.0f), isTranslucent ? 1.0f : 0.0f, lamps)), at);
}

kernel void previewExposeLobes(uint2 inRows [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant Room& room [[buffer(kRoomBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                          raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                          device const Placement* placements [[buffer(kPlacementsBuffer)]],
                          device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                          texture2d<float, access::read> reachBefore [[texture(kReachBeforeTexture)]],
                          texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                          texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                          texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]],
                          texture2d<float, access::write> penumbraOut [[texture(kPenumbraOutTexture)]],
                          texture2d<float, access::write> reachOut [[texture(kReachOutTexture)]]) {
    const uint2 at = uint2(inRows.x, inRows.y + preview.firstRow);
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughPixel(preview, view, at));
    float3 restSum = float3(0.0f), matteLightSum = float3(0.0f), lampMatteSum = float3(0.0f);
    float3 firstMatteColor = float3(0.0f);
    float2 lampSum = float2(0.0f), inverseWidthSum = float2(0.0f), blockedSum = float2(0.0f);
    float squaredMatteLightSum = 0.0f, squaredRestSum = 0.0f, nearnessSum = 0.0f;
    bool isTranslucent = false;
    float imageNearnessSum = 0.0f, alpha = 1.0f;
    float2 lampsFromAfar = float2(0.0f);
    // All paths of a pixel start with the same ray.
    Found first;
    device const Placement* firstPlacement = nullptr;
    const bool hitsThing = tracer.nearestPoint(ray, first, firstPlacement);
    uint samples = preview.samples;
    if (preview.knobs[8] > 0.0f && preview.hasPictureBefore && (preview.knobs[22] != 0.0f || !(hitsThing && firstPlacement->look.scatterDistanceMetres > 0.0f))) {
        // Where light may be smoothed over many pixels, one path in each tells enough.
        const float distance = hitsThing ? first.distance : distanceToPaper(room, ray);
        const float pixelWidth = 2.0f * length(view.up) / float(preview.height) * distance;
        if (reachBefore.read(at).z * pixelWidth * preview.knobs[8] < 1.0f) samples = 1u;
    }
    const uint shineSamples = preview.knobs[21] == 0.0f ? samples : 1u;
    for (uint part = 0; part < 2u * samples; ++part) {
        const bool isMatte = part % 2u == 0u;
        if (!isMatte && part >= 2u * shineSamples) continue;
        Path path = startPath(ray, zOrderBlueNoiseRandomFor(at.x, at.y, preview.firstSample + part / 2u,
                                                            preview.seed + (isMatte ? 0u : 31u), uint(knobOr(preview, 0, 1.0f))));
        path.lobe = isMatte ? 1 : 2;
        path.lampGlintsAreSummed = preview.knobs[18] == 0.0f;
        path.skipsGlowSeenDirectly = preview.knobs[20] == 0.0f;
        path.mirroredPlasticIsPlain = preview.knobs[6] != 0.0f;
        if (continuePathFrom(tracer, room, coatReflectance, preview.mostBounces, hitsThing, first, firstPlacement, path)) {
            while (continuePathToNextSurface(tracer, room, coatReflectance, preview.mostBounces, path)) {}
        }
        const float brightness = luminance(path.light);
        if (isMatte) {
            firstMatteColor = path.firstSurface.matte;
            isTranslucent = path.firstSurface.isTranslucent;
            const float pixelWidth = 2.0f * length(view.up) / float(preview.height) * path.firstSurface.distance;
            nearnessSum += 1.0f / max(path.distanceToSecondSurface, pixelWidth);
        }
        if (!isMatte) {
            alpha = ggxAlpha(path.firstSurface.roughness);
            imageNearnessSum += 1.0f / max(path.distanceToSecondSurface, 0.0005f);
        }
        if (!isfinite(brightness)) continue;
        if (isMatte) {
            matteLightSum += path.light;
            lampsFromAfar += path.lampLightFromAfar;
            squaredMatteLightSum += brightness * brightness;
        } else {
            restSum += path.light;
            squaredRestSum += brightness * brightness;
        }
    }
    const float count = float(samples);
    const float countMinusOne = max(count - 1.0f, 1.0f);
    const float3 matteColor = max(firstMatteColor, kMinMatteColor);
    const float3 matteLight = matteLightSum / count;
    const float3 scattered = max(matteLight - lampMatteSum / count, 0.0f);
    const float shineCount = float(shineSamples);
    const float3 rest = restSum / shineCount;
    // One path alone cannot tell how much it is off.
    const float kNoiseOfOnePath = 0.7f;
    const float noise = samples == 1u ? kNoiseOfOnePath * luminance(scattered)
        : sqrt(max(squaredMatteLightSum / count - square(luminance(scattered)), 0.0f) / countMinusOne);
    const float restNoise = shineSamples == 1u ? kNoiseOfOnePath * luminance(rest)
        : sqrt(max(squaredRestSum / shineCount - square(luminance(rest)), 0.0f) / countMinusOne);
    const float2 lamps = lampSum / count / luminance(matteColor);
    matteLightOut.write(toNearestHalf4(float4(scattered / matteColor, noise / luminance(matteColor))), at);
    restOut.write(toNearestHalf4(float4(rest, restNoise)), at);
    lampOut.write(float4(min(imageNearnessSum / shineCount, 60000.0f), alpha, min(lampsFromAfar / count / luminance(matteColor), 60000.0f)), at);
    penumbraOut.write(toNearestHalf4(float4(inverseWidthSum.x, blockedSum.x, inverseWidthSum.y, blockedSum.y) / count), at);
    reachOut.write(toNearestHalf4(float4(min(nearnessSum / count, 60000.0f), isTranslucent ? 1.0f : 0.0f, lamps)), at);
}

// Averages over the surroundings how wide the half-shadows are there, with ever wider steps. The last step turns that
// into how far each kind of light may be smoothed: one over metres for lamp 0, lamp 1 and all other light.
kernel void previewSpreadReach(uint2 at [[thread_position_in_grid]],
                               constant Preview& preview [[buffer(kPreviewBuffer)]],
                               constant int& spacing [[buffer(kSpacingBuffer)]],
                               constant View& view [[buffer(kViewBuffer)]],
                               texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                               texture2d<float, access::read> penumbraIn [[texture(kPenumbraTexture)]],
                               texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                               texture2d<float, access::write> penumbraOut [[texture(kPenumbraOutTexture)]],
                               texture2d<float, access::write> reachOut [[texture(kReachOutTexture)]]) {
    const float4 ownReach = reachIn.read(at);
    float4 penumbra = penumbraIn.read(at), reach = ownReach;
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
            penumbra += penumbraIn.read(uint2(neighbour)) * weight;
            reach += reachIn.read(uint2(neighbour)) * weight;
            weightSum += weight;
        }
        penumbra /= weightSum;
        reach /= weightSum;
    }
    if (spacing > 2) reach.zw = ownReach.zw;
    if (spacing > int(knobOr(preview, 12, 2.0f))) reach.x = ownReach.x;
    reach.y = ownReach.y;
    penumbraOut.write(toNearestHalf4(penumbra), at);
    reachOut.write(toNearestHalf4(reach), at);
}

kernel void previewReach(uint2 at [[thread_position_in_grid]],
                         constant Preview& preview [[buffer(kPreviewBuffer)]],
                         texture2d<float, access::read> penumbraIn [[texture(kPenumbraTexture)]],
                         texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                         texture2d<float, access::write> reachOut [[texture(kReachOutTexture)]]) {
    const float kScatterReachMetres = 0.0015f;
    const float4 penumbra = penumbraIn.read(at), reach = reachIn.read(at);
    const float2 inverseWidth = float2(penumbra.x / max(penumbra.y, 1e-3f), penumbra.z / max(penumbra.w, 1e-3f));
    const float2 forLamps = inverseWidth / knobOr(preview, 2, 0.2f);
    const float2 blocked = penumbra.yw;
    const bool needsSmoothing = any(blocked > 0.0f && blocked < 0.995f);
    float forOther = reach.x / knobOr(preview, 3, 0.15f);
    if (reach.y > 0.0f) forOther = min(forOther, 1.0f / kScatterReachMetres);
    reachOut.write(toNearestHalf4(float4(forLamps, forOther, needsSmoothing ? 1.0f : 0.0f)), at);
}

namespace pathtracer {

// Where the mirror image that a flat, still, polished surface shows here was seen in the picture before.
inline float2 placeOfMirrorImageBefore(SeenSurface own, float3 direction, float imageNearness, constant View& view,
                                       constant View& viewBefore) {
    const float toSurface = length(direction) / own.inverseDepth;
    const float toImage = toSurface + 1.0f / max(imageNearness, 0.1f);
    const float3 fromEye = view.eye + direction / own.inverseDepth * (toImage / toSurface) - viewBefore.eye;
    const float depth = dot(fromEye, viewBefore.forward);
    if (depth <= 1e-6f) return float2(-1.0f);
    return float2(0.5f + 0.5f * dot(fromEye, viewBefore.right) / (depth * dot(viewBefore.right, viewBefore.right)),
                  0.5f - 0.5f * dot(fromEye, viewBefore.up) / (depth * dot(viewBefore.up, viewBefore.up)));
}

}

kernel void previewReuseLamps(uint2 at [[thread_position_in_grid]],
                              constant Preview& preview [[buffer(kPreviewBuffer)]],
                              constant View& view [[buffer(kViewBuffer)]],
                              device const Placement* placements [[buffer(kPlacementsBuffer)]],
                              constant View& viewBefore [[buffer(kViewBeforeBuffer)]],
                              device const Placement* placementsBefore [[buffer(kPlacementsBeforeBuffer)]],
                              texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                              texture2d<float, access::read> restIn [[texture(kRestTexture)]],
                              texture2d<float, access::read> shineIn [[texture(kLampTexture)]],
                              texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                              texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                              texture2d<float, access::read> guideIn [[texture(kGuideTexture)]],
                              texture2d<float, access::write> guideOut [[texture(kGuideOutTexture)]],
                              texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                              texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                              texture2d<float, access::write> shineReachOut [[texture(kLampOutTexture)]],
                              texture2d<float, access::write> historyOut [[texture(kHistoryOutTexture)]],
                              texture2d<float, access::read> matteLightBefore [[texture(kMatteLightBeforeTexture)]],
                              texture2d<float, access::read> restBefore [[texture(kRestBeforeTexture)]],
                              texture2d<float, access::read> shineReachBefore [[texture(kLampBeforeTexture)]],
                              texture2d<uint, access::read> surfacesBefore [[texture(kSurfacesBeforeTexture)]],
                              texture2d<float, access::read> guideBefore [[texture(kGuideBeforeTexture)]],
                              texture2d<float, access::read> historyBefore [[texture(kHistoryBeforeTexture)]]) {
    ReusableLight light = {matteLightIn.read(at), restIn.read(at), withSquaredNoises(guideIn.read(at)), float2(0.0f)};
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    const float alpha = shineIn.read(at).y;
    float imageNearness = 0.0f, imageCount = 0.0f;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const uint2 pixel = uint2(clamp(int2(at) + int2(x, y), int2(0), int2(preview.width, preview.height) - 1));
            const SeenSurface other = unpacked(surfaces.read(pixel).xy);
            if (other.ownerAndFlag != own.ownerAndFlag || dot(other.normal, own.normal) < 0.98f) continue;
            imageNearness += shineIn.read(pixel).x;
            imageCount += 1.0f;
        }
    }
    imageNearness /= max(imageCount, 1.0f);
    const float3 direction = directionThroughPixel(preview, view, at);
    ReprojectedPlace place = kNoPlaceBefore;
    if (preview.hasPictureBefore) {
        place = reprojectedIntoPictureBefore(own, direction, view, placements, viewBefore, placementsBefore);
    }
    float2 fromAfar = shineIn.read(at).zw, fromAfarBefore = float2(0.0f);
    ReusableLight before = {float4(0.0f), float4(0.0f), float4(0.0f), float2(0.0f)};
    const int2 sizeBefore = int2(preview.sizeBefore);
    const float2 tracedPointInPixelBefore =
        kFinePixelSizeInPixels * (float2(preview.tracedFinePixelBefore) + 0.5f + preview.jitterBefore);
    const float2 tracedPointInPixelNow = kFinePixelSizeInPixels * (float2(preview.tracedFinePixel) + 0.5f + preview.jitter);
    const float2 tracedPoint = tracedPointInPixelNow;
    const bool reusesMirrorImage = place.exists && preview.knobs[15] == 0.0f && alpha < 0.1f &&
                                   distance(place.point, view.eye + direction / own.inverseDepth) < 1e-5f;
    if (place.exists) {
        const float2 pixelBefore = place.inPicture * float2(sizeBefore) - tracedPoint;
        const float2 lowCorner = floor(pixelBefore);
        const float2 fraction = pixelBefore - lowCorner;
        const float4 across = cubicWeights(fraction.x);
        const float4 down = cubicWeights(fraction.y);
        float4 matteLightSum = float4(0.0f), sharpMatteLight = float4(0.0f);
        float4 restSum = float4(0.0f), sharpRest = float4(0.0f);
        float4 guideSum = float4(0.0f), historySum = float4(0.0f);
        float2 fromAfarSum = float2(0.0f);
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
                const float sharpWeight = across[x + 1] * down[y + 1];
                sharpMatteLight += otherMatteLight * sharpWeight;
                sharpRest += otherRest * sharpWeight;
                if (!isNear) continue;
                const float weight = bilinearWeight(corner, fraction);
                matteLightSum += otherMatteLight * weight;
                restSum += otherRest * weight;
                guideSum += withSquaredNoises(guideBefore.read(pixel)) * weight;
                historySum += historyBefore.read(pixel) * weight;
                fromAfarSum += shineReachBefore.read(pixel).zw * weight;
                weightSum += weight;
            }
        }
        if (weightSum > 0.01f) {
            before = {allWereThere ? max(sharpMatteLight, 0.0f) : matteLightSum / weightSum,
                      allWereThere ? max(sharpRest, 0.0f) : restSum / weightSum, guideSum / weightSum,
                      historySum.xy / weightSum};
            fromAfarBefore = fromAfarSum / weightSum;
        }
    }
    float directionChange = place.directionChange * 0.1f / clamp(preview.knobs[15] == 0.0f ? 0.5f * alpha : 0.1f, 0.01f, 0.1f);
    if (reusesMirrorImage) {
        directionChange = 0.0f;
        const float2 inPicture = placeOfMirrorImageBefore(own, direction, imageNearness, view, viewBefore);
        const float2 pixelBefore = inPicture * float2(sizeBefore) - tracedPoint;
        const float2 lowCorner = floor(pixelBefore);
        const float2 fraction = pixelBefore - lowCorner;
        const float4 across = cubicWeights(fraction.x);
        const float4 down = cubicWeights(fraction.y);
        float4 restSum = float4(0.0f), sharpRest = float4(0.0f);
        float2 guideSum = float2(0.0f);
        float historySum = 0.0f, weightSum = 0.0f;
        bool allWereThere = true;
        const float pixelWidth = 2.0f * length(view.up) / float(preview.height) / own.inverseDepth;
        for (int y = -1; y <= 2; ++y) {
            for (int x = -1; x <= 2; ++x) {
                const int2 corner = int2(x, y);
                const bool isNear = all(corner >= 0) && all(corner <= 1);
                if (!isNear && !allWereThere) continue;
                const int2 neighbour = int2(lowCorner) + corner;
                const bool isInside = all(neighbour >= 0) && all(neighbour < sizeBefore);
                const uint2 pixel = uint2(clamp(neighbour, int2(0), sizeBefore - 1));
                const SeenSurface other = unpacked(surfacesBefore.read(pixel).xy);
                bool isUsable = isInside && other.ownerAndFlag == own.ownerAndFlag && dot(other.normal, own.normal) > 0.98f;
                if (isUsable) {
                    const float2 finePixel = float2(pixel * kFinePixelsAcrossPixel + preview.tracedFinePixelBefore);
                    const float2 seenAt = (finePixel + 0.5f + preview.jitterBefore) / float2(kFinePixelsAcrossPixel * preview.sizeBefore);
                    const float3 toOther = viewBefore.eye + directionThrough(viewBefore, seenAt) / other.inverseDepth - place.point;
                    isUsable = abs(dot(toOther, own.normal)) < 0.001f + 0.5f * pixelWidth;
                }
                if (!isUsable) {
                    allWereThere = false;
                    continue;
                }
                const float4 otherRest = restBefore.read(pixel);
                sharpRest += otherRest * across[x + 1] * down[y + 1];
                if (!isNear) continue;
                const float weight = bilinearWeight(corner, fraction);
                restSum += otherRest * weight;
                guideSum += withSquaredNoises(guideBefore.read(pixel)).zw * weight;
                historySum += historyBefore.read(pixel).y * weight;
                weightSum += weight;
            }
        }
        if (weightSum > 0.01f) {
            before.rest = allWereThere ? max(sharpRest, 0.0f) : restSum / weightSum;
            before.guide.zw = guideSum / weightSum;
            before.historyFrames.y = historySum / weightSum;
        } else {
            before.historyFrames.y = 0.0f;
        }
    }
    if (any(before.historyFrames > 0.0f)) {
        float2 usableHistoryFrames = usableHistoryFramesOfMatteAndRest(light.guide, before.guide, before.historyFrames,
                                                                       directionChange, preview.maxHistoryFrames);
        if (!preview.thingsMoved) usableHistoryFrames.x = min(before.historyFrames.x, knobOr(preview, 5, 8.0f));
        if (preview.knobs[13] > 0.0f) {
            // Where two surfaces almost touch, the shadow between them is a pixel wide. Averaging over many pictures would wash it out.
            const float pixelsPerMetre = float(preview.height) * own.inverseDepth / (2.0f * length(view.up));
            const float pixelsToNextSurface = pixelsPerMetre / max(reachIn.read(at).x, 1e-3f);
            usableHistoryFrames.x = min(usableHistoryFrames.x, preview.knobs[13] * pixelsToNextSurface);
        }
        light = blended(light, before, usableHistoryFrames);
        fromAfar = mix(fromAfarBefore, fromAfar, 1.0f / (usableHistoryFrames.x + 1.0f));
    }
    // One over how far shine may be smoothed: a share of how far its lobe spreads on the way to what is mirrored.
    // A mirror image shifts less than the surface under it when the eye is near. That narrows its blur on the surface.
    const float nearnessOfEye = own.inverseDepth / length(direction);
    const float shineReach = (imageNearness + nearnessOfEye) / (knobOr(preview, 14, 0.2f) * 1.5f * alpha);
    matteLightOut.write(toNearestHalf4(light.matte), at);
    restOut.write(toNearestHalf4(light.rest), at);
    guideOut.write(toNearestHalf4(withNoises(light.guide)), at);
    shineReachOut.write(float4(min(shineReach, 60000.0f), alpha, fromAfar), at);
    historyOut.write(float4(light.historyFrames + 1.0f, 0.0f, 0.0f), at);
}

kernel void previewSmoothLamps(uint2 at [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant int& spacing [[buffer(kSpacingBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                          texture2d<float, access::read> restIn [[texture(kRestTexture)]],
                          texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                          texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                          texture2d<float, access::read> guide [[texture(kGuideTexture)]],
                          texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                          texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                          texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                          texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]]) {
    float3 matteLight = matteLightIn.read(at).xyz, rest = restIn.read(at).xyz;
    const float4 ownShine = lampIn.read(at);
    const float shineReach = ownShine.x;
    const float kFromAfarReachMetres = 0.002f;
    float2 fromAfar = ownShine.zw;
    float fromAfarWeightSum = 1.0f;
    const bool byBrightnessOnly = preview.knobs[7] != 0.0f;
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    if (!isEmpty(own)) {
        const SurfacePlane plane = planeOf(preview, view, own, directionThroughPixel(preview, view, at));
        const float4 ownGuide = withSquaredNoises(guide.read(at));
        const float2 brightness = brightnessOfMatteAndRest(ownGuide);
        const float3 ownReach = reachIn.read(at).xyz;
        float4 weightSum = float4(1.0f);
        for (int i = 0; i < 8; ++i) {
            const int2 neighbour = int2(at) + kNeighbours[i] * spacing;
            if (any(neighbour < 0) || any(neighbour >= int2(preview.width, preview.height))) continue;
            const uint2 pixel = uint2(neighbour);
            const SeenSurface other = unpacked(surfaces.read(pixel).xy);
            if (isEmpty(other) || other.ownerAndFlag != own.ownerAndFlag) continue;
            const float3 direction = directionThroughPixel(preview, view, pixel);
            const float way = length(direction / other.inverseDepth - plane.point);
            const float4 otherShine = lampIn.read(pixel);
            const float fromAfarWeight = distanceWeight(kNeighbours[i]) * exp(-0.5f * square(way / kFromAfarReachMetres));
            fromAfar += otherShine.zw * fromAfarWeight;
            fromAfarWeightSum += fromAfarWeight;
            const float surfaceWeight = distanceWeight(kNeighbours[i]) * likeness(plane, other, direction);
            if (surfaceWeight < 1e-3f) continue;
            const float3 overReach = way * max(ownReach, reachIn.read(pixel).xyz);
            const float3 byReach = exp(-0.5f * overReach * overReach);
            const float4 otherGuide = withSquaredNoises(guide.read(pixel));
            const float2 allowed =
                3.0f * sqrt(squaredNoiseOfMatteAndRest(ownGuide) + squaredNoiseOfMatteAndRest(otherGuide)) +
                0.01f * brightness + 1e-6f;
            const float2 change = abs(brightnessOfMatteAndRest(otherGuide) - brightness);
            const float2 byBrightness = exp(-change / allowed);
            const float overShineReach = way * max(shineReach, otherShine.x);
            const float4 weight = surfaceWeight * float4(byReach, byBrightnessOnly ? byBrightness.y : exp(-0.5f * overShineReach * overShineReach));
            matteLight += matteLightIn.read(pixel).xyz * weight.z;
            rest += restIn.read(pixel).xyz * weight.w;
            weightSum += weight;
        }
        matteLight /= weightSum.z;
        rest /= weightSum.w;
    }
    matteLightOut.write(toNearestHalf4(float4(matteLight, 0.0f)), at);
    restOut.write(toNearestHalf4(float4(rest, 0.0f)), at);
    lampOut.write(float4(ownShine.xy, fromAfar / fromAfarWeightSum), at);
}

// Puts the lamps' light back into the matte light, for the steps that follow.
kernel void previewJoinLamps(uint2 at [[thread_position_in_grid]],
                             constant Preview& preview [[buffer(kPreviewBuffer)]],
                             constant Room& room [[buffer(kRoomBuffer)]],
                             texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                             texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                             texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]]) {
    const float2 lamp = lampIn.read(at).xy;
    float3 light = matteLightIn.read(at).xyz;
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        light += room.softboxes[i].radiance / luminance(room.softboxes[i].radiance) * lamp[i];
    }
    matteLightOut.write(toNearestHalf4(float4(light, 0.0f)), at);
}


// ---------------------------------------------------------------------------------------------------------------------
// Lamp shadows at full picture size: one ray to each lamp from every fine pixel. What is stored is the lamp's light that
// arrives and what would arrive with nothing in the way. Their smoothed ratio times the exact unshadowed light is noise-free
// wherever a lamp is all visible or all hidden.
// knobs: 2 share of a half-shadow's width to smooth over, 4 allowed lag, 5 most pictures reused, 6 not 0 = no reuse while things move
namespace pathtracer {

// Exact enough sums over a softbox: 3 by 3 points for the even part of its cloth and 3 by 3 for the bright spot.
constant float kEvenAt[3] = {-0.7745967f, 0.0f, 0.7745967f}, kEvenWeight[3] = {0.5555556f, 0.8888889f, 0.5555556f};

inline float facingBothWays(constant Softbox& softbox, float3 from, float3 normal, float u, float v) {
    const float3 toLamp = softbox.centre + softbox.halfAcross * u + softbox.halfUp * v - from;
    const float distance2 = dot(toLamp, toLamp);
    const float3 direction = toLamp / sqrt(distance2);
    return max(dot(direction, normal), 0.0f) * max(-dot(direction, softbox.front), 0.0f) / distance2;
}

inline float unshadowedLampLight(constant Softbox& softbox, float3 from, float3 normal) {
    float even = 0.0f, spot = 0.0f;
    // Three points across that sum a glow exactly. The wide one ends at the edge of the cloth, two of its widths out.
    const bool endsAtEdge = softbox.spotSigmaOverHalfSize > 0.3f;
    const float outer = endsAtEdge ? 1.3529f : 1.7320508f, outerWeight = endsAtEdge ? 0.2113f : 0.1666667f;
    const float kSpotAt[3] = {-outer, 0.0f, outer}, kSpotWeight[3] = {outerWeight, 1.0f - 2.0f * outerWeight, outerWeight};
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            even += kEvenWeight[i] * kEvenWeight[j] * facingBothWays(softbox, from, normal, kEvenAt[i], kEvenAt[j]);
            spot += kSpotWeight[i] * kSpotWeight[j] *
                    facingBothWays(softbox, from, normal, kSpotAt[i] * softbox.spotSigmaOverHalfSize,
                                   kSpotAt[j] * softbox.spotSigmaOverHalfSize);
        }
    }
    return luminance(softbox.radiance) * quarterAreaOf(softbox) *
           ((1.0f - softbox.spotShareOfPower) * even + 4.0f * softbox.spotShareOfPower * spot);
}

// How wide the lamp is for the edge of a shadow, as the standard deviation of its light over the cloth.
inline float spreadOfLampMetres(constant Softbox& softbox) {
    const float share = softbox.spotShareOfPower;
    return sqrt(quarterAreaOf(softbox) / (share / square(softbox.spotSigmaOverHalfSize) + (1.0f - share) * 3.0f));
}

inline SurfacePlane finePlaneOf(constant Preview& preview, constant View& view, SeenSurface surface, float3 direction) {
    return {surface.normal, direction / surface.inverseDepth, length(view.up) / float(preview.height) / surface.inverseDepth};
}

inline bool wasThereFine(ReprojectedPlace place, SeenSurface other, uint2 pixelBefore, constant Preview& preview,
                         constant View& viewBefore) {
    if (abs(other.inverseDepth - place.inverseDepth) > 0.03f * place.inverseDepth) return false;
    const float2 inPicture = (float2(pixelBefore) + 0.5f + preview.jitterBefore) /
                             float2(kFinePixelsAcrossPixel * preview.sizeBefore);
    const float3 toOther =
        viewBefore.eye + directionThrough(viewBefore, inPicture) / other.inverseDepth - place.point;
    const float pixelWidth = length(viewBefore.up) / float(preview.sizeBefore.y) / place.inverseDepth;
    const float distanceFromPlane = max(abs(dot(toOther, place.normal)), abs(dot(toOther, other.normal)));
    return distanceFromPlane < 0.12f * length(toOther) + 0.5f * pixelWidth && dot(other.normal, place.normal) > 0.9f;
}

}

// The sum of a lamp's glint on a satin surface, with nothing in the way. Nine points on each part of the lamp are enough there.
inline float unshadowedLampGlint(constant Softbox& softbox, float3 from, thread const Reflection& reflection, float3 facetNormal) {
    const bool endsAtEdge = softbox.spotSigmaOverHalfSize > 0.3f;
    const float outer = endsAtEdge ? 1.3529f : 1.7320508f, outerWeight = endsAtEdge ? 0.2113f : 0.1666667f;
    const float spotWeight[3] = {outerWeight, 1.0f - 2.0f * outerWeight, outerWeight};
    const float mirror = luminance(reflection.mirror), alpha2 = reflection.alpha * reflection.alpha;
    const auto glintFrom = [&](float u, float v) {
        const float3 toLamp = softbox.centre + softbox.halfAcross * u + softbox.halfUp * v - from;
        const float distance2 = dot(toLamp, toLamp);
        const float3 direction = toLamp / sqrt(distance2);
        const float nl = dot(reflection.normal, direction);
        if (nl <= 0.0f || dot(direction, facetNormal) <= 0.0f) return 0.0f;
        const float3 halfway = normalize(direction + reflection.toEye);
        const float grazing = 1.0f - saturate(dot(reflection.toEye, halfway)), grazing2 = grazing * grazing;
        return (mirror + (1.0f - mirror) * grazing2 * grazing2 * grazing) *
               ggxDistribution(saturate(dot(reflection.normal, halfway)), alpha2) *
               smithMaskingShadowingOver4NlNv(nl, reflection.nv, alpha2) * nl *
               max(-dot(direction, softbox.front), 0.0f) / distance2;
    };
    float even = 0.0f, spot = 0.0f;
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            even += kEvenWeight[i] * kEvenWeight[j] * glintFrom(kEvenAt[i], kEvenAt[j]);
            spot += spotWeight[i] * spotWeight[j] *
                    glintFrom(float(i - 1) * outer * softbox.spotSigmaOverHalfSize, float(j - 1) * outer * softbox.spotSigmaOverHalfSize);
        }
    }
    return luminance(softbox.radiance) * quarterAreaOf(softbox) *
           ((1.0f - softbox.spotShareOfPower) * even + 4.0f * softbox.spotShareOfPower * spot);
}

// The light of a lamp is kept as a share of what an open surface facing it no worse than this would get.
inline float3 normalToCompareWith(constant Softbox& box, float3 from, float3 normal, bool walks) {
    const float kLeastCosine = 0.35f;
    const float3 toMiddle = normalize(box.centre - from);
    const float cosine = dot(normal, toMiddle);
    if (!walks || cosine >= kLeastCosine) return normal;
    const float3 across = normal - toMiddle * cosine;
    return normalize(across * (sqrt(1.0f - kLeastCosine * kLeastCosine) / max(length(across), 1e-4f)) + toMiddle * kLeastCosine);
}

// One ray to each lamp. Light that shows on plastic has walked through it first, so there the rays start where it entered.
inline void shootAtLamps(thread const HardwareTracer& tracer, constant Room& room, device const float2* coatReflectance,
                         thread const Surface& seen, thread const Reflection& reflection, float3 lampNormal,
                         thread const Found& found, device const Placement* placement, bool walks,
                         thread Random& random, thread Random& inside, thread float4& lamps, thread float4& penumbra) {
    const float kFinestOnPlasticPerMetre = 700.0f;
    float3 start = seen.rayStart, normal = lampNormal, facetNormal = seen.facetNormal;
    float weight = 1.0f, comparedWeight = 1.0f;
    if (walks) {
        const PlasticExit exit = scatterInsidePlastic(tracer, placement->look, found, inside);
        if (!exit.exists) return;
        start = exit.point.positionOnRoundSurface + exit.point.facetNormal * selfHitMargin(exit.point.position);
        normal = exit.point.normal;
        facetNormal = exit.point.facetNormal;
        weight = luminance(exit.lightLeft);
        // A thin wall sends back more in all than a thick one, by this much of what leaves through its far side.
        const float kExtraThroughWall = 0.6f;
        if (dot(found.facetNormal, exit.point.facetNormal) < -0.2f) comparedWeight = 1.0f - kExtraThroughWall;
    }
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        const LampLight lamp = sampleSoftbox(room.softboxes[i], start, random);
        if (lamp.probabilityDensity <= 0.0f) continue;
        const float3 compared = normalToCompareWith(room.softboxes[i], seen.rayStart, lampNormal, walks);
        const float light = luminance(lamp.radiance) * weight / lamp.probabilityDensity;
        lamps[2 * i + 1] += light * comparedWeight * max(dot(compared, lamp.direction), 0.0f);
        const float cosine = dot(normal, lamp.direction);
        const bool facesLamp = cosine > 0.0f && dot(lamp.direction, facetNormal) > 0.0f;
        if (!facesLamp) {
            if (walks) { penumbra[2 * i] = kFinestOnPlasticPerMetre; penumbra[2 * i + 1] = 1.0f; }
            continue;
        }
        Ray toLamp;
        toLamp.origin = start;
        toLamp.direction = lamp.direction;
        const float blocker = tracer.blockerDistance(toLamp, lamp.distance * 0.9999f);
        if (blocker >= kNoHitDistanceMetres) {
            float passes = 1.0f;
            if (walks) {
                const float comparedCosine = max(dot(compared, normalize(room.softboxes[i].centre - seen.rayStart)), 0.05f);
                passes = luminance(passageThroughCoat(reflection, cosine, coatReflectance).transmission) /
                         max(luminance(passageThroughCoat(reflection, comparedCosine, coatReflectance).transmission), 0.01f);
            }
            lamps[2 * i] += light * cosine * passes;
        } else if (blocker > 0.0f) {
            const float lampWidth = spreadOfLampMetres(room.softboxes[i]);
            const float inverseWidth = (lamp.distance - blocker) / (lampWidth * max(blocker, 1e-4f));
            penumbra[2 * i] = min(inverseWidth, walks ? kFinestOnPlasticPerMetre : 10000.0f);
            penumbra[2 * i + 1] = 1.0f;
        }
    }
}

kernel void previewSurfacesAndLamps(uint2 at [[thread_position_in_grid]],
                            constant Preview& preview [[buffer(kPreviewBuffer)]],
                            constant Room& room [[buffer(kRoomBuffer)]],
                            constant View& view [[buffer(kViewBuffer)]],
                            device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                            raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                            device const Placement* placements [[buffer(kPlacementsBuffer)]],
                            device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                            texture2d<float, access::read> reachBefore [[texture(kReachBeforeTexture)]],
                            texture2d<uint, access::write> fineSurfaces [[texture(kFineSurfacesTexture)]],
                            texture2d<float, access::write> matteColorOut [[texture(kMatteColorTexture)]],
                            texture2d<uint, access::write> surfaces [[texture(kSurfacesTexture)]],
                            texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]],
                            texture2d<float, access::write> lampFullOut [[texture(kLampFullTexture)]],
                            texture2d<float, access::write> penumbraOut [[texture(kPenumbraOutTexture)]]) {
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughFinePixel(preview, view, at));
    SeenSurface surface{float3(0.0f), 0.0f, kNoOwner};
    float3 matteColor = float3(1.0f);
    float distance = kNoHitDistanceMetres;
    Found found;
    Surface seen;
    bool isBareMetal = false;
    device const Placement* placement = nullptr;
    if (tracer.nearestPoint(ray, found, placement)) {
        distance = found.distance;
        surface.normal = dot(found.normal, ray.direction) > 0.0f ? -found.normal : found.normal;
        seen = surfaceOf(found, *placement, room, -ray.direction, true);
        matteColor = seen.matte;
        isBareMetal = all(matteColor < 0.002f);
        surface.ownerAndFlag = min(kFirstThingOwner + uint(found.thing), kOwnerOfAllFurtherThings);
        if (isBareMetal) surface.ownerAndFlag |= kBareMetalFlag;
    } else if (room.hasPaper) {
        distance = distanceToPaper(room, ray);
        if (distance < kNoHitDistanceMetres) {
            seen = paperSurfaceAt(room, ray.origin + ray.direction * distance);
            surface.normal = seen.normal;
            surface.ownerAndFlag = kPaperOwner;
            matteColor = seen.matte;
        }
    }
    float4 lamps = float4(0.0f), penumbra = float4(0.0f);
    float2 full = float2(0.0f), glint = float2(0.0f);
    if (distance < kNoHitDistanceMetres && !isBareMetal) {
        const Reflection reflection = reflectionOf(seen, -ray.direction, coatReflectance);
        // Light that has spread inside the plastic knows nothing of the print lines where it is seen.
        const float3 lampNormal = seen.isTranslucent ? surface.normal : seen.normal;
        Random random = zOrderBlueNoiseRandomFor(at.x, at.y, preview.firstSample / preview.samples, preview.seed + 77u, 0u);
        // Far from every shadow's edge one ray for four pixels tells enough. knob 1: 1 = always a ray for each pixel
        const bool isFarFromEdges = preview.knobs[1] != 1.0f && preview.hasPictureBefore &&
                                    reachBefore.read(at / kFinePixelsAcrossPixel).w == 0.0f;
        const bool tracesLamps = !isFarFromEdges || all(at % kFinePixelsAcrossPixel == preview.tracedFinePixel);
        const bool walks = false;
        for (int i = 0; i < min(room.softboxCount, 2); ++i) {
            const float3 compared = normalToCompareWith(room.softboxes[i], seen.rayStart, lampNormal, walks);
            const float cosineOfMiddle = max(dot(compared, normalize(room.softboxes[i].centre - seen.rayStart)), 0.05f);
            const float throughCoat = seen.coat == 0.0f ? 1.0f :
                luminance(reflection.coatTransmissionToEye * passageThroughCoat(reflection, cosineOfMiddle, coatReflectance).transmission);
            full[i] = unshadowedLampLight(room.softboxes[i], seen.rayStart, compared) * throughCoat / kPi;
            if (preview.knobs[18] == 0.0f && hasSatinShine(seen)) {
                glint[i] = unshadowedLampGlint(room.softboxes[i], seen.rayStart, reflection, seen.facetNormal);
            }
        }
        if (tracesLamps) {
            Random inside = zOrderBlueNoiseRandomFor(at.x, at.y, preview.firstSample / preview.samples, preview.seed + 79u, 0u);
            shootAtLamps(tracer, room, coatReflectance, seen, reflection, lampNormal, found, placement, walks, random, inside, lamps, penumbra);
        }
    }
    if (distance < kNoHitDistanceMetres) surface.inverseDepth = 1.0f / (distance * dot(ray.direction, view.forward));
    const uint4 packedSurface = uint4(packed(surface), 0u, 0u);
    fineSurfaces.write(packedSurface, at);
    matteColorOut.write(float4(max(matteColor, kMinMatteColor), 0.0f), at);
    lampOut.write(toNearestHalf4(lamps), at);
    lampFullOut.write(toNearestHalf4(float4(full, glint.x, distance < kNoHitDistanceMetres && seen.isTranslucent ? -glint.y - 1e-6f : glint.y)), at);
    penumbraOut.write(toNearestHalf4(penumbra), at);
    const uint2 pixel = at / kFinePixelsAcrossPixel;
    if (all(at % kFinePixelsAcrossPixel == preview.tracedFinePixel)) surfaces.write(packedSurface, pixel);
}

kernel void previewSpreadFine(uint2 at [[thread_position_in_grid]],
                               constant Preview& preview [[buffer(kPreviewBuffer)]],
                               constant int& spacing [[buffer(kSpacingBuffer)]],
                               constant View& view [[buffer(kViewBuffer)]],
                               texture2d<uint, access::read> surfaces [[texture(kFineSurfacesTexture)]],
                               texture2d<float, access::read> penumbraIn [[texture(kPenumbraTexture)]],
                               texture2d<float, access::read> averageIn [[texture(kLampAverageTexture)]],
                               texture2d<float, access::write> penumbraOut [[texture(kPenumbraOutTexture)]],
                               texture2d<float, access::write> averageOut [[texture(kLampAverageOutTexture)]]) {
    const float4 ownAverage = averageIn.read(at);
    float4 penumbra = penumbraIn.read(at), average = ownAverage;
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    if (!isEmpty(own)) {
        const SurfacePlane plane = finePlaneOf(preview, view, own, directionThroughFinePixel(preview, view, at));
        float weightSum = 1.0f;
        for (int i = 0; i < 8; ++i) {
            const int2 neighbour = int2(at) + kNeighbours[i] * spacing;
            if (any(neighbour < 0) || any(neighbour >= int2(sizeInFinePixels(preview)))) continue;
            const SeenSurface other = unpacked(surfaces.read(uint2(neighbour)).xy);
            if (isEmpty(other) || other.ownerAndFlag != own.ownerAndFlag) continue;
            const float weight = distanceWeight(kNeighbours[i]) *
                                 likeness(plane, other, directionThroughFinePixel(preview, view, uint2(neighbour)));
            penumbra += penumbraIn.read(uint2(neighbour)) * weight;
            if (spacing <= 4) average += averageIn.read(uint2(neighbour)) * weight;
            weightSum += weight;
        }
        penumbra /= weightSum;
        if (spacing <= 4) average /= weightSum;
    }
    penumbraOut.write(toNearestHalf4(penumbra), at);
    averageOut.write(toNearestHalf4(average), at);
}

// Four fine pixels' lamp rays gathered into one light pixel, for working out at half size how soft the shadows are there.
kernel void previewGatherLamps(uint2 at [[thread_position_in_grid]],
                               texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                               texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                               texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                               texture2d<float, access::read> penumbraIn [[texture(kPenumbraTexture)]],
                               texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                               texture2d<float, access::write> penumbraOut [[texture(kPenumbraOutTexture)]],
                               texture2d<float, access::write> reachOut [[texture(kReachOutTexture)]]) {
    const uint owner = unpacked(surfaces.read(at).xy).ownerAndFlag;
    float4 penumbra = float4(0.0f), lamp = float4(0.0f);
    float count = 0.0f;
    for (uint i = 0; i < 4; ++i) {
        const uint2 fine = at * kFinePixelsAcrossPixel + uint2(i & 1u, i >> 1u);
        if (unpacked(fineSurfaces.read(fine).xy).ownerAndFlag != owner) continue;
        penumbra += penumbraIn.read(fine);
        lamp += lampIn.read(fine);
        count += 1.0f;
    }
    const float4 reach = reachIn.read(at);
    penumbraOut.write(toNearestHalf4(penumbra / max(count, 1.0f)), at);
    reachOut.write(toNearestHalf4(float4(reach.xy, lamp.x / max(lamp.y, 1e-6f), lamp.z / max(lamp.w, 1e-6f))), at);
}

// More rays to the lamps where a shadow's soft edge is near. knob 11: how many for each fine pixel
kernel void previewMoreLampRays(uint2 at [[thread_position_in_grid]],
                            constant Preview& preview [[buffer(kPreviewBuffer)]],
                            constant Room& room [[buffer(kRoomBuffer)]],
                            constant View& view [[buffer(kViewBuffer)]],
                            device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                            raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                            device const Placement* placements [[buffer(kPlacementsBuffer)]],
                            device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                            texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                            texture2d<float, access::read> averageIn [[texture(kLampAverageTexture)]],
                            texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                            texture2d<float, access::read_write> lampOut [[texture(kLampOutTexture)]]) {
    const uint samples = uint(knobOr(preview, 11, 4.0f));
    if (reachIn.read(at / kFinePixelsAcrossPixel).w <= 0.0f) return;
    if (preview.knobs[16] > 0.0f) {
        // Only where the lamp is partly hidden close by. knob 16: how near all or nothing counts as such
        const float2 share = averageIn.read(at / kFinePixelsAcrossPixel).zw;
        if (all(share <= preview.knobs[16] || abs(share - 1.0f) <= preview.knobs[16])) return;
    }
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    if (isEmpty(own) || (own.ownerAndFlag & kBareMetalFlag) != 0u) return;
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughFinePixel(preview, view, at));
    Found found;
    Surface seen;
    device const Placement* placement = nullptr;
    if (ownerOf(own) != kPaperOwner && tracer.nearestPoint(ray, found, placement)) {
        seen = surfaceOf(found, *placement, room, -ray.direction, true);
    } else {
        seen = paperSurfaceAt(room, ray.origin + ray.direction * distanceToPaper(room, ray));
    }
    const uint log2OfSamples = samples <= 1u ? 0u : 32u - clz(samples - 1u);
    float4 lamps = lampOut.read(at), unused = float4(0.0f);
    const bool walks = false;
    const float3 lampNormal = seen.isTranslucent ? (dot(found.normal, ray.direction) > 0.0f ? -found.normal : found.normal) : seen.normal;
    const Reflection reflection = reflectionOf(seen, -ray.direction, coatReflectance);
    for (uint sample = 0; sample < samples; ++sample) {
        Random random = zOrderBlueNoiseRandomFor(at.x, at.y, (preview.firstSample / preview.samples << log2OfSamples) + sample,
                                                 preview.seed + 78u, log2OfSamples);
        Random inside = zOrderBlueNoiseRandomFor(at.x, at.y, (preview.firstSample / preview.samples << log2OfSamples) + sample,
                                                 preview.seed + 80u, log2OfSamples);
        shootAtLamps(tracer, room, coatReflectance, seen, reflection, lampNormal, found, placement, walks, random, inside, lamps, unused);
    }
    lampOut.write(toNearestHalf4(lamps), at);
}

kernel void previewReuseFineLamps(uint2 at [[thread_position_in_grid]],
                              constant Preview& preview [[buffer(kPreviewBuffer)]],
                              constant View& view [[buffer(kViewBuffer)]],
                              device const Placement* placements [[buffer(kPlacementsBuffer)]],
                              constant View& viewBefore [[buffer(kViewBeforeBuffer)]],
                              device const Placement* placementsBefore [[buffer(kPlacementsBeforeBuffer)]],
                              texture2d<uint, access::read> surfaces [[texture(kFineSurfacesTexture)]],
                              texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                              texture2d<float, access::read> averageIn [[texture(kLampAverageTexture)]],
                              texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                              texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]],
                              texture2d<float, access::write> averageOut [[texture(kLampAverageOutTexture)]],
                              texture2d<float, access::read> lampBefore [[texture(kLampBeforeTexture)]],
                              texture2d<float, access::read> averageBefore [[texture(kLampAverageBeforeTexture)]],
                              texture2d<uint, access::read> surfacesBefore [[texture(kSurfacesBeforeTexture)]]) {
    float4 lamp = lampIn.read(at);
    const float2 shareNow = averageIn.read(at / kFinePixelsAcrossPixel).zw;
    float2 share = shareNow;
    float frames = 0.0f;
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    ReprojectedPlace place = kNoPlaceBefore;
    // Few rays are blocked far from a shadow's edge, but some are. Averaged they cannot be seen, alone they are dark specks.
    const bool isNearEdge = preview.knobs[19] != 1.0f || reachIn.read(at / kFinePixelsAcrossPixel).w > 0.0f;
    if (!isNearEdge) frames = 8.0f;
    if (isNearEdge && preview.hasPictureBefore) {
        place = reprojectedIntoPictureBefore(own, directionThroughFinePixel(preview, view, at), view, placements,
                                             viewBefore, placementsBefore);
    }
    if (place.exists) {
        const int2 sizeBefore = int2(kFinePixelsAcrossPixel * preview.sizeBefore);
        const float2 pixelBefore = place.inPicture * float2(sizeBefore) - 0.5f - preview.jitter;
        const float2 lowCorner = floor(pixelBefore);
        const float2 fraction = pixelBefore - lowCorner;
        const float4 across = cubicWeights(fraction.x), down = cubicWeights(fraction.y);
        float4 lampSum = float4(0.0f), sharpLamp = float4(0.0f), averageSum = float4(0.0f);
        float weightSum = 0.0f;
        // Only a shadow's edge needs the sharper look at 16 pixels. Elsewhere the nearest four say the same.
        bool allWereThere = preview.knobs[19] != 2.0f || reachIn.read(at / kFinePixelsAcrossPixel).w > 0.0f;
        const int first = allWereThere ? -1 : 0, last = allWereThere ? 2 : 1;
        for (int y = first; y <= last; ++y) {
            for (int x = first; x <= last; ++x) {
                const int2 corner = int2(x, y);
                const bool isNear = all(corner >= 0) && all(corner <= 1);
                if (!isNear && !allWereThere) continue;
                const int2 neighbour = int2(lowCorner) + corner;
                const bool isInside = all(neighbour >= 0) && all(neighbour < sizeBefore);
                const uint2 pixel = uint2(clamp(neighbour, int2(0), sizeBefore - 1));
                const SeenSurface other = unpacked(surfacesBefore.read(pixel).xy);
                if (!isInside || other.ownerAndFlag != own.ownerAndFlag ||
                    !wasThereFine(place, other, pixel, preview, viewBefore)) {
                    allWereThere = false;
                    continue;
                }
                const float4 otherLamp = lampBefore.read(pixel);
                sharpLamp += otherLamp * across[x + 1] * down[y + 1];
                if (!isNear) continue;
                const float weight = bilinearWeight(corner, fraction);
                lampSum += otherLamp * weight;
                averageSum += averageBefore.read(pixel) * weight;
                weightSum += weight;
            }
        }
        if (weightSum > 0.01f) {
            const float4 then = allWereThere ? max(sharpLamp, 0.0f) : lampSum / weightSum;
            averageSum /= weightSum;
            frames = min(averageSum.z, preview.knobs[5] != 0.0f ? preview.knobs[5] : 8.0f);
            if (preview.thingsMoved) {
                const float2 lag = max(abs(share - averageSum.xy) - 0.015f, 0.0f);
                const float2 oldShare = min((preview.knobs[4] != 0.0f ? preview.knobs[4] : 0.01f) / max(lag, 1e-6f), 0.97f);
                const float least = min(oldShare.x, oldShare.y);
                frames = min(frames, least / (1.0f - least));
            }
            const float newShare = 1.0f / (frames + 1.0f);
            lamp = mix(then, lamp, newShare);
            share = mix(averageSum.xy, share, newShare);
        }
    }
    // Where no ray went yet, what the pixels around have seen must do. Only those of the same surface can tell: beside
    // something that has just moved away, the average of the larger pixel may be of the thing instead.
    if (any(lamp.yw <= 0.0f)) {
        float2 shareAround = shareNow;
        if (preview.knobs[23] == 0.0f) {
            float4 around = float4(0.0f);
            for (int y = -2; y <= 2; ++y) {
                for (int x = -2; x <= 2; ++x) {
                    const int2 neighbour = int2(at) + int2(x, y);
                    if (any(neighbour < 0) || any(neighbour >= int2(sizeInFinePixels(preview)))) continue;
                    const uint2 pixel = uint2(neighbour);
                    if (unpacked(surfaces.read(pixel).xy).ownerAndFlag == own.ownerAndFlag) around += lampIn.read(pixel);
                }
            }
            if (around.y > 0.0f) shareAround.x = around.x / around.y;
            if (around.w > 0.0f) shareAround.y = around.z / around.w;
        }
        if (lamp.y <= 0.0f) lamp.xy = 1e-3f * float2(shareAround.x, 1.0f);
        if (lamp.w <= 0.0f) lamp.zw = 1e-3f * float2(shareAround.y, 1.0f);
    }
    lampOut.write(toNearestHalf4(lamp), at);
    averageOut.write(toNearestHalf4(float4(share, frames + 1.0f, 0.0f)), at);
}

kernel void previewSmoothFineLamps(uint2 at [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant int& spacing [[buffer(kSpacingBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          texture2d<uint, access::read> surfaces [[texture(kFineSurfacesTexture)]],
                          texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                          texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                          texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]]) {
    float4 lamp = lampIn.read(at);
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    const float4 reachHere = reachIn.read(at / kFinePixelsAcrossPixel);
    if (!isEmpty(own) && reachHere.w > 0.0f) {
        const SurfacePlane plane = finePlaneOf(preview, view, own, directionThroughFinePixel(preview, view, at));
        const float2 ownReach = reachHere.xy;
        float2 weightSum = float2(1.0f);
        for (int i = 0; i < 8; ++i) {
            const int2 neighbour = int2(at) + kNeighbours[i] * spacing;
            if (any(neighbour < 0) || any(neighbour >= int2(sizeInFinePixels(preview)))) continue;
            const uint2 pixel = uint2(neighbour);
            const SeenSurface other = unpacked(surfaces.read(pixel).xy);
            if (isEmpty(other) || other.ownerAndFlag != own.ownerAndFlag) continue;
            const float3 direction = directionThroughFinePixel(preview, view, pixel);
            const float surfaceWeight = distanceWeight(kNeighbours[i]) * likeness(plane, other, direction);
            if (surfaceWeight < 1e-3f) continue;
            const float2 overReach = length(direction / other.inverseDepth - plane.point) * max(ownReach, reachIn.read(pixel / kFinePixelsAcrossPixel).xy);
            const float2 weight = surfaceWeight * exp(-0.5f * overReach * overReach);
            lamp += lampIn.read(pixel) * weight.xxyy;
            weightSum += weight;
        }
        lamp /= weightSum.xxyy;
    }
    lampOut.write(toNearestHalf4(lamp), at);
}

namespace pathtracer {

// How much of the light that enters the white plastic leaves it again at this distance, for each square metre. Four bells
// fitted to the walks that plastic.h makes in a flat wall. The rest leaves within a tenth of a millimetre.
inline float leavingPlasticPerArea(float distance) {
    const float4 kWidthsMetres = float4(0.0002f, 0.00035f, 0.0006f, 0.0012f);
    const float4 kShares = float4(0.28f, 0.20f, 0.16f, 0.09f);
    const float4 inverseSquares = 1.0f / (kWidthsMetres * kWidthsMetres);
    return dot(kShares * inverseSquares / (2.0f * kPi), exp(-0.5f * distance * distance * inverseSquares));
}

inline float2 lampLightAt(texture2d<float, access::read> lampIn, float2 full, uint2 at) {
    const float4 lamp = lampIn.read(at);
    return full * min(lamp.xz / max(lamp.yw, 1e-6f), 8.0f);
}

}

// knob 9: not 0 = no spreading inside the plastic
kernel void previewAddFineLamps(uint2 at [[thread_position_in_grid]],
                                constant Preview& preview [[buffer(kPreviewBuffer)]],
                                constant View& view [[buffer(kViewBuffer)]],
                                constant Room& room [[buffer(kRoomBuffer)]],
                                texture2d<uint, access::read> surfaces [[texture(kFineSurfacesTexture)]],
                                texture2d<float, access::read> matteColor [[texture(kMatteColorTexture)]],
                                texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                                texture2d<float, access::read> lampFull [[texture(kLampFullTexture)]],
                                texture2d<float, access::read_write> light [[texture(kFineLightTexture)]]) {
    const float4 full = lampFull.read(at);
    float2 lamps = lampLightAt(lampIn, full.xy, at);
    if (full.w < 0.0f && preview.knobs[9] == 0.0f) {
        const SeenSurface own = unpacked(surfaces.read(at).xy);
        const float3 point = directionThroughFinePixel(preview, view, at) / own.inverseDepth;
        const float pixelWidthOverDepth = length(view.up) / float(preview.height);
        const float kMostThatSpreads = 0.85f;
        float2 sum = float2(0.0f);
        float weightSum = 0.0f;
        for (int ring = 0; ring < 3; ++ring) {
            const float kPixelsForEach[3] = {1.0f, 5.8f, 28.0f};
            for (int i = 0; i < 8; ++i) {
                const int2 kSteps[3] = {kNeighbours[i], kNeighbours[i] * (all(kNeighbours[i] != 0) ? 2 : 3),
                                        kNeighbours[i] * (all(kNeighbours[i] != 0) ? 5 : 7)};
                const int2 neighbour = int2(at) + kSteps[ring];
                if (any(neighbour < 0) || any(neighbour >= int2(sizeInFinePixels(preview)))) continue;
                const SeenSurface other = unpacked(surfaces.read(uint2(neighbour)).xy);
                if (other.ownerAndFlag != own.ownerAndFlag) continue;
                const float4 otherFull = lampFull.read(uint2(neighbour));
                const float3 direction = directionThroughFinePixel(preview, view, uint2(neighbour));
                const float3 otherPoint = direction / other.inverseDepth;
                const float cosine = max(abs(dot(normalize(direction), other.normal)), 0.2f);
                const float width = pixelWidthOverDepth / other.inverseDepth;
                const float weight = leavingPlasticPerArea(length(otherPoint - point)) * kPixelsForEach[ring] * width * width / cosine;
                sum += lampLightAt(lampIn, otherFull.xy, uint2(neighbour)) * weight;
                weightSum += weight;
            }
        }
        const float share = min(weightSum, kMostThatSpreads);
        if (weightSum > 1e-6f) lamps = mix(lamps, sum / weightSum, share);
        if (true) {
            // The share of its color that a flat wall sends back within 1.5 mm. The traced paths bring the rest.
            const float color = luminance(matteColor.read(at).xyz) - 0.6f;
            lamps *= clamp(1.035f - 0.33f * color - 0.6f * color * color, 0.8f, 1.1f);
        }
    }
    float3 sum = float3(0.0f);
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        sum += room.softboxes[i].radiance / luminance(room.softboxes[i].radiance) * lamps[i];
    }
    // The lamps' glints on satin surfaces, as wide as they are, with the same shadows as the light beside them.
    const float4 lampHere = lampIn.read(at);
    const float2 seenShare = saturate(lampHere.xz / max(lampHere.yw, 1e-6f));
    const float2 glints = float2(full.z, abs(full.w)) * seenShare;
    float3 shine = float3(0.0f);
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        shine += room.softboxes[i].radiance / luminance(room.softboxes[i].radiance) * glints[i];
    }
    // The paper glows by a formula. Traced at half the size and smoothed, its curve would be flattened.
    float3 glow = float3(0.0f);
    const SeenSurface seen = unpacked(surfaces.read(at).xy);
    if (preview.knobs[20] == 0.0f && seen.ownerAndFlag == kPaperOwner && !isEmpty(seen)) {
        glow = paperSurfaceAt(room, view.eye + directionThroughFinePixel(preview, view, at) / seen.inverseDepth).glow;
    }
    light.write(toNearestHalf4(float4(light.read(at).xyz + sum * matteColor.read(at).xyz + shine + glow, 1.0f)), at);
}

kernel void previewCompose(uint2 at [[thread_position_in_grid]],
                           constant Preview& preview [[buffer(kPreviewBuffer)]],
                           constant View& view [[buffer(kViewBuffer)]],
                           constant Room& room [[buffer(kRoomBuffer)]],
                           texture2d<float, access::read> shine [[texture(kLampTexture)]],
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
    float2 fromAfarSum = float2(0.0f);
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
        fromAfarSum += shine.read(pixel).zw * weight;
        weightSum += weight;
    };
    const float2 tracedFinePixel = preview.hasPictureBefore ? float2(0.5f) : float2(preview.tracedFinePixel);
    const float2 inPreview = kFinePixelSizeInPixels * (float2(at) - tracedFinePixel);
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
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        matteLightSum += room.softboxes[i].radiance / luminance(room.softboxes[i].radiance) * fromAfarSum[i];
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
    const uint kSamples = preview.knobs[17] != 0.0f ? uint(preview.knobs[17]) : 4;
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

inline float3 sharpened(texture2d<float, access::read> light, float kSharpening, uint2 at, uint2 size, uint lightPixelsAcross, float linearShare) {
    const auto compressed = [&](uint2 pixel) {
        const uint lightPixels = lightPixelsAcross * lightPixelsAcross;
        float3 sum = float3(0.0f), linear = float3(0.0f);
        for (uint i = 0; i < lightPixels; ++i) {
            const uint2 inPixel = uint2(i % lightPixelsAcross, i / lightPixelsAcross);
            const float3 color = max(light.read(pixel * lightPixelsAcross + inPixel).xyz, 0.0f);
            sum += color / (1.0f + luminance(color));
            linear += color;
        }
        linear /= float(lightPixels);
        return mix(sum / float(lightPixels), linear / (1.0f + luminance(linear)), linearShare);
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
    const float3 color = sharpened(light, preview.knobs[10] != 0.0f ? preview.knobs[10] - 1.0f : 0.3f, at, size, preview.enlargedPixelsAcrossPrintPixel, preview.knobs[9]);
    const uchar3 rgb = developedColor(color, bloom, at, size.x, size.y);
    print[at.y * size.x + at.x] = uchar4(rgb.zyx, 255);
}
