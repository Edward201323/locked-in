#include "denoise.metal"
#include "develop.metal"
#include "path.h"
#include "shader_types.h"
#include "trace.metal"

namespace pathtracer {

constant uint kFinePixelsAcrossPixel = 2u;
constant float kFinePixelSizeInPixels = 0.5f;

constant float kLargestInHalf = 60000.0f;

constant uint kNoOwner = 0u;
constant uint kPaperOwner = 1u;
constant uint kFirstThingOwner = 2u;
constant uint kOwnerOfAllFurtherThings = kFirstThingOwner + kMaxFollowedThings;
constant uint kOwnerMask = 2047u;
constant uint kBareMetalFlag = 2048u;
constant uint kOwnerBitsBesideDepth = 8u;
constant uint kBesideDepthMask = (1u << kOwnerBitsBesideDepth) - 1u;
constant uint kNormalBits = 14u;
constant uint kNormalMask = (1u << kNormalBits) - 1u;
constant float kNormalSteps = 8191.0f;
static_assert(kOwnerOfAllFurtherThings <= kOwnerMask, "Too many things to tell apart.");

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

// What the same surface was called in the picture before, or kNoOwner. Things get other numbers when a part is added or
// deleted.
inline uint ownerAndFlagBefore(SeenSurface surface, constant int* thingsBefore) {
    const uint owner = ownerOf(surface);
    if (owner < kFirstThingOwner || owner == kOwnerOfAllFurtherThings) return surface.ownerAndFlag;
    const int thingBefore = thingsBefore[owner - kFirstThingOwner];
    if (thingBefore == kNotThereBefore || thingBefore >= int(kMaxFollowedThings)) return kNoOwner;
    return (kFirstThingOwner + uint(thingBefore)) | (surface.ownerAndFlag & kBareMetalFlag);
}

inline uint2 packed(SeenSurface surface) {
    const float3 n = surface.normal / max(abs(surface.normal.x) + abs(surface.normal.y) + abs(surface.normal.z), 1e-9f);
    const float2 folded = (1.0f - abs(n.yx)) * select(float2(-1.0f), float2(1.0f), n.xy >= 0.0f);
    const uint2 octahedral = uint2(int2(rint((n.z < 0.0f ? folded : n.xy) * kNormalSteps))) & kNormalMask;
    const uint besideNormal = surface.ownerAndFlag >> kOwnerBitsBesideDepth << (2u * kNormalBits);
    return uint2(octahedral.x | octahedral.y << kNormalBits | besideNormal,
                 (as_type<uint>(surface.inverseDepth) & ~kBesideDepthMask) | (surface.ownerAndFlag & kBesideDepthMask));
}

inline SeenSurface unpacked(uint2 bits) {
    const uint kUnusedBits = 32u - kNormalBits;
    const uint2 octahedral = uint2(bits.x, bits.x >> kNormalBits) << kUnusedBits;
    const float2 p = float2(as_type<int2>(octahedral) >> kUnusedBits) / kNormalSteps;
    float3 n = float3(p, 1.0f - abs(p.x) - abs(p.y));
    const float folded = max(-n.z, 0.0f);
    n.xy -= select(float2(-folded), float2(folded), n.xy >= 0.0f);
    const uint ownerAndFlag = (bits.y & kBesideDepthMask) | bits.x >> (2u * kNormalBits) << kOwnerBitsBesideDepth;
    return {normalize(n), as_type<float>(bits.y & ~kBesideDepthMask), ownerAndFlag};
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

// Of the picture that is shown. Its pixels can be finer than the fine pixels, as the enlarger joins several pictures.
inline float shownPixelWidthAt(constant Preview& preview, constant View& view, float distance) {
    return 2.0f * length(view.up) / float(preview.printSize.y) * distance;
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
    uint ownerAndFlag;
    float2 inPicture;
    float inverseDepth;
    float directionChange;
    float3 point, normal;
};

constant ReprojectedPlace kNoPlaceBefore = {false,        kNoOwner,     float2(-1.0f), 0.0f,
                                             1.0f, float3(0.0f), float3(0.0f)};

inline ReprojectedPlace reprojectedIntoPictureBefore(SeenSurface surface, float3 direction, constant View& view,
                                                     device const Placement* placements, constant View& viewBefore,
                                                     device const Placement* placementsBefore,
                                                     constant int* thingsBefore) {
    ReprojectedPlace before = kNoPlaceBefore;
    const uint owner = ownerOf(surface);
    if (isEmpty(surface) || owner == kOwnerOfAllFurtherThings) return before;
    before.ownerAndFlag = ownerAndFlagBefore(surface, thingsBefore);
    if (before.ownerAndFlag == kNoOwner) return before;
    const bool isOnThing = owner >= kFirstThingOwner;
    const uint thing = isOnThing ? owner - kFirstThingOwner : 0u;
    device const Placement& placementBefore = placementsBefore[isOnThing ? thingsBefore[thing] : 0];
    const float3 point = view.eye + direction / surface.inverseDepth;
    const float3 pointBefore =
        isOnThing ? transformPoint(placementBefore.toWorld, transformPoint(placements[thing].toLocal, point))
                  : point;
    before.point = pointBefore;
    before.normal =
        isOnThing ? normalize(transformDirection(placementBefore.toWorld,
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
                                       transformDirection(placementBefore.toLocal, seenBefore))
                  : seenBefore;
    before.directionChange = length(seenBeforeOnThingNow - normalize(point - view.eye));
    before.exists = all(before.inPicture >= 0.0f) && all(before.inPicture <= 1.0f);
    return before;
}

inline bool wasThere(ReprojectedPlace place, SeenSurface other, uint2 pixelBefore, constant Preview& preview,
                     constant View& viewBefore) {
    if (other.ownerAndFlag != place.ownerAndFlag) return false;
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

constant float kMaxDirectionChangeOverHistory = 0.1f;

inline float2 usableHistoryFramesOfMatteAndRest(float4 guide, float4 guideBefore, float2 historyFramesBefore,
                                                float directionChange, float maxHistoryFrames) {
    const float kToleratedShareOfBrightness = 0.03f;
    const float kSquaredChangeWithinNoise = 2.0f;
    const float kSquaredChangeBeyondNoise = 9.0f;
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

namespace pathtracer {

// The scratches of metal are divided out of its light before that is smoothed, and put back at full size.
inline float shareMirroredBy(thread const Surface& metal) { return max(luminance(metal.mirror), 0.001f); }

}

// Matte light and shine of each light pixel, each with paths of its own.
kernel void previewExpose(uint2 at [[thread_position_in_grid]],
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
                          texture2d<float, access::write> shineOut [[texture(kShineOutTexture)]],
                          texture2d<float, access::write> reachOut [[texture(kReachOutTexture)]]) {
    const float kPixelsInReachForOnePath = 6.0f;
    const float kNoiseOfOnePath = 0.7f;
    const uint kLog2OfPathsInPicture = 1u;
    const uint kSeedStepOfShine = 31u;
    const float kScatterReachPixels = 1.6f, kLeastScatterReachMetres = 0.0005f, kMostScatterReachMetres = 0.0015f;
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughPixel(preview, view, at));
    // All paths of a pixel start with the same ray.
    Found first;
    device const Placement* firstPlacement = nullptr;
    const bool hitsThing = tracer.nearestPoint(ray, first, firstPlacement);
    const float pixelWidthOverDistance = 2.0f * length(view.up) / float(preview.height);
    uint samples = preview.samples;
    const bool letsLightIn = hitsThing && firstPlacement->look.scatterDistanceMetres > 0.0f;
    if (preview.hasPictureBefore && !letsLightIn) {
        // Where light may be smoothed over many pixels, one path in each tells enough.
        const float pixelWidth = pixelWidthOverDistance * (hitsThing ? first.distance : distanceToPaper(room, ray));
        if (reachBefore.read(at).z * pixelWidth * kPixelsInReachForOnePath < 1.0f) samples = 1u;
    }
    float3 matteLightSum = float3(0.0f), restSum = float3(0.0f);
    float squaredMatteLightSum = 0.0f, squaredRestSum = 0.0f;
    float nearnessSum = 0.0f, imageNearnessSum = 0.0f, alpha = 1.0f;
    float2 lampsFromAfar = float2(0.0f);
    float3 matteColor = float3(0.0f);
    bool isTranslucent = false;
    // Metal has no matte light, so all its paths show what is mirrored.
    const bool isOfMetal = hitsThing && firstPlacement->look.kind == kBrushedMetal;
    for (uint part = 0; part < 2u * samples; ++part) {
        const bool isMatte = part % 2u == 0u && !isOfMetal;
        const uint seed = preview.seed + (part % 2u == 0u ? 0u : kSeedStepOfShine);
        Path path = startPath(ray, zOrderBlueNoiseRandomFor(at.x, at.y, preview.firstSample + part / 2u, seed,
                                                            kLog2OfPathsInPicture));
        path.firstReflection = isMatte ? FirstReflection::Matte : FirstReflection::Shine;
        bool continues = continuePathFrom(tracer, room, coatReflectance, preview.mostBounces, hitsThing, first,
                                          firstPlacement, path);
        while (continues) {
            continues = continuePathToNextSurface(tracer, room, coatReflectance, preview.mostBounces, path);
        }
        if (isMatte) {
            matteColor = path.firstSurface.matte;
            isTranslucent = path.firstSurface.isTranslucent;
            const float pixelWidth = pixelWidthOverDistance * path.firstSurface.distance;
            nearnessSum += 1.0f / max(path.distanceToSecondSurface, pixelWidth);
        } else {
            alpha = ggxAlpha(path.firstSurface.roughness);
            imageNearnessSum += 1.0f / max(path.distanceToSecondSurface, 0.0005f);
        }
        const float brightness = luminance(path.light);
        if (!isfinite(brightness)) continue;
        if (isMatte) {
            matteLightSum += path.light;
            squaredMatteLightSum += brightness * brightness;
            lampsFromAfar += path.lampLightFromAfar;
        } else {
            restSum += path.light;
            squaredRestSum += brightness * brightness;
        }
    }
    const float count = float(samples);
    const float countOfRest = isOfMetal ? 2.0f * count : count;
    // One path alone cannot tell how much it is off.
    const auto noiseOf = [&](float3 average, float squaredSum, float paths) {
        const float brightness = luminance(average);
        if (paths == 1.0f) return kNoiseOfOnePath * brightness;
        return sqrt(max(squaredSum / paths - square(brightness), 0.0f) / (paths - 1.0f));
    };
    matteColor = max(matteColor, kMinMatteColor);
    const float3 matteLight = matteLightSum / count;
    const float3 rest = restSum / countOfRest;
    const float matteLightNoise = noiseOf(matteLight, squaredMatteLightSum, count) / luminance(matteColor);
    const float2 fromAfar = lampsFromAfar / count / luminance(matteColor);
    matteLightOut.write(toNearestHalf4(float4(matteLight / matteColor, matteLightNoise)), at);
    const float mirrored =
        isOfMetal ? shareMirroredBy(surfaceOf(first, *firstPlacement, room, -ray.direction, true)) : 1.0f;
    restOut.write(toNearestHalf4(float4(rest, noiseOf(rest, squaredRestSum, countOfRest)) / mirrored), at);
    shineOut.write(min(float4(imageNearnessSum / countOfRest, alpha, fromAfar), kLargestInHalf), at);
    const float nearness = min(nearnessSum / count, kLargestInHalf);
    // Light that left plastic is even over a millimetre or so, but not over a hollow that is seen from near.
    const float scatterReach = clamp(kScatterReachPixels * pixelWidthOverDistance * first.distance,
                                     kLeastScatterReachMetres, kMostScatterReachMetres);
    reachOut.write(toNearestHalf4(float4(nearness, isTranslucent ? 1.0f / scatterReach : 0.0f, 0.0f, 0.0f)), at);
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
    if (spacing > 2) reach = ownReach;
    reach.y = ownReach.y;
    penumbraOut.write(toNearestHalf4(penumbra), at);
    reachOut.write(toNearestHalf4(reach), at);
}

kernel void previewReach(uint2 at [[thread_position_in_grid]],
                         texture2d<float, access::read> penumbraIn [[texture(kPenumbraTexture)]],
                         texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                         texture2d<float, access::write> reachOut [[texture(kReachOutTexture)]]) {
    const float kReachOverWidthOfHalfShadow = 0.2f;
    const float kReachOverDistanceToNextSurface = 0.15f;
    const float4 penumbra = penumbraIn.read(at), reach = reachIn.read(at);
    const float2 inverseWidth = float2(penumbra.x / max(penumbra.y, 1e-3f), penumbra.z / max(penumbra.w, 1e-3f));
    const float2 forLamps = inverseWidth / kReachOverWidthOfHalfShadow;
    const float2 blocked = penumbra.yw;
    const bool needsSmoothing = any(blocked > 0.0f && blocked < 0.995f);
    float forOther = reach.x / kReachOverDistanceToNextSurface;
    if (reach.y > 0.0f) forOther = min(forOther, reach.y);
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

inline float3 averageShineAround(uint2 at, SeenSurface own, int2 size, texture2d<float, access::read> rest,
                                 texture2d<uint, access::read> surfaces) {
    float3 sum = float3(0.0f);
    float count = 0.0f;
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            const int2 neighbour = int2(at) + 2 * int2(x, y);
            if (any(neighbour < 0) || any(neighbour >= size)) continue;
            const SeenSurface other = unpacked(surfaces.read(uint2(neighbour)).xy);
            if (other.ownerAndFlag != own.ownerAndFlag || dot(other.normal, own.normal) < 0.98f) continue;
            sum += rest.read(uint2(neighbour)).xyz;
            count += 1.0f;
        }
    }
    return sum / max(count, 1.0f);
}

}

kernel void previewReuseLight(uint2 at [[thread_position_in_grid]],
                              constant Preview& preview [[buffer(kPreviewBuffer)]],
                              constant View& view [[buffer(kViewBuffer)]],
                              device const Placement* placements [[buffer(kPlacementsBuffer)]],
                              constant View& viewBefore [[buffer(kViewBeforeBuffer)]],
                              device const Placement* placementsBefore [[buffer(kPlacementsBeforeBuffer)]],
                              constant int* thingsBefore [[buffer(kThingsBeforeBuffer)]],
                              texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                              texture2d<float, access::read> restIn [[texture(kRestTexture)]],
                              texture2d<float, access::read> shineIn [[texture(kShineTexture)]],
                              texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                              texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                              texture2d<float, access::read> guideIn [[texture(kGuideTexture)]],
                              texture2d<float, access::write> guideOut [[texture(kGuideOutTexture)]],
                              texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                              texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                              texture2d<float, access::write> shineReachOut [[texture(kShineOutTexture)]],
                              texture2d<float, access::write> historyFramesOut [[texture(kHistoryFramesOutTexture)]],
                              texture2d<float, access::read> matteLightBefore [[texture(kMatteLightBeforeTexture)]],
                              texture2d<float, access::read> restBefore [[texture(kRestBeforeTexture)]],
                              texture2d<float, access::read> shineReachBefore [[texture(kShineBeforeTexture)]],
                              texture2d<uint, access::read> surfacesBefore [[texture(kSurfacesBeforeTexture)]],
                              texture2d<float, access::read> guideBefore [[texture(kGuideBeforeTexture)]],
                              texture2d<float, access::read> historyFramesBefore
                              [[texture(kHistoryFramesBeforeTexture)]]) {
    const float kMaxHistoryFramesOfStillThings = 8.0f;
    const float kReachOverSpreadOfShine = 0.3f;
    const float kReachOverSpreadOfMetal = 1.0f;
    const float kFewPictures = 8.0f;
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
        place = reprojectedIntoPictureBefore(own, direction, view, placements, viewBefore, placementsBefore,
                                             thingsBefore);
    }
    float2 fromAfar = shineIn.read(at).zw, fromAfarBefore = float2(0.0f);
    ReusableLight before = {float4(0.0f), float4(0.0f), float4(0.0f), float2(0.0f)};
    const int2 sizeBefore = int2(preview.sizeBefore);
    const float2 tracedPoint = kFinePixelSizeInPixels * (float2(preview.tracedFinePixel) + 0.5f + preview.jitter);
    const bool reusesMirrorImage = place.exists && alpha < 0.1f &&
                                   distance(place.point, view.eye + direction / own.inverseDepth) < 1e-5f;
    if (place.exists) {
        const float2 pixelBefore = place.inPicture * float2(sizeBefore) - tracedPoint;
        const float2 lowCorner = floor(pixelBefore);
        const float2 fraction = pixelBefore - lowCorner;
        const float4 across = cubicWeights(fraction.x);
        const float4 down = cubicWeights(fraction.y);
        float4 matteLightSum = float4(0.0f), sharpMatteLight = float4(0.0f);
        float4 restSum = float4(0.0f), sharpRest = float4(0.0f);
        float4 guideSum = float4(0.0f);
        float2 historyFramesSum = float2(0.0f), fromAfarSum = float2(0.0f);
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
                if (!isInside || !wasThere(place, other, pixel, preview, viewBefore)) {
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
                historyFramesSum += historyFramesBefore.read(pixel).xy * weight;
                fromAfarSum += shineReachBefore.read(pixel).zw * weight;
                weightSum += weight;
            }
        }
        if (weightSum > 0.01f) {
            before = {allWereThere ? max(sharpMatteLight, 0.0f) : matteLightSum / weightSum,
                      allWereThere ? max(sharpRest, 0.0f) : restSum / weightSum, guideSum / weightSum,
                      historyFramesSum / weightSum};
            fromAfarBefore = fromAfarSum / weightSum;
        }
    }
    // The sharper the shine, the less it takes to see something else in it.
    float directionChange = place.directionChange * 0.1f / clamp(0.5f * alpha, 0.01f, 0.1f);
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
        float historyFramesSum = 0.0f, weightSum = 0.0f;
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
                bool isUsable =
                    isInside && other.ownerAndFlag == place.ownerAndFlag && dot(other.normal, own.normal) > 0.98f;
                if (isUsable) {
                    const float2 finePixel = float2(pixel * kFinePixelsAcrossPixel + preview.tracedFinePixelBefore);
                    const float2 seenAt = (finePixel + 0.5f + preview.jitterBefore) /
                                          float2(kFinePixelsAcrossPixel * preview.sizeBefore);
                    const float3 toOther =
                        viewBefore.eye + directionThrough(viewBefore, seenAt) / other.inverseDepth - place.point;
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
                historyFramesSum += historyFramesBefore.read(pixel).y * weight;
                weightSum += weight;
            }
        }
        if (weightSum > 0.01f) {
            before.rest = allWereThere ? max(sharpRest, 0.0f) : restSum / weightSum;
            before.guide.zw = guideSum / weightSum;
            before.historyFrames.y = historyFramesSum / weightSum;
        } else {
            before.historyFrames.y = 0.0f;
        }
    }
    // What a deleted part hid has no pictures before. There, a path that finds something bright by chance is a white
    // dot. So the shine borrows from the pixels around for a few pictures. On bare metal that would blur all there is.
    const bool isNewHere = float(preview.picturesWithTheseThings) < kFewPictures &&
                           before.historyFrames.y < kFewPictures &&
                           directionChange * kFewPictures < kMaxDirectionChangeOverHistory;
    if (isNewHere && !isEmpty(own) && (own.ownerAndFlag & kBareMetalFlag) == 0u) {
        const float3 around = averageShineAround(at, own, int2(preview.width, preview.height), restIn, surfaces);
        light.rest.xyz = mix(around, light.rest.xyz, before.historyFrames.y / kFewPictures);
    }
    if (any(before.historyFrames > 0.0f)) {
        float2 usableHistoryFrames = usableHistoryFramesOfMatteAndRest(light.guide, before.guide, before.historyFrames,
                                                                       directionChange, preview.maxHistoryFrames);
        if (!preview.thingsMoved) usableHistoryFrames.x = min(before.historyFrames.x, kMaxHistoryFramesOfStillThings);
        // Where two surfaces almost touch, the shadow between them is a pixel wide. Averaging over many pictures would
        // wash it out.
        const float pixelsPerMetre = float(preview.height) * own.inverseDepth / (2.0f * length(view.up));
        const float pixelsToNextSurface = pixelsPerMetre / max(reachIn.read(at).x, 1e-3f);
        usableHistoryFrames.x = min(usableHistoryFrames.x, pixelsToNextSurface);
        light = blended(light, before, usableHistoryFrames);
        fromAfar = mix(fromAfarBefore, fromAfar, 1.0f / (usableHistoryFrames.x + 1.0f));
    }
    // One over how far shine may be smoothed: a share of how far its lobe spreads on the way to what is mirrored.
    // A mirror image shifts less than the surface under it when the eye is near. That narrows its blur on the surface.
    const float nearnessOfEye = own.inverseDepth / length(direction);
    const uint owner = ownerOf(own);
    const bool isOfMetal = !isEmpty(own) && owner >= kFirstThingOwner && owner < kOwnerOfAllFurtherThings &&
                           placements[owner - kFirstThingOwner].look.kind == kBrushedMetal;
    const float reachOverSpread = isOfMetal ? kReachOverSpreadOfMetal : kReachOverSpreadOfShine;
    const float shineReach = (imageNearness + nearnessOfEye) / (reachOverSpread * alpha);
    matteLightOut.write(toNearestHalf4(light.matte), at);
    restOut.write(toNearestHalf4(light.rest), at);
    guideOut.write(toNearestHalf4(withNoises(light.guide)), at);
    shineReachOut.write(float4(min(shineReach, kLargestInHalf), alpha, fromAfar), at);
    historyFramesOut.write(float4(light.historyFrames + 1.0f, 0.0f, 0.0f), at);
}

// Smooths matte light, shine and the lamps' light from afar, each no further than it may be smoothed here.
kernel void previewSmooth(uint2 at [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant int& spacing [[buffer(kSpacingBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                          texture2d<float, access::read> restIn [[texture(kRestTexture)]],
                          texture2d<float, access::read> shineIn [[texture(kShineTexture)]],
                          texture2d<uint, access::read> surfaces [[texture(kSurfacesTexture)]],
                          texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                          texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                          texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                          texture2d<float, access::write> shineOut [[texture(kShineOutTexture)]]) {
    const float kFromAfarReachMetres = 0.002f;
    float3 matteLight = matteLightIn.read(at).xyz, rest = restIn.read(at).xyz;
    const float4 ownShine = shineIn.read(at);
    float2 fromAfar = ownShine.zw;
    float fromAfarWeightSum = 1.0f;
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    if (!isEmpty(own)) {
        const SurfacePlane plane = planeOf(preview, view, own, directionThroughPixel(preview, view, at));
        const float2 ownInverseReach = float2(reachIn.read(at).z, ownShine.x);
        float2 weightSum = float2(1.0f);
        for (int i = 0; i < 8; ++i) {
            const int2 neighbour = int2(at) + kNeighbours[i] * spacing;
            if (any(neighbour < 0) || any(neighbour >= int2(preview.width, preview.height))) continue;
            const uint2 pixel = uint2(neighbour);
            const SeenSurface other = unpacked(surfaces.read(pixel).xy);
            if (isEmpty(other) || other.ownerAndFlag != own.ownerAndFlag) continue;
            const float3 direction = directionThroughPixel(preview, view, pixel);
            const float way = length(direction / other.inverseDepth - plane.point);
            const float4 otherShine = shineIn.read(pixel);
            const float fromAfarWeight =
                distanceWeight(kNeighbours[i]) * exp(-0.5f * square(way / kFromAfarReachMetres));
            fromAfar += otherShine.zw * fromAfarWeight;
            fromAfarWeightSum += fromAfarWeight;
            const float surfaceWeight = distanceWeight(kNeighbours[i]) * likeness(plane, other, direction);
            if (surfaceWeight < 1e-3f) continue;
            const float2 overReach = way * max(ownInverseReach, float2(reachIn.read(pixel).z, otherShine.x));
            const float2 weight = surfaceWeight * exp(-0.5f * overReach * overReach);
            matteLight += matteLightIn.read(pixel).xyz * weight.x;
            rest += restIn.read(pixel).xyz * weight.y;
            weightSum += weight;
        }
        matteLight /= weightSum.x;
        rest /= weightSum.y;
    }
    matteLightOut.write(toNearestHalf4(float4(matteLight, 0.0f)), at);
    restOut.write(toNearestHalf4(float4(rest, 0.0f)), at);
    shineOut.write(float4(ownShine.xy, fromAfar / fromAfarWeightSum), at);
}

// Lamp shadows at full picture size: a ray to each lamp from every fine pixel. What is stored is the lamp's light that
// arrives and what would arrive with nothing in the way. Their smoothed ratio times the exact unshadowed light has no
// noise wherever a lamp is all visible or all hidden.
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
    const float kSpotAt[3] = {-outer, 0.0f, outer};
    const float kSpotWeight[3] = {outerWeight, 1.0f - 2.0f * outerWeight, outerWeight};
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
    return {surface.normal, direction / surface.inverseDepth,
            length(view.up) / float(preview.height) / surface.inverseDepth};
}

inline bool wasThereFine(ReprojectedPlace place, SeenSurface other, uint2 pixelBefore, constant Preview& preview,
                         constant View& viewBefore) {
    if (other.ownerAndFlag != place.ownerAndFlag) return false;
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

// The sum of a lamp's glint on a satin surface, with nothing in the way. Nine points on each part of the lamp are
// enough there.
inline float unshadowedLampGlint(constant Softbox& softbox, float3 from, thread const Reflection& reflection,
                                 float3 facetNormal) {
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
                    glintFrom(float(i - 1) * outer * softbox.spotSigmaOverHalfSize,
                              float(j - 1) * outer * softbox.spotSigmaOverHalfSize);
        }
    }
    return luminance(softbox.radiance) * quarterAreaOf(softbox) *
           ((1.0f - softbox.spotShareOfPower) * even + 4.0f * softbox.spotShareOfPower * spot);
}

namespace pathtracer {

// One ray to each lamp. Adds the light that arrives and what would arrive with nothing in the way, and tells how sharp
// the edge of the shadow is where something is in the way.
inline void shootAtLamps(thread const HardwareTracer& tracer, constant Room& room, thread const Surface& seen,
                         float3 normal, thread Random& random, thread float4& lamps, thread float4& penumbra) {
    const float kSharpestPerMetre = 10000.0f;
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        const LampLight lamp = sampleSoftbox(room.softboxes[i], seen.rayStart, random);
        if (lamp.probabilityDensity <= 0.0f) continue;
        const float cosine = dot(normal, lamp.direction);
        const float light = luminance(lamp.radiance) / lamp.probabilityDensity * max(cosine, 0.0f);
        lamps[2 * i + 1] += light;
        if (cosine <= 0.0f || dot(lamp.direction, seen.facetNormal) <= 0.0f) continue;
        Ray toLamp;
        toLamp.origin = seen.rayStart;
        toLamp.direction = lamp.direction;
        const float blocker = tracer.blockerDistance(toLamp, lamp.distance * 0.9999f);
        if (blocker >= kNoHitDistanceMetres) {
            lamps[2 * i] += light;
        } else if (blocker > 0.0f) {
            const float lampWidth = spreadOfLampMetres(room.softboxes[i]);
            const float inverseWidth = (lamp.distance - blocker) / (lampWidth * max(blocker, 1e-4f));
            penumbra[2 * i] = min(inverseWidth, kSharpestPerMetre);
            penumbra[2 * i + 1] = 1.0f;
        }
    }
}

}

kernel void previewSurfaces(uint2 at [[thread_position_in_grid]],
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
                            texture2d<float, access::write> unshadowedOut [[texture(kUnshadowedLampTexture)]],
                            texture2d<float, access::write> penumbraOut [[texture(kPenumbraOutTexture)]]) {
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughFinePixel(preview, view, at));
    SeenSurface surface{float3(0.0f), 0.0f, kNoOwner};
    float3 matteColor = float3(1.0f);
    float mirrored = 1.0f;
    float distance = kNoHitDistanceMetres;
    Found found;
    Surface seen;
    bool isBareMetal = false;
    device const Placement* placement = nullptr;
    if (tracer.nearestPoint(ray, found, placement)) {
        distance = found.distance;
        surface.normal = dot(found.normal, ray.direction) > 0.0f ? -found.normal : found.normal;
        seen = surfaceOf(found, *placement, room, -ray.direction, true, shownPixelWidthAt(preview, view, found.distance));
        matteColor = seen.matte;
        isBareMetal = all(matteColor < 0.002f);
        surface.ownerAndFlag = min(kFirstThingOwner + uint(found.thing), kOwnerOfAllFurtherThings);
        if (isBareMetal) surface.ownerAndFlag |= kBareMetalFlag;
        if (placement->look.kind == kBrushedMetal) mirrored = shareMirroredBy(seen);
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
    float2 unshadowed = float2(0.0f), glint = float2(0.0f);
    if (distance < kNoHitDistanceMetres && !isBareMetal) {
        const Reflection reflection = reflectionOf(seen, -ray.direction, coatReflectance);
        // Light that has spread inside the plastic knows nothing of the print lines where it is seen.
        const float3 lampNormal = seen.isTranslucent ? surface.normal : seen.normal;
        const uint picture = preview.firstSample / preview.samples;
        Random random = zOrderBlueNoiseRandomFor(at.x, at.y, picture, preview.seed + 77u, 0u);
        // Far from every shadow's edge one ray for four pixels tells enough.
        const bool isFarFromEdges =
            preview.hasPictureBefore && reachBefore.read(at / kFinePixelsAcrossPixel).w == 0.0f;
        const bool tracesLamps = !isFarFromEdges || all(at % kFinePixelsAcrossPixel == preview.tracedFinePixel);
        for (int i = 0; i < min(room.softboxCount, 2); ++i) {
            const float3 toMiddle = normalize(room.softboxes[i].centre - seen.rayStart);
            const float cosineOfMiddle = max(dot(lampNormal, toMiddle), 0.05f);
            const float3 intoCoat = passageThroughCoat(reflection, cosineOfMiddle, coatReflectance).transmission;
            const float throughCoat =
                seen.coat == 0.0f ? 1.0f : luminance(reflection.coatTransmissionToEye * intoCoat);
            unshadowed[i] = unshadowedLampLight(room.softboxes[i], seen.rayStart, lampNormal) * throughCoat / kPi;
            if (hasSatinShine(seen)) {
                glint[i] = unshadowedLampGlint(room.softboxes[i], seen.rayStart, reflection, seen.facetNormal);
            }
        }
        if (tracesLamps) shootAtLamps(tracer, room, seen, lampNormal, random, lamps, penumbra);
    }
    if (distance < kNoHitDistanceMetres) surface.inverseDepth = 1.0f / (distance * dot(ray.direction, view.forward));
    const uint4 packedSurface = uint4(packed(surface), 0u, 0u);
    fineSurfaces.write(packedSurface, at);
    matteColorOut.write(float4(max(matteColor, kMinMatteColor), mirrored), at);
    lampOut.write(toNearestHalf4(lamps), at);
    // The sign tells whether light walks through this surface before it shows.
    const bool isTranslucent = distance < kNoHitDistanceMetres && seen.isTranslucent;
    unshadowedOut.write(toNearestHalf4(float4(unshadowed, glint.x, isTranslucent ? -glint.y - 1e-6f : glint.y)), at);
    penumbraOut.write(toNearestHalf4(penumbra), at);
    const uint2 pixel = at / kFinePixelsAcrossPixel;
    if (all(at % kFinePixelsAcrossPixel == preview.tracedFinePixel)) surfaces.write(packedSurface, pixel);
}

// Four fine pixels' lamp rays gathered into one light pixel, for working out at half size how soft the shadows are.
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

// More rays to the lamps where a shadow's soft edge is near.
kernel void previewMoreLampRays(uint2 at [[thread_position_in_grid]],
                            constant Preview& preview [[buffer(kPreviewBuffer)]],
                            constant Room& room [[buffer(kRoomBuffer)]],
                            constant View& view [[buffer(kViewBuffer)]],
                            raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                            device const Placement* placements [[buffer(kPlacementsBuffer)]],
                            device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                            texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                            texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                            texture2d<float, access::read_write> lampOut [[texture(kLampOutTexture)]]) {
    const float kNearPixelWidthMetres = 0.0002f, kNarrowReachInPixels = 4.0f;
    const float4 reach = reachIn.read(at / kFinePixelsAcrossPixel);
    if (reach.w <= 0.0f) return;
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    if (isEmpty(own) || (own.ownerAndFlag & kBareMetalFlag) != 0u) return;
    // From near, a shadow's soft edge is many pixels wide, but the smoothing often reaches over only a few of them.
    const float pixelWidth = length(view.up) / float(preview.height) / own.inverseDepth;
    const bool needsMore = pixelWidth < kNearPixelWidthMetres &&
                           max(reach.x, reach.y) * pixelWidth * kNarrowReachInPixels > 1.0f;
    const uint rays = needsMore ? 6u : 2u, log2OfRays = needsMore ? 3u : 1u;
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughFinePixel(preview, view, at));
    Found found;
    Surface seen;
    device const Placement* placement = nullptr;
    if (ownerOf(own) != kPaperOwner && tracer.nearestPoint(ray, found, placement)) {
        seen = surfaceOf(found, *placement, room, -ray.direction, true, shownPixelWidthAt(preview, view, found.distance));
    } else {
        seen = paperSurfaceAt(room, ray.origin + ray.direction * distanceToPaper(room, ray));
    }
    const float3 faceNormal = dot(found.normal, ray.direction) > 0.0f ? -found.normal : found.normal;
    const float3 lampNormal = seen.isTranslucent ? faceNormal : seen.normal;
    const uint firstRay = preview.firstSample / preview.samples << log2OfRays;
    float4 lamps = lampOut.read(at), unused = float4(0.0f);
    for (uint i = 0; i < rays; ++i) {
        Random random = zOrderBlueNoiseRandomFor(at.x, at.y, firstRay + i, preview.seed + 78u, log2OfRays);
        shootAtLamps(tracer, room, seen, lampNormal, random, lamps, unused);
    }
    lampOut.write(toNearestHalf4(lamps), at);
}

namespace pathtracer {

constant float kMostPicturesOfLamps = 8.0f;

}

kernel void previewReuseFineLamps(uint2 at [[thread_position_in_grid]],
                              constant Preview& preview [[buffer(kPreviewBuffer)]],
                              constant View& view [[buffer(kViewBuffer)]],
                              device const Placement* placements [[buffer(kPlacementsBuffer)]],
                              constant View& viewBefore [[buffer(kViewBeforeBuffer)]],
                              device const Placement* placementsBefore [[buffer(kPlacementsBeforeBuffer)]],
                              constant int* thingsBefore [[buffer(kThingsBeforeBuffer)]],
                              texture2d<uint, access::read> surfaces [[texture(kFineSurfacesTexture)]],
                              texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                              texture2d<float, access::read> shareIn [[texture(kLampShareTexture)]],
                              texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                              texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]],
                              texture2d<float, access::write> shareAndFramesOut [[texture(kLampShareOutTexture)]],
                              texture2d<float, access::read> lampBefore [[texture(kLampBeforeTexture)]],
                              texture2d<float, access::read> shareAndFramesBefore [[texture(kLampShareBeforeTexture)]],
                              texture2d<uint, access::read> surfacesBefore [[texture(kSurfacesBeforeTexture)]]) {
    const float kAllowedLag = 0.01f;
    float4 lamp = lampIn.read(at);
    const float2 shareNow = shareIn.read(at / kFinePixelsAcrossPixel).zw;
    float2 share = shareNow;
    float frames = 0.0f;
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    ReprojectedPlace place = kNoPlaceBefore;
    // Few rays are blocked far from a shadow's edge, but some are. Averaged they cannot be seen, alone they are dark
    // specks.
    if (preview.hasPictureBefore) {
        place = reprojectedIntoPictureBefore(own, directionThroughFinePixel(preview, view, at), view, placements,
                                             viewBefore, placementsBefore, thingsBefore);
    }
    if (place.exists) {
        const int2 sizeBefore = int2(kFinePixelsAcrossPixel * preview.sizeBefore);
        const float2 pixelBefore = place.inPicture * float2(sizeBefore) - 0.5f - preview.jitter;
        const float2 lowCorner = floor(pixelBefore);
        const float2 fraction = pixelBefore - lowCorner;
        const float4 across = cubicWeights(fraction.x), down = cubicWeights(fraction.y);
        float4 lampSum = float4(0.0f), sharpLamp = float4(0.0f);
        float3 shareAndFramesSum = float3(0.0f);
        float weightSum = 0.0f;
        // Only a shadow's edge needs the sharper look at 16 pixels. Elsewhere the nearest four say the same.
        bool allWereThere = reachIn.read(at / kFinePixelsAcrossPixel).w > 0.0f;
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
                if (!isInside || !wasThereFine(place, other, pixel, preview, viewBefore)) {
                    allWereThere = false;
                    continue;
                }
                const float4 otherLamp = lampBefore.read(pixel);
                sharpLamp += otherLamp * across[x + 1] * down[y + 1];
                if (!isNear) continue;
                const float weight = bilinearWeight(corner, fraction);
                lampSum += otherLamp * weight;
                shareAndFramesSum += shareAndFramesBefore.read(pixel).xyz * weight;
                weightSum += weight;
            }
        }
        if (weightSum > 0.01f) {
            const float4 then = allWereThere ? max(sharpLamp, 0.0f) : lampSum / weightSum;
            const float2 shareBefore = shareAndFramesSum.xy / weightSum;
            frames = min(shareAndFramesSum.z / weightSum, kMostPicturesOfLamps);
            if (preview.thingsMoved) {
                const float2 lag = max(abs(share - shareBefore) - 0.015f, 0.0f);
                const float2 oldShare = min(kAllowedLag / max(lag, 1e-6f), 0.97f);
                const float least = min(oldShare.x, oldShare.y);
                frames = min(frames, least / (1.0f - least));
            }
            const float newShare = 1.0f / (frames + 1.0f);
            lamp = mix(then, lamp, newShare);
            share = mix(shareBefore, share, newShare);
        }
    }
    // Where no ray went yet, what the pixels around have seen must do. Only those of the same surface can tell: beside
    // something that has just moved away, the average of the larger pixel may be of the thing instead.
    if (any(lamp.yw <= 0.0f)) {
        float2 shareAround = shareNow;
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
        if (lamp.y <= 0.0f) lamp.xy = 1e-3f * float2(shareAround.x, 1.0f);
        if (lamp.w <= 0.0f) lamp.zw = 1e-3f * float2(shareAround.y, 1.0f);
    }
    lampOut.write(toNearestHalf4(lamp), at);
    shareAndFramesOut.write(toNearestHalf4(float4(share, frames + 1.0f, 0.0f)), at);
}

kernel void previewSmoothFineLamps(uint2 at [[thread_position_in_grid]],
                          constant Preview& preview [[buffer(kPreviewBuffer)]],
                          constant int& spacing [[buffer(kSpacingBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          texture2d<uint, access::read> surfaces [[texture(kFineSurfacesTexture)]],
                          texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                          texture2d<float, access::read> shareAndFrames [[texture(kLampShareTexture)]],
                          texture2d<float, access::read> reachIn [[texture(kReachTexture)]],
                          texture2d<float, access::write> lampOut [[texture(kLampOutTexture)]]) {
    float4 lamp = lampIn.read(at);
    const SeenSurface own = unpacked(surfaces.read(at).xy);
    const float4 reachHere = reachIn.read(at / kFinePixelsAcrossPixel);
    if (!isEmpty(own) && reachHere.w > 0.0f) {
        const SurfacePlane plane = finePlaneOf(preview, view, own, directionThroughFinePixel(preview, view, at));
        const float2 ownReach = reachHere.xy;
        const float pictures = max(shareAndFrames.read(at).z, 1.0f);
        const float narrowing = min(sqrt(pictures / (kMostPicturesOfLamps + 1.0f)), 1.0f);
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
            const float2 otherReach = reachIn.read(pixel / kFinePixelsAcrossPixel).xy;
            const float way = length(direction / other.inverseDepth - plane.point);
            const float2 overReach = way * narrowing * max(ownReach, otherReach);
            const float2 weight = surfaceWeight * exp(-0.5f * overReach * overReach);
            lamp += lampIn.read(pixel) * weight.xxyy;
            weightSum += weight;
        }
        lamp /= weightSum.xxyy;
    }
    lampOut.write(toNearestHalf4(lamp), at);
}

namespace pathtracer {

// How much of the light that enters the white plastic leaves it again at this distance, for each square metre. Four
// bells fitted to the walks that plastic.h makes in a flat wall. The rest leaves within a tenth of a millimetre.
inline float leavingPlasticPerArea(float distance) {
    const float4 kWidthsMetres = float4(0.0002f, 0.00035f, 0.0006f, 0.0012f);
    const float4 kShares = float4(0.28f, 0.20f, 0.16f, 0.09f);
    const float4 inverseSquares = 1.0f / (kWidthsMetres * kWidthsMetres);
    return dot(kShares * inverseSquares / (2.0f * kPi), exp(-0.5f * distance * distance * inverseSquares));
}

inline float2 lampLightAt(texture2d<float, access::read> lampIn, float2 unshadowed, uint2 at) {
    const float4 lamp = lampIn.read(at);
    return unshadowed * min(lamp.xz / max(lamp.yw, 1e-6f), 8.0f);
}

}

// Adds the lamps' light, which spreads inside the white plastic, their glints on satin and the paper's glow.
kernel void previewAddFineLamps(uint2 at [[thread_position_in_grid]],
                                constant Preview& preview [[buffer(kPreviewBuffer)]],
                                constant View& view [[buffer(kViewBuffer)]],
                                constant Room& room [[buffer(kRoomBuffer)]],
                                texture2d<uint, access::read> surfaces [[texture(kFineSurfacesTexture)]],
                                texture2d<float, access::read> matteColor [[texture(kMatteColorTexture)]],
                                texture2d<float, access::read> lampIn [[texture(kLampTexture)]],
                                texture2d<float, access::read> unshadowed [[texture(kUnshadowedLampTexture)]],
                                texture2d<float, access::read_write> light [[texture(kFineLightTexture)]]) {
    const float4 unshadowedHere = unshadowed.read(at);
    float2 lamps = lampLightAt(lampIn, unshadowedHere.xy, at);
    const bool isTranslucent = unshadowedHere.w < 0.0f;
    if (isTranslucent) {
        const SeenSurface own = unpacked(surfaces.read(at).xy);
        const float3 point = directionThroughFinePixel(preview, view, at) / own.inverseDepth;
        const float pixelWidthOverDepth = length(view.up) / float(preview.height);
        const float kMostThatSpreads = 0.85f;
        const float kWayInPlasticMetres = 0.0015f, kPixelsAround = 9.4f;
        const float stretch =
            max(kWayInPlasticMetres * own.inverseDepth / (kPixelsAround * pixelWidthOverDepth), 1.0f);
        float2 sum = float2(0.0f);
        float weightSum = 0.0f;
        for (int ring = 0; ring < 3; ++ring) {
            const float kPixelsForEach[3] = {1.0f, 5.8f, 28.0f};
            for (int i = 0; i < 8; ++i) {
                const int2 kSteps[3] = {kNeighbours[i], kNeighbours[i] * (all(kNeighbours[i] != 0) ? 2 : 3),
                                        kNeighbours[i] * (all(kNeighbours[i] != 0) ? 5 : 7)};
                const int2 neighbour = int2(at) + int2(round(float2(kSteps[ring]) * stretch));
                if (any(neighbour < 0) || any(neighbour >= int2(sizeInFinePixels(preview)))) continue;
                const SeenSurface other = unpacked(surfaces.read(uint2(neighbour)).xy);
                if (other.ownerAndFlag != own.ownerAndFlag) continue;
                const float2 otherUnshadowed = unshadowed.read(uint2(neighbour)).xy;
                const float3 direction = directionThroughFinePixel(preview, view, uint2(neighbour));
                const float3 otherPoint = direction / other.inverseDepth;
                const float cosine = max(abs(dot(normalize(direction), other.normal)), 0.2f);
                const float width = pixelWidthOverDepth / other.inverseDepth;
                const float area = kPixelsForEach[ring] * stretch * stretch * width * width / cosine;
                const float weight = leavingPlasticPerArea(length(otherPoint - point)) * area;
                sum += lampLightAt(lampIn, otherUnshadowed, uint2(neighbour)) * weight;
                weightSum += weight;
            }
        }
        const float share = min(weightSum, kMostThatSpreads);
        if (weightSum > 1e-6f) lamps = mix(lamps, sum / weightSum, share);
        // The share of its color that a flat wall sends back within 1.5 mm. The traced paths bring the rest.
        const float color = luminance(matteColor.read(at).xyz) - 0.6f;
        lamps *= clamp(1.035f - 0.33f * color - 0.6f * color * color, 0.8f, 1.1f);
    }
    float3 sum = float3(0.0f);
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        sum += room.softboxes[i].radiance / luminance(room.softboxes[i].radiance) * lamps[i];
    }
    // The lamps' glints on satin surfaces, as wide as they are, with the same shadows as the light beside them.
    const float4 lampHere = lampIn.read(at);
    const float2 seenShare = saturate(lampHere.xz / max(lampHere.yw, 1e-6f));
    const float2 glints = float2(unshadowedHere.z, abs(unshadowedHere.w)) * seenShare;
    float3 shine = float3(0.0f);
    for (int i = 0; i < min(room.softboxCount, 2); ++i) {
        shine += room.softboxes[i].radiance / luminance(room.softboxes[i].radiance) * glints[i];
    }
    // The paper glows by a formula. Traced at half the size and smoothed, its curve would be flattened.
    float3 glow = float3(0.0f);
    const SeenSurface seen = unpacked(surfaces.read(at).xy);
    if (seen.ownerAndFlag == kPaperOwner && !isEmpty(seen)) {
        glow = paperSurfaceAt(room, view.eye + directionThroughFinePixel(preview, view, at) / seen.inverseDepth).glow;
    }
    light.write(toNearestHalf4(float4(light.read(at).xyz + sum * matteColor.read(at).xyz + shine + glow, 1.0f)), at);
}

kernel void previewCompose(uint2 at [[thread_position_in_grid]],
                           constant Preview& preview [[buffer(kPreviewBuffer)]],
                           constant View& view [[buffer(kViewBuffer)]],
                           constant Room& room [[buffer(kRoomBuffer)]],
                           texture2d<float, access::read> shine [[texture(kShineTexture)]],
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
    const float4 matteColorAndMirrored = matteColor.read(at);
    const float3 light = matteLightSum / weightSum * matteColorAndMirrored.xyz +
                         restSum / weightSum * matteColorAndMirrored.w;
    lightOut.write(toNearestHalf4(float4(light, 1.0f)), at);
}

namespace pathtracer {

// The arm's screws and pins, also where they are seen from near, and the thin bits and corners of what else is of metal.
inline bool isSmallBitOfBareMetal(uint2 at, int2 size, device const Placement* placements,
                                  texture2d<uint, access::read> fineSurfaces) {
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    if (isEmpty(own) || (own.ownerAndFlag & kBareMetalFlag) == 0u) return false;
    const uint owner = ownerOf(own);
    const bool isOfArm = owner != kOwnerOfAllFurtherThings &&
                         placements[owner - kFirstThingOwner].look.kind != kBrushedMetal;
    const int distance = isOfArm ? 48 : 16;
    const int mostOfTheSame = isOfArm ? 3 : 2;
    int same = 0;
    for (int i = 0; i < 8; ++i) {
        const int2 pixel = clamp(int2(at) + kNeighbours[i] * distance, int2(0), size - 1);
        same += unpacked(fineSurfaces.read(uint2(pixel)).xy).ownerAndFlag == own.ownerAndFlag;
    }
    return same <= mostOfTheSame;
}

// The light of small metal where the last picture had this place, and in w how many pictures it is the average of.
inline float4 smallMetalLightBefore(ReprojectedPlace place, constant Preview& preview, constant View& viewBefore,
                                    device const Placement* placementsBefore,
                                    texture2d<uint, access::read> surfacesBefore,
                                    texture2d<float, access::read> lightBefore) {
    if (!place.exists) return float4(0.0f);
    const int2 sizeBefore = int2(kFinePixelsAcrossPixel * preview.sizeBefore);
    const float2 pixelBefore = place.inPicture * float2(sizeBefore) - 0.5f - preview.jitter;
    const float2 lowCorner = floor(pixelBefore);
    float4 sum = float4(0.0f);
    float weightSum = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const int2 corner = int2(i & 1, i >> 1), neighbour = int2(lowCorner) + corner;
        if (any(neighbour < 0) || any(neighbour >= sizeBefore)) continue;
        const uint2 pixel = uint2(neighbour);
        if (!wasThereFine(place, unpacked(surfacesBefore.read(pixel).xy), pixel, preview, viewBefore)) continue;
        if (!isSmallBitOfBareMetal(pixel, sizeBefore, placementsBefore, surfacesBefore)) continue;
        const float weight = bilinearWeight(corner, pixelBefore - lowCorner);
        sum += lightBefore.read(pixel) * weight;
        weightSum += weight;
    }
    return weightSum > 0.01f ? sum / weightSum : float4(0.0f);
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
    const uint kSamples = 2;
    const float kBrightestSample = 8.0f;
    if (!isSmallBitOfBareMetal(at, int2(sizeInFinePixels(preview)), placements, fineSurfaces)) return;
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
                                    constant View& view [[buffer(kViewBuffer)]],
                                    device const Placement* placements [[buffer(kPlacementsBuffer)]],
                                    constant View& viewBefore [[buffer(kViewBeforeBuffer)]],
                                    device const Placement* placementsBefore [[buffer(kPlacementsBeforeBuffer)]],
                                    constant int* thingsBefore [[buffer(kThingsBeforeBuffer)]],
                                    texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                                    texture2d<uint, access::read> surfacesBefore [[texture(kSurfacesBeforeTexture)]],
                                    texture2d<float, access::read> metalLight [[texture(kLightTexture)]],
                                    texture2d<float, access::read> reusableBefore [[texture(kLampBeforeTexture)]],
                                    texture2d<float, access::write> reusableOut [[texture(kLampOutTexture)]],
                                    texture2d<float, access::write> lightOut [[texture(kFineLightTexture)]]) {
    const int kReach = 2;
    const float kMostFrames = 8.0f;
    const float kMostTurn = 0.02f;
    const float kMostPixelsMoved = 1.0f;
    const int2 size = int2(sizeInFinePixels(preview));
    if (!isSmallBitOfBareMetal(at, size, placements, fineSurfaces)) return;
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    float3 sum = float3(0.0f), squares = float3(0.0f);
    float weightSum = 0.0f;
    for (int y = -kReach; y <= kReach; ++y) {
        for (int x = -kReach; x <= kReach; ++x) {
            const int2 neighbour = int2(at) + int2(x, y);
            if (any(neighbour < 0) || any(neighbour >= size)) continue;
            const SeenSurface other = unpacked(fineSurfaces.read(uint2(neighbour)).xy);
            if (other.ownerAndFlag != own.ownerAndFlag) continue;
            if (!isSmallBitOfBareMetal(uint2(neighbour), size, placements, fineSurfaces)) continue;
            const float3 light = metalLight.read(uint2(neighbour)).xyz;
            const float weight = exp(-float(x * x + y * y) / 4.5f) *
                                 pow(max(dot(own.normal, other.normal), 0.0f), 24.0f) / (2.0f + luminance(light));
            sum += light * weight;
            squares += light * light * weight;
            weightSum += weight;
        }
    }
    float3 light = sum / max(weightSum, 1e-6f);
    float frames = 0.0f;
    if (preview.hasPictureBefore) {
        const ReprojectedPlace place =
            reprojectedIntoPictureBefore(own, directionThroughFinePixel(preview, view, at), view, placements, viewBefore,
                                         placementsBefore, thingsBefore);
        const float4 before =
            smallMetalLightBefore(place, preview, viewBefore, placementsBefore, surfacesBefore, reusableBefore);
        // What the metal mirrors moves over it when it turns, or when it is seen from elsewhere. And each time that a
        // picture is shifted, it gets a little blurred.
        const float turn = place.directionChange + length(place.normal - own.normal);
        const float2 placeBefore = place.inPicture * float2(kFinePixelsAcrossPixel * preview.sizeBefore);
        const float pixelsMoved = length(placeBefore - (float2(at) + 0.5f + preview.jitter));
        frames = min(before.w, kMostFrames);
        frames = min(frames, kMostTurn / max(turn, 1e-5f));
        frames = min(frames, kMostPixelsMoved / max(pixelsMoved, 1e-3f));
        const float3 spread = sqrt(max(squares / max(weightSum, 1e-6f) - light * light, 0.0f));
        light = mix(clamp(before.xyz, light - spread, light + spread), light, 1.0f / (frames + 1.0f));
    }
    reusableOut.write(toNearestHalf4(float4(light, frames + 1.0f)), at);
    lightOut.write(toNearestHalf4(float4(light, 1.0f)), at);
}

namespace pathtracer {

// Whether a surface turns so fast here that the mirror image of a lamp may be narrower than a pixel.
inline bool mirrorsLampInThinLine(uint2 at, constant Preview& preview, constant View& view, constant Room& room,
                                  texture2d<uint, access::read> fineSurfaces) {
    const int2 kBeside[4] = {int2(-1, 0), int2(1, 0), int2(0, -1), int2(0, 1)};
    const float kLeastTurn = 0.05f, kSpreadOfShine = 0.05f;
    const int2 size = int2(sizeInFinePixels(preview));
    const SeenSurface own = unpacked(fineSurfaces.read(at).xy);
    if (isEmpty(own) || ownerOf(own) == kPaperOwner || (own.ownerAndFlag & kBareMetalFlag) != 0u) return false;
    float turn = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const uint2 pixel = uint2(clamp(int2(at) + kBeside[i], int2(0), size - 1));
        const SeenSurface other = unpacked(fineSurfaces.read(pixel).xy);
        if (other.ownerAndFlag == own.ownerAndFlag) turn = max(turn, length(other.normal - own.normal));
    }
    if (turn < kLeastTurn) return false;
    const float3 toPoint = directionThroughFinePixel(preview, view, at) / own.inverseDepth;
    const float3 mirrored = reflect(normalize(toPoint), own.normal);
    for (int i = 0; i < room.softboxCount; ++i) {
        const float3 toLamp = room.softboxes[i].centre - view.eye - toPoint;
        const float distance = length(toLamp);
        const float halfWidth = length(room.softboxes[i].halfAcross) + length(room.softboxes[i].halfUp);
        const float mostAngle = atan(halfWidth / distance) + 2.0f * turn + kSpreadOfShine;
        if (acos(clamp(dot(mirrored, toLamp / distance), -1.0f, 1.0f)) < mostAngle) return true;
    }
    return false;
}

inline bool isPolished(thread const Surface& surface) {
    const float kMostAlpha = 0.1f;
    return surface.coat > 0.0f && !surface.isTranslucent && ggxAlpha(surface.roughness) < kMostAlpha;
}

}

// A polished edge that mirrors a lamp may be narrower than a pixel. With one path for four pixels it breaks up into
// dots, so it gets four in each.
kernel void previewTraceThinEdges(uint2 at [[thread_position_in_grid]],
                                  constant Preview& preview [[buffer(kPreviewBuffer)]],
                                  constant Room& room [[buffer(kRoomBuffer)]],
                                  constant View& view [[buffer(kViewBuffer)]],
                                  device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                                  raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                                  device const Placement* placements [[buffer(kPlacementsBuffer)]],
                                  device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                                  texture2d<uint, access::read> fineSurfaces [[texture(kFineSurfacesTexture)]],
                                  texture2d<float, access::write> lightOut [[texture(kFineLightTexture)]]) {
    const uint kSamples = 4;
    const float2 kPlaces[kSamples] = {float2(0.375f, 0.125f), float2(0.875f, 0.375f), float2(0.125f, 0.625f),
                                      float2(0.625f, 0.875f)};
    const float kBrightestSample = 8.0f;
    const uint2 size = sizeInFinePixels(preview);
    if (!mirrorsLampInThinLine(at, preview, view, room, fineSurfaces)) return;
    const HardwareTracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(directionThroughFinePixel(preview, view, at));
    Found found;
    device const Placement* placement = nullptr;
    if (!tracer.nearestPoint(ray, found, placement)) return;
    if (!isPolished(surfaceOf(found, *placement, room, -ray.direction, true))) return;
    const uint firstSample = preview.firstSample / preview.samples * kSamples;
    float3 sum = float3(0.0f);
    for (uint i = 0; i < kSamples; ++i) {
        ray.direction = normalize(directionThrough(view, (float2(at) + kPlaces[i] + preview.jitter) / float2(size)));
        const Random random = zOrderBlueNoiseRandomFor(at.x, at.y, firstSample + i, preview.seed,
                                                       kLog2OfOpenEndedSequenceLength);
        const float3 light = tracePath(tracer, room, coatReflectance, ray, random, preview.mostBounces).light;
        const float brightness = luminance(light);
        if (isfinite(brightness)) sum += light * min(1.0f, kBrightestSample / max(brightness, 1e-6f));
    }
    lightOut.write(toNearestHalf4(float4(sum / float(kSamples), 1.0f)), at);
}

namespace pathtracer {

constant uint kOwnerOfEmptiness = ~0u;

// The surfaces at and beside a pixel, and what they were called in the picture before.
struct SurfacesAround {
    uint ownersAndFlagsBefore[9];
    uint2 nearestPixel;
    SeenSurface nearest;
};

inline SurfacesAround surfacesAround(uint2 at, int2 size, constant int* thingsBefore,
                                     texture2d<uint, access::read> fineSurfaces) {
    SurfacesAround around;
    around.nearestPixel = at;
    around.nearest = unpacked(fineSurfaces.read(at).xy);
    for (int i = 0; i < 9; ++i) {
        const uint2 pixel = uint2(clamp(int2(at) + int2(i % 3, i / 3) - 1, int2(0), size - 1));
        const SeenSurface surface = unpacked(fineSurfaces.read(pixel).xy);
        around.ownersAndFlagsBefore[i] =
            isEmpty(surface) ? kOwnerOfEmptiness : ownerAndFlagBefore(surface, thingsBefore);
        if (!isEmpty(surface) && surface.inverseDepth > around.nearest.inverseDepth) {
            around.nearestPixel = pixel;
            around.nearest = surface;
        }
    }
    return around;
}

inline bool has(thread const SurfacesAround& around, SeenSurface before) {
    const uint ownerAndFlag = isEmpty(before) ? kOwnerOfEmptiness : before.ownerAndFlag;
    for (int i = 0; i < 9; ++i) {
        if (around.ownersAndFlagsBefore[i] == ownerAndFlag) return true;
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
                          constant int* thingsBefore [[buffer(kThingsBeforeBuffer)]],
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
                                            viewBefore, placementsBefore, thingsBefore);
    };
    float2 motion = float2(0.0f);
    bool mustForget = false;
    if (preview.hasPictureBefore) {
        const SurfacesAround around = surfacesAround(at, int2(size), thingsBefore, fineSurfaces);
        const ReprojectedPlace ownBefore = placeBefore(own, at);
        const ReprojectedPlace nearestBefore = placeBefore(around.nearest, around.nearestPixel);
        const bool isNew = ownBefore.ownerAndFlag == kNoOwner || nearestBefore.ownerAndFlag == kNoOwner;
        mustForget = isNew;
        if (!isNew) motion = ownBefore.inPicture * size - (float2(at) + 0.5f + preview.jitter);

        // The scaler looks for a pixel's past where the nearest surface beside it came from. What it finds there may be
        // something that has moved away since. That would leave a trail.
        const float2 sizeBefore = float2(kFinePixelsAcrossPixel * preview.sizeBefore);
        const float2 pastOfNearest =
            nearestBefore.inPicture * sizeBefore + float2(at) - float2(around.nearestPixel);
        const int2 lowCorner = int2(floor(pastOfNearest - preview.jitterBefore - 0.5f));
        for (int i = 0; i < 4; ++i) {
            const int2 pixel = clamp(lowCorner + int2(i & 1, i >> 1), int2(0), int2(sizeBefore) - 1);
            const SeenSurface before = unpacked(fineSurfacesBefore.read(uint2(pixel)).xy);
            mustForget = mustForget || !has(around, before);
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
