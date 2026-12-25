#include "shader_types.h"
#include "surfaces.h"

namespace pathtracer {

constant float kMinInverseDistance = 1e-19f;
constant float kMinMatteColor = 0.004f;

inline float2 square(float2 v) { return v * v; }

inline float4 toNearestHalf4(float4 v) {
    const float kSafeHalfMax = 65000.0f;
    return float4(half4(min(v, kSafeHalfMax)));
}

inline float3 averageMatteColor(device const PixelSums& pixel, float samples) {
    return max(pixel.matteColorAndSquaredRestLuminance.xyz / samples, kMinMatteColor);
}

inline float tentWeight(int x, int y) { return (x == 0 ? 0.5f : 0.25f) * (y == 0 ? 0.5f : 0.25f); }

inline float3 directionThrough(constant View& view, float2 inPicture) {
    return view.forward + view.right * (inPicture.x * 2.0f - 1.0f) + view.up * (1.0f - inPicture.y * 2.0f);
}

struct SurfacePlane {
    float3 normal, point;
    float pixelWidth;
};

inline float likenessByPlane(thread const SurfacePlane& own, float3 otherNormal, float3 otherPoint) {
    const float3 way = otherPoint - own.point;
    const float outOfPlane = max(abs(dot(way, own.normal)), abs(dot(way, otherNormal))) /
                             (0.12f * length(way) + 0.5f * own.pixelWidth);
    return exp(-outOfPlane * outOfPlane);
}

inline int2 randomShift(uint2 at, int neighbour, int spacing) {
    const float2 random = vec2(randomFromPoint(float2(at) + float(neighbour) * 7.31f),
                               randomFromPoint(float2(at) + float(neighbour) * 3.77f + 91.0f));
    return int2(floor((random - 0.5f) * float(spacing) + 0.5f));
}

inline float2 noiseAround(texture2d<float, access::read> matteGuide, texture2d<float, access::read> restGuide, int2 at,
                          int2 size) {
    float2 squaredNoise = float2(0.0f);
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const uint2 neighbour = uint2(clamp(at + int2(x, y), int2(0), size - 1));
            squaredNoise +=
                square(float2(matteGuide.read(neighbour).w, restGuide.read(neighbour).w)) * tentWeight(x, y);
        }
    }
    return sqrt(squaredNoise);
}

}

kernel void splitLight(uint2 at [[thread_position_in_grid]],
                       constant Shot& shot [[buffer(kShotBuffer)]],
                       device const PixelSums* pixels [[buffer(kPixelsBuffer)]],
                       device const float* counts [[buffer(kCountsBuffer)]],
                       texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                       texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                       texture2d<float, access::write> shapeOut [[texture(kShapeTexture)]]) {
    const uint index = at.y * shot.width + at.x;
    device const PixelSums& pixel = pixels[index];
    const float count = max(counts[index], 1.0f);
    const float countMinusOne = max(count - 1.0f, 1.0f);
    const float3 matteColor = averageMatteColor(pixel, count);
    const float3 matteLight = pixel.matteLightAndSquaredLuminance.xyz / count;
    const float3 rest = max(pixel.lightAndSquaredLuminance.xyz / count - matteLight, 0.0f);
    const float matteLightVariance =
        max(pixel.matteLightAndSquaredLuminance.w / count - square(luminance(matteLight)), 0.0f) / countMinusOne;
    const float restVariance =
        max(pixel.matteColorAndSquaredRestLuminance.w / count - square(luminance(rest)), 0.0f) / countMinusOne;
    const float matteLightNoise = sqrt(matteLightVariance) / luminance(matteColor);
    matteLightOut.write(toNearestHalf4(float4(matteLight / matteColor, matteLightNoise)), at);
    restOut.write(toNearestHalf4(float4(rest, sqrt(restVariance))), at);
    const float3 normalSum = pixel.normalAndInverseDistance.xyz;
    const float normalLength = length(normalSum);
    const float3 normal = normalLength > 0.0f ? normalSum / normalLength : float3(0.0f);
    shapeOut.write(float4(normal, pixel.normalAndInverseDistance.w / count), at);
}

kernel void smoothLightATrous(uint2 at [[thread_position_in_grid]],
                              constant FilterStep& filter [[buffer(kFilterStepBuffer)]],
                              constant View& view [[buffer(kViewBuffer)]],
                              texture2d<float, access::read> matteLightIn [[texture(kMatteLightTexture)]],
                              texture2d<float, access::read> restIn [[texture(kRestTexture)]],
                              texture2d<float, access::read> shape [[texture(kShapeTexture)]],
                              texture2d<float, access::write> matteLightOut [[texture(kMatteLightOutTexture)]],
                              texture2d<float, access::write> restOut [[texture(kRestOutTexture)]],
                              texture2d<float, access::read> matteGuide [[texture(kMatteGuideTexture)]],
                              texture2d<float, access::read> restGuide [[texture(kRestGuideTexture)]]) {
    const int2 size = int2(int(filter.width), int(filter.height));
    const float4 matteLight = matteLightIn.read(at);
    const float4 rest = restIn.read(at);
    const float4 ownShape = shape.read(at);
    if (ownShape.w <= kMinInverseDistance) {
        matteLightOut.write(matteLight, at);
        restOut.write(rest, at);
        return;
    }
    const auto directionTo = [&](int2 pixel) {
        return directionThrough(view, (float2(pixel) + 0.5f) / float2(float(filter.width), float(filter.height)));
    };
    const SurfacePlane plane = {ownShape.xyz, normalize(directionTo(int2(at))) / ownShape.w,
                                2.0f * length(view.up) / float(filter.height) / ownShape.w};
    const float kAlwaysAllowedDifference = 0.01f;
    const float2 brightness = float2(luminance(matteGuide.read(at).xyz), luminance(restGuide.read(at).xyz));
    const float2 noise = noiseAround(matteGuide, restGuide, int2(at), size);
    const float2 oneOverAllowed =
        1.0f / (filter.allowedNoiseMultiples * noise + kAlwaysAllowedDifference * brightness + 1e-6f);
    const float kDistanceWeights[3] = {1.0f, 2.0f / 3.0f, 1.0f / 6.0f};

    float3 matteLightSum = matteLight.xyz;
    float3 restSum = rest.xyz;
    float2 squaredNoiseSum = square(float2(matteLight.w, rest.w));
    float2 weightSum = float2(1.0f);
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            int2 neighbour = int2(at) + int2(x, y) * filter.spacing;
            if (filter.shiftsNeighboursRandomly) neighbour += randomShift(at, 5 * y + x, filter.spacing);
            if ((x == 0 && y == 0) || any(neighbour < 0) || any(neighbour >= size)) continue;
            const uint2 other = uint2(neighbour);
            const float4 otherShape = shape.read(other);
            if (otherShape.w <= kMinInverseDistance) continue;
            const float3 otherPoint = normalize(directionTo(neighbour)) / otherShape.w;
            const float likenessByNormal = pow(max(dot(ownShape.xyz, otherShape.xyz), 0.0f), 128.0f);
            const float likeness = kDistanceWeights[abs(x)] * kDistanceWeights[abs(y)] * likenessByNormal *
                                   likenessByPlane(plane, otherShape.xyz, otherPoint);
            if (likeness < 1e-4f) continue;
            const float2 otherBrightness =
                float2(luminance(matteGuide.read(other).xyz), luminance(restGuide.read(other).xyz));
            const float2 weight = likeness * exp(-(abs(otherBrightness - brightness) * oneOverAllowed));
            const float4 otherMatteLight = matteLightIn.read(other);
            const float4 otherRest = restIn.read(other);
            matteLightSum += otherMatteLight.xyz * weight.x;
            restSum += otherRest.xyz * weight.y;
            squaredNoiseSum += square(float2(otherMatteLight.w, otherRest.w) * weight);
            weightSum += weight;
        }
    }
    const float2 noiseSum = sqrt(squaredNoiseSum);
    matteLightOut.write(toNearestHalf4(float4(matteLightSum, noiseSum.x) / weightSum.x), at);
    restOut.write(toNearestHalf4(float4(restSum, noiseSum.y) / weightSum.y), at);
}

kernel void joinLight(uint2 at [[thread_position_in_grid]],
                      constant Shot& shot [[buffer(kShotBuffer)]],
                      device const PixelSums* pixels [[buffer(kPixelsBuffer)]],
                      device const float* counts [[buffer(kCountsBuffer)]],
                      texture2d<float, access::read> matteLight [[texture(kMatteLightTexture)]],
                      texture2d<float, access::read> rest [[texture(kRestTexture)]],
                      texture2d<float, access::write> lightOut [[texture(kLightTexture)]]) {
    const uint index = at.y * shot.width + at.x;
    const float3 matteColor = averageMatteColor(pixels[index], max(counts[index], 1.0f));
    lightOut.write(float4(matteLight.read(at).xyz * matteColor + rest.read(at).xyz, 1.0f), at);
}

kernel void averageLight(uint2 at [[thread_position_in_grid]],
                         constant Shot& shot [[buffer(kShotBuffer)]],
                         device const PixelSums* pixels [[buffer(kPixelsBuffer)]],
                         device const float* counts [[buffer(kCountsBuffer)]],
                         texture2d<float, access::write> lightOut [[texture(kLightTexture)]]) {
    const uint index = at.y * shot.width + at.x;
    lightOut.write(float4(pixels[index].lightAndSquaredLuminance.xyz / max(counts[index], 1.0f), 1.0f), at);
}
