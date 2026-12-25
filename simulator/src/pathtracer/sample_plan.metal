#include "denoise.metal"
#include "film_curve.h"
#include "shader_types.h"

namespace pathtracer {

constant uint kPartPixels = 8;
constant float kUnknownError = 1e9f;

inline float3 differenceOnFilm(float3 light, float3 before) {
    return 255.0f * (onFilmPerChannel(light) - onFilmPerChannel(before));
}

inline float updatedError(Area area, float samples, float squaredPixelError, float squaredPartError,
                          float allowedErrorOutOf255) {
    const float kUnseenFilterError = 2.0f;
    const float kBlotchVisibility = 2.0f;
    const float samplesBefore = area.samples;
    const float samplesAdded = samples - samplesBefore;
    if (samplesBefore <= 0.0f) return kUnknownError;
    const float expected = area.squaredErrorOverAllowed * samplesBefore / samples;
    if (samplesAdded <= 0.2f * samplesBefore) return min(expected, kUnknownError);
    const float measured = kUnseenFilterError * max(squaredPixelError / 4.0f, kBlotchVisibility * squaredPartError) /
                           square(allowedErrorOutOf255) * samplesBefore / samplesAdded;
    return area.squaredErrorOverAllowed < kUnknownError ? 0.5f * (measured + expected) : measured;
}

}

kernel void measureError(uint2 at [[thread_position_in_grid]],
                         constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                         device Area* areas [[buffer(kAreasBuffer)]],
                         device const float* counts [[buffer(kCountsBuffer)]],
                         texture2d<float, access::read> light [[texture(kLightTexture)]],
                         texture2d<float, access::read> lightBefore [[texture(kLightBeforeTexture)]]) {
    const uint2 size = uint2(plan.width, plan.height);
    const uint2 from = at * kAreaPixels;
    const uint2 to = min(from + kAreaPixels, size);
    float pixelErrorSum = 0.0f;
    float partErrorSum = 0.0f;
    float partCount = 0.0f;
    float samples = 0.0f;
    for (uint partY = from.y; partY < to.y; partY += kPartPixels) {
        for (uint partX = from.x; partX < to.x; partX += kPartPixels) {
            const uint2 partEnd = min(uint2(partX, partY) + kPartPixels, size);
            float3 differenceSum = float3(0.0f);
            for (uint y = partY; y < partEnd.y; ++y) {
                for (uint x = partX; x < partEnd.x; ++x) {
                    const uint2 pixel = uint2(x, y);
                    const float3 difference = differenceOnFilm(light.read(pixel).xyz, lightBefore.read(pixel).xyz);
                    pixelErrorSum += dot(difference, difference) / 3.0f;
                    differenceSum += difference;
                    samples += counts[y * size.x + x];
                }
            }
            const float3 partDifference = differenceSum / float((partEnd.x - partX) * (partEnd.y - partY));
            partErrorSum += dot(partDifference, partDifference) / 3.0f;
            partCount += 1.0f;
        }
    }
    const float squaredPixelError = pixelErrorSum / float((to.x - from.x) * (to.y - from.y));
    const float squaredPartError = partErrorSum / partCount;
    device Area& area = areas[at.y * plan.areasAcross + at.x];
    area.squaredErrorOverAllowed =
        updatedError(area, samples, squaredPixelError, squaredPartError, plan.allowedErrorOutOf255);
    area.samples = samples;
}

kernel void rememberLight(uint2 at [[thread_position_in_grid]],
                          texture2d<float, access::read> light [[texture(kLightTexture)]],
                          texture2d<float, access::write> lightBefore [[texture(kLightBeforeTexture)]]) {
    lightBefore.write(light.read(at), at);
}

kernel void measureSampleSpread(uint2 at [[thread_position_in_grid]],
                                constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                                device const PixelSums* pixels [[buffer(kPixelsBuffer)]],
                                device const float* counts [[buffer(kCountsBuffer)]],
                                texture2d<float, access::read> matteAndNoise [[texture(kMatteTexture)]],
                                texture2d<float, access::read> restAndNoise [[texture(kRestTexture)]],
                                texture2d<float, access::write> spread [[texture(kSpreadTexture)]]) {
    const uint index = at.y * plan.width + at.x;
    const float3 matteColor = averageMatteColor(pixels[index], counts[index]);
    const float4 matte = matteAndNoise.read(at);
    const float4 rest = restAndNoise.read(at);
    const float brightness = luminance(matte.xyz * matteColor + rest.xyz);
    const float sampleVariance = (square(matte.w * luminance(matteColor)) + square(rest.w)) * counts[index];
    spread.write(float4(sqrt(sampleVariance) * filmSlopeOutOf255(brightness)), at);
}

kernel void planSamplesOfAreas(uint2 at [[thread_position_in_grid]],
                               constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                               device Area* areas [[buffer(kAreasBuffer)]],
                               texture2d<float, access::read> spread [[texture(kSpreadTexture)]]) {
    device Area& area = areas[at.y * plan.areasAcross + at.x];
    const int2 lastArea = int2(int(plan.areasAcross), int(plan.areasDown)) - 1;
    float errorAround = 0.0f;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const int2 neighbour = clamp(int2(at) + int2(x, y), int2(0), lastArea);
            errorAround +=
                areas[neighbour.y * int(plan.areasAcross) + neighbour.x].squaredErrorOverAllowed * tentWeight(x, y);
        }
    }
    const float error = 0.5f * (area.squaredErrorOverAllowed + errorAround);
    const uint2 from = at * kAreaPixels;
    const uint2 to = min(from + kAreaPixels, uint2(plan.width, plan.height));
    float spreadSum = 0.0f;
    for (uint y = from.y; y < to.y; ++y) {
        for (uint x = from.x; x < to.x; ++x) spreadSum += spread.read(uint2(x, y)).x;
    }
    area.samplesPerSpread = error > 1.0f ? area.samples * clamp(error, 1.5f, 8.0f) / max(spreadSum, 1e-6f) : 0.0f;
}

kernel void countBlocksWanted(uint2 at [[thread_position_in_grid]],
                              constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                              device ushort* blocksWanted [[buffer(kBlocksWantedBuffer)]],
                              device atomic_uint* blocksInRow [[buffer(kBlocksInRowBuffer)]],
                              device const Area* areas [[buffer(kAreasBuffer)]],
                              device const float* counts [[buffer(kCountsBuffer)]],
                              texture2d<float, access::read> spread [[texture(kSpreadTexture)]]) {
    const float kSinglePixelTolerance = 6.0f;
    const int2 lastPixel = int2(int(plan.width), int(plan.height)) - 1;
    float spreadAround = 0.0f;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const int2 neighbour = clamp(int2(at) + int2(x, y), int2(0), lastPixel);
            spreadAround += spread.read(uint2(neighbour)).x * tentWeight(x, y);
        }
    }
    const uint index = at.y * plan.width + at.x;
    const uint area = at.y / kAreaPixels * plan.areasAcross + at.x / kAreaPixels;
    const float samplesForArea = spreadAround * areas[area].samplesPerSpread;
    const float samplesForPixelAlone = square(spreadAround / (kSinglePixelTolerance * plan.allowedErrorOutOf255));
    const float samples = clamp(max(samplesForArea, samplesForPixelAlone), 0.0f, float(plan.maxSamplesPerPixel));
    const uint blocks = uint(samples / float(kSamplesPerBlock) + 0.5f);
    const uint blocksDone = uint(counts[index]) / kSamplesPerBlock;
    const uint wanted = blocks > blocksDone ? blocks - blocksDone : 0u;
    blocksWanted[index] = ushort(wanted);
    if (wanted > 0) atomic_fetch_add_explicit(&blocksInRow[at.y], wanted, memory_order_relaxed);
}

kernel void listBlocksWanted(uint2 inRows [[thread_position_in_grid]],
                             constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                             device const ushort* blocksWanted [[buffer(kBlocksWantedBuffer)]],
                             device uint* blockList [[buffer(kBlockListBuffer)]],
                             device atomic_uint& blockListLength [[buffer(kBlockListLengthBuffer)]],
                             constant int& firstRow [[buffer(kFirstRowBuffer)]],
                             device const float* counts [[buffer(kCountsBuffer)]]) {
    const uint pixel = (uint(firstRow) + inRows.y) * plan.width + inRows.x;
    const uint blocks = blocksWanted[pixel];
    if (blocks == 0) return;
    const uint blocksDone = uint(counts[pixel]) / kSamplesPerBlock;
    const uint firstInList = atomic_fetch_add_explicit(&blockListLength, blocks, memory_order_relaxed);
    for (uint i = 0; i < blocks; ++i) blockList[firstInList + i] = pixel | ((blocksDone + i) << kPixelIndexBits);
}
