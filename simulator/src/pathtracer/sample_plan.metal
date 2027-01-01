#include "denoise.metal"
#include "film_curve.h"
#include "shader_types.h"

namespace pathtracer {

constant uint kPatchPixels = 8;
constant float kUnknownSquaredNoise = 1e9f;

inline float3 changeOnFilmOutOf255(float3 light, float3 before, float times) {
    if (times != 1.0f) light *= times, before *= times;
    return 255.0f * (filmBrightnessPerChannel(light) - filmBrightnessPerChannel(before));
}

inline float updatedSquaredNoiseOverAllowed(Area area, float samples, float squaredPixelChange,
                                            float squaredPatchChange, float allowedNoiseOutOf255) {
    const float samplesBefore = area.samples;
    const float samplesAdded = samples - samplesBefore;
    if (samplesBefore <= 0.0f) return kUnknownSquaredNoise;
    const float predicted = area.squaredNoiseOverAllowed * samplesBefore / samples;
    const float kMinShareOfNewSamples = 0.2f;
    if (samplesAdded <= kMinShareOfNewSamples * samplesBefore) return min(predicted, kUnknownSquaredNoise);

    const float kSquaredToleranceForGrain = 4.0f;
    const float kSquaredVisibilityOfBlotches = 2.0f;
    const float kSquaredNoiseOverVisibleChange = 2.0f;
    const float visibleChange =
        max(squaredPixelChange / kSquaredToleranceForGrain, kSquaredVisibilityOfBlotches * squaredPatchChange);
    const float measured = kSquaredNoiseOverVisibleChange * visibleChange / square(allowedNoiseOutOf255) *
                           samplesBefore / samplesAdded;
    const bool hasPrediction = area.squaredNoiseOverAllowed < kUnknownSquaredNoise;
    const float averageWithPrediction = 0.5f * (measured + predicted);
    return hasPrediction ? averageWithPrediction : measured;
}

}

kernel void estimateNoiseOfAreas(uint2 at [[thread_position_in_grid]],
                                 constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                                 device Area* areas [[buffer(kAreasBuffer)]],
                                 device const float* counts [[buffer(kCountsBuffer)]],
                                 texture2d<float, access::read> light [[texture(kLightTexture)]],
                                 texture2d<float, access::read> lightBefore [[texture(kLightBeforeTexture)]]) {
    const uint2 size = uint2(plan.width, plan.height);
    const uint2 from = at * kAreaPixels;
    const uint2 to = min(from + kAreaPixels, size);
    float squaredPixelChangeSum = 0.0f;
    float squaredPatchChangeSum = 0.0f;
    float patchCount = 0.0f;
    float samples = 0.0f;
    for (uint patchY = from.y; patchY < to.y; patchY += kPatchPixels) {
        for (uint patchX = from.x; patchX < to.x; patchX += kPatchPixels) {
            const uint2 patchEnd = min(uint2(patchX, patchY) + kPatchPixels, size);
            float3 changeSum = float3(0.0f);
            for (uint y = patchY; y < patchEnd.y; ++y) {
                for (uint x = patchX; x < patchEnd.x; ++x) {
                    const uint2 pixel = uint2(x, y);
                    const float3 change = changeOnFilmOutOf255(light.read(pixel).xyz, lightBefore.read(pixel).xyz, plan.exposure);
                    squaredPixelChangeSum += dot(change, change) / 3.0f;
                    changeSum += change;
                    samples += counts[y * size.x + x];
                }
            }
            const float3 patchChange = changeSum / float((patchEnd.x - patchX) * (patchEnd.y - patchY));
            squaredPatchChangeSum += dot(patchChange, patchChange) / 3.0f;
            patchCount += 1.0f;
        }
    }
    const float squaredPixelChange = squaredPixelChangeSum / float((to.x - from.x) * (to.y - from.y));
    const float squaredPatchChange = squaredPatchChangeSum / patchCount;
    device Area& area = areas[at.y * plan.areasAcross + at.x];
    area.squaredNoiseOverAllowed = updatedSquaredNoiseOverAllowed(area, samples, squaredPixelChange,
                                                                  squaredPatchChange, plan.allowedNoiseOutOf255);
    area.samples = samples;
}

kernel void rememberLight(uint2 at [[thread_position_in_grid]],
                          texture2d<float, access::read> light [[texture(kLightTexture)]],
                          texture2d<float, access::write> lightBefore [[texture(kLightBeforeTexture)]]) {
    lightBefore.write(light.read(at), at);
}

kernel void measureNoiseOfOneSample(uint2 at [[thread_position_in_grid]],
                                    constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                                    device const PixelSums* pixels [[buffer(kPixelsBuffer)]],
                                    device const float* counts [[buffer(kCountsBuffer)]],
                                    texture2d<float, access::read> matteAndNoise [[texture(kMatteLightTexture)]],
                                    texture2d<float, access::read> restAndNoise [[texture(kRestTexture)]],
                                    texture2d<float, access::write> noiseOfOneSample
                                    [[texture(kNoiseOfOneSampleTexture)]]) {
    const uint index = at.y * plan.width + at.x;
    const float3 matteColor = averageMatteColor(pixels[index], counts[index]);
    const float4 matteLight = matteAndNoise.read(at);
    const float4 rest = restAndNoise.read(at);
    const float brightness = luminance(matteLight.xyz * matteColor + rest.xyz);
    const float varianceOfOneSample = (square(matteLight.w * luminance(matteColor)) + square(rest.w)) * counts[index];
    noiseOfOneSample.write(float4(noiseOnFilmOutOf255(sqrt(varianceOfOneSample), brightness, plan.exposure)), at);
}

kernel void planSamplesOfAreas(uint2 at [[thread_position_in_grid]],
                               constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                               device Area* areas [[buffer(kAreasBuffer)]],
                               texture2d<float, access::read> noiseOfOneSample [[texture(kNoiseOfOneSampleTexture)]]) {
    device Area& area = areas[at.y * plan.areasAcross + at.x];
    const int2 lastArea = int2(int(plan.areasAcross), int(plan.areasDown)) - 1;
    float squaredNoiseAround = 0.0f;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const int2 neighbour = clamp(int2(at) + int2(x, y), int2(0), lastArea);
            squaredNoiseAround +=
                areas[neighbour.y * int(plan.areasAcross) + neighbour.x].squaredNoiseOverAllowed * tentWeight(x, y);
        }
    }
    const float squaredNoise = 0.5f * (area.squaredNoiseOverAllowed + squaredNoiseAround);
    const uint2 from = at * kAreaPixels;
    const uint2 to = min(from + kAreaPixels, uint2(plan.width, plan.height));
    float noiseOfOneSampleSum = 0.0f;
    for (uint y = from.y; y < to.y; ++y) {
        for (uint x = from.x; x < to.x; ++x) noiseOfOneSampleSum += noiseOfOneSample.read(uint2(x, y)).x;
    }
    const float kMinGrowth = 1.5f;
    const float kMaxGrowth = 8.0f;
    const bool needsMoreSamples = squaredNoise > 1.0f;
    const float samplesNeeded = area.samples * clamp(squaredNoise, kMinGrowth, kMaxGrowth);
    area.samplesPerNoise = needsMoreSamples ? samplesNeeded / max(noiseOfOneSampleSum, 1e-6f) : 0.0f;
}

kernel void countBatchesWanted(uint2 at [[thread_position_in_grid]],
                               constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                               device ushort* batchesWanted [[buffer(kBatchesWantedBuffer)]],
                               device atomic_uint* batchesInRow [[buffer(kBatchesInRowBuffer)]],
                               device const Area* areas [[buffer(kAreasBuffer)]],
                               device const float* counts [[buffer(kCountsBuffer)]],
                               texture2d<float, access::read> noiseOfOneSample [[texture(kNoiseOfOneSampleTexture)]]) {
    const float kSinglePixelTolerance = 6.0f;
    const int2 lastPixel = int2(int(plan.width), int(plan.height)) - 1;
    float noiseOfOneSampleAround = 0.0f;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const int2 neighbour = clamp(int2(at) + int2(x, y), int2(0), lastPixel);
            noiseOfOneSampleAround += noiseOfOneSample.read(uint2(neighbour)).x * tentWeight(x, y);
        }
    }
    const uint index = at.y * plan.width + at.x;
    const uint area = at.y / kAreaPixels * plan.areasAcross + at.x / kAreaPixels;
    const float samplesForArea = noiseOfOneSampleAround * areas[area].samplesPerNoise;
    const float samplesForPixelAlone =
        square(noiseOfOneSampleAround / (kSinglePixelTolerance * plan.allowedNoiseOutOf255));
    const float samples = clamp(max(samplesForArea, samplesForPixelAlone), 0.0f, float(plan.maxSamplesPerPixel));
    const uint batches = uint(samples / float(kSamplesPerBatch) + 0.5f);
    const uint batchesDone = uint(counts[index]) / kSamplesPerBatch;
    const uint wanted = batches > batchesDone ? batches - batchesDone : 0u;
    batchesWanted[index] = ushort(wanted);
    if (wanted > 0) atomic_fetch_add_explicit(&batchesInRow[at.y], wanted, memory_order_relaxed);
}

kernel void listBatchesWanted(uint2 inRows [[thread_position_in_grid]],
                              constant SamplePlan& plan [[buffer(kSamplePlanBuffer)]],
                              device const ushort* batchesWanted [[buffer(kBatchesWantedBuffer)]],
                              device uint* batchList [[buffer(kBatchListBuffer)]],
                              device atomic_uint& batchListLength [[buffer(kBatchListLengthBuffer)]],
                              constant int& firstRow [[buffer(kFirstRowBuffer)]],
                              device const float* counts [[buffer(kCountsBuffer)]]) {
    const uint pixel = (uint(firstRow) + inRows.y) * plan.width + inRows.x;
    const uint batches = batchesWanted[pixel];
    if (batches == 0) return;
    const uint batchesDone = uint(counts[pixel]) / kSamplesPerBatch;
    const uint firstInList = atomic_fetch_add_explicit(&batchListLength, batches, memory_order_relaxed);
    for (uint i = 0; i < batches; ++i) batchList[firstInList + i] = pixel | ((batchesDone + i) << kPixelIndexBits);
}
