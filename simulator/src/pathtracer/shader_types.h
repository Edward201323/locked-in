#pragma once

#include "metal_compat.h"
#include "scene_types.h"

namespace pathtracer {

SHARED_CONSTANT uint kTilePixels = 16u;
SHARED_CONSTANT uint kAreaPixels = 32u;
SHARED_CONSTANT uint kSamplesPerBatch = 8u;
SHARED_CONSTANT uint kPixelIndexBits = 24u;
SHARED_CONSTANT uint kNotFiniteCounters = 4096u;
SHARED_CONSTANT uint kNearCellsPerFarCell = 4u;
SHARED_CONSTANT uint kMaxFollowedThings = 1000u;
SHARED_CONSTANT int kNotThereBefore = -1;

enum BufferIndex {
    kShotBuffer,
    kRoomBuffer,
    kViewBuffer,
    kCoatReflectanceBuffer,
    kThingsBuffer,
    kPlacementsBuffer,
    kMeshesBuffer,
    kTilesBuffer,
    kPixelsBuffer,
    kCountsBuffer,
    kNotFiniteBuffer,
    kBatchSumsBuffer,
    kTileNoiseBuffer,
    kFilterStepBuffer,
    kSamplePlanBuffer,
    kBatchesWantedBuffer,
    kBatchesInRowBuffer,
    kAreasBuffer,
    kBatchListBuffer,
    kBatchListLengthBuffer,
    kFirstRowBuffer,
    kNearGridBuffer,
    kNearBloomBuffer,
    kFarGridBuffer,
    kFarBloomBuffer,
    kPrintBuffer,
    kPreviewBuffer,
    kSpacingBuffer,
    kViewBeforeBuffer,
    kPlacementsBeforeBuffer,
    kThingsBeforeBuffer,
    kBlurBuffer = kSpacingBuffer,
    kSensorBuffer = kSpacingBuffer,
};

enum RayTestBufferIndex { kRaysBuffer = 0, kRayAnswersBuffer = 1 };

enum TextureIndex {
    kMatteLightTexture,
    kRestTexture,
    kShapeTexture,
    kLightTexture,
    kLightBeforeTexture,
    kNoiseOfOneSampleTexture,
    kGuideTexture,
    kMatteGuideTexture,
    kRestGuideTexture,
    kMatteLightOutTexture,
    kRestOutTexture,
    kGuideOutTexture,
    kHistoryFramesOutTexture,
    kFineSurfacesTexture,
    kSurfacesTexture,
    kMatteColorTexture,
    kMatteLightBeforeTexture,
    kRestBeforeTexture,
    kSurfacesBeforeTexture,
    kGuideBeforeTexture,
    kHistoryFramesBeforeTexture,
    kFineLightTexture,
    kFineDepthTexture,
    kFineMotionTexture,
    kFineForgetTexture,
    kLampTexture,
    kLampOutTexture,
    kLampBeforeTexture,
    kUnshadowedLampTexture,
    kLampShareTexture,
    kLampShareOutTexture,
    kLampShareBeforeTexture,
    kShineTexture,
    kShineOutTexture,
    kShineBeforeTexture,
    kPenumbraTexture,
    kPenumbraOutTexture,
    kReachTexture,
    kReachOutTexture,
    kReachBeforeTexture,
    kBlurLightTexture,
    kBlurSmearTexture,
    kBlurTilesTexture,
    kBlurTilesOutTexture,
};

struct Shot {
    uint width, height;
    uint firstSample, samples;
    uint seed;
    int mostBounces;
    uint tilesAcross;
    int usesBlueNoise;
    uint log2OfRandomSequenceLength;
    float exposure;
};

struct PixelSums {
    float4 lightAndSquaredLuminance;
    float4 matteLightAndSquaredLuminance;
    float4 matteColorAndSquaredRestLuminance;
    float4 normalAndInverseDistance;
};

struct FilterStep {
    uint width, height;
    int spacing;
    float allowedNoiseMultiples;
    int shiftsNeighboursRandomly;
};

struct SamplePlan {
    uint width, height;
    uint areasAcross, areasDown;
    float allowedNoiseOutOf255;
    uint maxSamplesPerPixel;
    float exposure;
};

struct Area {
    float squaredNoiseOverAllowed;
    float samples;
    float samplesPerNoise;
};

struct BloomGrid {
    uint2 cells;
    uint cellPixels;
};

struct RayAnswer {
    float distance, u, v;
    int thing;
    uint triangle, blocked;
};

struct Preview {
    uint width, height;
    uint2 sizeBefore;
    uint2 tracedFinePixel, tracedFinePixelBefore;
    uint firstSample, samples;
    uint seed;
    int mostBounces;
    int hasPictureBefore;
    int thingsMoved;
    uint picturesWithTheseThings;
    float maxHistoryFrames;
    float2 jitter, jitterBefore;
    uint2 printSize;
    uint enlargedPixelsAcrossPrintPixel;
};

struct Blur {
    uint2 tiles;
    uint tilePixels;
    float smearPerMotion;
};

#if defined(__METAL_VERSION__)
struct MeshOnChip {
    device const Corner* corners;
    device const uint* indices;
    raytracing::primitive_acceleration_structure triangles;
};
#elif defined(__OBJC__)
struct MeshOnChip {
    uint64_t corners, indices;
    MTLResourceID triangles;
};
#endif

}
