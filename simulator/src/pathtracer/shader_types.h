#pragma once

#include "metal_compat.h"
#include "scene_types.h"

namespace pathtracer {

SHARED_CONSTANT uint kTilePixels = 16u;
SHARED_CONSTANT uint kAreaPixels = 32u;
SHARED_CONSTANT uint kSamplesPerBlock = 8u;
SHARED_CONSTANT uint kPixelIndexBits = 24u;
SHARED_CONSTANT uint kLostCounters = 4096u;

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
    kLostBuffer,
    kBlockSumsBuffer,
    kTileNoiseBuffer,
    kFilterStepBuffer,
    kSamplePlanBuffer,
    kBlocksWantedBuffer,
    kBlocksInRowBuffer,
    kAreasBuffer,
    kBlockListBuffer,
    kBlockListLengthBuffer,
    kFirstRowBuffer,
    kNearGridBuffer,
    kNearGlowBuffer,
    kFarGridBuffer,
    kFarGlowBuffer,
    kPrintBuffer,
    kPreviewBuffer,
    kStepBuffer,
    kViewBeforeBuffer,
    kPlacementsBeforeBuffer,
};

enum RayTestBufferIndex { kRaysBuffer = 0, kRayAnswersBuffer = 1 };

enum TextureIndex {
    kMatteTexture,
    kRestTexture,
    kShapeTexture,
    kLightTexture,
    kLightBeforeTexture,
    kSpreadTexture,
    kGuideTexture,
    kMatteGuideTexture,
    kRestGuideTexture,
    kMatteOutTexture,
    kRestOutTexture,
    kGuideOutTexture,
    kPicturesOutTexture,
    kFineSpotsTexture,
    kSpotsTexture,
    kMatteColorTexture,
    kMatteBeforeTexture,
    kRestBeforeTexture,
    kSpotsBeforeTexture,
    kGuideBeforeTexture,
    kPicturesBeforeTexture,
};

struct Shot {
    uint width, height;
    uint firstSample, samples;
    uint seed;
    int mostBounces;
    uint tilesAcross;
    int usesBlueNoise;
    uint log2SamplesPerBlock;
};

struct PixelSums {
    float4 lightAndSquaredLuminance;
    float4 matteLightAndSquaredLuminance;
    float4 matteColorAndSquaredRestLuminance;
    float4 normalAndNearness;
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
    float allowedErrorOutOf255;
    uint maxSamplesPerPixel;
};

struct Area {
    float squaredErrorOverAllowed;
    float samples;
    float samplesPerSpread;
};

struct GlowGrid {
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
    uint firstRow;
    uint firstSample, samples;
    uint seed;
    int mostBounces;
    int hasPictureBefore;
    float maxPicturesReused;
};

#if defined(__METAL_VERSION__)
struct Mesh {
    device const Corner* corners;
    device const uint* indices;
    raytracing::primitive_acceleration_structure triangles;
};
#elif defined(__OBJC__)
struct Mesh {
    uint64_t corners, indices;
    MTLResourceID triangles;
};
#endif

}
