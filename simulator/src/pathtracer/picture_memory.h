#pragma once

#include <mutex>
#include <optional>
#include <vector>

#include "chip.h"

namespace pathtracer {

const uint kMaxSamplesPlannedPerPixel = 2048;
const uint kMaxBatchesPerPiece = 1 << 17;

struct SplitLight {
    id<MTLTexture> matteAndNoise, restAndNoise;
};

struct PictureMemory {
    int width = 0, height = 0;
    id<MTLBuffer> pixels, counts, notFinite;
    id<MTLBuffer> tiles, tileNoise;
    id<MTLBuffer> areas, batchesWanted, batchesInRow, batchList, batchListLength, batchSums;
    id<MTLBuffer> nearBloom, farBloom, print;
    SplitLight unfiltered, filteredOnce, filteredTwice;
    id<MTLTexture> shapeThenNoiseOfOneSample, light, lightBefore;
};

class PictureMemoryCache {
public:
    static PictureMemoryCache& instance();
    std::optional<PictureMemory> takeOrAllocate(int width, int height);
    void giveBack(const PictureMemory& memory);
    void release();

private:
    std::mutex mutex_;
    std::optional<PictureMemory> unused_;
};

}
