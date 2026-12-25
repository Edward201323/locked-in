#pragma once

#include <mutex>
#include <optional>
#include <vector>

#include "chip.h"

namespace pathtracer {

const uint kMaxSamplesPlannedPerPixel = 2048;
const uint kMaxBlocksPerPiece = 1 << 17;

struct SplitLight {
    id<MTLTexture> matteAndNoise, restAndNoise;
};

struct PictureMemory {
    int width = 0, height = 0;
    id<MTLBuffer> pixels, counts, lost;
    id<MTLBuffer> tiles, tileNoise;
    id<MTLBuffer> areas, blocksWanted, blocksInRow, blockList, blockListLength, blockSums;
    id<MTLBuffer> nearGlow, farGlow, print;
    SplitLight unfiltered, filteredOnce, filteredTwice;
    id<MTLTexture> shapeThenSpread, light, lightBefore;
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
