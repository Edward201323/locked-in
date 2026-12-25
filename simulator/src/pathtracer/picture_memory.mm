#include "picture_memory.h"

#include <algorithm>

#include "film.h"

namespace pathtracer {

namespace {

std::optional<PictureMemory> allocate(int width, int height) {
    Chip& chip = Chip::instance();
    bool allAllocated = true;
    const auto shared = [&](size_t bytes) {
        const id<MTLBuffer> buffer = chip.newBuffer(bytes);
        allAllocated = allAllocated && buffer;
        return buffer;
    };
    const auto onlyOnChip = [&](size_t bytes) {
        const id<MTLBuffer> buffer = chip.newBuffer(bytes, MTLResourceStorageModePrivate);
        allAllocated = allAllocated && buffer;
        return buffer;
    };
    const auto texture = [&](MTLPixelFormat format) {
        const id<MTLTexture> texture = chip.newPrivateTexture(format, width, height);
        allAllocated = allAllocated && texture;
        return texture;
    };
    const auto cellsOf = [&](int cellPixels) {
        return static_cast<size_t>(cellsToCover(width, cellPixels)) * cellsToCover(height, cellPixels);
    };
    const auto bloomCells = [&](int minCellPixels) {
        return static_cast<size_t>(width / minCellPixels + 1) * (height / minCellPixels + 1);
    };
    const auto splitLight = [&] {
        return SplitLight{texture(MTLPixelFormatRGBA16Float), texture(MTLPixelFormatRGBA16Float)};
    };
    const size_t pixels = static_cast<size_t>(width) * height;
    const size_t mostBatchesInRow = static_cast<size_t>(width) * kMaxSamplesPlannedPerPixel / kSamplesPerBatch;

    PictureMemory memory;
    memory.width = width;
    memory.height = height;
    memory.pixels = onlyOnChip(pixels * sizeof(PixelSums));
    memory.counts = shared(pixels * sizeof(float));
    memory.notFinite = shared(kNotFiniteCounters * sizeof(uint32_t));
    memory.tiles = shared(cellsOf(kTilePixels) * sizeof(uint32_t));
    memory.tileNoise = shared(cellsOf(kTilePixels) * sizeof(float));
    memory.areas = shared(cellsOf(kAreaPixels) * sizeof(Area));
    memory.batchesWanted = onlyOnChip(pixels * sizeof(uint16_t));
    memory.batchesInRow = shared(height * sizeof(uint32_t));
    memory.batchList = onlyOnChip(std::max(pixels, mostBatchesInRow) * sizeof(uint32_t));
    memory.batchListLength = shared(sizeof(uint32_t));
    memory.batchSums = onlyOnChip(kMaxBatchesPerPiece * sizeof(PixelSums));
    memory.nearBloom = onlyOnChip(bloomCells(kMinNearBloomCellPixels) * sizeof(float4));
    memory.farBloom = onlyOnChip(bloomCells(kMinNearBloomCellPixels * kNearCellsPerFarCell) * sizeof(float4));
    memory.print = shared(pixels * 3);
    memory.unfiltered = splitLight();
    memory.filteredOnce = splitLight();
    memory.filteredTwice = splitLight();
    memory.shapeThenSpread = texture(MTLPixelFormatRGBA32Float);
    memory.light = texture(MTLPixelFormatRGBA32Float);
    memory.lightBefore = texture(MTLPixelFormatRGBA16Float);
    if (!allAllocated) return std::nullopt;
    return memory;
}

}

PictureMemoryCache& PictureMemoryCache::instance() {
    static PictureMemoryCache cache;
    return cache;
}

std::optional<PictureMemory> PictureMemoryCache::takeOrAllocate(int width, int height) {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (unused_ && unused_->width == width && unused_->height == height) {
            const std::optional<PictureMemory> memory = std::move(unused_);
            unused_.reset();
            return memory;
        }
    }
    const std::optional<PictureMemory> memory = allocate(width, height);
    if (!memory) release();
    return memory;
}

void PictureMemoryCache::giveBack(const PictureMemory& memory) {
    const std::lock_guard<std::mutex> lock(mutex_);
    unused_ = memory;
}

void PictureMemoryCache::release() {
    const std::lock_guard<std::mutex> lock(mutex_);
    unused_.reset();
}

}
