#include "picture_memory.h"

#include <algorithm>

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
    const auto cellsOf = [&](size_t cellPixels) {
        return (width + cellPixels - 1) / cellPixels * ((height + cellPixels - 1) / cellPixels);
    };
    const size_t pixels = static_cast<size_t>(width) * height;
    const size_t mostBlocksInRow = static_cast<size_t>(width) * kMaxSamplesPlannedPerPixel / kSamplesPerBlock;

    PictureMemory memory;
    memory.width = width;
    memory.height = height;
    memory.pixels = onlyOnChip(pixels * sizeof(PixelSums));
    memory.counts = shared(pixels * sizeof(float));
    memory.lost = shared(kLostCounters * sizeof(uint32_t));
    memory.tiles = shared(cellsOf(kTilePixels) * sizeof(uint32_t));
    memory.tileNoise = shared(cellsOf(kTilePixels) * sizeof(float));
    memory.areas = shared(cellsOf(kAreaPixels) * sizeof(Area));
    memory.blocksWanted = onlyOnChip(pixels * sizeof(uint16_t));
    memory.blocksInRow = shared(height * sizeof(uint32_t));
    memory.blockList = onlyOnChip(std::max(pixels, mostBlocksInRow) * sizeof(uint32_t));
    memory.blockListLength = shared(sizeof(uint32_t));
    memory.blockSums = onlyOnChip(kMaxBlocksPerPiece * sizeof(PixelSums));
    memory.nearGlow = onlyOnChip((width / 16 + 1) * (height / 16 + 1) * sizeof(float4));
    memory.farGlow = onlyOnChip((width / 64 + 1) * (height / 64 + 1) * sizeof(float4));
    memory.print = shared(pixels * 3);
    for (int i = 0; i < 3; ++i) {
        memory.matte[i] = texture(MTLPixelFormatRGBA16Float);
        memory.rest[i] = texture(MTLPixelFormatRGBA16Float);
    }
    memory.shape = texture(MTLPixelFormatRGBA32Float);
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
