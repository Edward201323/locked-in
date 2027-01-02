#pragma once

#include "patterns.h"
#include "scene_types.h"

namespace pathtracer {

SHARED_CONSTANT int kSideOfTile = 64, kLevelsOfPaper = 7;
SHARED_CONSTANT int kPaperColumns = 3008, kPaperRows = 4224;
SHARED_CONSTANT int kFirstTileOfLevel[kLevelsOfPaper] = {0, 3102, 3894, 4098, 4152, 4167, 4173};

inline float reflectedByPaperAt(METAL_DEVICE const uchar* METAL_DEVICE const* tiles, int level, int column, int row) {
    const int width = kPaperColumns >> level, height = kPaperRows >> level;
    const int x = column < 0 ? 0 : column < width ? column : width - 1, y = row < 0 ? 0 : row < height ? row : height - 1;
    const int tilesAcross = (width + kSideOfTile - 1) / kSideOfTile;
    METAL_DEVICE const uchar* const tile = tiles[kFirstTileOfLevel[level] + y / kSideOfTile * tilesAcross + x / kSideOfTile];
    return reflectedOfShownGrey(float(tile[y % kSideOfTile * kSideOfTile + x % kSideOfTile]) / 255.0f);
}

inline float reflectedByPaperOfLevel(METAL_DEVICE const uchar* METAL_DEVICE const* tiles, int level, float2 cells) {
    const float perPixel = float(1 << level);
    const float x = cells.x / perPixel - 0.5f, y = cells.y / perPixel - 0.5f;
    const float left = floor(x), top = floor(y);
    const int column = int(left), row = int(top);
    return mix(mix(reflectedByPaperAt(tiles, level, column, row), reflectedByPaperAt(tiles, level, column + 1, row), x - left),
               mix(reflectedByPaperAt(tiles, level, column, row + 1), reflectedByPaperAt(tiles, level, column + 1, row + 1), x - left), y - top);
}

inline float reflectedByPaper(METAL_DEVICE const uchar* METAL_DEVICE const* tiles, float2 cells, float cellsPerPixel) {
    const float level = clamp(log(max(cellsPerPixel, 1.0f)) * 1.4426950f, 0.0f, float(kLevelsOfPaper - 1));
    const int finer = int(level);
    const float fine = reflectedByPaperOfLevel(tiles, finer, cells);
    return finer == kLevelsOfPaper - 1 ? fine : mix(fine, reflectedByPaperOfLevel(tiles, finer + 1, cells), level - float(finer));
}

}
