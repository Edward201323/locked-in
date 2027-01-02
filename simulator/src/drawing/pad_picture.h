#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "drawing/drawing.h"

namespace drawing {

constexpr int kTileSide = 64, kLevelsOfPicture = 7;

struct PicturePlace {
    int width = 0, height = 0, tilesAcross = 0, tilesDown = 0, firstTile = 0;
};
constexpr int roundedUp(int count, int to) { return (count + to - 1) / to; }
constexpr PicturePlace placeOfLevel(int level) {
    const int coarsest = 1 << (kLevelsOfPicture - 1);
    int firstTile = 0;
    for (int finer = 0;; ++finer) {
        const int width = (roundedUp(kPadColumns, coarsest) * coarsest) >> finer, height = (roundedUp(kPadRows, coarsest) * coarsest) >> finer;
        const int across = roundedUp(width, kTileSide), down = roundedUp(height, kTileSide);
        if (finer == level) return {width, height, across, down, firstTile};
        firstTile += across * down;
    }
}
constexpr int kTilesOfPicture = placeOfLevel(kLevelsOfPicture).firstTile;

using Tile = std::array<uint8_t, kTileSide * kTileSide>;
struct PadPicture {
    std::vector<std::shared_ptr<const Tile>> tiles;

    uint8_t grey(int level, int x, int y) const;
};

std::shared_ptr<const Grain> usualGrain();
std::shared_ptr<const PadPicture> blankPad();
std::shared_ptr<const PadPicture> blankPadOnceReady();

class DrawnPad {
public:
    DrawnPad();

    Drawing drawing;
    std::shared_ptr<const PadPicture> picture();

private:
    std::vector<Picture> levels_;
    std::shared_ptr<const PadPicture> shown_;
};

}
