#include "drawing/pad_picture.h"

#include <algorithm>
#include <chrono>
#include <future>

namespace drawing {

namespace {

std::shared_ptr<const Tile> tileOf(const Picture& picture, int across, int down, uint8_t beyond) {
    auto tile = std::make_shared<Tile>();
    tile->fill(beyond);
    const int left = across * kTileSide, top = down * kTileSide;
    const int wide = std::min(kTileSide, picture.width - left), high = std::min(kTileSide, picture.height - top);
    for (int row = 0; row < high && wide > 0; ++row) {
        const uint8_t* const from = &picture.grey[static_cast<size_t>(top + row) * picture.width + left];
        std::copy(from, from + wide, tile->data() + row * kTileSide);
    }
    return tile;
}

void copyTiles(const std::vector<Picture>& levels, const CellArea& changed, PadPicture& into) {
    const uint8_t beyond = levels.back().grey.front();
    for (int level = 0; level < kLevelsOfPicture; ++level) {
        const PicturePlace place = placeOfLevel(level);
        const int cells = kTileSide << level;
        for (int down = changed.top / cells; down <= (changed.bottom - 1) / cells; ++down) {
            for (int across = changed.left / cells; across <= (changed.right - 1) / cells; ++across) {
                into.tiles[place.firstTile + down * place.tilesAcross + across] = tileOf(levels[level], across, down, beyond);
            }
        }
    }
}

struct Blank {
    std::vector<Picture> levels;
    std::shared_ptr<const PadPicture> picture;
};

const Blank& blank() {
    static const Blank once = [] {
        Blank made;
        const Drawing empty(usualGrain());
        for (int level = 0; level < kLevelsOfPicture; ++level) made.levels.push_back(empty.picture(1 << level));
        auto picture = std::make_shared<PadPicture>();
        picture->tiles.resize(kTilesOfPicture);
        copyTiles(made.levels, {0, 0, placeOfLevel(0).width, placeOfLevel(0).height}, *picture);
        made.picture = std::move(picture);
        return made;
    }();
    return once;
}

}

uint8_t PadPicture::grey(int level, int x, int y) const {
    const PicturePlace place = placeOfLevel(level);
    return (*tiles[place.firstTile + y / kTileSide * place.tilesAcross + x / kTileSide])[y % kTileSide * kTileSide + x % kTileSide];
}

std::shared_ptr<const Grain> usualGrain() {
    static const auto once = std::make_shared<const Grain>(1);
    return once;
}

std::shared_ptr<const PadPicture> blankPad() { return blank().picture; }

std::shared_ptr<const PadPicture> blankPadOnceReady() {
    static const std::shared_future<std::shared_ptr<const PadPicture>> made = std::async(std::launch::async, blankPad).share();
    return made.wait_for(std::chrono::seconds(0)) == std::future_status::ready ? made.get() : nullptr;
}

DrawnPad::DrawnPad() : drawing(usualGrain()), levels_(blank().levels), shown_(blank().picture) {}

std::shared_ptr<const PadPicture> DrawnPad::picture() {
    const CellArea changed = drawing.takeChanged();
    if (changed.isEmpty()) return shown_;
    for (Picture& level : levels_) drawing.update(level, changed);
    auto next = std::make_shared<PadPicture>(*shown_);
    copyTiles(levels_, changed, *next);
    return shown_ = std::move(next);
}

}
