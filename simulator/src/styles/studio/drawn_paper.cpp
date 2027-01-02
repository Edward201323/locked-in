#include "drawn_paper.h"

#include <algorithm>

#include "../gl_tools.h"
#include "targets.h"

namespace studio {

namespace {

using drawing::PicturePlace;
using drawing::placeOfLevel;

const TextureFormat kGrey{GL_R8, GL_RED, GL_UNSIGNED_BYTE};

unsigned int makePaperTexture() {
    const GLenum kMostAnisotropy = 0x84FE;  // GL_TEXTURE_MAX_ANISOTROPY_EXT, which the core headers lack
    const PicturePlace whole = placeOfLevel(0);
    const unsigned int texture = makeTexture(whole.width, whole.height, kGrey, GL_LINEAR_MIPMAP_LINEAR);
    for (int level = 1; level < drawing::kLevelsOfPicture; ++level) {
        const PicturePlace place = placeOfLevel(level);
        glTexImage2D(GL_TEXTURE_2D, level, kGrey.internal, place.width, place.height, 0, kGrey.layout, kGrey.type, nullptr);
    }
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, drawing::kLevelsOfPicture - 1);
    glTexParameterf(GL_TEXTURE_2D, kMostAnisotropy, 8);
    return texture;
}

void uploadWhatChanged(const drawing::PadPicture* before, const drawing::PadPicture& now) {
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, drawing::kTileSide);
    for (int level = 0; level < drawing::kLevelsOfPicture; ++level) {
        const PicturePlace place = placeOfLevel(level);
        for (int tile = 0; tile < place.tilesAcross * place.tilesDown; ++tile) {
            const int number = place.firstTile + tile;
            if (before && before->tiles[number] == now.tiles[number]) continue;
            const int left = tile % place.tilesAcross * drawing::kTileSide, top = tile / place.tilesAcross * drawing::kTileSide;
            glTexSubImage2D(GL_TEXTURE_2D, level, left, top, std::min(drawing::kTileSide, place.width - left),
                            std::min(drawing::kTileSide, place.height - top), kGrey.layout, kGrey.type, now.tiles[number]->data());
        }
    }
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
}

}

void DrawnPapers::update(const std::vector<DrawItem>& items) {
    for (auto paper = papers_.begin(); paper != papers_.end();) {
        const bool isInScene = std::any_of(items.begin(), items.end(), [&](const DrawItem& item) { return item.material.drawn && item.partId == paper->first; });
        if (!isInScene) glDeleteTextures(1, &paper->second.texture);
        paper = isInScene ? std::next(paper) : papers_.erase(paper);
    }
    for (const DrawItem& item : items) {
        if (!item.material.drawn) continue;
        Paper& paper = papers_[item.partId];
        if (paper.picture == item.material.drawn) continue;
        glActiveTexture(GL_TEXTURE0);
        if (!paper.texture) paper.texture = makePaperTexture();
        glBindTexture(GL_TEXTURE_2D, paper.texture);
        uploadWhatChanged(paper.picture.get(), *item.material.drawn);
        paper.picture = item.material.drawn;
    }
}

unsigned int DrawnPapers::textureIfAny(const DrawItem& item) const {
    const auto paper = papers_.find(item.partId);
    return item.material.drawn && paper != papers_.end() ? paper->second.texture : 0;
}

}
