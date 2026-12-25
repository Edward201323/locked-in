#include "picture_texture.h"

#include <algorithm>

#include "../gl_tools.h"

namespace {

const int kMaxBytesUploadedPerFrame = 12 << 20;
const GLenum kDriversOwnPixelType = GL_UNSIGNED_INT_8_8_8_8_REV;

}

void PictureTexture::create() {
    glGenTextures(1, &name_);
    glBindTexture(GL_TEXTURE_2D, name_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
}

void PictureTexture::allocate(int width, int height) {
    allocatedWidth_ = std::max(allocatedWidth_, width);
    allocatedHeight_ = std::max(allocatedHeight_, height);
    glBindTexture(GL_TEXTURE_2D, name_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, allocatedWidth_, allocatedHeight_, 0, GL_BGRA, kDriversOwnPixelType,
                 nullptr);
}

void PictureTexture::startPicture(int width, int height, int viewWidth, int viewHeight) {
    if (width > allocatedWidth_ || height > allocatedHeight_) {
        allocate(std::max(width, viewWidth), std::max(height, viewHeight));
    }
    width_ = width;
    height_ = height;
    rowsUploaded_ = 0;
}

void PictureTexture::uploadNextRows(const std::vector<unsigned char>& bgra) {
    const int bytesPerRow = width_ * 4;
    const int rows = std::min(height_ - rowsUploaded_, std::max(1, kMaxBytesUploadedPerFrame / bytesPerRow));
    const unsigned char* firstRow = bgra.data() + static_cast<size_t>(rowsUploaded_) * bytesPerRow;
    glBindTexture(GL_TEXTURE_2D, name_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, rowsUploaded_, width_, rows, GL_BGRA, kDriversOwnPixelType, firstRow);
    rowsUploaded_ += rows;
}
