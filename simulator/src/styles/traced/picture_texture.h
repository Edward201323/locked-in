#pragma once

#include <vector>

class PictureTexture {
public:
    void create();
    void startPicture(int width, int height, int viewWidth, int viewHeight);
    void uploadNextRows(const std::vector<unsigned char>& bgra);
    bool isUploaded() const { return rowsUploaded_ == height_; }

    unsigned int name() const { return name_; }
    int width() const { return width_; }
    int height() const { return height_; }

private:
    void allocate(int width, int height);

    unsigned int name_ = 0;
    int allocatedWidth_ = 0, allocatedHeight_ = 0;
    int width_ = 0, height_ = 0;
    int rowsUploaded_ = 0;
};
