#pragma once

#include <string>

#include "../scene.h"
#include "style.h"

struct WidePicture {
    SceneView scene;
    int width, height;
    unsigned int framebuffer;
};

class LensPass {
public:
    WidePicture begin(const SceneView& throughLens, int width, int height);
    bool bendInto(const PixelRect& place, const SceneView& throughLens, std::string& error);

private:
    void resize(int width, int height);

    unsigned int program_ = 0, emptyVertexArray_ = 0;
    unsigned int framebuffer_ = 0, color_ = 0, depth_ = 0;
    int width_ = 0, height_ = 0;
    Slopes edge_{};
};
