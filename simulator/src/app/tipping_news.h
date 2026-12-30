#pragma once

#include <cstddef>

#include "../scene_layout.h"
#include "captures.h"
#include "scene_physics.h"

class TippingNews {
public:
    void follow(const ScenePhysics& physics, const SceneLayout& layout, double now, Toast& toast);

private:
    size_t toldCount_ = 0;
};
