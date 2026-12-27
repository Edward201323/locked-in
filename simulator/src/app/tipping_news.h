#pragma once

#include <cstddef>

#include "../scene_layout.h"
#include "captures.h"
#include "scene_physics.h"

// Says of each SO-101 that tips over how to hold it, once until physics is stopped.
class TippingNews {
public:
    void follow(const ScenePhysics& physics, const SceneLayout& layout, double now, Toast& toast);

private:
    size_t told_ = 0;
};
