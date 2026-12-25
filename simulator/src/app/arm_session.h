#pragma once

#include "../pretend_arm.h"

struct Sliders {
    bool ready = false;
    Pose low{};
    Pose high{};
    Pose goal{};
};
