#pragma once

#include <vector>

#include "../ui.h"
#include "part_touches.h"
#include "view_camera.h"

struct TouchesShown {
    bool wanted = false;
    std::vector<PartTouch> now;
};

Color colorOfTouch(Hold hold, double nearSliding);

void drawTouches(Ui& ui, const std::vector<PartTouch>& touches, int pickedPart, const ViewCamera& camera, ViewSize view);
