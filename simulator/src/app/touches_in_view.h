#pragma once

#include <vector>

#include "../ui.h"
#include "part_touches.h"
#include "view_camera.h"

struct TouchesShown {
    bool wanted = false;
    std::vector<PartTouch> now;
};

// From holding well to nearly sliding it goes over bit by bit, and to sliding at once.
Color colorOfTouch(Hold hold, double nearSliding);

// Over the 3D view. `pickedPart` is the id of the part whose touches matter, or 0 if all do.
void drawTouches(Ui& ui, const std::vector<PartTouch>& touches, int pickedPart, const ViewCamera& camera, ViewSize view);
