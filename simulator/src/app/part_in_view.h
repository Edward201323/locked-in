#pragma once

#include <vector>

#include "../ui.h"
#include "scene_editor.h"
#include "scene_items.h"
#include "user_input.h"
#include "view_camera.h"

// The mouse on a part in the 3D view: a click selects it, and dragging moves it along the table.
struct PartGrab {
    bool isHolding = false;
    int partId = 0;
    Vec3 grabbedAt;
    double partXWhenGrabbed = 0;
    double partYWhenGrabbed = 0;

    bool pressedBesideParts = false;
    CameraPose cameraWhenPressed;
};

struct ViewOfScene {
    const ViewCamera& camera;
    ViewSize size;
    const SceneItems& items;
    const std::vector<Mat4>& linkPoses;
    const MeshList& meshes;
};

void grabOrReleasePart(PartGrab& grab, bool usable, const Pointer& pointer, const ViewOfScene& view,
                       SceneEditor& editor);
void dragPartWithMouse(const PartGrab& grab, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                       SceneEditor& editor);

void drawBoxAround(Ui& ui, const Part& part, const Ground& ground, const ViewCamera& camera, ViewSize view);
