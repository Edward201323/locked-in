#pragma once

#include <optional>
#include <vector>

#include "../ui.h"
#include "scene_editor.h"
#include "scene_items.h"
#include "user_input.h"
#include "view_camera.h"

// The mouse on a part in the 3D view: a click picks it, and dragging moves it level with the floor. The picked part has
// a handle above it that moves it up and down.
struct PartGrab {
    enum class Way { None, Level, Up };

    bool isHolding() const { return way != Way::None; }

    Way way = Way::None;
    int partId = 0;
    Vec3 grabbedAt;
    double heightUnderMouse = 0;  // On the vertical line through grabbedAt.
    double partXWhenGrabbed = 0;
    double partYWhenGrabbed = 0;
    double partUpWhenGrabbed = 0;

    bool pressedBesideParts = false;
    CameraPose cameraWhenPressed;
};

struct ViewOfScene {
    const ViewCamera& camera;
    ViewSize size;
    const SceneItems& items;
    const std::vector<Mat4>& linkPoses;  // In the room.
    const MeshList& meshes;
};

void grabOrReleasePart(PartGrab& grab, bool usable, const Pointer& pointer, const ViewOfScene& view,
                       SceneEditor& editor);
void dragPartWithMouse(const PartGrab& grab, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                       SceneEditor& editor);

// Nothing when one looks straight down on it.
std::optional<ScreenPoint> upHandleOnScreen(const Part& part, const ViewOfScene& view);

// Frames around the picked part and around those that are inside each other, and the handle.
void drawPartMarks(Ui& ui, const SceneEditor& editor, const ViewOfScene& view, const Pointer& pointer,
                   const PartGrab& grab);
