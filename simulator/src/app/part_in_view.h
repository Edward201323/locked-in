#pragma once

#include <optional>
#include <vector>

#include "../ui.h"
#include "scene_editor.h"
#include "scene_items.h"
#include "tool_in_hand.h"
#include "user_input.h"
#include "view_camera.h"

struct ViewOfScene {
    const ViewCamera& camera;
    ViewSize size;
    const SceneItems& items;
    const std::vector<Mat4>& linkPoses;  // In the room.
    const MeshList& meshes;
};

// True when a part was clicked, and not dragged.
bool pressOrReleaseInView(ToolInHand& inHand, bool usable, const Pointer& pointer, const ViewOfScene& view,
                          SceneEditor& editor);
void dragWithTool(ToolInHand& inHand, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                  SceneEditor& editor);

// Nothing when one looks straight down on it.
std::optional<ScreenPoint> upHandleOnScreen(const Part& part, const ViewOfScene& view);

// Frames around the picked part and around those that are inside each other, and the handle of the Move tool.
void drawPartMarks(Ui& ui, const SceneEditor& editor, const ViewOfScene& view, const Pointer& pointer,
                   const ToolInHand& inHand);
