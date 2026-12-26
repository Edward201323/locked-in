#pragma once

#include <optional>
#include <string>
#include <vector>

#include "../ui.h"
#include "scene_editor.h"
#include "tool_in_hand.h"
#include "user_input.h"
#include "view_of_scene.h"

// The handles of the Scale and Rotate tools: one on each side of the picked part, or three rings around it. A part that
// is locked has none.

std::optional<Grip> gripOnHandle(Tool tool, const Pointer& pointer, const SceneEditor& editor,
                                 const ViewOfScene& view);
void dragSide(const SideDrag& drag, const Ray& mouse, SceneEditor& editor);
void dragRing(RingDrag& drag, const Pointer& pointer, const ViewCamera& camera, ViewSize view, SceneEditor& editor);
void drawHandles(Ui& ui, const ToolInHand& inHand, const Pointer& pointer, const SceneEditor& editor,
                 const ViewOfScene& view);

// For tests: "+x" is the handle on the side towards the part's x, and "x@90" the place on the ring of the turn about x
// that comes to where "x@180" is with a quarter turn.
struct NamedHandle {
    std::string name;
    ScreenPoint at;
};
std::vector<NamedHandle> handlesOnScreen(const ToolInHand& inHand, const SceneEditor& editor, const ViewOfScene& view);
