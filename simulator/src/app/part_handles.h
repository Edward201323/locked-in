#pragma once

#include <optional>
#include <string>
#include <vector>

#include "../ui.h"
#include "scene_editor.h"
#include "tool_in_hand.h"
#include "user_input.h"
#include "view_of_scene.h"

std::optional<Grip> gripOnHandle(Tool tool, const Pointer& pointer, const SceneEditor& editor,
                                 const ViewOfScene& view);

bool isOnLamp(const Pointer& pointer, const SceneEditor& editor, const ViewOfScene& view);
LampDrag lampDragFrom(const Pointer& pointer, const SceneEditor& editor, const ViewOfScene& view);
void dragLamp(const LampDrag& drag, const Ray& mouse, SceneEditor& editor);

void dragArrow(const ArrowDrag& drag, const Ray& mouse, SceneEditor& editor);
void dragSide(const SideDrag& drag, const Ray& mouse, SceneEditor& editor);
void dragRing(RingDrag& drag, const Pointer& pointer, const ViewCamera& camera, ViewSize view, SceneEditor& editor);
void drawLampHandles(Ui& ui, const ToolInHand& inHand, const Pointer& pointer, const SceneEditor& editor, const ViewOfScene& view);
void drawHandles(Ui& ui, const ToolInHand& inHand, const Pointer& pointer, const SceneEditor& editor,
                 const ViewOfScene& view);

struct NamedHandle {
    std::string name;
    ScreenPoint at;
};
std::vector<NamedHandle> handlesOnScreen(const ToolInHand& inHand, const SceneEditor& editor, const ViewOfScene& view);
