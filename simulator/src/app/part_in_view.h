#pragma once

#include <optional>

#include "../ui.h"
#include "scene_editor.h"
#include "tool_in_hand.h"
#include "user_input.h"
#include "view_of_scene.h"

// True when a part was clicked, and not dragged.
enum class CanBePicked { Nothing, OnlyTheLamp, All };
bool pressOrReleaseInView(ToolInHand& inHand, CanBePicked usable, const Pointer& pointer, const ViewOfScene& view,
                          SceneEditor& editor);
void pointPartToPlace(SceneEditor& editor, bool isInView, const Pointer& pointer, const ViewOfScene& view);
void dragWithTool(ToolInHand& inHand, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                  SceneEditor& editor);

// Frames around the picked part and around those that are inside each other, and the handles of the tool.
void drawPartMarks(Ui& ui, const SceneEditor& editor, const ViewOfScene& view, const Pointer& pointer,
                   const ToolInHand& inHand);
