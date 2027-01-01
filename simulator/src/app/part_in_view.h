#pragma once

#include <optional>

#include "../ui.h"
#include "scene_editor.h"
#include "tool_in_hand.h"
#include "user_input.h"
#include "view_of_scene.h"

enum class CanBePicked { Nothing, OnlyTheLamp, All };
bool pressOrReleaseInView(ToolInHand& inHand, CanBePicked usable, const Pointer& pointer, const ViewOfScene& view,
                          SceneEditor& editor);
std::optional<Vec3> pointedAtInRoom(const Pointer& pointer, const ViewOfScene& view, const std::vector<int>& seenThrough = {});
bool isClickedInView(ToolInHand& inHand, const Pointer& pointer, const ViewOfScene& view);
void dragWithTool(ToolInHand& inHand, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                  SceneEditor& editor);

void drawPartMarks(Ui& ui, const SceneEditor& editor, const ViewOfScene& view, const Pointer& pointer,
                   const ToolInHand& inHand);
