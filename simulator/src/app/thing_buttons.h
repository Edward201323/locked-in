#pragma once

#include <optional>

#include "menu.h"
#include "view_of_scene.h"

struct Column;
struct PageContext;

void drawThingButtonsWithoutRoomInView(Column& column, PageContext& context);
void drawThingButtons(Ui& ui, const ViewOfScene& view, MenuState& menu, const RecordingList& recordings, SceneControls& controls,
                      const std::optional<ScreenPoint>& ball);
