#pragma once

#include "menu.h"

void drawOverlay(Ui& ui, const MenuFrame& frame, const MenuState& menu, ArmSession& session, SceneControls& controls,
                 const Progress* renderProgress, const GripperTarget& target, Vec3 tip, const std::string& wristOf);
