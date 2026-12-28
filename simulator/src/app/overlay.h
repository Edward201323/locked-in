#pragma once

#include "menu.h"

void drawOverlay(Ui& ui, const MenuFrame& frame, const MenuState& menu, const ArmSession& session, const Toast& toast,
                 const Progress* renderProgress, const GripperTarget& target, Vec3 tip, const ViewCamera& camera,
                 const CameraAxes& cameraAxes, const std::string& wristOf);
