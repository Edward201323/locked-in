#pragma once

#include <ostream>

#include "../renderer.h"
#include "../udp.h"
#include "../ui.h"
#include "arm_collision.h"
#include "arm_in_hand.h"
#include "arm_session.h"
#include "captures.h"
#include "frame_stats.h"
#include "gripper_target.h"
#include "menu.h"
#include "part_in_view.h"
#include "recording_list.h"
#include "user_input.h"
#include "view_camera.h"

struct StateSources {
    ViewSize currentView() const;
    ViewOfScene viewOfScene() const { return {controls.camera, currentView(), sceneItems, linkPosesInRoom, controls.renderer.meshes()}; }

    const SceneControls& controls;
    GLFWwindow* window;
    bool interactive;
    const Ui& ui;
    const ArmOnScreen& armWithoutPhysics;
    const Sample& lastSample;
    const UdpReceiver& receiver;
    const ArmSession& session;
    const GripperTarget& target;
    const MenuState& menu;
    const RecordingList& recordings;
    const InputQueue& input;
    const FrameStats& stats;
    const TracedViews& tracedViews;
    const SceneItems& sceneItems;
    const std::vector<Mat4>& linkPosesInRoom;
};

void writeState(std::ostream& out, const StateSources& from);
