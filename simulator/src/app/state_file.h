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
    ViewOfScene viewOfScene() const { return {camera, currentView(), sceneItems, linkPosesInRoom, renderer.meshes()}; }

    GLFWwindow* window;
    bool interactive;
    const Ui& ui;
    const Renderer& renderer;
    const Arm& arm;
    const ArmCollision& collision;
    const ArmOnScreen& armWithoutPhysics;
    const ArmOnScreen& armOnScreen;
    const UdpReceiver& receiver;
    const ArmSession& session;
    const GripperTarget& target;
    const MenuState& menu;
    const RecordingList& recordings;
    const ViewCamera& camera;
    const int& lightRig;
    const Captures& captures;
    const Toast& toast;
    const InputQueue& input;
    const FrameStats& stats;
    const TracedViews& tracedViews;
    const SceneEditor& editor;
    const SceneItems& sceneItems;
    const std::vector<Mat4>& linkPosesInRoom;
    const ScenePhysics& physics;
    const TouchesShown& touches;
    const ArmInHand& hand;
    const Grabber& grabber;
    const WorldPlayer& player;
};

void writeState(std::ostream& out, const StateSources& from);
