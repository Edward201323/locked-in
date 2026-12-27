#pragma once

#include <optional>

#include "../scene.h"
#include "arm_collision.h"
#include "arm_session.h"
#include "user_input.h"
#include "view_camera.h"

constexpr double kReachTolerance = 0.003;

struct GripperTarget {
    Mat4 roomFromArm;  // Where the arm stands on screen. Its base may have gone somewhere while physics is on.
    Vec3 position;     // In the room.
    Vec3 grabOffset;
    bool shown = false;
    bool grabbed = false;
    double missDistance = 0;
};

struct TargetGrab {
    bool hovered = false;
    bool releasedNow = false;
};

TargetGrab grabOrReleaseTarget(GripperTarget& target, bool active, const Pointer& pointer, bool pointerOnMenu,
                               bool turningCamera, const ViewCamera& camera, ViewSize view);

void dragTargetWithMouse(GripperTarget& target, const Pointer& pointer, const ViewCamera& camera, ViewSize view,
                         const ArmCollision& collision, double wheelNotches);
// Once a frame. The ball goes along with the arm's base, unless the mouse holds it.
void followBase(GripperTarget& target, const Mat4& roomFromArm);
bool pullArmToTarget(GripperTarget& target, const Arm& arm, const ArmCollision& collision, Sliders& sliders);
void reachTargetFromAnotherPose(const GripperTarget& target, const Arm& arm, const ArmCollision& collision,
                                Sliders& sliders);
void moveTargetToTip(GripperTarget& target, const Arm& arm, const Pose& goal);

void updateTargetMarker(const GripperTarget& target, bool hovered, DrawItem& marker);
std::optional<ScreenPoint> targetOnScreen(const GripperTarget& target, const ViewCamera& camera, ViewSize view);
