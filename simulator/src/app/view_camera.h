#pragma once

#include <optional>
#include <vector>

#include "../camera.h"
#include "../scene_layout.h"
#include "options.h"
#include "wrist_camera.h"

enum class ViewPreset { Home, Front, Side, Top };

struct ViewSize {
    double width;
    double height;
};

struct CameraAxes {
    Vec3 forward;
    Vec3 right;
    Vec3 up;
};

struct ScreenPoint {
    double x;
    double y;
    double depth;
};

struct LineOnScreen {
    ScreenPoint from, to;
};

struct ViewRect {
    double left, top, width, height;
};

struct MoveKeys {
    bool forward = false;
    bool back = false;
    bool right = false;
    bool left = false;
    bool faster = false;
};

CameraAxes axesOf(const Viewpoint& from);

class ViewCamera {
public:
    ViewCamera(const Options& options, const SceneLayout& layout);

    Viewpoint viewpoint() const;
    CameraAxes axes() const { return axesOf(viewpoint()); }
    ViewRect pictureIn(ViewSize view) const;
    Vec3 rayThrough(double x, double y, ViewSize view) const;
    std::optional<ScreenPoint> project(Vec3 point, ViewSize view) const;
    std::vector<LineOnScreen> projectLine(Vec3 from, Vec3 to, ViewSize view) const;

    void goToPreset(ViewPreset view, const std::vector<Vec3>& armOutline);
    void goTo(const CameraPose& target, const std::vector<Vec3>& armOutline);
    void followGlide(double frameStart, bool scrollingOverView, double scrollGestureBeganAt);
    void stopGlide();
    bool gliding() const;

    void lookFromWrist() { looksFromWrist_ = true; }
    bool looksFromWrist() const { return looksFromWrist_; }
    void followGripper(const Mat4& roomFromGripper) { roomFromGripper_ = roomFromGripper; }
    void glideHomeWhenArmLeaves();

    void turn(double pointsRight, double pointsDown);
    void moveWithKeys(const MoveKeys& held, bool textFieldFocused, double frameStart);

    CameraPose freeView;
    WristCamera wristCamera;

private:
    struct Glide {
        CameraGlide path;
        double startedAt;
    };

    const Part& armOrWhereItStood() const;
    Mat4 worldFromArm() const;
    CameraPose besideArm(CameraPose fromStartingPlace) const;

    double freeVerticalFovRadians_;
    CameraPose homeForArmAtStart_;
    const SceneLayout& layout_;
    Part armLastSeen_;
    bool animatesViewChanges_;
    std::optional<Glide> glide_;
    bool looksFromWrist_ = false;
    Mat4 roomFromGripper_;
    double movedAt_;
};
