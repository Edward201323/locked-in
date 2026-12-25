#pragma once

#include <optional>
#include <vector>

#include "../camera.h"
#include "options.h"

enum class View { Home, Front, Side, Top };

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

struct MoveKeys {
    bool forward = false;
    bool back = false;
    bool right = false;
    bool left = false;
};

class ViewCamera {
public:
    ViewCamera(const Options& options, double tableTopZ);

    CameraAxes axes() const;
    Vec3 rayThrough(double x, double y, ViewSize view) const;
    std::optional<ScreenPoint> project(Vec3 point, ViewSize view) const;

    void goToView(View view, const std::vector<Vec3>& armOutline);
    void followGlide(double frameStart, bool wheelTurnedOverView, double scrollGestureBeganAt);
    void stopGlide();
    bool gliding() const;

    void turn(double pointsRight, double pointsDown);
    void moveWithKeys(const MoveKeys& held, bool textFieldFocused, double frameStart);

    CameraPose pose;
    double verticalFov;

private:
    struct Glide {
        CameraGlide path;
        double startedAt;
    };

    CameraPose home_;
    CameraRoom room_;
    double lowestEyeZ_;
    bool viewsGlide_;
    std::optional<Glide> glide_;
    double movedAt_;
};
