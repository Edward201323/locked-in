#include "view_camera.h"

#include <algorithm>
#include <cmath>

#include <GLFW/glfw3.h>

namespace {

const Vec3 kArmCentre{0.07, 0, 0.12};
const double kClearOfArmMetres = 0.6;
const double kDefaultVerticalFovDegrees = 38;
const double kMoveMetresPerSecond = 0.5;
const double kTurnPerPoint = 0.2 * kRadiansPerDegree;
const double kSteepestPitch = 89 * kRadiansPerDegree;
const double kEyeAboveSurfaceMetres = 0.02;
const double kNearestProjectedMetres = 0.03;
const double kLongestMoveStepSeconds = 0.1;

CameraPose lookAtArmFrom(double azimuthDegrees, double elevationDegrees) {
    const double azimuth = azimuthDegrees * kRadiansPerDegree;
    const double elevation = elevationDegrees * kRadiansPerDegree;
    const Vec3 eye = kArmCentre + Vec3{std::cos(elevation) * std::cos(azimuth),
                                       std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
    return {eye, std::atan2(kArmCentre.y - eye.y, kArmCentre.x - eye.x), -elevation};
}

CameraPose poseOf(const CameraPlacement& placement) {
    const Vec3 toward = normalize(placement.lookAt - placement.eye);
    return {placement.eye, std::atan2(toward.y, toward.x), std::asin(toward.z)};
}

CameraPose poseOf(ViewPreset view, const CameraPose& home) {
    switch (view) {
        case ViewPreset::Home:
            return home;
        case ViewPreset::Front:
            return lookAtArmFrom(0, 12);
        case ViewPreset::Side:
            return lookAtArmFrom(-90, 12);
        case ViewPreset::Top:
            return lookAtArmFrom(-90, 89);
    }
}

}

ViewCamera::ViewCamera(const Options& options, const SceneLayout& layout)
    : layout_(layout),
      animatesViewChanges_(options.screenshotPath.empty() && options.tracedPath.empty() && options.benchFrames == 0),
      movedAt_(glfwGetTime()) {
    if (options.cameraPlacement) {
        pose = poseOf(*options.cameraPlacement);
        verticalFovRadians = options.cameraPlacement->verticalFovDegrees * kRadiansPerDegree;
    } else {
        pose = lookAtArmFrom(options.viewAzimuthDegrees, options.viewElevationDegrees);
        verticalFovRadians = kDefaultVerticalFovDegrees * kRadiansPerDegree;
    }
    home_ = pose;
}

CameraAxes ViewCamera::axes() const {
    const Vec3 forward{std::cos(pose.pitchRadians) * std::cos(pose.headingRadians),
                       std::cos(pose.pitchRadians) * std::sin(pose.headingRadians),
                       std::sin(pose.pitchRadians)};
    const Vec3 right{std::sin(pose.headingRadians), -std::cos(pose.headingRadians), 0};
    return {forward, right, cross(right, forward)};
}

Vec3 ViewCamera::rayThrough(double x, double y, ViewSize view) const {
    const CameraAxes a = axes();
    const double reach = std::tan(verticalFovRadians / 2);
    const double across = (2 * x / view.width - 1) * reach * view.width / view.height;
    const double upwards = (1 - 2 * y / view.height) * reach;
    return normalize(a.forward + a.right * across + a.up * upwards);
}

std::optional<ScreenPoint> ViewCamera::project(Vec3 point, ViewSize view) const {
    const CameraAxes a = axes();
    const Vec3 fromEye = point - pose.eye;
    const double depth = dot(fromEye, a.forward);
    if (depth < kNearestProjectedMetres) return std::nullopt;
    const double reach = std::tan(verticalFovRadians / 2);
    const double x = (dot(fromEye, a.right) / (depth * reach * view.width / view.height) + 1) / 2 * view.width;
    const double y = (1 - dot(fromEye, a.up) / (depth * reach)) / 2 * view.height;
    return ScreenPoint{x, y, depth};
}

CameraPose ViewCamera::besideArm(CameraPose fromStartingPlace) const {
    const Mat4 worldFromArm = worldFromPart(layout_.arm(), layout_.floorZ);
    const double turned = std::atan2(worldFromArm.at(1, 0), worldFromArm.at(0, 0));
    const Mat4 withoutLean = translation(transformPoint(worldFromArm, {})) * rotationAboutAxis({0, 0, 1}, turned);
    return {transformPoint(withoutLean, fromStartingPlace.eye), fromStartingPlace.headingRadians + turned,
            fromStartingPlace.pitchRadians};
}

void ViewCamera::goToPreset(ViewPreset view, const std::vector<Vec3>& armOutline) {
    goTo(besideArm(poseOf(view, home_)), armOutline);
}

void ViewCamera::goTo(const CameraPose& target, const std::vector<Vec3>& armOutline) {
    if (!animatesViewChanges_) {
        pose = target;
        return;
    }
    const bool alreadyOnTheWay = glide_ && glide_->path.destination() == target;
    if (alreadyOnTheWay) return;
    if (pose == target) {
        glide_.reset();
        return;
    }
    const Mat4 worldFromArm = worldFromPart(layout_.arm(), layout_.floorZ);
    const double standsAt = layout_.floorZ + layout_.arm().upMetres;
    const GlideLimits limits{transformPoint(worldFromArm, kArmCentre), kClearOfArmMetres,
                             standsAt + kEyeAboveSurfaceMetres};
    const CameraGlide path(pose, target, limits, armOutline);
    glide_ = Glide{path, glfwGetTime()};
}

void ViewCamera::followGlide(double frameStart, bool scrollingOverView, double scrollGestureBeganAt) {
    if (!glide_) return;
    const double seconds = frameStart - glide_->startedAt;
    pose = glide_->path.at(seconds);
    const bool arrived = seconds >= CameraGlide::kDurationSeconds;
    const bool userTookOver = scrollingOverView && scrollGestureBeganAt > glide_->startedAt;
    if (arrived || userTookOver) glide_.reset();
}

void ViewCamera::stopGlide() {
    glide_.reset();
}

bool ViewCamera::gliding() const {
    return glide_.has_value();
}

void ViewCamera::turn(double pointsRight, double pointsDown) {
    pose.headingRadians -= pointsRight * kTurnPerPoint;
    pose.pitchRadians -= pointsDown * kTurnPerPoint;
    pose.pitchRadians = std::max(-kSteepestPitch, std::min(kSteepestPitch, pose.pitchRadians));
}

void ViewCamera::moveWithKeys(const MoveKeys& held, bool textFieldFocused, double frameStart) {
    const double step = kMoveMetresPerSecond * std::min(frameStart - movedAt_, kLongestMoveStepSeconds);
    movedAt_ = frameStart;
    if (!textFieldFocused) {
        if (held.forward || held.back || held.right || held.left) glide_.reset();
        const CameraAxes a = axes();
        const int forward = held.forward - held.back;
        const int right = held.right - held.left;
        pose.eye = pose.eye + a.forward * (step * forward) + a.right * (step * right);
    }
    pose.eye.z = std::max(pose.eye.z, layout_.floorZ + kEyeAboveSurfaceMetres);
}
