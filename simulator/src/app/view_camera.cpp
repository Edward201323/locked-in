#include "view_camera.h"

#include <algorithm>
#include <cmath>

#include <GLFW/glfw3.h>

namespace {

const Vec3 kArmCentre{0.07, 0, 0.12};
const double kClearOfArmMetres = 0.6;
const double kDefaultVerticalFovDegrees = 38;
const double kMoveMetresPerSecond = 0.5;
const double kFasterMoveMetresPerSecond = 1.0;
const double kTurnPerPoint = 0.2 * kRadiansPerDegree;
const double kSteepestPitch = 89 * kRadiansPerDegree;
const double kEyeAboveSurfaceMetres = 0.02;
const double kNearestProjectedMetres = 0.03;
const double kLongestMoveStepSeconds = 0.1;
const int kPiecesOfBentLine = 48;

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

CameraAxes axesOf(const Viewpoint& from) {
    const Vec3 forward = normalize(from.target - from.eye);
    const Vec3 right = normalize(cross(forward, from.up));
    return {forward, right, cross(right, forward)};
}

ViewCamera::ViewCamera(const Options& options, const SceneLayout& layout)
    : layout_(layout),
      armLastSeen_(*layout.arm()),
      animatesViewChanges_(options.screenshotPath.empty() && options.tracedPath.empty() && options.benchFrames == 0),
      movedAt_(glfwGetTime()) {
    if (options.cameraPlacement) {
        freeView = poseOf(*options.cameraPlacement);
        freeVerticalFovRadians_ = options.cameraPlacement->verticalFovDegrees * kRadiansPerDegree;
    } else {
        freeView = lookAtArmFrom(options.viewAzimuthDegrees, options.viewElevationDegrees);
        freeVerticalFovRadians_ = kDefaultVerticalFovDegrees * kRadiansPerDegree;
    }
    homeForArmAtStart_ = freeView;
}

Viewpoint ViewCamera::viewpoint() const {
    if (looksFromWrist_) {
        const auto inRoom = [&](Vec3 point) { return transformPoint(roomFromGripper_, point); };
        return {inRoom(wristCamera.eyeMetres), inRoom(wristCamera.lookAtMetres), inRoom(wristCamera.upInPicture) - inRoom({}),
                wristCamera.verticalFovDegrees * kRadiansPerDegree, wristCamera.lens};
    }
    const Vec3 forward{std::cos(freeView.pitchRadians) * std::cos(freeView.headingRadians),
                       std::cos(freeView.pitchRadians) * std::sin(freeView.headingRadians),
                       std::sin(freeView.pitchRadians)};
    return {freeView.eye, freeView.eye + forward, {0, 0, 1}, freeVerticalFovRadians_};
}

ViewRect ViewCamera::pictureIn(ViewSize view) const {
    if (!looksFromWrist_ || !wristCamera.lens) return {0, 0, view.width, view.height};
    const double aspect = static_cast<double>(wristCamera.lens->width) / wristCamera.lens->height;
    const double width = std::max(std::round(std::min(view.width, view.height * aspect)), 1.0);
    const double height = std::max(std::round(std::min(view.height, view.width / aspect)), 1.0);
    return {std::floor((view.width - width) / 2), std::floor((view.height - height) / 2), width, height};
}

Vec3 ViewCamera::rayThrough(double x, double y, ViewSize view) const {
    const CameraAxes a = axes();
    if (const std::optional<CameraLens> lens = viewpoint().lens) {
        const ViewRect picture = pictureIn(view);
        const Slopes slopes = slopesThrough(*lens, {(x - picture.left) / picture.width, (y - picture.top) / picture.height});
        return normalize(a.forward + a.right * slopes.right + a.up * slopes.up);
    }
    const double reach = std::tan(viewpoint().verticalFovRadians / 2);
    const double across = (2 * x / view.width - 1) * reach * view.width / view.height;
    const double upwards = (1 - 2 * y / view.height) * reach;
    return normalize(a.forward + a.right * across + a.up * upwards);
}

std::optional<ScreenPoint> ViewCamera::project(Vec3 point, ViewSize view) const {
    const Viewpoint from = viewpoint();
    const CameraAxes a = axesOf(from);
    const Vec3 fromEye = point - from.eye;
    const double depth = dot(fromEye, a.forward);
    if (depth < kNearestProjectedMetres) return std::nullopt;
    if (from.lens) {
        const ViewRect picture = pictureIn(view);
        const std::optional<PicturePoint> at = shareOfPictureAt(*from.lens, {dot(fromEye, a.right) / depth, dot(fromEye, a.up) / depth});
        if (!at || at->x < 0 || at->x > 1 || at->y < 0 || at->y > 1) return std::nullopt;
        return ScreenPoint{picture.left + at->x * picture.width, picture.top + at->y * picture.height, depth};
    }
    const double reach = std::tan(from.verticalFovRadians / 2);
    const double x = (dot(fromEye, a.right) / (depth * reach * view.width / view.height) + 1) / 2 * view.width;
    const double y = (1 - dot(fromEye, a.up) / (depth * reach)) / 2 * view.height;
    return ScreenPoint{x, y, depth};
}

std::vector<LineOnScreen> ViewCamera::projectLine(Vec3 from, Vec3 to, ViewSize view) const {
    const int pieces = viewpoint().lens ? kPiecesOfBentLine : 1;
    std::vector<LineOnScreen> line;
    std::optional<ScreenPoint> before = project(from, view);
    for (int piece = 1; piece <= pieces; ++piece) {
        const std::optional<ScreenPoint> now = project(piece == pieces ? to : from + (to - from) * (static_cast<double>(piece) / pieces), view);
        if (before && now) line.push_back({*before, *now});
        before = now;
    }
    return line;
}

void ViewCamera::glideHomeWhenArmLeaves() {
    const Part* const arm = layout_.arm();
    if (arm) armLastSeen_ = *arm;
    const bool hasWrist = std::any_of(layout_.parts.begin(), layout_.parts.end(), [](const Part& part) { return part.robot != nullptr; });
    if (hasWrist || !looksFromWrist_) return;
    const Viewpoint onWrist = viewpoint();
    freeView = poseOf({onWrist.eye, onWrist.target, 0});
    goToPreset(ViewPreset::Home, {});
}

const Part& ViewCamera::armOrWhereItStood() const {
    const Part* const arm = layout_.arm();
    return arm ? *arm : armLastSeen_;
}

Mat4 ViewCamera::worldFromArm() const {
    return worldFromPart(armOrWhereItStood(), layout_.floorZ);
}

CameraPose ViewCamera::besideArm(CameraPose fromStartingPlace) const {
    const Mat4 worldFromArm = this->worldFromArm();
    const double turned = std::atan2(worldFromArm.at(1, 0), worldFromArm.at(0, 0));
    const Mat4 withoutLean = translation(transformPoint(worldFromArm, {})) * rotationAboutAxis({0, 0, 1}, turned);
    return {transformPoint(withoutLean, fromStartingPlace.eye), fromStartingPlace.headingRadians + turned,
            fromStartingPlace.pitchRadians};
}

void ViewCamera::goToPreset(ViewPreset view, const std::vector<Vec3>& armOutline) {
    goTo(besideArm(poseOf(view, homeForArmAtStart_)), armOutline);
}

void ViewCamera::goTo(const CameraPose& target, const std::vector<Vec3>& armOutline) {
    looksFromWrist_ = false;
    if (!animatesViewChanges_) {
        freeView = target;
        return;
    }
    const bool alreadyOnTheWay = glide_ && glide_->path.destination() == target;
    if (alreadyOnTheWay) return;
    if (freeView == target) {
        glide_.reset();
        return;
    }
    const double standsAt = layout_.floorZ + armOrWhereItStood().upMetres;
    const GlideLimits limits{transformPoint(worldFromArm(), kArmCentre), kClearOfArmMetres,
                             standsAt + kEyeAboveSurfaceMetres};
    const CameraGlide path(freeView, target, limits, armOutline);
    glide_ = Glide{path, glfwGetTime()};
}

void ViewCamera::followGlide(double frameStart, bool scrollingOverView, double scrollGestureBeganAt) {
    if (!glide_) return;
    const double seconds = frameStart - glide_->startedAt;
    freeView = glide_->path.at(seconds);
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
    if (pointsRight != 0 || pointsDown != 0) looksFromWrist_ = false;
    freeView.headingRadians -= pointsRight * kTurnPerPoint;
    freeView.pitchRadians -= pointsDown * kTurnPerPoint;
    freeView.pitchRadians = std::max(-kSteepestPitch, std::min(kSteepestPitch, freeView.pitchRadians));
}

void ViewCamera::moveWithKeys(const MoveKeys& held, bool textFieldFocused, double frameStart) {
    const double speed = held.faster ? kFasterMoveMetresPerSecond : kMoveMetresPerSecond;
    const double step = speed * std::min(frameStart - movedAt_, kLongestMoveStepSeconds);
    movedAt_ = frameStart;
    if (!textFieldFocused) {
        if (held.forward || held.back || held.right || held.left) {
            glide_.reset();
            looksFromWrist_ = false;
        }
        const CameraAxes a = axes();
        const int forward = held.forward - held.back;
        const int right = held.right - held.left;
        freeView.eye = freeView.eye + a.forward * (step * forward) + a.right * (step * right);
    }
    freeView.eye.z = std::max(freeView.eye.z, layout_.floorZ + kEyeAboveSurfaceMetres);
}
