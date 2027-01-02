#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "app/arm_collision.h"
#include "app/gripper_target.h"
#include "app/scene_physics.h"
#include "kinematics.h"
#include "pad_and_pencil.h"
#include "scene_with_arm.h"

struct PadPlace {
    double reachMetres = 0.19, panDegrees = 0, turnedDegrees = 0;
    double standPanDegrees = 50;
    double upMetres = 0;
};

class PadScene {
public:
    static constexpr int kArm = 1, kPad = 20, kStand = 21, kPencil = 22;
    static constexpr double kPicture = 1.0 / 60;

    explicit PadScene(const PadPlace& place = {}) : place(place), layout_(layoutWith(place)), collision(scene().arm, scene().meshes, layout_) {
        const std::vector<double> folded = modelJointsFor(scene().arm, kFoldedPose);
        collision.ignoreContactsAlreadyIn(forwardKinematics(scene().arm.robot, folded));
        physics.leadArm({folded, false});
    }

    static const SceneWithArm& scene() {
        static const SceneWithArm once(true);
        return once;
    }
    static Vec3 shoulder() {
        const Arm& arm = scene().arm;
        const Mat4 pan = forwardKinematics(arm.robot, modelJointsFor(arm, kFoldedPose))[arm.robot.joints[arm.jointMaps[0].modelJoint].child];
        return transformPoint(worldFromPart(*scene().layout.arm(), scene().layout.floorZ) * pan, {});
    }
    static SceneLayout layoutWith(const PadPlace& place) {
        SceneLayout layout = scene().layout;
        const double ground = layout.arm()->upMetres;
        const auto put = [&](Part part, int id, double pan, double up) {
            part.id = id;
            part.isPainted = false;
            giveUsualMaterial(part);
            const Vec3 middle = shoulder();
            part.xMetres = middle.x + place.reachMetres * std::cos(pan * kRadiansPerDegree);
            part.yMetres = middle.y + place.reachMetres * std::sin(pan * kRadiansPerDegree);
            part.upMetres = ground + up;
            part.turnDegrees.z = pan;
            part.isAnchored = true;
            return part;
        };
        Part pad, stand, pencil;
        pad.shape = PartShape::Pad, pad.name = "pad-1", pad.sizeMetres = kPadMetres;
        stand.shape = PartShape::Bin, stand.name = "pencil-stand-1", stand.sizeMetres = kStandOfPencilMetres;
        pencil.shape = PartShape::Pencil, pencil.name = "pencil-1", pencil.sizeMetres = sizeOfPencil();
        pad = put(pad, kPad, place.panDegrees, place.upMetres);
        pad.turnDegrees.z += place.turnedDegrees;
        stand = put(stand, kStand, place.standPanDegrees, 0);
        pencil = onStand(put(pencil, kPencil, place.standPanDegrees, 0), stand);
        pencil.isAnchored = false;
        layout.parts.insert(layout.parts.end(), {pad, stand, pencil});
        return layout;
    }

    const SceneLayout& layout() const { return layout_; }
    const Part& pad() const { return *layout_.find(kPad); }

    void pass(double seconds) {
        for (long picture = std::lround(seconds / kPicture); picture > 0; --picture) pictures(1);
    }
    std::string takePencil() {
        const auto selfDepth = [this](const std::vector<Mat4>& links) { return collision.selfPenetrationWithMarginMetres(links); };
        if (const std::string why = physics.grab(*layout_.arm(), kPencil, scene().arm, selfDepth); !why.empty()) return why;
        for (int i = 0; i < 40 * 60 && physics.grabbingOf(kArm)->grab.isMoving(); ++i) pictures(1);
        if (!holds()) return physics.grabbingOf(kArm)->grab.whatWentWrong() + " (not held)";
        pass(0.5);
        takeBall();
        return "";
    }
    bool holds() const { return physics.grabbingOf(kArm) && physics.grabbingOf(kArm)->grab.doing() == Grab::Doing::Holding; }

    Vec3 point() const { return transformPoint(placeOfPencil(), pencilForm().point()); }
    Mat4 placeOfPencil() const {
        const auto moved = physics.moved().find(kPencil);
        return moved == physics.moved().end() ? worldFromPart(*layout_.find(kPencil), layout_.floorZ) : moved->second;
    }
    Mat4 roomFromPaper() const { return worldFromPart(pad(), layout_.floorZ) * translation({0, 0, kPadMetres.z / 2}); }
    Vec3 onPaper(double xMm, double yMm, double upMm = 0) const {
        return transformPoint(roomFromPaper(), Vec3{xMm / 1000 - kPadMetres.x / 2, kPadMetres.y / 2 - yMm / 1000, upMm / 1000});
    }
    Vec3 pointOnPaperMm() const {
        const Mat4 paper = roomFromPaper();
        const Vec3 from = point() - transformPoint(paper, {}), x = transformPoint(paper, {1, 0, 0}) - transformPoint(paper, {}), y = transformPoint(paper, {0, 1, 0}) - transformPoint(paper, {});
        return Vec3{dot(from, x) + kPadMetres.x / 2, kPadMetres.y / 2 - dot(from, y), from.z} * 1000;
    }

    void takeBall() {
        const std::vector<double> joints = *physics.jobs.jointsOf(kArm);
        sliders_.low = scene().arm.lowestTold, sliders_.high = scene().arm.highestTold;
        for (int k = 0; k < kJointCount; ++k) {
            sliders_.goal[k] = poseValueFor(scene().arm, k, joints);
            if (sliders_.low[k] > sliders_.high[k]) std::swap(sliders_.low[k], sliders_.high[k]);
        }
        ball.roomFromArm = worldFromPart(*layout_.arm(), layout_.floorZ);
        moveTargetToTip(ball, scene().arm, sliders_.goal);
    }
    void lead() {
        pullArmToTarget(ball, scene().arm, collision, sliders_);
        physics.jobs.lead(kArm, modelJointsFor(scene().arm, sliders_.goal));
        pictures(1);
    }
    void moveBallTo(Vec3 goal, double metresPerSecond = 0.1) {
        const Vec3 from = ball.position;
        const int count = std::max(1, static_cast<int>(std::ceil(length(goal - from) / metresPerSecond / kPicture)));
        for (int i = 1; i <= count; ++i) {
            ball.position = from + (goal - from) * (static_cast<double>(i) / count);
            lead();
        }
    }
    void liftBy(double metres) { moveBallTo(ball.position + Vec3{0, 0, metres}, 0.05); }
    void goOver(double xMm, double yMm, double upMm = 20) {
        const Vec3 middle = shoulder(), goal = onPaper(xMm, yMm);
        const auto around = [&](Vec3 at) { return std::atan2(at.y - middle.y, at.x - middle.x); };
        liftBy(std::max(0.0, onPaper(0, 0, upMm).z - point().z));
        const double reach = std::hypot(ball.position.x - middle.x, ball.position.y - middle.y), from = around(ball.position), to = around(goal);
        const int count = std::max(1, static_cast<int>(std::fabs(to - from) * reach / 0.1 / kPicture));
        for (int i = 1; i <= count; ++i) {
            const double at = from + (to - from) * i / count;
            ball.position.x = middle.x + reach * std::cos(at), ball.position.y = middle.y + reach * std::sin(at);
            lead();
        }
        for (int round = 0; round < 3; ++round) {
            const Vec3 off = goal - point();
            moveBallTo(ball.position + Vec3{off.x, off.y, round ? off.z + upMm / 1000 : 0});
            for (int i = 0; i < 20; ++i) lead();
        }
        wanted_ = point();
    }
    double newtons() const {
        const drawing::Drawing* const drawn = physics.drawingOn(kPad);
        return !drawn || drawn->strokes().empty() ? 0 : drawn->strokes().back().touches.back().newtons;
    }
    void openFingers() {
        const int kJaw = kJointCount - 1;
        sliders_.goal[kJaw] = sliders_.high[kJaw];
        physics.stopGrabbing(kArm);
        physics.jobs.lead(kArm, modelJointsFor(scene().arm, sliders_.goal));
    }
    bool press(double wantedNewtons, bool isNewStroke = true) {
        const size_t before = isNewStroke ? strokes().size() : 0;
        for (int i = 0; i < 400; ++i) {
            if (strokes().size() > before && newtons() >= wantedNewtons) return true;
            ball.position.z -= 0.0001;
            lead(), lead();
        }
        return false;
    }
    void drawTo(double xMm, double yMm, double metresPerSecond = 0.04) {
        const Vec3 goal = onPaper(xMm, yMm), from = wanted_;
        Vec3 way = goal - from;
        way.z = 0;
        const double high = ball.position.z;
        const int count = std::max(1, static_cast<int>(std::ceil(length(way) / metresPerSecond / kPicture)));
        Vec3 off = ball.position - wanted_;
        for (int i = 1; i <= count; ++i) {
            wanted_ = from + way * (static_cast<double>(i) / count);
            off = off + (wanted_ - point()) * 0.06;
            ball.position = {wanted_.x + off.x, wanted_.y + off.y, high};
            lead();
        }
    }
    const std::vector<drawing::Stroke>& strokes() const {
        static const std::vector<drawing::Stroke> none;
        const drawing::Drawing* const drawn = physics.drawingOn(kPad);
        return drawn ? drawn->strokes() : none;
    }

    void pictures(int count) {
        for (int i = 0; i < count; ++i) {
            physics.letTimePass(kPicture);
            if (afterEachPicture) afterEachPicture();
        }
    }

    const PadPlace place;
    ScenePhysics physics;

private:
    SceneLayout layout_;

public:
    ArmCollision collision;
    GripperTarget ball;
    std::function<void()> afterEachPicture;

private:
    Sliders sliders_;
    Vec3 wanted_;
};
