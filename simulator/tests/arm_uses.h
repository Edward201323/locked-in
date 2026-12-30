#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "arm_pose_solver.h"
#include "arm_scene.h"
#include "physics/control.h"

class ArmUses {
public:
    struct Spot {
        double awayMetres, bearingDegrees, turnedDegrees;
    };

    ArmScene scene;
    physics::ControlForm form;
    physics::ControlInWorld control;
    physics::Pose basePose;
    double hardestPressNewtons = 0;

    ArmUses(const physics::ControlForm& used, const physics::Control& plan, const Spot& spot, double share)
        : scene(startingJoints(), kArmMotors, true), form(used), goals_(startingJoints()),
          sagCorrection_(goals_.size()), bearing_(spot.bearingDegrees * kRadiansPerDegree) {
        const double x = kShoulderX + spot.awayMetres * std::cos(bearing_), y = spot.awayMetres * std::sin(bearing_);
        basePose = {{x, y, form.base.size.z / 2},
                    physics::turnAlong({0, 0, bearing_ + spot.turnedDegrees * kRadiansPerDegree})};
        control = addControl(scene.world, plan, basePose, physics::Motion::Still, share);
    }

    double angle() const { return scene.world.angle(control.hinge); }
    double worstPoseError() const { return worstPoseError_; }

    void press(double depth) {
        const Vec3 touch = inRoom(form.touch.position), down = touch - Vec3{0, 0, depth + 0.003};
        go({touch + Vec3{0, 0, kAbove}, bearing_, kFingertip, 1.6});
        go({touch + Vec3{0, 0, 0.004}, bearing_, kFingertip, 0.6});
        go({down, bearing_, kFingertip, 0.8});
        go({down, bearing_, kFingertip, 0.6});
    }
    void release() {
        const Vec3 touch = inRoom(form.touch.position);
        go({touch + Vec3{0, 0, kAbove}, bearing_, kFingertip, 0.8});
    }

    void flip(bool on) {
        const double sign = on ? 1 : -1, lean = form.highest, radius = form.moving.size.x / 2;
        const double leverTop = form.touch.position.z, leverHeight = leverTop - form.base.size.z / 2;
        const double fingerReachesDown = std::min(0.016, leverHeight - 0.0015);
        const double low = leverTop - fingerReachesDown, high = leverTop + 0.01;
        const double pushedLever = low + fingerReachesDown / 2 - form.hinge.position.z;
        const double startX = -sign * (std::sin(lean) * form.lever + radius + kHalfFinger + 0.006);
        const double endX = sign * (std::sin(0.7 * lean) * pushedLever - radius - kHalfFinger);
        const double yaw = bearing_ + baseTurnedFromBearing() + M_PI / 2;
        go({inRoom({startX, 0, high}), yaw, kSideOfFinger, 1.6});
        go({inRoom({startX, 0, low}), yaw, kSideOfFinger, 1});
        go({inRoom({startX, 0, low}), yaw, kSideOfFinger, 0.3});
        go({inRoom({endX, 0, low}), yaw, kSideOfFinger, 1.6});
        go({inRoom({endX, 0, low}), yaw, kSideOfFinger, 1});
        go({inRoom({endX, 0, high}), yaw, kSideOfFinger, 0.8});
    }

    void turn(double degrees) {
        const double kOverBase = 0.003, kFixedFingerFaceX = -0.0079, kClearance = 0.004, kMetresPerJawDegree = 0.0018;
        const double radius = form.moving.size.x / 2;
        const double yawChange = -degrees * kRadiansPerDegree;
        const double yawBefore = bearing_ - yawChange / 2, yawAfter = yawBefore + yawChange;
        const double openJaw = std::min(100.0, 10 + 2 * radius / kMetresPerJawDegree) * kRadiansPerDegree;
        const Vec3 knob = inRoom({0, 0, form.base.size.z / 2 + kOverBase}), above = knob + Vec3{0, 0, kAbove};
        const Vec3 knobWhenHeld{kFixedFingerFaceX + radius, kFingertip.y, kFingertip.z};
        const Vec3 knobWhenClear = knobWhenHeld + Vec3{kClearance, 0, 0};
        go({above, yawBefore, knobWhenClear, 1.6, false, openJaw});
        go({knob, yawBefore, knobWhenClear, 0.8, false, openJaw});
        go({knob, yawBefore, knobWhenHeld, 0.8, true});
        go({knob, yawAfter, knobWhenHeld, 1.6, true});
        go({knob, yawAfter, knobWhenHeld, 0.2, true});
        go({knob, yawAfter, knobWhenClear, 0.6, false, openJaw});
        go({above, yawAfter, knobWhenClear, 0.8, false, openJaw});
    }

    void wait(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) step();
    }

private:
    static inline const double kJawShut = -10 * kRadiansPerDegree;
    static constexpr double kShoulderX = 0.0388, kAbove = 0.03, kHalfFinger = 0.004;
    static constexpr Vec3 kFingertip{-0.0095, -0.0009, -0.1045}, kSideOfFinger{-0.0105, -0.0009, -0.1045};

    struct Move {
        Vec3 place;
        double yaw = 0;
        Vec3 pointInGripper;
        double seconds = 0;
        bool isGripping = false;
        double jaw = kJawShut;
    };

    std::vector<double> goals_, sagCorrection_;
    double bearing_ = 0;
    std::optional<Move> last_;
    double worstPoseError_ = 0, jaw_ = kJawShut;

    static std::vector<double> startingJoints() { return modelAngles({0, -60, 60, 40, 0, 0}); }
    static double smooth(double share) { return share * share * (3 - 2 * share); }

    Vec3 inRoom(Vec3 place) const { return basePose.position + mat3Of(basePose.turn) * place; }
    double baseTurnedFromBearing() const {
        const Vec3 x = mat3Of(basePose.turn).x;
        return std::remainder(std::atan2(x.y, x.x) - bearing_, 2 * M_PI);
    }

    void step() {
        scene.world.step();
        for (const Touch& touch : scene.world.touches()) {
            const bool isOnControl = touch.bodyA == control.moving || touch.bodyB == control.moving;
            if (isOnControl) hardestPressNewtons = std::max(hardestPressNewtons, touch.forceNewtons);
        }
    }

    void go(const Move& move) {
        const std::vector<double> from = goals_;
        const std::vector<double> firstPose = last_ ? from : jointsForFirst(move);
        const bool wasGripping = last_ && last_->isGripping, learnsSag = !move.isGripping && !wasGripping;
        const double jawBefore = jaw_;
        const long steps = stepsIn(move.seconds);
        for (long i = 1; i <= steps; ++i) {
            const double share = smooth(static_cast<double>(i) / steps);
            const std::vector<double> before = goals_;
            if (last_) {
                leadBetween(*last_, move, share);
            } else {
                for (size_t k = 0; k < goals_.size(); ++k) goals_[k] = from[k] + (firstPose[k] - from[k]) * share;
            }
            jaw_ = move.isGripping ? squeezingJaw(share, wasGripping) : jawBefore + (move.jaw - jawBefore) * share;
            goals_[modelJointOf(kGripper)] = jaw_;
            sendGoals(before, learnsSag);
            step();
        }
        last_ = move;
    }

    std::vector<double> jointsForFirst(const Move& move) {
        std::vector<double> joints = modelAngles({-bearing_ / kRadiansPerDegree, 0, 20, 70, 0, 0});
        solve(joints, move.place, move.yaw, move.pointInGripper);
        return joints;
    }

    void leadBetween(const Move& from, const Move& to, double share) {
        const auto between = [&](Vec3 a, Vec3 b) { return a + (b - a) * share; };
        const double yaw = from.yaw + (to.yaw - from.yaw) * share;
        solve(goals_, between(from.place, to.place), yaw, between(from.pointInGripper, to.pointInGripper));
    }

    double squeezingJaw(double share, bool wasGripping) const {
        const double kSqueeze = 8 * kRadiansPerDegree;
        const double squeeze = kSqueeze * std::min(1.0, 2 * share + (wasGripping ? 1 : 0));
        return std::max(kJawShut, std::min(jaw_, scene.world.angle(scene.hinge(kGripper)) - squeeze));
    }

    void sendGoals(const std::vector<double>& before, bool learnsSag) {
        const double kSagLearningSeconds = 0.1;
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = modelJointOf(k), hinge = scene.hinge(k);
            const double behind = before[joint] - scene.world.angle(hinge);
            if (learnsSag && k != kGripper) sagCorrection_[joint] += behind * kStep / kSagLearningSeconds;
            const double speed = k == kGripper ? 0 : (goals_[joint] - before[joint]) / kStep;
            scene.world.setGoal(hinge, {goals_[joint] + sagCorrection_[joint], speed});
        }
    }

    void solve(std::vector<double>& joints, Vec3 place, double yaw, Vec3 pointInGripper) {
        const Vec3 outward{std::cos(bearing_), std::sin(bearing_), 0}, acrossJaw{-std::sin(yaw), std::cos(yaw), 0};
        const auto errorAt = [&](const std::vector<double>& at) {
            const physics::Pose gripper = gripperPoseFor(at);
            const physics::Mat3 turn = mat3Of(gripper.turn);
            const Vec3 off = gripper.position + turn * pointInGripper - place;
            return PoseError{off.x * kPoseErrorPerMetre, off.y * kPoseErrorPerMetre, off.z * kPoseErrorPerMetre,
                             dot(turn.z, outward), dot(turn.x, acrossJaw)};
        };
        const int kMostRounds = 60;
        double worst = 0;
        for (int round = 0; round < kMostRounds; ++round) {
            const PoseError error = errorAt(joints);
            worst = largestOf(error);
            if (worst < kNegligiblePoseError) break;
            const std::array<double, kPoseJointCount> turns = newtonStep(joints, error, errorAt);
            for (int k = 0; k < kPoseJointCount; ++k) {
                const int joint = modelJointOf(k);
                const Joint& limits = armFiles().arm.robot.joints[joint];
                joints[joint] = std::clamp(joints[joint] + turns[k], limits.lower, limits.upper);
            }
        }
        worstPoseError_ = std::max(worstPoseError_, worst);
    }
};
