#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <optional>
#include <vector>

#include "arm_scene.h"
#include "physics/control.h"

class ArmUses {
public:
    struct Spot {
        double awayMetres, degrees, turnedDegrees;
    };
    struct Move {
        Vec3 to;
        double yaw = 0;
        Vec3 pointInGripper;
        double seconds = 0;
        bool isGripping = false;
        double jaw = -10 * kRadiansPerDegree;
    };

    static inline const double kShut = -10 * kRadiansPerDegree;
    static constexpr Vec3 kFingertip{-0.0095, -0.0009, -0.1045}, kSideOfFinger{-0.0105, -0.0009, -0.1045};

    ArmScene scene;
    physics::ControlForm form;
    physics::ControlInWorld thing;
    physics::Pose basePose;
    std::vector<Move> moves;
    double hardest = 0;
    std::function<void()> watch;

    ArmUses(const physics::ControlForm& used, const physics::Control& plan, const Spot& spot, double share,
            physics::Motion motionOfBase = physics::Motion::Still, bool letsThingsSleep = true)
        : scene(modelAngles({0, -60, 60, 40, 0, 0}), kArmMotors, letsThingsSleep), form(used),
          goals_(modelAngles({0, -60, 60, 40, 0, 0})), sagCorrection_(goals_.size()) {
        const double line = spot.degrees * kRadiansPerDegree;
        basePose = {{kShoulder + spot.awayMetres * std::cos(line), spot.awayMetres * std::sin(line), form.base.size.z / 2},
                  physics::turnAlong({0, 0, line + spot.turnedDegrees * kRadiansPerDegree})};
        thing = addControl(scene.world, plan, basePose, motionOfBase, share);
        line_ = line;
    }

    double angle() const { return scene.world.angle(thing.hinge); }
    double topOfBase() const { return form.base.size.z; }
    Vec3 inRoom(Vec3 place) const { return basePose.position + mat3Of(basePose.turn) * place; }
    double worstPoseError() const { return worstPoseError_; }

    void press(double depth) {
        const Vec3 over = inRoom(form.touch.position);
        go({over + Vec3{0, 0, kAbove}, line_, kFingertip, 1.6});
        go({over + Vec3{0, 0, 0.004}, line_, kFingertip, 0.6});
        const Vec3 down = over - Vec3{0, 0, depth + 0.003};
        go({down, line_, kFingertip, 0.8});
        go({down, line_, kFingertip, 0.6});
    }
    void release() {
        const Vec3 over = inRoom(form.touch.position);
        go({over + Vec3{0, 0, kAbove}, line_, kFingertip, 0.8});
    }

    void flip(bool on) {
        const double sign = on ? 1 : -1, size = form.touch.position.z - form.base.size.z / 2, radius = form.moving.size.x / 2;
        const double deep = std::min(0.016, size - 0.0015), low = form.touch.position.z - deep, high = form.touch.position.z + 0.01;
        const double lever = low + deep / 2 - form.hinge.position.z, swing = form.highest;
        const double begins = -sign * (std::sin(swing) * form.lever + radius + kHalfFinger + 0.006);
        const double ends = sign * (std::sin(0.7 * swing) * lever - radius - kHalfFinger);
        const double yaw = line_ + turnedFromLine() + M_PI / 2;
        go({inRoom({begins, 0, high}), yaw, kSideOfFinger, 1.6});
        go({inRoom({begins, 0, low}), yaw, kSideOfFinger, 1});
        go({inRoom({begins, 0, low}), yaw, kSideOfFinger, 0.3});
        go({inRoom({ends, 0, low}), yaw, kSideOfFinger, 1.6});
        go({inRoom({ends, 0, low}), yaw, kSideOfFinger, 1});
        go({inRoom({ends, 0, high}), yaw, kSideOfFinger, 0.8});
    }

    void turn(double degrees) {
        const double radius = form.moving.size.x / 2, low = form.base.size.z / 2 + kOverBase, way = -degrees * kRadiansPerDegree;
        const double from = line_ - way / 2, open = std::min(100.0, 10 + 2 * radius / 0.0018) * kRadiansPerDegree;
        const Vec3 at = inRoom({0, 0, low}), above = at + Vec3{0, 0, kAbove};
        const Vec3 held{-0.0079 + radius, kFingertip.y, kFingertip.z}, wide = held + Vec3{0.004, 0, 0};
        go({above, from, wide, 1.6, false, open});
        go({at, from, wide, 0.8, false, open});
        go({at, from, held, 0.8, true});
        go({at, from + way, held, 1.6, true});
        go({at, from + way, held, 0.2, true});
        go({at, from + way, wide, 0.6, false, open});
        go({above, from + way, wide, 0.8, false, open});
    }

    void wait(double seconds) {
        for (long i = stepsIn(seconds); i > 0; --i) step();
    }

private:
    static constexpr double kShoulder = 0.0388, kAbove = 0.03, kOverBase = 0.003, kHalfFinger = 0.004;

    std::vector<double> goals_, sagCorrection_;
    std::optional<Move> last_;
    double line_ = 0, worstPoseError_ = 0, jaw_ = kShut;

    double turnedFromLine() const {
        const Vec3 x = mat3Of(basePose.turn).x;
        return std::remainder(std::atan2(x.y, x.x) - line_, 2 * M_PI);
    }
    static double smooth(double share) { return share * share * (3 - 2 * share); }

    void step() {
        scene.world.step();
        for (const Touch& touch : scene.world.touches()) {
            const bool isIts = touch.bodyA == thing.moving || touch.bodyB == thing.moving;
            if (isIts) hardest = std::max(hardest, touch.forceNewtons);
        }
        if (watch) watch();
    }

    void go(const Move& move) {
        moves.push_back(move);
        const std::vector<double> from = goals_;
        std::vector<double> to = goals_;
        const bool isFirst = !last_;
        if (isFirst) {
            to = modelAngles({-line_ / kRadiansPerDegree, 0, 20, 70, 0, 0});
            worstPoseError_ = std::max(worstPoseError_, solve(to, move.to, move.yaw, move.pointInGripper, line_));
        }
        const double jawFrom = jaw_;
        const long steps = stepsIn(move.seconds);
        for (long i = 1; i <= steps; ++i) {
            const double share = smooth(static_cast<double>(i) / steps);
            const std::vector<double> before = goals_;
            if (isFirst) {
                for (size_t k = 0; k < goals_.size(); ++k) goals_[k] = from[k] + (to[k] - from[k]) * share;
            } else {
                const auto mixed = [&](Vec3 a, Vec3 b) { return a + (b - a) * share; };
                const double yaw = last_->yaw + (move.yaw - last_->yaw) * share;
                worstPoseError_ = std::max(worstPoseError_, solve(goals_, mixed(last_->to, move.to), yaw, mixed(last_->pointInGripper, move.pointInGripper), line_));
            }
            const int jaw = armFiles().arm.jointMaps[kGripper].modelJoint;
            const double squeeze = 8 * kRadiansPerDegree;
            jaw_ = move.isGripping ? std::max(kShut, std::min(jaw_, scene.world.angle(scene.hinge(kGripper)) - squeeze * std::min(1.0, 2 * share + last_->isGripping)))
                                   : jawFrom + (move.jaw - jawFrom) * share;
            goals_[jaw] = jaw_;
            const double kSagLearningSeconds = 0.1;
            const bool learnsSag = !move.isGripping && !(last_ && last_->isGripping);
            for (int k = 0; k < kJointCount; ++k) {
                const int joint = armFiles().arm.jointMaps[k].modelJoint;
                if (k != kGripper && learnsSag) sagCorrection_[joint] += (before[joint] - scene.world.angle(scene.hinge(k))) * kStep / kSagLearningSeconds;
                scene.world.setGoal(scene.hinge(k), {goals_[joint] + sagCorrection_[joint], k == kGripper ? 0 : (goals_[joint] - before[joint]) / kStep});
            }
            step();
        }
        last_ = move;
    }

    static double solve(std::vector<double>& joints, Vec3 place, double yaw, Vec3 pointInGripper, double line) {
        const Vec3 outward{std::cos(line), std::sin(line), 0}, across{-std::sin(yaw), std::cos(yaw), 0};
        const auto errorAt = [&](const std::vector<double>& at) {
            const physics::Pose gripper =
                armFiles().onFloor * physics::poseOf(forwardKinematics(armFiles().arm.robot, at)[armFiles().arm.gripperLink]);
            const physics::Mat3 turn = mat3Of(gripper.turn);
            const Vec3 off = gripper.position + turn * pointInGripper - place;
            const double kPerMetre = 10;
            return std::array<double, 5>{off.x * kPerMetre, off.y * kPerMetre, off.z * kPerMetre, dot(turn.z, outward), dot(turn.x, across)};
        };
        double worst = 0;
        for (int round = 0; round < 60; ++round) {
            const std::array<double, 5> now = errorAt(joints);
            worst = 0;
            for (double each : now) worst = std::max(worst, std::fabs(each));
            if (worst < 1e-6) break;
            double rows[5][6];
            const double kTiny = 1e-6;
            for (int k = 0; k < 5; ++k) {
                std::vector<double> moved = joints;
                moved[armFiles().arm.jointMaps[k].modelJoint] += kTiny;
                const std::array<double, 5> then = errorAt(moved);
                for (int i = 0; i < 5; ++i) rows[i][k] = (then[i] - now[i]) / kTiny;
            }
            for (int i = 0; i < 5; ++i) rows[i][5] = -now[i];
            for (int column = 0; column < 5; ++column) {
                int best = column;
                for (int i = column; i < 5; ++i) best = std::fabs(rows[i][column]) > std::fabs(rows[best][column]) ? i : best;
                std::swap(rows[column], rows[best]);
                for (int i = 0; i < 5; ++i) {
                    if (i == column) continue;
                    const double share = rows[i][column] / rows[column][column];
                    for (int k = column; k < 6; ++k) rows[i][k] -= share * rows[column][k];
                }
            }
            double farthest = 0;
            for (int k = 0; k < 5; ++k) farthest = std::max(farthest, std::fabs(rows[k][5] / rows[k][k]));
            const double share = std::min(1.0, 0.2 / farthest);
            for (int k = 0; k < 5; ++k) {
                const int joint = armFiles().arm.jointMaps[k].modelJoint;
                const Joint& own = armFiles().arm.robot.joints[joint];
                joints[joint] = std::clamp(joints[joint] + share * rows[k][5] / rows[k][k], own.lower, own.upper);
            }
        }
        return worst;
    }
};
