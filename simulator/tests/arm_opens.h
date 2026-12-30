#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <vector>

#include "arm_scene.h"
#include "physics/openable.h"

class ArmOpens {
public:
    struct Thing {
        const char* name;
        physics::Openable plan;
        Vec3 size;
        double bearingLeftDegrees;
        double handleAwayMetres, handleLeftMetres;
        double frontTurnedRightDegrees;
        double opens;
        double fingerTiltDegrees[2];
        double wristRollGuessDegrees;
        physics::OpenableInWorld inWorld;
        physics::Pose stands;
        double began = 0, ended = 0;
    };

    ArmScene scene;
    std::vector<Thing> things;
    std::vector<std::pair<int, physics::BodyPlan>> loads;

    explicit ArmOpens(const physics::Material& material = physicsOf(kPlastic), physics::Moves moves = physics::Moves::Normal,
                      physics::Motion motionOfFrames = physics::Motion::Free)
        : scene(modelAngles({0, -60, 60, 40, 0, 20}), kArmMotors, true),
          goals_(modelAngles({0, -60, 60, 40, 0, 20})), sagCorrection_(goals_.size()) {
        const double kWall = 0.004;
        const Vec3 cabinet{0.12, 0.12, 0.10}, box{0.12, 0.12, 0.08};
        const double kDegrees = kRadiansPerDegree;
        const auto made = [&](physics::OpenableKind kind, Vec3 size) { return openable(formOf(kind, size, kWall), material, moves); };
        things = {{"drawer", made(physics::OpenableKind::CabinetWithDrawer, cabinet), cabinet, 0, 0.31, 0, 0, 0.08, {-25, -40}, 3, {}, {}},
                  {"door", made(physics::OpenableKind::CabinetWithDoor, cabinet), cabinet, 40, 0.32, 0.15, 0, 70 * kDegrees, {-25, -40}, 93, {}, {}},
                  {"lid", made(physics::OpenableKind::BoxWithLid, box), box, -30, 0.18, -0.18, 90, 55 * kDegrees, {-50, -40}, -34, {}, {}}};
        double seconds = kBefore;
        for (Thing& thing : things) {
            const physics::Quat line = physics::turnAlong({0, 0, thing.bearingLeftDegrees * kDegrees});
            const physics::Quat turn = line * physics::turnAlong({0, 0, thing.frontTurnedRightDegrees * kDegrees});
            const Vec3 handle = shoulder() + mat3Of(line) * Vec3{thing.handleAwayMetres, thing.handleLeftMetres, 0} - mat3Of(turn) * thing.plan.handle.position;
            thing.stands = {{handle.x, handle.y, thing.size.z / 2}, turn};
            thing.inWorld = addOpenable(scene.world, thing.plan, thing.stands, motionOfFrames);
            putLoadsInto(thing);
            thing.began = seconds + kGo + kReach, thing.ended = thing.began + kClose + kPull + kLetGo;
            seconds = thing.ended + kBack;
        }
    }

    static constexpr double kBefore = 0.5, kGo = 1.6, kReach = 1.0, kClose = 0.6, kPull = 2.0, kLetGo = 0.4, kBack = 0.8;
    double secondsInAll() const { return things.back().ended + kBack; }

    void aim(World& world) {
        const double now = world.seconds() - kBefore, one = kGo + kReach + kClose + kPull + kLetGo + kBack;
        const int number = static_cast<int>(now / one);
        if (now >= 0 && number < static_cast<int>(things.size())) follow(world, things[number], now - number * one);
    }

    static physics::Pose handleWhenOpenBy(const Thing& thing, double opened) {
        const physics::HingePlan& hinge = thing.plan.hinge;
        const physics::Pose way = hinge.slides ? physics::Pose{{0, 0, opened}, {}} : physics::Pose{{}, physics::turnAlong({0, 0, opened})};
        return thing.stands * hinge.inA * way * opposite(hinge.inB) * thing.plan.handle;
    }

    const std::vector<double>& goals() const { return goals_; }

private:
    const double kOpen = 14 * kRadiansPerDegree, kShut = -7 * kRadiansPerDegree;
    static constexpr double kWaitBeforeHandleMetres = 0.05;

    std::vector<double> goals_;
    std::vector<double> sagCorrection_;
    std::vector<double> glideFrom_, glideTo_;

    void putLoadsInto(const Thing& thing) {
        const bool isDrawer = thing.plan.hinge.slides;
        const double kSide = 0.024, floor = -thing.size.z / 2 + (isDrawer ? 0.009 : 0.004), height = floor + kSide / 2 + 0.0002;
        const physics::ShapePtr shapes[]{physics::box({kSide, kSide, kSide}), physics::ball({kSide, kSide, kSide}),
                                         physics::cylinder({kSide, kSide, kSide})};
        for (int i = 0; i < 3; ++i) {
            const physics::Pose at{{i == 1 ? 0.03 : -0.012, 0.032 * (i - 1), height}, {}};
            BodyPlan plan = bodyOf(shapes[i], thing.stands * at, physicsOf(i == 1 ? kPlastic : kWood));
            loads.push_back({scene.world.add(plan), plan});
        }
    }

    static Vec3 shoulder() { return {0.0388, 0, 0}; }

    static double smooth(double share) {
        share = std::clamp(share, 0.0, 1.0);
        return share * share * (3 - 2 * share);
    }

    void follow(World& world, const Thing& thing, double seconds) {
        const std::vector<double> before = goals_;
        const auto shareOfNextPhase = [&](double length) {
            const double share = seconds / length;
            seconds -= length;
            return share;
        };
        const auto holdHandle = [&](double opened, double metresBeforeHandle) {
            const double share = opened / thing.opens;
            solve(goals_, handleWhenOpenBy(thing, opened), metresBeforeHandle, (thing.fingerTiltDegrees[0] + (thing.fingerTiltDegrees[1] - thing.fingerTiltDegrees[0]) * share) * kRadiansPerDegree);
        };
        const int gripper = armFiles().arm.jointMaps[kGripper].modelJoint;
        bool learnsSag = true;
        if (const double share = shareOfNextPhase(kGo); share < 1) {
            if (glideFrom_.empty()) {
                glideFrom_ = goals_, glideTo_ = startingGuessFor(thing);
                solve(glideTo_, handleWhenOpenBy(thing, 0), kWaitBeforeHandleMetres, thing.fingerTiltDegrees[0] * kRadiansPerDegree);
                glideTo_[gripper] = kOpen;
            }
            for (size_t i = 0; i < goals_.size(); ++i) goals_[i] = glideFrom_[i] + (glideTo_[i] - glideFrom_[i]) * smooth(share);
        } else if (const double share = shareOfNextPhase(kReach); share < 1) {
            glideFrom_.clear();
            holdHandle(0, kWaitBeforeHandleMetres * (1 - smooth(share)));
        } else if (const double share = shareOfNextPhase(kClose); share < 1) {
            goals_[gripper] = kOpen + (kShut - kOpen) * smooth(share);
            learnsSag = false;
        } else if (const double share = shareOfNextPhase(kPull); share < 1) {
            holdHandle(thing.opens * smooth(share), 0);
        } else if (const double share = shareOfNextPhase(kLetGo); share < 1) {
            goals_[gripper] = kShut + (kOpen - kShut) * smooth(share);
            learnsSag = false;
        } else {
            holdHandle(thing.opens, kWaitBeforeHandleMetres * smooth(shareOfNextPhase(kBack)));
        }
        const double kSagLearningSeconds = 0.1;
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double behind = before[joint] - world.angle(scene.hinge(k));
            if (learnsSag && k != kGripper) sagCorrection_[joint] += behind * kStep / kSagLearningSeconds;
            world.setGoal(scene.hinge(k), {goals_[joint] + sagCorrection_[joint], (goals_[joint] - before[joint]) / kStep});
        }
    }

    static std::vector<double> startingGuessFor(const Thing& thing) {
        std::vector<double> joints(armFiles().arm.robot.joints.size());
        const double pan = -thing.bearingLeftDegrees - std::atan2(thing.handleLeftMetres, thing.handleAwayMetres) / kRadiansPerDegree;
        const double degrees[]{pan, 0, 20, 20, thing.wristRollGuessDegrees, 0};
        for (int k = 0; k < kJointCount; ++k) joints[armFiles().arm.jointMaps[k].modelJoint] = degrees[k] * kRadiansPerDegree;
        return joints;
    }

public:
    static void solve(std::vector<double>& joints, const physics::Pose& handle, double metresBeforeHandle, double fingerTiltDegrees) {
        const Vec3 kBetweenFingertips{-0.003, 0, -0.092};
        const Vec3 bar = mat3Of(handle.turn).y;
        const auto errorAt = [&](const std::vector<double>& at) {
            const physics::Pose gripper =
                armFiles().onFloor * physics::poseOf(forwardKinematics(armFiles().arm.robot, at)[armFiles().arm.gripperLink]);
            const physics::Mat3 turn = mat3Of(gripper.turn);
            const Vec3 pointing = turn.z * -1, off = gripper.position + turn * kBetweenFingertips + pointing * metresBeforeHandle - handle.position;
            const double kPerMetre = 10;
            return std::array<double, 5>{off.x * kPerMetre, off.y * kPerMetre, off.z * kPerMetre,
                                         std::asin(std::clamp(pointing.z, -1.0, 1.0)) - fingerTiltDegrees, dot(turn.x, bar)};
        };
        const int kRounds = 40;
        for (int round = 0; round < kRounds; ++round) {
            const std::array<double, 5> now = errorAt(joints);
            double worst = 0;
            for (double each : now) worst = std::max(worst, std::fabs(each));
            if (worst < 1e-6) return;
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
            const double kMost = 0.2;
            const double share = std::min(1.0, kMost / farthest);
            for (int k = 0; k < 5; ++k) joints[armFiles().arm.jointMaps[k].modelJoint] += share * rows[k][5] / rows[k][k];
        }
    }
};
