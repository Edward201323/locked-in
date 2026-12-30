#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "arm_pose_solver.h"
#include "arm_scene.h"
#include "physics/openable.h"

class ArmOpens {
public:
    struct Thing {
        const char* name;
        physics::Openable plan;
        Vec3 size;
        double bearingLeftDegrees = 0;
        double handleAwayMetres = 0, handleLeftMetres = 0;
        double frontTurnedRightDegrees = 0;
        double opens = 0;
        double fingerTiltShutDegrees = 0, fingerTiltOpenDegrees = 0;
        double wristRollGuessDegrees = 0;
        physics::OpenableInWorld inWorld{};
        physics::Pose stands{};
        double began = 0, ended = 0;
    };

    static constexpr double kBefore = 0.5, kGo = 1.6, kReach = 1.0, kClose = 0.6;
    static constexpr double kPull = 2.0, kLetGo = 0.4, kBack = 0.8;
    static constexpr Vec3 kBetweenFingertips{-0.003, 0, -0.092};

    ArmScene scene;
    std::vector<Thing> things;
    std::vector<std::pair<int, physics::BodyPlan>> loads;

    explicit ArmOpens(const physics::Material& material = physicsOf(kPlastic),
                      physics::Moves moves = physics::Moves::Normal,
                      physics::Motion motionOfFrames = physics::Motion::Free)
        : scene(startingJoints(), kArmMotors, true), goals_(startingJoints()), sagCorrection_(goals_.size()) {
        things = {drawerAhead(material, moves), doorOnTheLeft(material, moves), lidOnTheRight(material, moves)};
        double seconds = kBefore;
        for (Thing& thing : things) {
            thing.stands = frameWithHandleInPlace(thing);
            thing.inWorld = addOpenable(scene.world, thing.plan, thing.stands, motionOfFrames);
            putLoadsInto(thing);
            thing.began = seconds + kGo + kReach;
            thing.ended = thing.began + kClose + kPull + kLetGo;
            seconds = thing.ended + kBack;
        }
    }

    double secondsInAll() const { return things.back().ended + kBack; }
    const std::vector<double>& goals() const { return goals_; }

    void aim(World& world) {
        const double secondsForEach = kGo + kReach + kClose + kPull + kLetGo + kBack;
        const double now = world.seconds() - kBefore;
        const int number = static_cast<int>(now / secondsForEach);
        if (now >= 0 && number < static_cast<int>(things.size())) {
            workOn(world, things[number], now - number * secondsForEach);
        }
    }

    static void solve(std::vector<double>& joints, const physics::Pose& handle, double metresBeforeHandle,
                      double fingerTilt) {
        const Vec3 bar = mat3Of(handle.turn).y;
        const auto errorAt = [&](const std::vector<double>& at) {
            const physics::Pose gripper = gripperPoseFor(at);
            const physics::Mat3 turn = mat3Of(gripper.turn);
            const Vec3 pointing = turn.z * -1;
            const Vec3 grip = gripper.position + turn * kBetweenFingertips;
            const Vec3 off = grip + pointing * metresBeforeHandle - handle.position;
            const double tilt = std::asin(std::clamp(pointing.z, -1.0, 1.0));
            return PoseError{off.x * kPoseErrorPerMetre, off.y * kPoseErrorPerMetre, off.z * kPoseErrorPerMetre,
                             tilt - fingerTilt, dot(turn.x, bar)};
        };
        const int kMostRounds = 40;
        for (int round = 0; round < kMostRounds; ++round) {
            const PoseError error = errorAt(joints);
            if (largestOf(error) < kNegligiblePoseError) return;
            const std::array<double, kPoseJointCount> turns = newtonStep(joints, error, errorAt);
            for (int k = 0; k < kPoseJointCount; ++k) joints[modelJointOf(k)] += turns[k];
        }
    }

private:
    enum class Phase { Go, Reach, Close, Pull, LetGo, Back };
    struct Progress {
        Phase phase;
        double share;
    };

    static constexpr double kJawMeetsBarDegrees = -5, kSqueezeDegrees = 2;
    static inline const double kOpen = 14 * kRadiansPerDegree;
    static inline const double kShut = (kJawMeetsBarDegrees - kSqueezeDegrees) * kRadiansPerDegree;
    static constexpr double kWaitBeforeHandleMetres = 0.05;
    static constexpr double kWall = 0.004;
    static constexpr Vec3 kCabinetSize{0.12, 0.12, 0.10}, kBoxSize{0.12, 0.12, 0.08};
    static constexpr Vec3 kShoulder{0.0388, 0, 0};

    std::vector<double> goals_;
    std::vector<double> sagCorrection_;
    std::vector<double> glideFrom_, glideTo_;

    static std::vector<double> startingJoints() { return modelAngles({0, -60, 60, 40, 0, 20}); }

    static Thing thingOf(const char* name, physics::OpenableKind kind, Vec3 size, const physics::Material& material,
                         physics::Moves moves) {
        return {name, openable(formOf(kind, size, kWall), material, moves), size};
    }
    static Thing drawerAhead(const physics::Material& material, physics::Moves moves) {
        Thing drawer = thingOf("drawer", physics::OpenableKind::CabinetWithDrawer, kCabinetSize, material, moves);
        drawer.handleAwayMetres = 0.31;
        drawer.opens = 0.08;
        drawer.fingerTiltShutDegrees = -25;
        drawer.fingerTiltOpenDegrees = -40;
        drawer.wristRollGuessDegrees = 3;
        return drawer;
    }
    static Thing doorOnTheLeft(const physics::Material& material, physics::Moves moves) {
        Thing door = thingOf("door", physics::OpenableKind::CabinetWithDoor, kCabinetSize, material, moves);
        door.bearingLeftDegrees = 40;
        door.handleAwayMetres = 0.32;
        door.handleLeftMetres = 0.15;
        door.opens = 70 * kRadiansPerDegree;
        door.fingerTiltShutDegrees = -25;
        door.fingerTiltOpenDegrees = -40;
        door.wristRollGuessDegrees = 93;
        return door;
    }
    static Thing lidOnTheRight(const physics::Material& material, physics::Moves moves) {
        Thing lid = thingOf("lid", physics::OpenableKind::BoxWithLid, kBoxSize, material, moves);
        lid.bearingLeftDegrees = -30;
        lid.handleAwayMetres = 0.18;
        lid.handleLeftMetres = -0.18;
        lid.frontTurnedRightDegrees = 90;
        lid.opens = 55 * kRadiansPerDegree;
        lid.fingerTiltShutDegrees = -50;
        lid.fingerTiltOpenDegrees = -40;
        lid.wristRollGuessDegrees = -34;
        return lid;
    }

    static physics::Pose frameWithHandleInPlace(const Thing& thing) {
        const physics::Quat bearing = physics::turnAlong({0, 0, thing.bearingLeftDegrees * kRadiansPerDegree});
        const double frontTurned = thing.frontTurnedRightDegrees * kRadiansPerDegree;
        const physics::Quat turn = bearing * physics::turnAlong({0, 0, frontTurned});
        const Vec3 handle = kShoulder + mat3Of(bearing) * Vec3{thing.handleAwayMetres, thing.handleLeftMetres, 0};
        const Vec3 middle = handle - mat3Of(turn) * thing.plan.handle.position;
        return {{middle.x, middle.y, thing.size.z / 2}, turn};
    }

    void putLoadsInto(const Thing& thing) {
        const double kSide = 0.024, kGap = 0.0002;
        const double floorThickness = thing.plan.hinge.slides ? 0.009 : kWall;
        const double floor = -thing.size.z / 2 + floorThickness, height = floor + kSide / 2 + kGap;
        const physics::ShapePtr shapes[]{physics::box({kSide, kSide, kSide}), physics::ball({kSide, kSide, kSide}),
                                         physics::cylinder({kSide, kSide, kSide})};
        for (int i = 0; i < 3; ++i) {
            const physics::Pose at{{i == 1 ? 0.03 : -0.012, 0.032 * (i - 1), height}, {}};
            const BodyPlan plan = bodyOf(shapes[i], thing.stands * at, physicsOf(i == 1 ? kPlastic : kWood));
            loads.push_back({scene.world.add(plan), plan});
        }
    }

    static physics::Pose handleWhenOpenBy(const Thing& thing, double opened) {
        const physics::HingePlan& hinge = thing.plan.hinge;
        const physics::Pose motion =
            hinge.slides ? physics::Pose{{0, 0, opened}, {}} : physics::Pose{{}, physics::turnAlong({0, 0, opened})};
        return thing.stands * hinge.hingeInA * motion * inverseOf(hinge.hingeInB) * thing.plan.handle;
    }

    static double smooth(double share) {
        share = std::clamp(share, 0.0, 1.0);
        return share * share * (3 - 2 * share);
    }

    static Progress progressAt(double seconds) {
        const std::pair<Phase, double> phasesBeforeBack[]{{Phase::Go, kGo},
                                                          {Phase::Reach, kReach},
                                                          {Phase::Close, kClose},
                                                          {Phase::Pull, kPull},
                                                          {Phase::LetGo, kLetGo}};
        for (const auto& [phase, length] : phasesBeforeBack) {
            if (seconds / length < 1) return {phase, smooth(seconds / length)};
            seconds -= length;
        }
        return {Phase::Back, smooth(seconds / kBack)};
    }

    void workOn(World& world, const Thing& thing, double seconds) {
        const std::vector<double> before = goals_;
        const Progress progress = progressAt(seconds);
        moveGoals(thing, progress);
        const bool handleHoldsArm = progress.phase == Phase::Close || progress.phase == Phase::LetGo;
        sendGoals(world, before, !handleHoldsArm);
    }

    void moveGoals(const Thing& thing, const Progress& progress) {
        const double share = progress.share;
        double& jaw = goals_[modelJointOf(kGripper)];
        switch (progress.phase) {
            case Phase::Go:
                if (glideFrom_.empty()) planGlideTo(thing);
                for (size_t i = 0; i < goals_.size(); ++i) {
                    goals_[i] = glideFrom_[i] + (glideTo_[i] - glideFrom_[i]) * share;
                }
                break;
            case Phase::Reach:
                glideFrom_.clear();
                leadFingersTo(thing, 0, kWaitBeforeHandleMetres * (1 - share));
                break;
            case Phase::Close:
                jaw = kOpen + (kShut - kOpen) * share;
                break;
            case Phase::Pull:
                leadFingersTo(thing, thing.opens * share, 0);
                break;
            case Phase::LetGo:
                jaw = kShut + (kOpen - kShut) * share;
                break;
            case Phase::Back:
                leadFingersTo(thing, thing.opens, kWaitBeforeHandleMetres * share);
                break;
        }
    }

    void planGlideTo(const Thing& thing) {
        glideFrom_ = goals_;
        const double handleLeftDegrees = std::atan2(thing.handleLeftMetres, thing.handleAwayMetres) / kRadiansPerDegree;
        const double pan = -thing.bearingLeftDegrees - handleLeftDegrees;
        glideTo_ = modelAngles({pan, 0, 20, 20, thing.wristRollGuessDegrees, 0});
        const double fingerTilt = thing.fingerTiltShutDegrees * kRadiansPerDegree;
        solve(glideTo_, handleWhenOpenBy(thing, 0), kWaitBeforeHandleMetres, fingerTilt);
        glideTo_[modelJointOf(kGripper)] = kOpen;
    }

    void leadFingersTo(const Thing& thing, double opened, double metresBeforeHandle) {
        const double tiltChange = thing.fingerTiltOpenDegrees - thing.fingerTiltShutDegrees;
        const double tiltDegrees = thing.fingerTiltShutDegrees + tiltChange * (opened / thing.opens);
        solve(goals_, handleWhenOpenBy(thing, opened), metresBeforeHandle, tiltDegrees * kRadiansPerDegree);
    }

    void sendGoals(World& world, const std::vector<double>& before, bool learnsSag) {
        const double kSagLearningSeconds = 0.1;
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = modelJointOf(k), hinge = scene.hinge(k);
            const double behind = before[joint] - world.angle(hinge);
            if (learnsSag && k != kGripper) sagCorrection_[joint] += behind * kStep / kSagLearningSeconds;
            const double speed = (goals_[joint] - before[joint]) / kStep;
            world.setGoal(hinge, {goals_[joint] + sagCorrection_[joint], speed});
        }
    }
};
