#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <vector>

#include "arm_scene.h"
#include "physics/openable.h"

// The SO-101 opens a drawer, a door and a lid by their handles, one after the other. For the test and for the film
// (tools/physics_film.cpp). Nothing but its motors' goals is set, and those come from the measures of the things alone.

class ArmOpens {
public:
    struct Thing {
        const char* name;
        physics::Openable plan;
        Vec3 size;
        double turnedDegrees;      // The line on which it stands, about the shoulder and to the left.
        double away, aside;        // Where its handle is at first: along that line, and to the left of it.
        double frontDegrees;       // How far its front looks to the right of the arm.
        double opens;              // Metres or radians.
        double tilt[2];            // How far the fingers point up while it is shut and while it is open, in degrees.
        double rollDegrees;        // Of the wrist at first, or nearly.
        physics::OpenableInWorld inWorld;
        physics::Pose stands;  // Its frame, at first.
        double began = 0, ended = 0;  // When the arm takes its handle, and when it has let go of it.
    };

    ArmScene scene;
    std::vector<Thing> things;
    std::vector<std::pair<int, physics::BodyPlan>> loads;  // What is in them, by the numbers of their bodies.

    // The arm is anchored: on its loose base it tips over as soon as it reaches out this far.
    explicit ArmOpens(const physics::Material& material = physicsOf(kPlastic), physics::Moves moves = physics::Moves::Normal,
                      physics::Motion motionOfFrames = physics::Motion::Free)
        : scene(modelAngles({0, -60, 60, 40, 0, 20}), kArmMotors, true),
          goals_(modelAngles({0, -60, 60, 40, 0, 20})), sag_(goals_.size()) {
        const double kWall = 0.004;
        const Vec3 cabinet{0.12, 0.12, 0.10}, box{0.12, 0.12, 0.08};
        const double kDegrees = kRadiansPerDegree;
        // The fingers end up nearly along a door or a lid that turns under them, so these stand where that leaves them room.
        const auto made = [&](physics::OpenableKind kind, Vec3 size) { return openable(formOf(kind, size, kWall), material, moves); };
        things = {{"drawer", made(physics::OpenableKind::CabinetWithDrawer, cabinet), cabinet, 0, 0.31, 0, 0, 0.08, {-25, -40}, 3, {}, {}},
                  {"door", made(physics::OpenableKind::CabinetWithDoor, cabinet), cabinet, 40, 0.32, 0.15, 0, 70 * kDegrees, {-25, -40}, 93, {}, {}},
                  {"lid", made(physics::OpenableKind::BoxWithLid, box), box, -30, 0.18, -0.18, 90, 55 * kDegrees, {-50, -40}, -34, {}, {}}};
        double seconds = kBefore;
        for (Thing& thing : things) {
            const physics::Quat line = physics::turnAlong({0, 0, thing.turnedDegrees * kDegrees});
            const physics::Quat turn = line * physics::turnAlong({0, 0, thing.frontDegrees * kDegrees});
            const Vec3 handle = shoulder() + mat3Of(line) * Vec3{thing.away, thing.aside, 0} - mat3Of(turn) * thing.plan.handle.position;
            thing.stands = {{handle.x, handle.y, thing.size.z / 2}, turn};
            thing.inWorld = addOpenable(scene.world, thing.plan, thing.stands, motionOfFrames);
            fill(thing);
            thing.began = seconds + kGo + kReach, thing.ended = thing.began + kClose + kPull + kLetGo;
            seconds = thing.ended + kBack;
        }
    }

    static constexpr double kBefore = 0.5, kGo = 1.6, kReach = 1.0, kClose = 0.6, kPull = 2.0, kLetGo = 0.4, kBack = 0.8;
    double secondsInAll() const { return things.back().ended + kBack; }

    // Sets the motors' goals for the next step, of `scene.world` or of a copy that goes on in its place. Everything after `kBefore`
    // seconds is one thing after the other: go there, reach, close, pull, let go, and back.
    void aim(World& world) {
        const double now = world.seconds() - kBefore, one = kGo + kReach + kClose + kPull + kLetGo + kBack;
        const int number = static_cast<int>(now / one);
        if (now >= 0 && number < static_cast<int>(things.size())) follow(world, things[number], now - number * one);
    }

    // Where the bar is and how it lies while the thing is open by so much, if its frame is still where it was at first.
    static physics::Pose handleOf(const Thing& thing, double opened) {
        const physics::HingePlan& hinge = thing.plan.hinge;
        const physics::Pose way = hinge.slides ? physics::Pose{{0, 0, opened}, {}} : physics::Pose{{}, physics::turnAlong({0, 0, opened})};
        return thing.stands * hinge.inA * way * opposite(hinge.inB) * thing.plan.handle;
    }

    const std::vector<double>& goals() const { return goals_; }  // Where its joints should be now, without what they sag.

private:
    // Of the gripper. Its fingers meet the bar at -5 degrees, and how far it wants to go on is how hard they press: here with 2 N,
    // and the drawer needs 0.6 N. As hard as it can, turning the bar between them would cost as much as opening the lid.
    const double kOpen = 14 * kRadiansPerDegree, kShut = -7 * kRadiansPerDegree;
    static constexpr double kBeforeHandle = 0.05;  // Metres that it waits in front of the bar.

    std::vector<double> goals_;  // Where its joints should be, one for each of the model.
    std::vector<double> sag_;    // How much farther than that it is told to go, as its weight pulls it down.
    std::vector<double> from_, to_;  // While it goes to the next thing: where they were at first, and where they will be.

    void fill(const Thing& thing) {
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
        const auto shareOf = [&](double length) {  // Of the part that is on, and the next one's time.
            const double share = seconds / length;
            seconds -= length;
            return share;
        };
        const auto stand = [&](double opened, double back) {
            const double share = opened / thing.opens;
            solve(goals_, handleOf(thing, opened), back, (thing.tilt[0] + (thing.tilt[1] - thing.tilt[0]) * share) * kRadiansPerDegree);
        };
        const int gripper = armFiles().arm.jointMaps[kGripper].modelJoint;
        bool learns = true;  // How far its own weight pulls it down. Not while it takes hold and lets go, when the handle holds it.
        if (const double share = shareOf(kGo); share < 1) {
            if (from_.empty()) {
                from_ = goals_, to_ = turnedTo(thing);
                solve(to_, handleOf(thing, 0), kBeforeHandle, thing.tilt[0] * kRadiansPerDegree);
                to_[gripper] = kOpen;
            }
            for (size_t i = 0; i < goals_.size(); ++i) goals_[i] = from_[i] + (to_[i] - from_[i]) * smooth(share);
        } else if (const double share = shareOf(kReach); share < 1) {
            from_.clear();
            stand(0, kBeforeHandle * (1 - smooth(share)));
        } else if (const double share = shareOf(kClose); share < 1) {
            goals_[gripper] = kOpen + (kShut - kOpen) * smooth(share);
            learns = false;
        } else if (const double share = shareOf(kPull); share < 1) {
            stand(thing.opens * smooth(share), 0);
        } else if (const double share = shareOf(kLetGo); share < 1) {
            goals_[gripper] = kShut + (kOpen - kShut) * smooth(share);
            learns = false;
        } else {
            stand(thing.opens, kBeforeHandle * smooth(shareOf(kBack)));
        }
        // Seconds. The motors are soft, so it also learns how far they lag while it pulls. Slower, it would still go on by that
        // when the thing is open, and push the drawer to its end.
        const double kLearning = 0.1;
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double behind = before[joint] - world.angle(scene.hinge(k));
            if (learns && k != kGripper) sag_[joint] += behind * kStep / kLearning;
            world.setGoal(scene.hinge(k), {goals_[joint] + sag_[joint], (goals_[joint] - before[joint]) / kStep});
        }
    }

    // From where the search for a pose in front of a thing begins.
    static std::vector<double> turnedTo(const Thing& thing) {
        std::vector<double> joints(armFiles().arm.robot.joints.size());
        const double pan = -thing.turnedDegrees - std::atan2(thing.aside, thing.away) / kRadiansPerDegree;
        const double degrees[]{pan, 0, 20, 20, thing.rollDegrees, 0};
        for (int k = 0; k < kJointCount; ++k) joints[armFiles().arm.jointMaps[k].modelJoint] = degrees[k] * kRadiansPerDegree;
        return joints;
    }

public:
    // Brings the place between the fingers to the bar, or some way back from it, with the bar across them.
    static void solve(std::vector<double>& joints, const physics::Pose& handle, double back, double tilt) {
        const Vec3 kBetween{-0.003, 0, -0.092};  // In the gripper's axes: the bar's middle when its fingers hold it by their tips.
        const Vec3 bar = mat3Of(handle.turn).y;
        const auto miss = [&](const std::vector<double>& at) {
            const physics::Pose gripper =
                armFiles().onFloor * physics::poseOf(forwardKinematics(armFiles().arm.robot, at)[armFiles().arm.gripperLink]);
            const physics::Mat3 turn = mat3Of(gripper.turn);
            const Vec3 pointing = turn.z * -1, off = gripper.position + turn * kBetween + pointing * back - handle.position;
            const double kPerMetre = 10;
            return std::array<double, 5>{off.x * kPerMetre, off.y * kPerMetre, off.z * kPerMetre,
                                         std::asin(std::clamp(pointing.z, -1.0, 1.0)) - tilt, dot(turn.x, bar)};
        };
        const int kRounds = 40;
        for (int round = 0; round < kRounds; ++round) {
            const std::array<double, 5> now = miss(joints);
            double worst = 0;
            for (double each : now) worst = std::max(worst, std::fabs(each));
            if (worst < 1e-6) return;
            double rows[5][6];
            const double kTiny = 1e-6;
            for (int k = 0; k < 5; ++k) {
                std::vector<double> moved = joints;
                moved[armFiles().arm.jointMaps[k].modelJoint] += kTiny;
                const std::array<double, 5> then = miss(moved);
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
            const double kMost = 0.2;  // Radians in one round.
            const double share = std::min(1.0, kMost / farthest);
            for (int k = 0; k < 5; ++k) joints[armFiles().arm.jointMaps[k].modelJoint] += share * rows[k][5] / rows[k][k];
        }
    }
};
