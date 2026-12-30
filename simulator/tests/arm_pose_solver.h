#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

#include "arm_scene.h"

inline constexpr int kPoseJointCount = kGripper;
using PoseError = std::array<double, kPoseJointCount>;

inline constexpr double kPoseErrorPerMetre = 10;
inline constexpr double kNegligiblePoseError = 1e-6;

inline int modelJointOf(int streamedJoint) { return armFiles().arm.jointMaps[streamedJoint].modelJoint; }

inline physics::Pose gripperPoseFor(const std::vector<double>& joints) {
    const Arm& arm = armFiles().arm;
    return armFiles().onFloor * physics::poseOf(forwardKinematics(arm.robot, joints)[arm.gripperLink]);
}

inline double largestOf(const PoseError& error) {
    double largest = 0;
    for (double each : error) largest = std::max(largest, std::fabs(each));
    return largest;
}

using LinearEquations = std::array<std::array<double, kPoseJointCount + 1>, kPoseJointCount>;

inline void diagonalize(LinearEquations& rows) {
    for (int column = 0; column < kPoseJointCount; ++column) {
        int pivot = column;
        for (int row = column; row < kPoseJointCount; ++row) {
            if (std::fabs(rows[row][column]) > std::fabs(rows[pivot][column])) pivot = row;
        }
        std::swap(rows[column], rows[pivot]);
        for (int row = 0; row < kPoseJointCount; ++row) {
            if (row == column) continue;
            const double factor = rows[row][column] / rows[column][column];
            for (int k = column; k <= kPoseJointCount; ++k) rows[row][k] -= factor * rows[column][k];
        }
    }
}

template <typename ErrorAt>
std::array<double, kPoseJointCount> newtonStep(const std::vector<double>& joints, const PoseError& error,
                                               const ErrorAt& errorAt) {
    const double kNudgeRadians = 1e-6, kMostRadiansPerStep = 0.2;
    const int kRightSide = kPoseJointCount;
    LinearEquations rows;
    for (int k = 0; k < kPoseJointCount; ++k) {
        std::vector<double> nudged = joints;
        nudged[modelJointOf(k)] += kNudgeRadians;
        const PoseError nudgedError = errorAt(nudged);
        for (int i = 0; i < kPoseJointCount; ++i) rows[i][k] = (nudgedError[i] - error[i]) / kNudgeRadians;
    }
    for (int i = 0; i < kPoseJointCount; ++i) rows[i][kRightSide] = -error[i];
    diagonalize(rows);

    double largestTurn = 0;
    for (int k = 0; k < kPoseJointCount; ++k) {
        largestTurn = std::max(largestTurn, std::fabs(rows[k][kRightSide] / rows[k][k]));
    }
    const double share = std::min(1.0, kMostRadiansPerStep / largestTurn);
    std::array<double, kPoseJointCount> turns;
    for (int k = 0; k < kPoseJointCount; ++k) turns[k] = share * rows[k][kRightSide] / rows[k][k];
    return turns;
}
