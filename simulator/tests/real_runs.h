#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "arm_scene.h"

constexpr double kTicksPerTurn = 4096;
using Ticks = std::array<double, kJointCount>;

inline std::vector<std::istringstream> linesOf(const std::string& path) {
    std::vector<std::istringstream> lines;
    std::ifstream file(path);
    for (std::string line; std::getline(file, line);) {
        if (!line.empty() && line[0] != '#') lines.emplace_back(line);
    }
    return lines;
}

struct Calibration {
    Ticks least{}, most{};
    ::Pose poseAsStreamed(const Ticks& ticks) const {
        ::Pose pose{};
        for (int k = 0; k < kAngleCount; ++k) {
            const double middle = (least[k] + most[k]) / 2;
            pose[k] = (ticks[k] - middle) * 2 * M_PI / kTicksPerTurn;
        }
        pose[kGripper] = (ticks[kGripper] - least[kGripper]) / (most[kGripper] - least[kGripper]);
        return pose;
    }
    std::vector<double> modelJoints(const Ticks& ticks) const {
        return modelJointsFor(armFiles().arm, poseAsStreamed(ticks));
    }
};

struct RealRow {
    double seconds = 0;
    Ticks goal{}, measured{};
    double volts = 0, lowestVolts = 0;
    bool isClearOfTable = true;
};
struct RealRun {
    std::string name;
    bool isToFit = false;
    double idleVolts = 0, lowestVolts = 0;
    std::vector<RealRow> rows;

    Ticks goalAt(double seconds) const {
        size_t i = 0;
        while (i + 2 < rows.size() && rows[i + 1].seconds <= seconds) ++i;
        const double share = std::min(1.0, (seconds - rows[i].seconds) / (rows[i + 1].seconds - rows[i].seconds));
        Ticks ticks{};
        for (int k = 0; k < kJointCount; ++k) {
            ticks[k] = rows[i].goal[k] + share * (rows[i + 1].goal[k] - rows[i].goal[k]);
        }
        return ticks;
    }
};
struct RealRuns {
    Calibration calibration;
    std::vector<RealRun> runs;
};
inline Ticks readTicks(std::istringstream& in) {
    Ticks ticks{};
    for (double& tick : ticks) in >> tick;
    return ticks;
}
inline bool isTipBelowFoot(const Calibration& calibration, const Ticks& ticks) {
    const Arm& arm = armFiles().arm;
    return tipPosition(arm, forwardKinematics(arm.robot, calibration.modelJoints(ticks))).z < 0;
}
inline RealRuns readRealRuns(const std::string& path) {
    const double kSecondsToRecover = 2;
    RealRuns read;
    double mayLeanOnTableUntil = -1;
    for (std::istringstream& line : linesOf(path)) {
        std::string word;
        line >> word;
        if (word == "least") {
            read.calibration.least = readTicks(line);
        } else if (word == "most") {
            read.calibration.most = readTicks(line);
        } else if (word == "run") {
            RealRun run;
            std::string day, time, kind;
            line >> day >> time >> kind >> run.idleVolts >> run.lowestVolts;
            run.name = day + " " + time;
            run.isToFit = kind == "fit";
            read.runs.push_back(run);
            mayLeanOnTableUntil = -1;
        } else {
            RealRow row;
            row.seconds = std::stod(word);
            row.goal = readTicks(line);
            row.measured = readTicks(line);
            line >> row.volts >> row.lowestVolts;
            if (isTipBelowFoot(read.calibration, row.goal)) mayLeanOnTableUntil = row.seconds + kSecondsToRecover;
            row.isClearOfTable = row.seconds > mayLeanOnTableUntil;
            read.runs.back().rows.push_back(row);
        }
    }
    return read;
}

constexpr int kNoRow = -1;

template <class AfterEachGoal>
void replay(const RealRun& run, const Calibration& calibration, ArmScene& scene, AfterEachGoal&& afterEachGoal) {
    const std::vector<RealRow>& rows = run.rows;
    const auto goalAt = [&](double seconds) { return calibration.modelJoints(run.goalAt(seconds)); };
    const double kSecondsPerGoal = 1 / 60.0;
    const double kMeanLagOfSteppedGoal = kSecondsPerGoal / 2;
    size_t next = 0;
    for (long i = 0; next < rows.size(); ++i) {
        const double now = i * kSecondsPerGoal;
        const std::vector<double> goal = goalAt(now), nextGoal = goalAt(now + kSecondsPerGoal);
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double speed = (nextGoal[joint] - goal[joint]) / kSecondsPerGoal;
            scene.world.setGoal(scene.hinge(k), {goal[joint] - speed * kMeanLagOfSteppedGoal, speed});
        }
        scene.run(kSecondsPerGoal);
        const bool isLogged = now + kSecondsPerGoal / 2 >= rows[next].seconds;
        afterEachGoal(isLogged ? static_cast<int>(next) : kNoRow);
        next += isLogged;
    }
}
