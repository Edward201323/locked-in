#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "arm_scene.h"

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
    ::Pose pose(const Ticks& ticks) const {
        ::Pose pose{};
        for (int k = 0; k < kAngleCount; ++k) pose[k] = (ticks[k] - (least[k] + most[k]) / 2) * 2 * M_PI / 4096;
        pose[kGripper] = (ticks[kGripper] - least[kGripper]) / (most[kGripper] - least[kGripper]);
        return pose;
    }
    std::vector<double> modelJoints(const Ticks& ticks) const { return modelJointsFor(armFiles().arm, pose(ticks)); }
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
inline RealRuns readRealRuns(const std::string& path) {
    RealRuns read;
    double leaningUntil = -1;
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
            run.name = day + " " + time, run.isToFit = kind == "fit";
            read.runs.push_back(run);
            leaningUntil = -1;
        } else {
            RealRow row;
            row.seconds = std::stod(word);
            row.goal = readTicks(line), row.measured = readTicks(line);
            line >> row.volts >> row.lowestVolts;
            const Arm& arm = armFiles().arm;
            const double kSecondsToRecover = 2;
            const bool isTipBelowFoot = tipPosition(arm, forwardKinematics(arm.robot, read.calibration.modelJoints(row.goal))).z < 0;
            if (isTipBelowFoot) leaningUntil = row.seconds + kSecondsToRecover;
            row.isClearOfTable = row.seconds > leaningUntil;
            read.runs.back().rows.push_back(row);
        }
    }
    return read;
}

template <class Each>
void replay(const RealRun& run, const Calibration& calibration, ArmScene& scene, Each&& afterEachGoal) {
    const std::vector<RealRow>& rows = run.rows;
    const auto goalAt = [&](double seconds) {
        size_t i = 0;
        while (i + 2 < rows.size() && rows[i + 1].seconds <= seconds) ++i;
        const double share = std::min(1.0, (seconds - rows[i].seconds) / (rows[i + 1].seconds - rows[i].seconds));
        Ticks ticks{};
        for (int k = 0; k < kJointCount; ++k) ticks[k] = rows[i].goal[k] + share * (rows[i + 1].goal[k] - rows[i].goal[k]);
        return calibration.modelJoints(ticks);
    };
    const double kSecondsPerGoal = 1 / 60.0;
    size_t next = 0;
    for (long i = 0; next < rows.size(); ++i) {
        const double now = i * kSecondsPerGoal;
        const std::vector<double> goal = goalAt(now), nextGoal = goalAt(now + kSecondsPerGoal);
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double speed = (nextGoal[joint] - goal[joint]) / kSecondsPerGoal;
            scene.world.setGoal(scene.hinge(k), {goal[joint] - speed * kSecondsPerGoal / 2, speed});
        }
        scene.run(kSecondsPerGoal);
        const bool isLogged = now + kSecondsPerGoal / 2 >= rows[next].seconds;
        afterEachGoal(now, isLogged ? static_cast<int>(next) : -1);
        next += isLogged;
    }
}
