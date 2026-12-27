#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "arm_scene.h"

// Runs of the real arm from its log (tests/real_runs.txt), and the same goals given to the arm of the physics.

using Ticks = std::array<double, kJointCount>;

// Lines of a file without what comes after a #.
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
    ::Pose pose(const Ticks& ticks) const {  // As streamer/stream_angles.py makes angles of them.
        ::Pose pose{};
        for (int k = 0; k < kAngleCount; ++k) pose[k] = (ticks[k] - (least[k] + most[k]) / 2) * 2 * M_PI / 4096;
        pose[kGripper] = (ticks[kGripper] - least[kGripper]) / (most[kGripper] - least[kGripper]);
        return pose;
    }
    std::vector<double> modelJoints(const Ticks& ticks) const { return modelJointsFor(armFiles().arm, pose(ticks)); }
};

struct RealRow {
    double seconds = 0;
    Ticks goal{}, was{};
    double volts = 0, lowestVolts = 0;
    bool isClear = true;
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
    double lowUntil = -1;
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
            lowUntil = -1;
        } else {
            RealRow row;
            row.seconds = std::stod(word);
            row.goal = readTicks(line), row.was = readTicks(line);
            line >> row.volts >> row.lowestVolts;
            // Below its own foot the real arm leaned on something or hung over the edge of its table. The log does not say which.
            // So such rows count no more than those of the 2 s after them.
            const Arm& arm = armFiles().arm;
            const double kAfter = 2;
            const bool isLow = tipPosition(arm, forwardKinematics(arm.robot, read.calibration.modelJoints(row.goal))).z < 0;
            if (isLow) lowUntil = row.seconds + kAfter;
            row.isClear = row.seconds > lowUntil;
            read.runs.back().rows.push_back(row);
        }
    }
    return read;
}

// The arm of the physics led through a run as the real one was: a goal every 1/60 s. `each` is called after each of those, with the
// row of the log if there is one from then, or -1.
template <class Each>
void replay(const RealRun& run, const Calibration& calibration, ArmScene& scene, Each&& each) {
    const std::vector<RealRow>& rows = run.rows;
    const auto goalAt = [&](double seconds) {
        size_t i = 0;
        while (i + 2 < rows.size() && rows[i + 1].seconds <= seconds) ++i;
        const double share = std::min(1.0, (seconds - rows[i].seconds) / (rows[i + 1].seconds - rows[i].seconds));
        Ticks ticks{};
        for (int k = 0; k < kJointCount; ++k) ticks[k] = rows[i].goal[k] + share * (rows[i + 1].goal[k] - rows[i].goal[k]);
        return calibration.modelJoints(ticks);
    };
    const double kEach = 1 / 60.0;
    size_t next = 0;
    for (long i = 0; next < rows.size(); ++i) {
        const double now = i * kEach;
        // The real goal stays for 1/60 s and then jumps. So it is half of that behind one that goes on evenly.
        const std::vector<double> goal = goalAt(now), then = goalAt(now + kEach);
        for (int k = 0; k < kJointCount; ++k) {
            const int joint = armFiles().arm.jointMaps[k].modelJoint;
            const double speed = (then[joint] - goal[joint]) / kEach;
            scene.world.setGoal(scene.hinge(k), {goal[joint] - speed * kEach / 2, speed});
        }
        scene.run(kEach);
        const bool isLogged = now + kEach / 2 >= rows[next].seconds;
        each(now, isLogged ? static_cast<int>(next) : -1);
        next += isLogged;
    }
}
