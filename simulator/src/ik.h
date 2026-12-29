#pragma once

#include <functional>
#include <vector>

#include "math3d.h"
#include "urdf.h"

struct IkJoint {
    int jointIndex = -1;
    double lower = 0, upper = 0;
};

using JointsPenetrationMetres = std::function<double(const std::vector<double>&)>;
double solveIk(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int tipLink,
               Vec3 target, int iterations = 30, const JointsPenetrationMetres& depth = nullptr);

double solveIkAnywhere(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain,
                       int tipLink, Vec3 target, int tries = 16, const JointsPenetrationMetres& depth = nullptr);

struct PoseMiss {
    double metres = 0, radians = 0;
};
PoseMiss solveIkForPose(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int link,
                        const Mat4& wanted, int iterations);
