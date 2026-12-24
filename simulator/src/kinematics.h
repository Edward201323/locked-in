#pragma once

#include <vector>

#include "math3d.h"
#include "urdf.h"

std::vector<Mat4> forwardKinematics(const Robot& robot, const std::vector<double>& jointValues);
