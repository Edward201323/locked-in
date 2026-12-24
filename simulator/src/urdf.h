#pragma once

#include <string>
#include <vector>

#include "math3d.h"

struct Visual {
    Mat4 origin;
    std::string meshPath;
    Vec3 color{0.7, 0.7, 0.7};
    std::string material;
};

struct Link {
    std::string name;
    std::vector<Visual> visuals;
};

enum class JointType { Fixed, Revolute, Prismatic };

struct Joint {
    std::string name;
    JointType type = JointType::Fixed;
    int parent = -1, child = -1;
    Mat4 origin;
    Vec3 axis{1, 0, 0};
    double lower = 0, upper = 0;
};

struct Robot {
    std::string name;
    std::vector<Link> links;
    std::vector<Joint> joints;
    int root = -1;

    int findJoint(const std::string& jointName) const;
};

bool loadUrdf(const std::string& path, Robot& robot, std::string& error);
