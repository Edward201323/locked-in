#pragma once

#include <optional>
#include <string>
#include <vector>

#include "math3d.h"
#include "physics/mass.h"

struct Visual {
    Mat4 linkFromMesh;
    std::string meshPath;
    std::string material;
};

struct Link {
    std::string name;
    std::vector<Visual> visuals;
    physics::Mass mass;
};

enum class JointType { Fixed, Revolute, Prismatic };

struct Stops {
    double lowest, highest;
};

struct Joint {
    std::string name;
    JointType type = JointType::Fixed;
    int parent = -1, child = -1;
    Mat4 origin;
    Vec3 axis{1, 0, 0};
    double lower = 0, upper = 0;
    std::optional<Stops> measuredStops;
};

struct Robot {
    std::string name;
    std::vector<Link> links;
    std::vector<Joint> joints;
    int root = -1;

    int findJoint(const std::string& jointName) const;
};

bool loadUrdf(const std::string& path, Robot& robot, std::string& error);
