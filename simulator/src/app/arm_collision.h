#pragma once

#include <map>
#include <string>
#include <vector>

#include "../selfcollision.h"
#include "../stl.h"
#include "arm_model.h"

constexpr double kPlatformWidth = 0.52;
constexpr double kPlatformDepth = 0.40;
constexpr double kPlatformHeight = 0.03;
constexpr double kPlatformCentreX = 0.09;

using MeshFiles = std::map<std::string, Mesh>;

bool loadArmMeshes(const Arm& arm, const std::string& normalsPath, MeshFiles& meshFiles, std::string& error);

class ArmCollision {
public:
    ArmCollision(const Arm& arm, const MeshFiles& meshFiles);

    double surfaceHeightAt(double x, double y) const;

    double tableDepth(const std::vector<Mat4>& linkPoses) const;
    SelfCollision::Nearest nearestParts(const std::vector<Mat4>& linkPoses) const;

    double depthWithMargin(const std::vector<double>& jointValues) const;
    double tableDepthWithMargin(const std::vector<Mat4>& linkPoses) const;
    double selfDepthWithMargin(const std::vector<Mat4>& linkPoses) const;

    std::vector<Vec3> outlinePoints(const std::vector<double>& jointValues) const;

    void forgiveContactsAt(const std::vector<Mat4>& linkPoses);

    const double tableTopZ;

private:
    struct LinkOutline {
        int link;
        std::vector<Vec3> points;
    };

    const Arm& arm_;
    std::vector<LinkOutline> outlines_;
    SelfCollision self_;
};
