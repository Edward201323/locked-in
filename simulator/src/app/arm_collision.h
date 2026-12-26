#pragma once

#include <map>
#include <string>
#include <vector>

#include "../scene_layout.h"
#include "../selfcollision.h"
#include "../stl.h"
#include "arm_model.h"

using MeshFiles = std::map<std::string, Mesh>;

bool loadArmMeshes(const Arm& arm, const std::string& normalsPath, MeshFiles& meshFiles, std::string& error);

class ArmCollision {
public:
    ArmCollision(const Arm& arm, const MeshFiles& meshFiles, const Table& table);

    Ground ground() const { return {table_, platformTopZ}; }
    const Footprint& baseFootprint() const { return baseFootprint_; }

    double surfacePenetrationMetres(const std::vector<Mat4>& linkPoses) const;
    bool wouldHitArm(const Table& table, const std::vector<double>& modelJoints) const;
    SelfCollision::Nearest nearestParts(const std::vector<Mat4>& linkPoses) const;

    double penetrationWithMarginMetres(const std::vector<double>& modelJoints) const;
    double surfacePenetrationWithMarginMetres(const std::vector<Mat4>& linkPoses) const;
    double selfPenetrationWithMarginMetres(const std::vector<Mat4>& linkPoses) const;

    std::vector<Vec3> outlinePoints(const std::vector<double>& modelJoints) const;

    void ignoreContactsAlreadyIn(const std::vector<Mat4>& linkPoses);

    const double platformTopZ;

private:
    struct LinkOutline {
        int link;
        std::vector<Vec3> points;
    };

    double deepestBelow(const Ground& ground, const std::vector<Mat4>& linkPoses) const;

    const Arm& arm_;
    const Table& table_;
    const Footprint baseFootprint_;
    std::vector<LinkOutline> outlines_;
    SelfCollision self_;
};
