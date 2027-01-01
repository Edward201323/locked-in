#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "../robot_model.h"
#include "../scene_layout.h"
#include "../selfcollision.h"
#include "arm_model.h"

bool loadArmMeshes(const Arm& arm, const std::string& normalsPath, MeshFiles& meshFiles, std::string& error);

class Surfaces {
public:
    Surfaces(const Part& arm, const SceneLayout& layout);

    double depthAt(Vec3 pointInArm) const;
    using DepthAt = std::function<double(Vec3)>;
    using IsInTop = std::function<bool(const DepthAt&)>;
    Surfaces withEnteredTablesSolidToFloor(const IsInTop& isInTop) const;
    bool hasOpenTablesBelowArm() const;
    Vec3 pushedOut(Vec3 pointInArm, double clearance) const;
    const Mat4& worldFromArm() const { return worldFromArm_; }

private:
    struct TableNearArm {
        Mat4 tableFromArm;
        Vec3 size;
        TableForm form;
        bool isOnFloorBelowArm;
        bool isSolidToFloor;
    };
    double depthInTable(const TableNearArm& table, Vec3 pointInArm) const;

    std::vector<TableNearArm> tables_;
    Mat4 worldFromArm_;
    double floorZ_;
};

class ArmCollision {
public:
    ArmCollision(const Arm& arm, const MeshFiles& meshFiles, const SceneLayout& layout);

    std::optional<Mat4> worldFromArm() const;
    const SceneLayout& layout() const { return layout_; }

    std::optional<double> surfacePenetrationMetres(const std::vector<Mat4>& linkPosesInArm) const;
    bool wouldHitArm(const SceneLayout& layout, const std::vector<double>& modelJoints) const;
    Vec3 pushedOutOfSurfaces(Vec3 pointInWorld, double clearance) const;
    SelfCollision::Nearest nearestParts(const std::vector<Mat4>& linkPosesInArm) const;

    double penetrationWithMarginMetres(const std::vector<double>& modelJoints) const;
    double surfacePenetrationWithMarginMetres(const std::vector<Mat4>& linkPosesInArm) const;
    double selfPenetrationWithMarginMetres(const std::vector<Mat4>& linkPosesInArm) const;
    std::function<double(const std::vector<Mat4>& linkPosesInArm)> selfPenetrationAsItIsNow() const;

    std::vector<Vec3> outlinePointsInWorld(const std::vector<double>& modelJoints) const;

    void ignoreContactsAlreadyIn(const std::vector<Mat4>& linkPosesInArm);

private:
    struct LinkOutline {
        int link;
        std::vector<Vec3> points;
    };

    double deepestIn(const Surfaces& surfaces, const std::vector<Mat4>& linkPosesInArm) const;
    double deepestInto(const Surfaces::DepthAt& depthAt, const std::vector<Mat4>& linkPosesInArm) const;
    const Surfaces* surfacesNow() const;

    const Arm& arm_;
    const SceneLayout& layout_;
    mutable SceneLayout surfacesAreOf_;
    mutable std::optional<Surfaces> surfaces_;
    std::vector<LinkOutline> outlines_;
    SelfCollision self_;
};
