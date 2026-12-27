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

// The tables of a scene and its floor, as the arm that stands in it meets them. The other parts do not stop it.
class Surfaces {
public:
    Surfaces(const Part& arm, const SceneLayout& layout);

    // Of a point in the arm's frame. Minus how far it is from them if it is outside.
    double depthAt(Vec3 point) const;
    // One can reach under a table that is open below, but what went into its top from above is as deep as it is far below
    // the surface, also where it comes out again underneath. So these are the same with each table filled down to the floor
    // that the arm stands on and that is in the arm somewhere, which `isInTop` tells of each.
    using DepthAt = std::function<double(Vec3)>;
    using IsInTop = std::function<bool(const DepthAt&)>;
    Surfaces withEnteredTablesFilled(const IsInTop& isInTop) const;
    bool canFillTables() const;
    // The nearest point in the arm's frame that is so far away from them, or almost.
    Vec3 pushedOut(Vec3 point, double clearance) const;
    const Mat4& worldFromArm() const { return worldFromArm_; }

private:
    struct TableNearArm {
        Mat4 tableFromArm;
        Vec3 size;
        TableForm form;
        bool isBelowArm;      // It stands on the floor, and its top is no higher than the arm's foot.
        bool reachesToFloor;  // Then nothing can be under it.
    };
    double depthInTable(const TableNearArm& table, Vec3 point) const;

    std::vector<TableNearArm> tables_;
    Mat4 worldFromArm_;
    double floorZ_;
};

// Link poses are in the arm's own frame, as forwardKinematics gives them. In a scene without the arm nobody knows where the real one stands among
// the tables, so nothing is measured to them, and with a margin every pose is as deep as can be: none is safe.
class ArmCollision {
public:
    ArmCollision(const Arm& arm, const MeshFiles& meshFiles, const SceneLayout& layout);

    std::optional<Mat4> worldFromArm() const;
    const SceneLayout& layout() const { return layout_; }

    std::optional<double> surfacePenetrationMetres(const std::vector<Mat4>& linkPoses) const;
    bool wouldHitArm(const SceneLayout& layout, const std::vector<double>& modelJoints) const;
    // In the world, and so is what it gives.
    Vec3 pushedOutOfSurfaces(Vec3 point, double clearance) const;
    SelfCollision::Nearest nearestParts(const std::vector<Mat4>& linkPoses) const;

    double penetrationWithMarginMetres(const std::vector<double>& modelJoints) const;
    double surfacePenetrationWithMarginMetres(const std::vector<Mat4>& linkPoses) const;
    double selfPenetrationWithMarginMetres(const std::vector<Mat4>& linkPoses) const;

    // In the world.
    std::vector<Vec3> outlinePoints(const std::vector<double>& modelJoints) const;

    void ignoreContactsAlreadyIn(const std::vector<Mat4>& linkPoses);

private:
    struct LinkOutline {
        int link;
        std::vector<Vec3> points;
    };

    double deepestIn(const Surfaces& surfaces, const std::vector<Mat4>& linkPoses) const;
    double deepestInto(const Surfaces::DepthAt& depthAt, const std::vector<Mat4>& linkPoses) const;
    const Surfaces* surfacesNow() const;

    const Arm& arm_;
    const SceneLayout& layout_;
    mutable SceneLayout surfacesAreOf_;
    mutable std::optional<Surfaces> surfaces_;
    std::vector<LinkOutline> outlines_;
    SelfCollision self_;
};
