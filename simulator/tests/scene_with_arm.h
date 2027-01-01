#pragma once

#include <string>
#include <vector>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "scene_layout.h"
#include "unit_testing.h"

// Layouts copied from it point into its arm and meshes: outliving it, they would read freed memory.
struct SceneWithArm {
    Arm arm;
    MeshFiles meshes;
    SceneLayout layout;

    explicit SceneWithArm(bool isAnchored) {
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, TEST_CALIBRATION, arm, error), error);
        CHECK_MSG(loadArmMeshes(arm, TEST_NORMALS, meshes, error), error);
        layout = startingLayout(makeRobotModel(arm.robot, meshes, modelJointsFor(arm, kFoldedPose)));
        layout.parts[0].isAnchored = isAnchored;
    }
    std::vector<double> joints(const Pose& degrees) const { return modelJointsFor(arm, poseFromDegrees(degrees)); }
};

inline SceneLayout onSmallSlab(SceneLayout layout) {
    const Vec3 kSlabMetres{0.52, 0.40, 0.03};
    Part &arm = layout.parts[0], &table = layout.parts[1];
    layout.floorZ += arm.upMetres - kSlabMetres.z;
    arm.upMetres = kSlabMetres.z;
    table.sizeMetres = kSlabMetres;
    table.xMetres = 0.09;
    return layout;
}
