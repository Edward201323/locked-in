#pragma once

#include <string>
#include <vector>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "scene_layout.h"
#include "unit_testing.h"

// The scene that the program starts with, for tests of its physics. It has to outlive all that it is copied to.
struct SceneWithArm {
    Arm arm;
    MeshFiles meshes;
    SceneLayout layout;

    explicit SceneWithArm(bool isAnchored) {
        std::string error;
        CHECK_MSG(loadArm(TEST_URDF, TEST_JOINT_MAP, arm, error), error);
        CHECK_MSG(loadArmMeshes(arm, TEST_NORMALS, meshes, error), error);
        layout = startingLayout(makeRobotModel(arm.robot, meshes, modelJointsFor(arm, kFoldedPose)));
        layout.parts[0].isAnchored = isAnchored;
    }
    std::vector<double> joints(const Pose& degrees) const { return modelJointsFor(arm, poseFromDegrees(degrees)); }
};
