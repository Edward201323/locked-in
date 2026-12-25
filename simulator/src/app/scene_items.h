#pragma once

#include <vector>

#include "../renderer.h"
#include "../scene.h"
#include "arm_collision.h"
#include "options.h"

constexpr double kTargetMarkerRadius = 0.011;

struct ArmPart {
    int link;
    int meshIndex;
    Mat4 linkFromMesh;
    Role role;
};

struct SceneItems {
    DrawItem platform;
    std::vector<DrawItem> objects;
    DrawItem targetMarker;
    std::vector<ArmPart> armParts;
};

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const ArmCollision& collision,
                          const std::vector<SceneObject>& objects, Renderer& renderer);

void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPoses,
                   std::vector<DrawItem>& drawItems);
