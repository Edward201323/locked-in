#pragma once

#include <map>
#include <optional>
#include <vector>

#include "../part_mesh.h"
#include "../renderer.h"
#include "../scene.h"
#include "../scene_layout.h"
#include "arm_collision.h"
#include "options.h"

constexpr double kTargetMarkerRadius = 0.011;

struct ArmPart {
    int link;
    int meshIndex;
    Mat4 linkFromMesh;
    Role role;
};

struct ItemOfPart {
    int partId;
    DrawItem item;
};

struct SceneItems {
    SceneLayout shown;
    std::vector<ItemOfPart> ownLookTable;  // The first table that is as it came and stands on the floor, or nothing.
    std::vector<ItemOfPart> parts;         // The other parts, but for the robot that follows the arm.
    DrawItem room;                         // The floor and the paper behind it. It has a size, but no triangles.
    std::map<PartMeshKey, MeshHandle> meshOfPart;

    std::vector<DrawItem> objects;
    DrawItem targetMarker;
    std::vector<ArmPart> armParts;
};

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const SceneLayout& layout,
                          const std::vector<SceneObject>& objects, Renderer& renderer);
void followLayout(const SceneLayout& layout, MeshList& meshes, SceneItems& items);

// Link poses are in the world here.
void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPoses,
                   std::vector<DrawItem>& drawItems);

struct Ray {
    Vec3 from, direction;
};
struct PartUnderRay {
    int partId;
    Vec3 at;
};
std::optional<PartUnderRay> partUnderRay(const Ray& ray, const SceneItems& sceneItems,
                                         const std::vector<Mat4>& linkPoses, const MeshList& meshes);
