#pragma once

#include <map>
#include <optional>
#include <vector>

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

// Parts with the same key share a mesh. A box or a cylinder is made anew for each size, so that its bevels stay as they are.
struct PartMeshKey {
    PartShape shape;
    double width, depth, height;
    const ReadyMesh* stl;
};
bool operator<(const PartMeshKey& a, const PartMeshKey& b);

struct SceneItems {
    SceneLayout shown;
    DrawItem platform;
    std::vector<DrawItem> objects;
    std::vector<DrawItem> parts;  // As in the layout.
    std::map<PartMeshKey, MeshHandle> meshOfPart;
    DrawItem targetMarker;
    std::vector<ArmPart> armParts;
};

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const ArmCollision& collision,
                          const SceneLayout& layout, const std::vector<SceneObject>& objects, Renderer& renderer);
void followLayout(const SceneLayout& layout, double tableTopZ, MeshList& meshes, SceneItems& items);

void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPoses,
                   std::vector<DrawItem>& drawItems);

struct Ray {
    Vec3 from, direction;
};
struct PartUnderRay {
    int partId;
    Vec3 at;
};
// Nothing if the ray meets the arm or the table first.
std::optional<PartUnderRay> partUnderRay(const Ray& ray, const SceneItems& sceneItems,
                                         const std::vector<Mat4>& linkPoses, const MeshList& meshes);
