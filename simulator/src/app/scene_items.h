#pragma once

#include <map>
#include <memory>
#include <optional>
#include <vector>

#include "../arm_cables.h"
#include "../part_mesh.h"
#include "../renderer.h"
#include "../scene.h"
#include "../scene_layout.h"
#include "arm_collision.h"
#include "options.h"
#include "scene_physics.h"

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
    Mat4 partFromMesh;
    Mat4 roomFromMeshAsPlaced;
    int indexInArmParts = -1;
    PieceOfPart piece = PieceOfPart::Main;
    int light = 0;
};

struct SceneItems {
    SceneLayout shown;
    PartPlaces moved;
    OpenedPlaces opened;
    RobotJoints robotJoints;
    std::vector<ItemOfPart> groundTableTop;
    std::vector<ItemOfPart> parts;
    DrawItem room;
    std::map<PartMeshKey, MeshHandle> meshOfPart;

    std::vector<DrawItem> objects;
    DrawItem targetMarker;
    std::vector<ArmPart> armParts;
    std::shared_ptr<const ArmCables> cables;
    MeshHandle cablePiece;
};

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const SceneLayout& layout,
                          const std::vector<SceneObject>& objects, Renderer& renderer);
void followLayout(const SceneLayout& layout, const ScenePhysics& physics, MeshList& meshes, SceneItems& items);

Mat4 placeOf(const Part& part, const SceneItems& items);
Opened openedOf(const Part& part, const SceneItems& items);

void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPosesInRoom,
                   std::vector<DrawItem>& drawItems);

struct Ray {
    Vec3 from, direction;
};
struct PartUnderRay {
    int partId;
    Vec3 at;
};
std::optional<PartUnderRay> partUnderRay(const Ray& ray, const SceneItems& sceneItems,
                                         const std::vector<Mat4>& linkPosesInRoom, const MeshList& meshes,
                                         const std::vector<int>& seenThrough = {});
