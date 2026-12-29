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
    Mat4 asPlaced;     // Where it is in the room without physics.
    int armPart = -1;  // Of a robot, which of its parts this is.
    PieceOfPart piece = PieceOfPart::Main;
    int light = 0;
};

struct SceneItems {
    SceneLayout shown;
    PartPlaces moved;         // Where physics has taken the parts that can move, while it is on.
    OpenedPlaces opened;      // And the lids, doors and drawers, also of parts that are anchored.
    RobotJoints robotJoints;  // How it has the robots stand that don't follow the arm.
    std::vector<ItemOfPart> groundTable;  // The top of the first table that stands on the floor, or nothing.
    std::vector<ItemOfPart> parts;        // The other parts, but for the robot that follows the arm, and the stand of that table.
    DrawItem room;                        // The floor and the paper behind it. It has a size, but no triangles.
    std::map<PartMeshKey, MeshHandle> meshOfPart;

    std::vector<DrawItem> objects;
    DrawItem targetMarker;
    std::vector<ArmPart> armParts;
};

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const SceneLayout& layout,
                          const std::vector<SceneObject>& objects, Renderer& renderer);
void followLayout(const SceneLayout& layout, const ScenePhysics& physics, MeshList& meshes, SceneItems& items);

// The axes and the middle of a part in the room, as it is on screen.
Mat4 placeOf(const Part& part, const SceneItems& items);
Opened openedOf(const Part& part, const SceneItems& items);  // Its lid, door or drawer.

// Link poses are in the world here, and only there if the scene has the arm.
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
