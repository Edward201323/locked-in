#include "scene_items.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <string>
#include <utility>

#include "../moving_piece.h"
#include "../part_looks.h"
#include "../shapes.h"

namespace {

const double kNothingMet = std::numeric_limits<double>::infinity();

DrawItem makeBox(double x, double y, double surfaceHeight, Renderer& renderer) {
    const double size = 0.04;
    const double bevel = 0.001;
    const double top = surfaceHeight + size;
    DrawItem box;
    box.role = Role::Object;
    box.meshIndex = renderer.addMesh(makeSlab({size, size, size, 2 * bevel, bevel}));
    box.model = translation({x, y, top});
    box.material = {{0.75, 0.13, 0.10}, 0.45, 0};
    return box;
}

DrawItem makeBall(double x, double y, double surfaceHeight, Renderer& renderer) {
    const double radius = 0.02;
    DrawItem ball;
    ball.role = Role::Object;
    ball.meshIndex = renderer.addMesh(makeSphere(radius, 64));
    ball.model = translation({x, y, surfaceHeight + radius});
    ball.material = {{0.80, 0.79, 0.77}, 0.12, 1};
    return ball;
}

bool isOnFloor(const Part& part) {
    const double kOnFloorMetres = 0.0001;
    return isTurnedOnlyAboutZ(part) && part.upMetres < kOnFloorMetres;
}

// Only one table can be what all stands on, with the finest light and the mirror image of the arm, and only while it stays level.
const Part* groundTableOf(const SceneLayout& layout, const PartPlaces& moved) {
    const auto found = std::find_if(layout.parts.begin(), layout.parts.end(), [&](const Part& part) {
        return part.shape == PartShape::Table && canBeDrawnAsGround(part) && isOnFloor(part) && !moved.count(part.id);
    });
    return found != layout.parts.end() ? &*found : nullptr;
}

ItemOfPart makeGroundTable(const Part& table, double floorZ, MeshList& meshes, const ItemOfPart* before) {
    const TableForm form = tableFormOf(table.sizeMetres);
    const auto isLinoleum = [](const DrawItem& item) { return item.material.pattern == Pattern::Linoleum; };
    ItemOfPart top;
    top.partId = table.id;
    top.partFromMesh = translation(form.top.middle);
    top.item.role = Role::Platform;
    top.item.model = top.asPlaced = worldFromPart(table, floorZ) * top.partFromMesh;
    top.item.material = materialOfGround(table);
    // The styles round the edges of a board more than those of linoleum, and one that is open below also has an underside.
    const bool isSameMesh = before && isLinoleum(before->item) == isLinoleum(top.item) &&
                            length(transformPoint(before->partFromMesh, {}) - form.top.middle) == 0 &&
                            length(meshes[before->item.meshIndex].high - form.top.size * 0.5) == 0;
    top.item.handleIfAny = isSameMesh ? before->item.handleIfAny : meshes.addWhileUsed(makeMeshFor(meshKeyOf(table)));
    top.item.meshIndex = *top.item.handleIfAny;
    return top;
}

std::vector<PartLook> standOf(const Part& table) {
    std::vector<PartLook> looks = looksOf(table);
    looks.erase(std::remove_if(looks.begin(), looks.end(), [](const PartLook& look) { return look.mesh.piece != PieceOfPart::Stand; }),
                looks.end());
    return looks;
}

void showRobot(const Part& part, double floorZ, const std::vector<ArmPart>& pieces, std::vector<ItemOfPart>& items) {
    const std::vector<Mat4> links = part.robot->linkPoses(part.joints);
    const Mat4 place = worldFromPart(part, floorZ);
    const std::optional<Vec3> paint = paintOfPrintedPieces(part);
    for (size_t i = 0; i < pieces.size(); ++i) {
        const ArmPart& piece = pieces[i];
        const Mat4 partFromMesh = links[piece.link] * piece.linkFromMesh, asPlaced = place * partFromMesh;
        items.push_back({part.id, {piece.meshIndex, asPlaced, {}, piece.role, nullptr, 0, paint}, partFromMesh, asPlaced, static_cast<int>(i)});
    }
}

// As they were placed.
void showParts(const SceneLayout& layout, const PartPlaces& moved, MeshList& meshes, SceneItems& items) {
    const std::map<PartMeshKey, MeshHandle> before = std::exchange(items.meshOfPart, {});
    const std::vector<ItemOfPart> itemsBefore = std::exchange(items.parts, {});
    const Part* const groundTable = groundTableOf(layout, moved);
    const Part* const groundTableBefore = groundTableOf(items.shown, items.moved);
    const auto meshOf = [&](const PartMeshKey& key, const Part& part) {
        MeshHandle& mesh = items.meshOfPart[key];
        if (mesh) return mesh;
        const auto known = before.find(key);
        if (known != before.end()) return mesh = known->second;
        return mesh = meshes.addWhileUsed(part.stl ? part.stl : makeReady(makeMeshFor(key)));
    };
    for (const Part& part : layout.parts) {
        if (part.followsArm) continue;
        const bool isGround = &part == groundTable;
        const std::vector<PartLook> looks = part.robot ? std::vector<PartLook>{} : isGround ? standOf(part) : looksOf(part);
        for (const PartLook& look : looks) meshOf(look.mesh, part);
        const Part* const partBefore = items.shown.find(part.id);
        const bool wasMoved = items.moved.count(part.id) || items.opened.count(part.id) || items.robotJoints.count(part.id);
        const bool isAsBefore = partBefore && *partBefore == part && items.shown.floorZ == layout.floorZ &&
                                (partBefore == groundTableBefore) == isGround && !wasMoved;
        if (isAsBefore) {
            std::copy_if(itemsBefore.begin(), itemsBefore.end(), std::back_inserter(items.parts),
                         [&](const ItemOfPart& known) { return known.partId == part.id; });
            continue;
        }
        if (part.robot) {
            showRobot(part, layout.floorZ, items.armParts, items.parts);
            continue;
        }
        const Mat4 place = worldFromPart(part, layout.floorZ);
        int lights = 0;
        for (const PartLook& look : looks) {
            const MeshHandle mesh = meshOf(look.mesh, part);
            const Mat4 asPlaced = place * look.partFromMesh;
            items.parts.push_back(
                {part.id, {*mesh, asPlaced, look.material, isGround ? Role::TableStand : Role::Object, mesh}, look.partFromMesh, asPlaced, -1, look.mesh.piece,
                 look.mesh.piece == PieceOfPart::Light ? lights++ : 0});
        }
    }
}

double farthestCorner(Vec3 centre, const Mat4& model, const Mesh& mesh) {
    double farthest = 0;
    for (const double x : {mesh.low.x, mesh.high.x}) {
        for (const double y : {mesh.low.y, mesh.high.y}) {
            for (const double z : {mesh.low.z, mesh.high.z}) {
                const Vec3 corner = transformPoint(model, {x, y, z}) - centre;
                farthest = std::max(farthest, std::hypot(corner.x, corner.y));
            }
        }
    }
    return farthest;
}

double farthestAsPlaced(Vec3 centre, const std::vector<ItemOfPart>& items, const MeshList& meshes) {
    double farthest = 0;
    for (const ItemOfPart& thing : items) {
        farthest = std::max(farthest, farthestCorner(centre, thing.asPlaced, meshes[thing.item.meshIndex]));
    }
    return farthest;
}

double farthestMoved(Vec3 centre, const SceneItems& items, const MeshList& meshes) {
    double farthest = 0;
    for (const ItemOfPart& thing : items.parts) {
        if (!items.moved.count(thing.partId) && !items.opened.count(thing.partId)) continue;
        farthest = std::max(farthest, farthestCorner(centre, thing.item.model, meshes[thing.item.meshIndex]));
    }
    return farthest;
}

// The flat part of the paper reaches a little further than this. It does not move with the table. Around what is placed
// it gets bigger in steps, as all of it is lit anew then. The bigger it is, the darker it looks, so behind what physics
// moves it grows evenly, and no more once that is far away.
DrawItem makeRoom(const SceneLayout& layout, const SceneItems& items, MeshList& meshes, const DrawItem* before) {
    const Vec3 kCentre{0.09, 0, 0};
    const Vec3 kUsualHalf{0.26, 0.20, 0};
    const double kUsuallyAllWithinMetres = 0.7;
    const double kStepMetres = 0.25;
    const double kFarthestMovedMetres = 2;
    const double kArmReachesMetres = 0.45;
    const Part* const arm = layout.arm();
    const auto armReaches = [&](const Mat4& place) {
        return std::hypot(place.at(0, 3) - kCentre.x, place.at(1, 3) - kCentre.y) + kArmReachesMetres;
    };
    const double placed = std::max({farthestAsPlaced(kCentre, items.groundTable, meshes),
                                    farthestAsPlaced(kCentre, items.parts, meshes),
                                    arm ? armReaches(worldFromPart(*arm, layout.floorZ)) : 0});
    const double aroundPlaced =
        placed <= kUsuallyAllWithinMetres ? kUsuallyAllWithinMetres : std::ceil(placed / kStepMetres) * kStepMetres;
    const double movedArm = arm && items.moved.count(arm->id) ? armReaches(items.moved.at(arm->id)) : 0;
    const double moved =
        std::min(std::max(farthestMoved(kCentre, items, meshes), movedArm), kFarthestMovedMetres);
    const double all = std::max(aroundPlaced, moved);
    const double halfOfSquare = all / std::sqrt(2.0);
    const Vec3 half = all <= kUsuallyAllWithinMetres ? kUsualHalf : Vec3{halfOfSquare, halfOfSquare, 0};
    const Part* const table = groundTableOf(layout, items.moved);
    Mesh sizeOnly;
    sizeOnly.low = kCentre - half + Vec3{0, 0, layout.floorZ};
    sizeOnly.high = kCentre + half + Vec3{0, 0, layout.floorZ + (table ? table->upMetres + table->sizeMetres.z : 0)};
    if (before) {
        const Mesh& known = meshes[before->meshIndex];
        if (length(known.low - sizeOnly.low) == 0 && length(known.high - sizeOnly.high) == 0) return *before;
    }
    DrawItem room;
    room.role = Role::Platform;
    room.handleIfAny = meshes.addWhileUsed(std::move(sizeOnly));
    room.meshIndex = *room.handleIfAny;
    return room;
}

// Takes the parts that physics moves to where it has them.
void moveParts(const ScenePhysics& physics, MeshList& meshes, SceneItems& items) {
    std::map<int, std::vector<Mat4>> linksOfRobot;
    for (const auto& [id, joints] : physics.robotJoints()) linksOfRobot[id] = items.shown.find(id)->robot->linkPoses(joints);
    items.moved = physics.moved();
    items.opened = physics.opened();
    items.robotJoints = physics.robotJoints();
    for (ItemOfPart& thing : items.parts) {
        const auto opened = items.opened.find(thing.partId);
        const bool goesWithWhatMoves = thing.piece == PieceOfPart::Moving || thing.piece == PieceOfPart::Pointer;
        if (goesWithWhatMoves && opened != items.opened.end()) {
            thing.item.model = opened->second.place;
            continue;
        }
        if (thing.piece == PieceOfPart::Light && opened != items.opened.end()) {
            thing.item.material = materialOfLight(*items.shown.find(thing.partId), thing.light, opened->second.share);
        }
        const auto links = linksOfRobot.find(thing.partId);
        if (links == linksOfRobot.end() && !items.moved.count(thing.partId)) continue;
        if (links != linksOfRobot.end()) {
            const ArmPart& piece = items.armParts[thing.armPart];
            thing.partFromMesh = links->second[piece.link] * piece.linkFromMesh;
        }
        thing.item.model = placeOf(*items.shown.find(thing.partId), items) * thing.partFromMesh;
    }
    items.room = makeRoom(items.shown, items, meshes, items.room.handleIfAny ? &items.room : nullptr);
}

void showLayout(const SceneLayout& layout, const ScenePhysics& physics, MeshList& meshes, SceneItems& items) {
    showParts(layout, physics.moved(), meshes, items);
    const std::vector<ItemOfPart> tableBefore = std::exchange(items.groundTable, {});
    if (const Part* const table = groundTableOf(layout, physics.moved())) {
        const ItemOfPart* const before = tableBefore.empty() ? nullptr : &tableBefore[0];
        items.groundTable = {makeGroundTable(*table, layout.floorZ, meshes, before)};
    }
    items.shown = layout;
    moveParts(physics, meshes, items);
}

template <typename OfPart>
bool haveSameParts(const std::map<int, OfPart>& a, const std::map<int, OfPart>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                      [](const auto& one, const auto& other) { return one.first == other.first; });
}

bool rayMeetsBox(Vec3 from, Vec3 direction, Vec3 low, Vec3 high) {
    double enters = 0;
    double leaves = kNothingMet;
    const double from3[3] = {from.x, from.y, from.z};
    const double direction3[3] = {direction.x, direction.y, direction.z};
    const double low3[3] = {low.x, low.y, low.z};
    const double high3[3] = {high.x, high.y, high.z};
    for (int axis = 0; axis < 3; ++axis) {
        if (direction3[axis] == 0) {
            if (from3[axis] < low3[axis] || from3[axis] > high3[axis]) return false;
            continue;
        }
        const double a = (low3[axis] - from3[axis]) / direction3[axis];
        const double b = (high3[axis] - from3[axis]) / direction3[axis];
        enters = std::max(enters, std::min(a, b));
        leaves = std::min(leaves, std::max(a, b));
    }
    return enters <= leaves;
}

double distanceToTriangle(Vec3 from, Vec3 direction, const float* vertices) {
    const auto corner = [&](int i) {
        const float* const at = vertices + i * kFloatsPerVertex;
        return Vec3{at[0], at[1], at[2]};
    };
    const Vec3 a = corner(0);
    const Vec3 alongAb = corner(1) - a;
    const Vec3 alongAc = corner(2) - a;
    const Vec3 p = cross(direction, alongAc);
    const double determinant = dot(alongAb, p);
    if (determinant == 0) return kNothingMet;
    const Vec3 fromA = from - a;
    const double u = dot(fromA, p) / determinant;
    if (u < 0 || u > 1) return kNothingMet;
    const Vec3 q = cross(fromA, alongAb);
    const double v = dot(direction, q) / determinant;
    if (v < 0 || u + v > 1) return kNothingMet;
    const double distance = dot(alongAc, q) / determinant;
    return distance > 0 ? distance : kNothingMet;
}

// In lengths of the ray's direction, which the model matrix leaves as they are.
double distanceTo(const Mat4& model, const Mesh& mesh, const Ray& ray) {
    const Mat4 meshFromWorld = inverse(model);
    const Vec3 from = transformPoint(meshFromWorld, ray.from);
    const Vec3 direction = transformPoint(meshFromWorld, ray.from + ray.direction) - from;
    double nearest = kNothingMet;
    if (!rayMeetsBox(from, direction, mesh.low, mesh.high)) return nearest;
    for (size_t v = 0; v < mesh.vertices.size(); v += kFloatsPerTriangle) {
        nearest = std::min(nearest, distanceToTriangle(from, direction, &mesh.vertices[v]));
    }
    return nearest;
}

}

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const SceneLayout& layout,
                          const std::vector<SceneObject>& objects, Renderer& renderer) {
    SceneItems items;
    std::map<std::string, int> meshOfFile;
    for (const auto& [path, mesh] : meshFiles) meshOfFile[path] = renderer.addMesh(mesh);
    for (size_t link = 0; link < arm.robot.links.size(); ++link) {
        for (const Visual& visual : arm.robot.links[link].visuals) {
            const Role role = visual.material == "sts3215" ? Role::Servo : Role::Printed;
            items.armParts.push_back({static_cast<int>(link), meshOfFile[visual.meshPath], visual.linkFromMesh, role});
        }
    }
    showLayout(layout, {}, renderer.meshes(), items);

    for (const SceneObject& object : objects) {
        const double surfaceHeight = layout.floorZ + groundUpAt(layout, object.xMetres, object.yMetres);
        const bool isBox = object.kind == ObjectKind::Box;
        items.objects.push_back(isBox ? makeBox(object.xMetres, object.yMetres, surfaceHeight, renderer)
                                      : makeBall(object.xMetres, object.yMetres, surfaceHeight, renderer));
    }

    items.targetMarker.meshIndex = renderer.addMesh(makeSphere(kTargetMarkerRadius));
    items.targetMarker.material.roughness = 0.35;
    items.targetMarker.role = Role::Marker;
    return items;
}

void followLayout(const SceneLayout& layout, const ScenePhysics& physics, MeshList& meshes, SceneItems& items) {
    const bool showsTheSame = items.shown == layout && haveSameParts(items.moved, physics.moved()) &&
                              haveSameParts(items.opened, physics.opened()) &&
                              haveSameParts(items.robotJoints, physics.robotJoints());
    const bool someAreMoved = !physics.moved().empty() || !physics.opened().empty() || !physics.robotJoints().empty();
    if (!showsTheSame) {
        showLayout(layout, physics, meshes, items);
    } else if (someAreMoved) {
        moveParts(physics, meshes, items);
    }
}

Mat4 placeOf(const Part& part, const SceneItems& items) {
    const auto place = items.moved.find(part.id);
    return place != items.moved.end() ? place->second : worldFromPart(part, items.shown.floorZ);
}

Opened openedOf(const Part& part, const SceneItems& items) {
    const auto opened = items.opened.find(part.id);
    if (opened != items.opened.end()) return opened->second;
    return {placeOf(part, items) * physics::matrixOf(movingPoseOf(part)), part.opening.share};
}

void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPoses,
                   std::vector<DrawItem>& drawItems) {
    drawItems.clear();
    const auto addPart = [&](const ItemOfPart& thing) {
        drawItems.push_back(thing.item);
        drawItems.back().partId = thing.partId;
    };
    for (const ItemOfPart& table : sceneItems.groundTable) addPart(table);
    drawItems.insert(drawItems.end(), sceneItems.objects.begin(), sceneItems.objects.end());
    for (const ItemOfPart& thing : sceneItems.parts) addPart(thing);
    if (showTargetMarker) drawItems.push_back(sceneItems.targetMarker);
    if (const Part* const arm = sceneItems.shown.arm()) {
        const std::optional<Vec3> paint = paintOfPrintedPieces(*arm);
        for (const ArmPart& part : sceneItems.armParts) {
            drawItems.push_back({part.meshIndex, linkPoses[part.link] * part.linkFromMesh, {}, part.role, nullptr, 0, paint});
        }
    }
    drawItems.push_back(sceneItems.room);  // Last: the tracer takes the room from the last one.
}

std::optional<PartUnderRay> partUnderRay(const Ray& ray, const SceneItems& sceneItems,
                                         const std::vector<Mat4>& linkPoses, const MeshList& meshes) {
    double nearest = kNothingMet;
    int found = 0;
    const auto look = [&](int partId, const Mat4& model, int meshIndex) {
        const double distance = distanceTo(model, meshes[meshIndex], ray);
        if (distance >= nearest) return;
        nearest = distance;
        found = partId;
    };
    if (const Part* const arm = sceneItems.shown.arm()) {
        for (const ArmPart& part : sceneItems.armParts) {
            look(arm->id, linkPoses[part.link] * part.linkFromMesh, part.meshIndex);
        }
    }
    for (const std::vector<ItemOfPart>* const items : {&sceneItems.groundTable, &sceneItems.parts}) {
        for (const ItemOfPart& thing : *items) look(thing.partId, thing.item.model, thing.item.meshIndex);
    }
    if (nearest == kNothingMet) return std::nullopt;
    return PartUnderRay{found, ray.from + ray.direction * nearest};
}
