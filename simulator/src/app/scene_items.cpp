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

bool standsLevelOnFloor(const Part& part) {
    const double kOnFloorMetres = 0.0001;
    return isTurnedOnlyAboutZ(part) && part.upMetres < kOnFloorMetres;
}

const Part* firstLevelTableOnFloor(const SceneLayout& layout, const PartPlaces& moved) {
    const auto found = std::find_if(layout.parts.begin(), layout.parts.end(), [&](const Part& part) {
        return part.shape == PartShape::Table && canBeDrawnAsGround(part) && standsLevelOnFloor(part) && !moved.count(part.id);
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
    top.item.model = top.roomFromMeshAsPlaced = worldFromPart(table, floorZ) * top.partFromMesh;
    top.item.material = materialOfGround(table);
    const auto hasSameRoundedEdges = [&] { return isLinoleum(before->item) == isLinoleum(top.item); };
    const auto isSameOpenBelow = [&] { return length(transformPoint(before->partFromMesh, {}) - form.top.middle) == 0; };
    const auto hasSameSize = [&] { return length(meshes[before->item.meshIndex].high - form.top.size * 0.5) == 0; };
    const bool isSameMesh = before && hasSameRoundedEdges() && isSameOpenBelow() && hasSameSize();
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

void showPartsAsPlaced(const SceneLayout& layout, const PartPlaces& moved, MeshList& meshes, SceneItems& items) {
    const std::map<PartMeshKey, MeshHandle> before = std::exchange(items.meshOfPart, {});
    const std::vector<ItemOfPart> itemsBefore = std::exchange(items.parts, {});
    const Part* const groundTableTop = firstLevelTableOnFloor(layout, moved);
    const Part* const groundTableBefore = firstLevelTableOnFloor(items.shown, items.moved);
    const auto meshOf = [&](const PartMeshKey& key, const Part& part) {
        MeshHandle& mesh = items.meshOfPart[key];
        if (mesh) return mesh;
        const auto known = before.find(key);
        if (known != before.end()) return mesh = known->second;
        return mesh = meshes.addWhileUsed(part.stl ? part.stl : makeReady(makeMeshFor(key)));
    };
    for (const Part& part : layout.parts) {
        if (part.followsArm) continue;
        const bool isGround = &part == groundTableTop;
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
        farthest = std::max(farthest, farthestCorner(centre, thing.roomFromMeshAsPlaced, meshes[thing.item.meshIndex]));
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

DrawItem makeRoom(const SceneLayout& layout, const SceneItems& items, MeshList& meshes, const DrawItem* before) {
    const Vec3 kCentre{0.09, 0, 0};
    const Vec3 kUsualHalf{0.26, 0.20, 0};
    const double kUsuallyAllWithinMetres = 0.7;
    const double kRelightStepMetres = 0.25;
    const double kFarthestMovedMetres = 2;
    const double kArmReachesMetres = 0.45;
    const Part* const arm = layout.arm();
    const auto armReaches = [&](const Mat4& place) {
        return std::hypot(place.at(0, 3) - kCentre.x, place.at(1, 3) - kCentre.y) + kArmReachesMetres;
    };
    const double placed = std::max({farthestAsPlaced(kCentre, items.groundTableTop, meshes),
                                    farthestAsPlaced(kCentre, items.parts, meshes),
                                    arm ? armReaches(worldFromPart(*arm, layout.floorZ)) : 0});
    const double aroundPlacedInSteps =
        placed <= kUsuallyAllWithinMetres ? kUsuallyAllWithinMetres : std::ceil(placed / kRelightStepMetres) * kRelightStepMetres;
    const double movedArm = arm && items.moved.count(arm->id) ? armReaches(items.moved.at(arm->id)) : 0;
    const double moved =
        std::min(std::max(farthestMoved(kCentre, items, meshes), movedArm), kFarthestMovedMetres);
    const double all = std::max(aroundPlacedInSteps, moved);
    const double halfOfSquare = all / std::sqrt(2.0);
    const Vec3 half = all <= kUsuallyAllWithinMetres ? kUsualHalf : Vec3{halfOfSquare, halfOfSquare, 0};
    const Part* const table = firstLevelTableOnFloor(layout, items.moved);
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

void movePartsToWherePhysicsHasThem(const ScenePhysics& physics, MeshList& meshes, SceneItems& items) {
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
            const ArmPart& piece = items.armParts[thing.indexInArmParts];
            thing.partFromMesh = links->second[piece.link] * piece.linkFromMesh;
        }
        thing.item.model = placeOf(*items.shown.find(thing.partId), items) * thing.partFromMesh;
    }
    items.room = makeRoom(items.shown, items, meshes, items.room.handleIfAny ? &items.room : nullptr);
}

void showLayout(const SceneLayout& layout, const ScenePhysics& physics, MeshList& meshes, SceneItems& items) {
    showPartsAsPlaced(layout, physics.moved(), meshes, items);
    const std::vector<ItemOfPart> tableBefore = std::exchange(items.groundTableTop, {});
    if (const Part* const table = firstLevelTableOnFloor(layout, physics.moved())) {
        const ItemOfPart* const before = tableBefore.empty() ? nullptr : &tableBefore[0];
        items.groundTableTop = {makeGroundTable(*table, layout.floorZ, meshes, before)};
    }
    items.shown = layout;
    const bool someHaveCables = std::any_of(layout.parts.begin(), layout.parts.end(), [](const Part& part) { return part.hasCables; });
    if (!someHaveCables) items.cablePiece = nullptr;
    if (someHaveCables && !items.cablePiece) items.cablePiece = meshes.addWhileUsed(makeCablePiece());
    movePartsToWherePhysicsHasThem(physics, meshes, items);
}

template <typename OfPart>
bool haveSameParts(const std::map<int, OfPart>& a, const std::map<int, OfPart>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                      [](const auto& one, const auto& other) { return one.first == other.first; });
}

ServoPlaces servosOf(const Part& robot, const SceneItems& items, const std::vector<Mat4>& linkPosesInRoom) {
    ServoPlaces places;
    size_t found = 0;
    const auto add = [&](Role role, const Mat4& place) {
        if (role == Role::Servo && found < places.size()) places[found++] = place;
    };
    if (robot.followsArm) {
        for (const ArmPart& part : items.armParts) add(part.role, linkPosesInRoom[part.link] * part.linkFromMesh);
        return places;
    }
    for (const ItemOfPart& thing : items.parts) {
        if (thing.partId == robot.id) add(thing.item.role, thing.item.model);
    }
    return places;
}

// With an id of their own, or switching cables on makes the moving view forget the light on all it follows under the same id.
int idOfCablesOf(const Part& robot) { return -1 - robot.id; }

void addCablesOf(const Part& robot, const SceneItems& items, const std::vector<Mat4>& linkPosesInRoom, std::vector<DrawItem>& drawItems) {
    for (const Mat4& piece : items.cables->roomFromPieces(servosOf(robot, items, linkPosesInRoom))) {
        drawItems.push_back({*items.cablePiece, piece, materialOfCable(), Role::Object, items.cablePiece, idOfCablesOf(robot)});
    }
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

double distanceInRayLengths(const Mat4& model, const Mesh& mesh, const Ray& ray) {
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

    items.cables = arm.cables;
    items.targetMarker.meshIndex = renderer.addMesh(makeSphere(kTargetMarkerRadius));
    items.targetMarker.material.roughness = 0.35;
    items.targetMarker.role = Role::Marker;
    return items;
}

void showDrawings(const ScenePhysics& physics, SceneItems& items) {
    for (ItemOfPart& thing : items.parts) {
        if (thing.piece == PieceOfPart::Sheets) thing.item.material.drawn = physics.pictureOf(thing.partId);
    }
}

void followLayout(const SceneLayout& layout, const ScenePhysics& physics, MeshList& meshes, SceneItems& items) {
    const bool showsTheSame = items.shown == layout && haveSameParts(items.moved, physics.moved()) &&
                              haveSameParts(items.opened, physics.opened()) &&
                              haveSameParts(items.robotJoints, physics.robotJoints());
    const bool someAreMoved = !physics.moved().empty() || !physics.opened().empty() || !physics.robotJoints().empty();
    if (!showsTheSame) {
        showLayout(layout, physics, meshes, items);
    } else if (someAreMoved) {
        movePartsToWherePhysicsHasThem(physics, meshes, items);
    }
    showDrawings(physics, items);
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

void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPosesInRoom,
                   std::vector<DrawItem>& drawItems) {
    drawItems.clear();
    const auto addPart = [&](const ItemOfPart& thing) {
        drawItems.push_back(thing.item);
        drawItems.back().partId = thing.partId;
    };
    for (const ItemOfPart& table : sceneItems.groundTableTop) addPart(table);
    drawItems.insert(drawItems.end(), sceneItems.objects.begin(), sceneItems.objects.end());
    for (const ItemOfPart& thing : sceneItems.parts) addPart(thing);
    if (showTargetMarker) drawItems.push_back(sceneItems.targetMarker);
    if (const Part* const arm = sceneItems.shown.arm()) {
        const std::optional<Vec3> paint = paintOfPrintedPieces(*arm);
        for (const ArmPart& part : sceneItems.armParts) {
            drawItems.push_back({part.meshIndex, linkPosesInRoom[part.link] * part.linkFromMesh, {}, part.role, nullptr, 0, paint});
        }
    }
    for (const Part& part : sceneItems.shown.parts) {
        if (part.hasCables && sceneItems.cables) addCablesOf(part, sceneItems, linkPosesInRoom, drawItems);
    }
    drawItems.push_back(sceneItems.room);  // Stays last: the tracer and SeeThrough take the last item for the room.
}

std::optional<PartUnderRay> partUnderRay(const Ray& ray, const SceneItems& sceneItems,
                                         const std::vector<Mat4>& linkPosesInRoom, const MeshList& meshes,
                                         const std::vector<int>& seenThrough) {
    double nearest = kNothingMet;
    int found = 0;
    const auto look = [&](int partId, const Mat4& model, int meshIndex) {
        if (std::find(seenThrough.begin(), seenThrough.end(), partId) != seenThrough.end()) return;
        const double distance = distanceInRayLengths(model, meshes[meshIndex], ray);
        if (distance >= nearest) return;
        nearest = distance;
        found = partId;
    };
    if (const Part* const arm = sceneItems.shown.arm()) {
        for (const ArmPart& part : sceneItems.armParts) {
            look(arm->id, linkPosesInRoom[part.link] * part.linkFromMesh, part.meshIndex);
        }
    }
    for (const std::vector<ItemOfPart>* const items : {&sceneItems.groundTableTop, &sceneItems.parts}) {
        for (const ItemOfPart& thing : *items) look(thing.partId, thing.item.model, thing.item.meshIndex);
    }
    if (nearest == kNothingMet) return std::nullopt;
    return PartUnderRay{found, ray.from + ray.direction * nearest};
}
