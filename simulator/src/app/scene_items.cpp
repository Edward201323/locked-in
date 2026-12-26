#include "scene_items.h"

#include <algorithm>
#include <limits>
#include <string>
#include <tuple>
#include <utility>

#include "../shapes.h"

namespace {

const double kNothingMet = std::numeric_limits<double>::infinity();

DrawItem makeTable(const Table& table, double topZ, MeshList& meshes) {
    Slab slab;
    slab.widthMetres = table.widthMetres;
    slab.depthMetres = table.depthMetres;
    slab.heightMetres = table.heightMetres;
    slab.cornerRadiusMetres = kTableCornerRadiusMetres;
    slab.bevelMetres = 0.003;
    DrawItem item;
    item.role = Role::Platform;
    item.handleIfAny = meshes.addWhileUsed(makeSlab(slab));
    item.meshIndex = *item.handleIfAny;
    item.model = translation({table.centreXMetres, table.centreYMetres, topZ});
    return item;
}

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

PartMeshKey meshKeyOf(const Part& part) {
    const Vec3 size = part.sizeMetres;
    switch (part.shape) {
        case PartShape::Box:
            return {part.shape, size.x, size.y, size.z, nullptr};
        case PartShape::Cylinder:
            return {part.shape, std::max(size.x, size.y), 0, size.z, nullptr};
        case PartShape::Ball:
            return {part.shape, 0, 0, 0, nullptr};
        case PartShape::Stl:
            return {part.shape, 0, 0, 0, part.stl.get()};
    }
}

double bevelFor(std::initializer_list<double> sides) {
    const double kBevelMetres = 0.001;
    const double kShareOfSide = 0.1;
    return std::min(kBevelMetres, kShareOfSide * std::min(sides));
}

std::shared_ptr<const ReadyMesh> meshOf(const Part& part, const PartMeshKey& key) {
    switch (part.shape) {
        case PartShape::Box: {
            const double bevel = bevelFor({key.width, key.depth, key.height});
            return makeReady(makeSlab({key.width, key.depth, key.height, 2 * bevel, bevel, bevel}));
        }
        case PartShape::Cylinder: {
            const double bevel = bevelFor({key.width, key.height});
            return makeReady(makeSlab({key.width, key.width, key.height, key.width / 2, bevel, bevel}));
        }
        case PartShape::Ball:
            return makeReady(makeSphere(0.5, 64));
        case PartShape::Stl:
            return part.stl;
    }
}

Mat4 partFromMesh(const Part& part, const PartMeshKey& key) {
    const Mat4 fromTopToMiddle = translation({0, 0, part.sizeMetres.z / 2});
    switch (part.shape) {
        case PartShape::Box:
            return fromTopToMiddle;
        case PartShape::Cylinder:
            return scaling({part.sizeMetres.x / key.width, part.sizeMetres.y / key.width, 1}) * fromTopToMiddle;
        case PartShape::Ball:
            return scaling(part.sizeMetres);
        case PartShape::Stl:
            return scaling(stretchOf(part));
    }
}

void showParts(const SceneLayout& layout, double tableTopZ, MeshList& meshes, SceneItems& items) {
    const double kRoughness = 0.45;
    const double kWhitestPaint = 0.93;  // On the screen. It throws back 85 % of the light.
    const Ground ground{layout.table, tableTopZ};
    const std::map<PartMeshKey, MeshHandle> before = std::move(items.meshOfPart);
    const std::vector<DrawItem> itemsBefore = std::exchange(items.parts, {});
    items.meshOfPart.clear();
    const bool groundIsSame = items.shown.table == layout.table;
    for (size_t i = 0; i < layout.parts.size(); ++i) {
        const Part& part = layout.parts[i];
        const PartMeshKey key = meshKeyOf(part);
        MeshHandle& mesh = items.meshOfPart[key];
        if (!mesh) {
            const auto known = before.find(key);
            mesh = known != before.end() ? known->second : meshes.addWhileUsed(meshOf(part, key));
        }
        const bool isAsBefore = groundIsSame && i < itemsBefore.size() && items.shown.parts[i] == part;
        if (isAsBefore) {
            items.parts.push_back(itemsBefore[i]);
            continue;
        }
        DrawItem item;
        item.role = Role::Object;
        item.handleIfAny = mesh;
        item.meshIndex = *mesh;
        item.model = worldFromPart(part, ground) * partFromMesh(part, key);
        item.material = {screenRgbOf(part.color) * kWhitestPaint, kRoughness, 0};
        items.parts.push_back(item);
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

bool operator<(const PartMeshKey& a, const PartMeshKey& b) {
    return std::tie(a.shape, a.width, a.depth, a.height, a.stl) < std::tie(b.shape, b.width, b.depth, b.height, b.stl);
}

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const ArmCollision& collision,
                          const SceneLayout& layout, const std::vector<SceneObject>& objects, Renderer& renderer) {
    SceneItems items;
    std::map<std::string, int> meshOfFile;
    for (const auto& [path, mesh] : meshFiles) meshOfFile[path] = renderer.addMesh(mesh);
    for (size_t link = 0; link < arm.robot.links.size(); ++link) {
        for (const Visual& visual : arm.robot.links[link].visuals) {
            const Role role = visual.material == "sts3215" ? Role::Servo : Role::Printed;
            items.armParts.push_back({static_cast<int>(link), meshOfFile[visual.meshPath], visual.linkFromMesh, role});
        }
    }

    items.shown = layout;
    items.platform = makeTable(layout.table, collision.platformTopZ, renderer.meshes());
    showParts(layout, collision.platformTopZ, renderer.meshes(), items);

    const Ground ground = collision.ground();
    for (const SceneObject& object : objects) {
        const double surfaceHeight = ground.heightAt(object.xMetres, object.yMetres);
        const bool isBox = object.kind == ObjectKind::Box;
        items.objects.push_back(isBox ? makeBox(object.xMetres, object.yMetres, surfaceHeight, renderer)
                                      : makeBall(object.xMetres, object.yMetres, surfaceHeight, renderer));
    }

    items.targetMarker.meshIndex = renderer.addMesh(makeSphere(kTargetMarkerRadius));
    items.targetMarker.material.roughness = 0.35;
    items.targetMarker.role = Role::Marker;
    return items;
}

void followLayout(const SceneLayout& layout, double tableTopZ, MeshList& meshes, SceneItems& items) {
    if (items.shown == layout) return;
    if (!(items.shown.table == layout.table)) items.platform = makeTable(layout.table, tableTopZ, meshes);
    showParts(layout, tableTopZ, meshes, items);
    items.shown = layout;
}

void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPoses,
                   std::vector<DrawItem>& drawItems) {
    drawItems.clear();
    drawItems.push_back(sceneItems.platform);
    drawItems.insert(drawItems.end(), sceneItems.objects.begin(), sceneItems.objects.end());
    drawItems.insert(drawItems.end(), sceneItems.parts.begin(), sceneItems.parts.end());
    if (showTargetMarker) drawItems.push_back(sceneItems.targetMarker);
    for (const ArmPart& part : sceneItems.armParts) {
        drawItems.push_back({part.meshIndex, linkPoses[part.link] * part.linkFromMesh, {}, part.role, nullptr});
    }
}

std::optional<PartUnderRay> partUnderRay(const Ray& ray, const SceneItems& sceneItems,
                                         const std::vector<Mat4>& linkPoses, const MeshList& meshes) {
    double nearest = distanceTo(sceneItems.platform.model, meshes[sceneItems.platform.meshIndex], ray);
    for (const ArmPart& part : sceneItems.armParts) {
        const Mat4 model = linkPoses[part.link] * part.linkFromMesh;
        nearest = std::min(nearest, distanceTo(model, meshes[part.meshIndex], ray));
    }
    std::optional<PartUnderRay> found;
    for (size_t i = 0; i < sceneItems.parts.size(); ++i) {
        const DrawItem& item = sceneItems.parts[i];
        const double distance = distanceTo(item.model, meshes[item.meshIndex], ray);
        if (distance >= nearest) continue;
        nearest = distance;
        found = PartUnderRay{sceneItems.shown.parts[i].id, ray.from + ray.direction * distance};
    }
    return found;
}
