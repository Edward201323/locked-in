#include "scene_items.h"

#include <map>
#include <string>

#include "../shapes.h"

namespace {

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

}

SceneItems makeSceneItems(const Arm& arm, const MeshFiles& meshFiles, const ArmCollision& collision,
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

    Slab platform;
    platform.widthMetres = kPlatformWidth;
    platform.depthMetres = kPlatformDepth;
    platform.heightMetres = kPlatformHeight;
    platform.cornerRadiusMetres = kTableCornerRadiusMetres;
    platform.bevelMetres = 0.003;
    items.platform.meshIndex = renderer.addMesh(makeSlab(platform));
    items.platform.model = translation({kPlatformCentreX, 0, collision.platformTopZ});
    items.platform.role = Role::Platform;

    for (const SceneObject& object : objects) {
        const double surfaceHeight = collision.surfaceHeightAt(object.xMetres, object.yMetres);
        const bool isBox = object.kind == ObjectKind::Box;
        items.objects.push_back(isBox ? makeBox(object.xMetres, object.yMetres, surfaceHeight, renderer)
                                      : makeBall(object.xMetres, object.yMetres, surfaceHeight, renderer));
    }

    items.targetMarker.meshIndex = renderer.addMesh(makeSphere(kTargetMarkerRadius));
    items.targetMarker.material.roughness = 0.35;
    items.targetMarker.role = Role::Marker;
    return items;
}

void listDrawItems(const SceneItems& sceneItems, bool showTargetMarker, const std::vector<Mat4>& linkPoses,
                   std::vector<DrawItem>& drawItems) {
    drawItems.clear();
    drawItems.push_back(sceneItems.platform);
    drawItems.insert(drawItems.end(), sceneItems.objects.begin(), sceneItems.objects.end());
    if (showTargetMarker) drawItems.push_back(sceneItems.targetMarker);
    for (const ArmPart& part : sceneItems.armParts) {
        drawItems.push_back({part.meshIndex, linkPoses[part.link] * part.linkFromMesh, {}, part.role});
    }
}
