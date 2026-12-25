#include "studio_set.h"

#include <algorithm>
#include <chrono>

#include "../styles/studio/geometry.h"
#include "../styles/studio/light_rig.h"
#include "../styles/studio/materials.h"
#include "hardware.h"
#include "parallel.h"

namespace pathtracer {

namespace {

std::shared_ptr<const Shape> shapeOf(const studio::MeshData& mesh) {
    if (mesh.indices.empty()) return nullptr;
    return std::make_shared<Shape>(mesh.vertices, mesh.floatsPerVertex, mesh.indices);
}

// How far light goes on average in the white plastic before it is turned aside, in metres. With three times this, holes in the arm are as
// bright inside as in photographs, but then it looks like wax: the holes in its foot melt away and edges lose their shape. With this they
// can be counted, and edges still have a soft rim.
const float kStepInPlastic = 0.0002f;

// Studio lets the main box light the scene from the middle 35% of its width and height, so that shadows have a shape, but shows
// all of it in reflections. Here both are the same lamp: most of its power is in a round spot about as wide.
void lightStudio(Room& room) {
    const std::vector<studio::Softbox> boxes = studio::softboxes();
    const double lamps[][2] = {{0.80, 0.20}, {0.35, 0.50}};  // how much of the power is in the spot, and how wide that is
    for (size_t i = 0; i < boxes.size() && i < static_cast<size_t>(kMostBoxes); ++i) {
        const double* lamp = lamps[std::min<size_t>(i, 1)];
        room.boxes[room.boxCount++] = makeSoftbox(boxes[i].centre, boxes[i].across, boxes[i].up, boxes[i].radiance, lamp[0], lamp[1]);
    }
    const Vec3 horizon = studio::domeRadiance({1, 0, 0}), overhead = studio::domeRadiance({0, 0, 1});
    room.domeColor = toFloat(horizon) / static_cast<float>(horizon.z);
    room.domeLevel = static_cast<float>(horizon.z), room.domeRise = static_cast<float>(overhead.z - horizon.z);
}

}

std::shared_ptr<const World> StudioSet::arrange(const std::vector<DrawItem>& items, const std::vector<SceneMesh>& meshes, bool tableGrid) {
    const auto started = std::chrono::steady_clock::now();
    std::vector<int> fresh;
    bool newPlinth = false;
    for (const DrawItem& item : items) {
        if (item.role == Role::Platform) {
            newPlinth = !plinth_;
        } else if (item.role != Role::Ground && !prepared_.count(item.mesh)) {
            prepared_[item.mesh] = {};
            fresh.push_back(item.mesh);
        }
    }
    if (!fresh.empty() || newPlinth) {
        inParallel(static_cast<int>(fresh.size()), 0, [&](int i) {
            const Mesh& mesh = meshes[fresh[i]].shape;
            const ScrewHeads screws = makeScrewHeads(mesh);
            prepared_.at(fresh[i]) = {shapeOf(studio::makeWelded(closePinholes(mesh))), shapeOf(screws.heads), shapeOf(screws.crosses), studio::printDirection(mesh)};
        });
        for (const DrawItem& item : items) {
            if (item.role == Role::Platform) plinth_ = shapeOf(studio::makePlinth(meshes[item.mesh].shape, 0.03));
        }
    }
    preparedMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();

    auto world = std::make_shared<World>();
    Room& room = world->room;
    lightStudio(room);
    room.grid = tableGrid;
    std::map<const Shape*, int> added;
    auto place = [&](const std::shared_ptr<const Shape>& shape, const Mat4& where, const Look& look) {
        const auto [known, isNew] = added.try_emplace(shape.get(), 0);
        if (isNew) known->second = world->add(shape);
        world->place(known->second, where, look);
    };
    for (const DrawItem& item : items) {
        if (item.role == Role::Ground) continue;
        if (item.role == Role::Platform) {
            const Mesh& mesh = meshes[item.mesh].shape;
            const Vec3 low = transformPoint(item.model, mesh.low), high = transformPoint(item.model, mesh.high);
            room.hasPaper = true;
            room.paperColor = vec3(0.385f, 0.385f, 0.394f);
            room.tableCentre = toFloat((low + high) * 0.5).xy, room.tableHalf = toFloat((high - low) * 0.5).xy;
            room.paperHeight = static_cast<float>(low.z), room.tableTop = static_cast<float>(high.z);
            room.paperFlat = 0.9f, room.paperCurve = 2.8f, room.paperTop = 2.8f;
            room.wallLamps = 0.60f;  // Studio has 0.95, and no light going from wall to wall
            place(plinth_, item.model, {vec3(0), vec3(0), 0.27f, 0, kTable});
            continue;
        }
        const Prepared& mesh = prepared_.at(item.mesh);
        const Material material = studio::photographed(item);
        Look look{toFloat(material.color), vec3(0), static_cast<float>(material.roughness), static_cast<float>(material.metallic), kPlain};
        if (item.role == Role::Printed) {
            look.kind = kPrinted, look.printedAlong = toFloat(mesh.printedAlong);
            if (mesh.shape && mesh.shape->closed()) look.step = kStepInPlastic, look.goesOn = goesOnFor(look.color);
        }
        if (item.role == Role::Servo) {
            // Not Studio's black, which looks like cut-out paper here on the side away from the lamps. The base is the same on every face; it is the
            // broad, weak sheen that differs from one to the next and gives the case its shape. With more of it, a face that mirrors a lamp
            // looks like a grey plate, and with a lighter base instead all faces look painted grey.
            look.kind = kServo, look.color = vec3(0.031f, 0.033f, 0.0365f), look.roughness = 0.50f;
        }
        if (mesh.shape) place(mesh.shape, item.model, look);
        if (item.role == Role::Printed && mesh.screws) {
            // Steel with a bright coat of zinc. The driver and the press leave what is in the cross rough and dull.
            place(mesh.screws, item.model, {vec3(0.74f, 0.745f, 0.765f), vec3(0), 0.14f, 1, kPlain});
            place(mesh.crosses, item.model, {vec3(0.14f, 0.14f, 0.145f), vec3(0), 0.50f, 1, kPlain});
        }
    }
    world->finish();
    return world;
}

}
