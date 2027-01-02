#include "studio_set.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "../styles/studio/geometry.h"
#include "../styles/studio/light_rig.h"
#include "../styles/studio/materials.h"
#include "parallel.h"
#include "plastic.h"
#include "room_photo.h"
#include "screws_and_pinholes.h"
#include "surfaces.h"

namespace pathtracer {

namespace {

const Look kZincPlatedSteel{vec3(0.74f, 0.745f, 0.765f), vec3(0), 0.14f, 1, kPlain};
const Look kDullCrossRecess{vec3(0.14f, 0.14f, 0.145f), vec3(0), 0.50f, 1, kPlain};
const Look kLinoleumTable{vec3(0), vec3(0), 0.27f, 0, kLinoleumOnPlywood};

static_assert(kTableCornerRadiusOnChipMetres == static_cast<float>(kTableCornerRadiusMetres));

float3 colorThatSixMillimetresKeep(float3 color) {
    const auto kept = [](float share) {
        const float kThickness = 5.1f, absorbing = 1.0f - share * share;
        return std::min(share * (1.0f + absorbing * std::exp(-kThickness * absorbing / std::max(share, 1e-3f))), 1.0f);
    };
    return vec3(kept(color.x), kept(color.y), kept(color.z));
}

std::shared_ptr<const Shape> shapeFrom(const studio::MeshData& mesh) {
    if (mesh.indices.empty()) return nullptr;
    return std::make_shared<Shape>(mesh.vertices, mesh.floatsPerVertex, mesh.indices);
}

static_assert(studio::kMostSoftboxes <= kMostSoftboxes);

void addLight(Room& room, int lightRigIndex, const std::optional<Vec3>& lampAt) {
    const studio::LightRig rig = studio::lightRigWithLampAt(lightRigIndex, lampAt);
    room.lightRigIndex = lightRigIndex;
    for (const studio::Softbox& softbox : rig.softboxes) {
        room.softboxes[room.softboxCount] =
            makeSoftbox(softbox.centre, softbox.halfAcross, softbox.halfUp, softbox.radiance,
                        softbox.spot.shareOfPower, softbox.spot.sigmaOverHalfSize, softbox.isRound);
        ++room.softboxCount;
    }
    room.paperColor = toFloat(rig.paperColor);
    const Vec3 horizon = studio::domeRadiance(rig, {1, 0, 0});
    const Vec3 overhead = studio::domeRadiance(rig, {0, 0, 1});
    room.skyColor = toFloat(horizon) / static_cast<float>(horizon.z);
    room.skyBrightnessAtHorizon = static_cast<float>(horizon.z);
    room.skyBrightnessAddedOverhead = static_cast<float>(overhead.z - horizon.z);
}

void addPaperAroundTable(Room& room, const DrawItem& table, const Mesh& tableMesh) {
    const Vec3 low = transformPoint(table.model, tableMesh.low);
    const Vec3 high = transformPoint(table.model, tableMesh.high);
    room.hasPaper = true;
    const Vec3 halfSize = (high - low) * 0.5;
    room.tableCentreMetres = toFloat((low + high) * 0.5).xy;
    room.tableHalfSizeMetres = toFloat(halfSize).xy;
    room.paperFloorZMetres = static_cast<float>(low.z);
    room.tableTopZMetres = static_cast<float>(high.z);
    room.paperFlatRadiusMetres = static_cast<float>(studio::paperFlatRadiusMetresAround(halfSize));
    room.paperCurveRadiusMetres = static_cast<float>(studio::kPaperCurveRadiusMetres);
    room.paperWallHeightMetres = 2.8f;
}

LookKind kindFor(Pattern pattern) {
    switch (pattern) {
    case Pattern::None:
        return kPlain;
    case Pattern::WoodGrain:
        return kWood;
    case Pattern::SharpenedWood:
        return kSharpenedWood;
    case Pattern::Brushed:
        return kBrushedMetal;
    case Pattern::Oak:
        return kOakBoard;
    case Pattern::Linoleum:
        return kLinoleumOnPlywood;
    case Pattern::PrintLines:
        return kPrintedThing;
    case Pattern::Cable:
        return kCable;
    case Pattern::Paper:
        return kDrawnPaper;
    }
}

Look withGrid(Look look, const GridLines& grid) {
    look.gridOn = grid.on == GridLines::On::Nothing ? kNoGrid : grid.on == GridLines::On::Top ? kGridOnTop : kGridOnAllFaces;
    look.gridCrossing = toFloat(grid.crossing);
    look.halfOfGridMetres = toFloat(grid.half).xy;
    return look;
}

Look lookOf(const DrawItem& item, const Shape* shape, Vec3 printedAlong) {
    const Material material = studio::studioMaterial(item);
    Look look{toFloat(material.color), vec3(0), static_cast<float>(material.roughness),
              static_cast<float>(material.metallic), kindFor(material.pattern)};
    look.patternAlong = toFloat(material.patternAlong);
    look = withGrid(look, material.grid);
    if (item.role == Role::Printed) {
        look.kind = kPrinted;
        look.patternAlong = toFloat(printedAlong);
        if (shape && shape->closed()) {
            look.scatterAlbedo = scatterAlbedoFor(colorThatSixMillimetresKeep(look.color));
            look.scatterDistanceMetres = freePathWithPigment(look.scatterAlbedo);
        }
    }
    if (item.role == Role::Servo) {
        look.kind = kServo;
        look.color = vec3(0.031f, 0.033f, 0.0365f);
        look.roughness = 0.50f;
    }
    return look;
}

Look lookOfTable(const DrawItem& table) {
    if (table.material.pattern == Pattern::Linoleum) return withGrid(kLinoleumTable, table.material.grid);
    return lookOf(table, nullptr, {});
}

}

void StudioSet::forgetMeshesNotIn(const MeshList& meshes) {
    for (auto prepared = prepared_.begin(); prepared != prepared_.end();) {
        prepared = meshes.has(prepared->first) ? std::next(prepared) : prepared_.erase(prepared);
    }
}

void StudioSet::prepareNewMeshes(const std::vector<DrawItem>& items, const MeshList& meshes) {
    std::vector<int> newMeshes;
    for (const DrawItem& item : items) {
        if (item.role == Role::Platform || prepared_.count(item.meshIndex) != 0) continue;
        PreparedMesh& prepared = prepared_[item.meshIndex];
        if (const std::shared_ptr<const ReadyMesh> ready = meshes.readyIfAny(item.meshIndex)) {
            prepared.shape = ready->shape;
        } else {
            newMeshes.push_back(item.meshIndex);
        }
    }
    inParallel(static_cast<int>(newMeshes.size()), 0, [&](int i) {
        const Mesh& mesh = meshes[newMeshes[i]];
        const ScrewHeads screws = makeScrewHeads(mesh);
        PreparedMesh& prepared = prepared_.at(newMeshes[i]);
        prepared.shape = shapeFrom(studio::makeWelded(closePinholes(mesh)));
        prepared.screwHeadsIfAny = shapeFrom(screws.heads);
        prepared.crossRecessesIfAny = shapeFrom(screws.crossRecesses);
        prepared.printedAlong = studio::axisAcrossLargestFlatFace(mesh);
    });
    for (const DrawItem& item : items) {
        if (item.role != Role::Platform || prepared_.count(item.meshIndex) != 0) continue;
        prepared_[item.meshIndex].shape =
            shapeFrom(studio::makeTableMesh(meshes[item.meshIndex], kTableCornerRadiusMetres,
                                            studio::edgesOf(item, meshes[item.meshIndex], items)));
    }
}

std::shared_ptr<const World> StudioSet::arrange(const std::vector<DrawItem>& items,
                                                const MeshList& meshes, int lightRigIndex,
                                                const std::optional<Vec3>& lampAt) {
    forgetMeshesNotIn(meshes);
    prepareNewMeshes(items, meshes);
    auto world = std::make_shared<World>();
    addLight(world->room, lightRigIndex, lampAt);
    std::map<const Shape*, int> shapeNumbers;
    const auto place = [&](const std::shared_ptr<const Shape>& shape, const DrawItem& item, const Look& look) {
        if (!shape) return;
        const auto [known, isNew] = shapeNumbers.try_emplace(shape.get(), 0);
        if (isNew) known->second = world->add(shape);
        world->place(known->second, item.model, look, item.partId, item.material.drawn);
    };
    for (const DrawItem& item : items) {
        if (item.role == Role::Platform) {
            addPaperAroundTable(world->room, item, meshes[item.meshIndex]);
            if (studio::lightRigs()[lightRigIndex].isPhotoOfRoom) addRoomPhoto(world->room);
            place(prepared_.at(item.meshIndex).shape, item, lookOfTable(item));
            continue;
        }
        const PreparedMesh& mesh = prepared_.at(item.meshIndex);
        place(mesh.shape, item, lookOf(item, mesh.shape.get(), mesh.printedAlong));
        if (item.role == Role::Printed) {
            place(mesh.screwHeadsIfAny, item, kZincPlatedSteel);
            place(mesh.crossRecessesIfAny, item, kDullCrossRecess);
        }
    }
    world->finish();
    return world;
}

}
