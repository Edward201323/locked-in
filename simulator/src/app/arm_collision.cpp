#include "arm_collision.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "../kinematics.h"
#include "../normalstore.h"
#include "../penetration.h"

namespace {

const double kSurfaceMarginMetres = 0.001;
const double kSelfMarginMetres = 0.0015;
const int kOutlineDirections = 160;
const double kNoPoseIsSafe = 1e300;

void printLoadedSummary(const Arm& arm, const MeshFiles& meshFiles) {
    size_t triangles = 0;
    size_t parts = 0;
    for (const Link& link : arm.robot.links) {
        for (const Visual& visual : link.visuals) {
            triangles += meshFiles.at(visual.meshPath).triangleCount();
            ++parts;
        }
    }
    std::printf("Loaded %s: %zu links, %zu joints, %zu parts from %zu mesh files, %zu triangles.\n",
                arm.robot.name.c_str(), arm.robot.links.size(), arm.robot.joints.size(), parts, meshFiles.size(),
                triangles);
}

}

bool loadArmMeshes(const Arm& arm, const std::string& normalsPath, MeshFiles& meshFiles, std::string& error) {
    for (const Link& link : arm.robot.links) {
        for (const Visual& visual : link.visuals) meshFiles[visual.meshPath];
    }
    int partsNotInStore = 0;
    if (!loadParts(meshFiles, NormalStore(normalsPath), partsNotInStore, error)) return false;
    printLoadedSummary(arm, meshFiles);
    if (partsNotInStore) {
        std::printf("%s has no normals that fit %d of the mesh files, so they were worked out now.\n",
                    normalsPath.c_str(), partsNotInStore);
    }
    return true;
}

Surfaces::Surfaces(const Part& arm, const SceneLayout& layout)
    : worldFromArm_(worldFromPart(arm, layout.floorZ)), floorZ_(layout.floorZ) {
    const double kOnFloorMetres = 0.0001;
    for (const Part& part : layout.parts) {
        if (part.shape != PartShape::Table) continue;
        const Mat4 tableFromWorld = inverse(worldFromPart(part, layout.floorZ));
        const bool standsOnFloor = isTurnedOnlyAboutZ(part) && part.upMetres < kOnFloorMetres;
        const TableForm form = tableFormOf(part.sizeMetres);
        const bool isOnFloorBelowArm = standsOnFloor && part.upMetres + part.sizeMetres.z < arm.upMetres + kOnFloorMetres;
        tables_.push_back({tableFromWorld * worldFromArm_, part.sizeMetres, form, isOnFloorBelowArm, standsOnFloor && !form.isOpenBelow()});
    }
}

bool Surfaces::hasOpenTablesBelowArm() const {
    return std::any_of(tables_.begin(), tables_.end(), [](const TableNearArm& table) { return table.isOnFloorBelowArm && !table.isSolidToFloor; });
}

Surfaces Surfaces::withEnteredTablesSolidToFloor(const IsInTop& isInTop) const {
    Surfaces filled = *this;
    for (TableNearArm& table : filled.tables_) {
        if (!table.isOnFloorBelowArm || table.isSolidToFloor) continue;
        table.isSolidToFloor = isInTop([&](Vec3 point) { return depthInTop(table.form, transformPoint(table.tableFromArm, point)); });
    }
    return filled;
}

double Surfaces::depthInTable(const TableNearArm& table, Vec3 pointInArm) const {
    const Vec3 p = transformPoint(table.tableFromArm, pointInArm);
    if (!table.isSolidToFloor) {
        const double inTop = depthInTop(table.form, p);
        const bool topIsNearerThanStand = p.z >= table.form.undersideZ();
        return topIsNearerThanStand ? inTop : std::max(inTop, depthInStand(table.form, p));
    }
    const double beside = distanceFromTableOutline(table.size, p.x, p.y);
    const double over = p.z - table.size.z / 2;
    const double outside = std::hypot(std::max(beside, 0.0), std::max(over, 0.0));
    return -(outside + std::min(std::max(beside, over), 0.0));
}

double Surfaces::depthAt(Vec3 pointInArm) const {
    double deepest = floorZ_ - transformPoint(worldFromArm_, pointInArm).z;
    for (const TableNearArm& table : tables_) deepest = std::max(deepest, depthInTable(table, pointInArm));
    return deepest;
}

Vec3 Surfaces::pushedOut(Vec3 pointInArm, double clearance) const {
    const Mat4 armFromWorld = inverse(worldFromArm_);
    for (const TableNearArm& table : tables_) {
        const Vec3 p = transformPoint(table.tableFromArm, pointInArm);
        const double missing = table.size.z / 2 + clearance - p.z;
        const bool wayOutIsUp = table.isSolidToFloor || table.isOnFloorBelowArm;
        if (!wayOutIsUp || missing <= 0 || distanceFromTableOutline(table.size, p.x, p.y) > 0) continue;
        const Vec3 world = transformPoint(worldFromArm_, pointInArm) + Vec3{0, 0, missing};
        pointInArm = transformPoint(armFromWorld, world);
    }
    const int kMostSteps = 6;
    const double kSmallMetres = 1e-6;
    for (int step = 0; step < kMostSteps; ++step) {
        const double missing = depthAt(pointInArm) + clearance;
        if (missing <= kSmallMetres) break;
        const auto slope = [&](Vec3 way) { return (depthAt(pointInArm - way) - depthAt(pointInArm + way)) / (2 * kSmallMetres); };
        const Vec3 outwards{slope({kSmallMetres, 0, 0}), slope({0, kSmallMetres, 0}), slope({0, 0, kSmallMetres})};
        pointInArm = pointInArm + normalize(outwards) * missing;
    }
    return pointInArm;
}

ArmCollision::ArmCollision(const Arm& arm, const MeshFiles& meshFiles, const SceneLayout& layout)
    : arm_(arm), layout_(layout), self_(arm.robot, meshFiles) {
    std::map<std::string, std::vector<Vec3>> outlineOfMesh;
    for (const auto& [path, mesh] : meshFiles) outlineOfMesh[path] = outermostPoints(mesh, kOutlineDirections);

    for (size_t i = 0; i < arm.robot.links.size(); ++i) {
        LinkOutline outline{static_cast<int>(i), {}};
        for (const Visual& visual : arm.robot.links[i].visuals) {
            for (const Vec3& point : outlineOfMesh.at(visual.meshPath)) {
                outline.points.push_back(transformPoint(visual.linkFromMesh, point));
            }
        }
        if (!outline.points.empty()) outlines_.push_back(outline);
    }
}

const Surfaces* ArmCollision::surfacesNow() const {
    const Part* const arm = layout_.arm();
    if (!arm) return nullptr;
    if (!surfaces_ || !haveSameSurroundings(layout_, surfacesAreOf_)) {
        surfaces_.emplace(*arm, layout_);
        surfacesAreOf_ = surroundingsOfArm(layout_);
    }
    return &*surfaces_;
}

std::optional<Mat4> ArmCollision::worldFromArm() const {
    const Surfaces* const surfaces = surfacesNow();
    if (!surfaces) return std::nullopt;
    return surfaces->worldFromArm();
}

std::optional<double> ArmCollision::surfacePenetrationMetres(const std::vector<Mat4>& linkPosesInArm) const {
    const Surfaces* const surfaces = surfacesNow();
    if (!surfaces) return std::nullopt;
    return deepestIn(*surfaces, linkPosesInArm);
}

bool ArmCollision::wouldHitArm(const SceneLayout& layout, const std::vector<double>& modelJoints) const {
    const Surfaces* const surfaces = surfacesNow();
    const Part* const arm = layout.arm();
    if (!surfaces || !arm) return false;
    const std::vector<Mat4> linkPosesInArm = forwardKinematics(arm_.robot, modelJoints);
    const double deepestNow = deepestIn(*surfaces, linkPosesInArm);
    return deepestIn(Surfaces(*arm, layout), linkPosesInArm) > std::max(deepestNow, 0.0);
}

Vec3 ArmCollision::pushedOutOfSurfaces(Vec3 pointInWorld, double clearance) const {
    const Surfaces* const surfaces = surfacesNow();
    if (!surfaces) return pointInWorld;
    const Vec3 pointInArm = transformPoint(inverse(surfaces->worldFromArm()), pointInWorld);
    return transformPoint(surfaces->worldFromArm(), surfaces->pushedOut(pointInArm, clearance));
}

SelfCollision::Nearest ArmCollision::nearestParts(const std::vector<Mat4>& linkPosesInArm) const {
    return self_.nearest(linkPosesInArm);
}

double ArmCollision::penetrationWithMarginMetres(const std::vector<double>& modelJoints) const {
    const std::vector<Mat4> linkPosesInArm = forwardKinematics(arm_.robot, modelJoints);
    return std::max(surfacePenetrationWithMarginMetres(linkPosesInArm), selfPenetrationWithMarginMetres(linkPosesInArm));
}

double ArmCollision::surfacePenetrationWithMarginMetres(const std::vector<Mat4>& linkPosesInArm) const {
    const Surfaces* const surfaces = surfacesNow();
    if (!surfaces) return kNoPoseIsSafe;
    return deepestIn(*surfaces, linkPosesInArm) + kSurfaceMarginMetres;
}

double ArmCollision::deepestIn(const Surfaces& surfaces, const std::vector<Mat4>& linkPosesInArm) const {
    const auto deepestInAllOf = [&](const Surfaces& all) { return deepestInto([&](Vec3 point) { return all.depthAt(point); }, linkPosesInArm); };
    const double deepest = deepestInAllOf(surfaces);
    if (deepest <= 0 || !surfaces.hasOpenTablesBelowArm()) return deepest;
    const Surfaces::IsInTop isInTop = [&](const Surfaces::DepthAt& depthInTop) { return deepestInto(depthInTop, linkPosesInArm) > 0; };
    const Surfaces upIsTheWayOut = surfaces.withEnteredTablesSolidToFloor(isInTop);
    return std::max(deepest, deepestInAllOf(upIsTheWayOut));
}

double ArmCollision::deepestInto(const Surfaces::DepthAt& depthAt, const std::vector<Mat4>& linkPosesInArm) const {
    const int linkOnTable = arm_.robot.root;
    double deepestAtOutlines = -1e300;
    for (const LinkOutline& outline : outlines_) {
        if (outline.link == linkOnTable) continue;
        for (const Vec3& point : outline.points) {
            deepestAtOutlines = std::max(deepestAtOutlines, depthAt(transformPoint(linkPosesInArm[outline.link], point)));
        }
    }
    return self_.deepestInto(depthAt, linkPosesInArm, linkOnTable, deepestAtOutlines);
}

double ArmCollision::selfPenetrationWithMarginMetres(const std::vector<Mat4>& linkPosesInArm) const {
    return kSelfMarginMetres - self_.nearest(linkPosesInArm, kSelfMarginMetres + kKeptFreeForTheWayOutMetres).distanceMetres;
}

std::function<double(const std::vector<Mat4>&)> ArmCollision::selfPenetrationAsItIsNow() const {
    return [self = self_](const std::vector<Mat4>& linkPosesInArm) {
        return kSelfMarginMetres - self.nearest(linkPosesInArm, kSelfMarginMetres).distanceMetres;
    };
}

std::vector<Vec3> ArmCollision::outlinePointsInWorld(const std::vector<double>& modelJoints) const {
    const std::optional<Mat4> fromArm = worldFromArm();
    if (!fromArm) return {};
    const std::vector<Mat4> linkPosesInArm = forwardKinematics(arm_.robot, modelJoints);
    std::vector<Vec3> points;
    for (const LinkOutline& outline : outlines_) {
        const Mat4 worldFromLink = *fromArm * linkPosesInArm[outline.link];
        for (const Vec3& point : outline.points) points.push_back(transformPoint(worldFromLink, point));
    }
    return points;
}

void ArmCollision::ignoreContactsAlreadyIn(const std::vector<Mat4>& linkPosesInArm) {
    self_.ignoreContactsAlreadyIn(linkPosesInArm, kSelfMarginMetres);
}
