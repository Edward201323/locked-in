#include "arm_collision.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "../kinematics.h"
#include "../normalstore.h"

namespace {

const double kSurfaceMarginMetres = 0.001;
const double kSelfMarginMetres = 0.0015;
const int kOutlineDirections = 160;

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

struct Bounds {
    Vec3 low, high;
};

Bounds boundsOfBase(const Arm& arm, const MeshFiles& meshFiles) {
    Bounds bounds;
    for (const Visual& visual : arm.robot.links[arm.robot.root].visuals) {
        const Mesh& mesh = meshFiles.at(visual.meshPath);
        for (const double x : {mesh.low.x, mesh.high.x}) {
            for (const double y : {mesh.low.y, mesh.high.y}) {
                for (const double z : {mesh.low.z, mesh.high.z}) {
                    const Vec3 corner = transformPoint(visual.linkFromMesh, {x, y, z});
                    bounds.low = minPerAxis(bounds.low, corner);
                    bounds.high = maxPerAxis(bounds.high, corner);
                }
            }
        }
    }
    return bounds;
}

Footprint footprintOf(const Bounds& bounds) {
    return {bounds.low.x, bounds.high.x, bounds.low.y, bounds.high.y};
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

ArmCollision::ArmCollision(const Arm& arm, const MeshFiles& meshFiles, const Table& table)
    : platformTopZ(boundsOfBase(arm, meshFiles).low.z),
      arm_(arm),
      table_(table),
      baseFootprint_(footprintOf(boundsOfBase(arm, meshFiles))),
      self_(arm.robot, meshFiles) {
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

double ArmCollision::surfacePenetrationMetres(const std::vector<Mat4>& linkPoses) const {
    return deepestBelow(ground(), linkPoses);
}

bool ArmCollision::wouldHitArm(const Table& table, const std::vector<double>& modelJoints) const {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm_.robot, modelJoints);
    const double deepestNow = deepestBelow(ground(), linkPoses);
    return deepestBelow({table, platformTopZ}, linkPoses) > std::max(deepestNow, 0.0);
}

SelfCollision::Nearest ArmCollision::nearestParts(const std::vector<Mat4>& linkPoses) const {
    return self_.nearest(linkPoses);
}

double ArmCollision::penetrationWithMarginMetres(const std::vector<double>& modelJoints) const {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm_.robot, modelJoints);
    return std::max(surfacePenetrationWithMarginMetres(linkPoses), selfPenetrationWithMarginMetres(linkPoses));
}

double ArmCollision::surfacePenetrationWithMarginMetres(const std::vector<Mat4>& linkPoses) const {
    return deepestBelow(ground(), linkPoses) + kSurfaceMarginMetres;
}

double ArmCollision::deepestBelow(const Ground& ground, const std::vector<Mat4>& linkPoses) const {
    const int linkOnTable = arm_.robot.root;
    double deepest = -1e300;
    for (const LinkOutline& outline : outlines_) {
        if (outline.link == linkOnTable) continue;
        for (const Vec3& point : outline.points) {
            const Vec3 p = transformPoint(linkPoses[outline.link], point);
            deepest = std::max(deepest, ground.heightAt(p.x, p.y) - p.z);
        }
    }
    // The outline is exact where a link is lowest, but the table's edge can go into a link between two of its points.
    const auto highestWithin = [&](double x, double y, double radius) { return ground.highestWithin(x, y, radius); };
    return self_.deepestBelow(highestWithin, linkPoses, linkOnTable, deepest);
}

double ArmCollision::selfPenetrationWithMarginMetres(const std::vector<Mat4>& linkPoses) const {
    return kSelfMarginMetres - self_.nearest(linkPoses, kSelfMarginMetres).distanceMetres;
}

std::vector<Vec3> ArmCollision::outlinePoints(const std::vector<double>& modelJoints) const {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm_.robot, modelJoints);
    std::vector<Vec3> points;
    for (const LinkOutline& outline : outlines_) {
        for (const Vec3& point : outline.points) points.push_back(transformPoint(linkPoses[outline.link], point));
    }
    return points;
}

void ArmCollision::ignoreContactsAlreadyIn(const std::vector<Mat4>& linkPoses) {
    self_.ignoreContactsAlreadyIn(linkPoses, kSelfMarginMetres);
}
