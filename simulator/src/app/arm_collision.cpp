#include "arm_collision.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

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

double lowestPointOfBase(const Arm& arm, const MeshFiles& meshFiles) {
    double lowest = 0;
    for (const Visual& visual : arm.robot.links[arm.robot.root].visuals) {
        const Mesh& mesh = meshFiles.at(visual.meshPath);
        for (const double x : {mesh.low.x, mesh.high.x}) {
            for (const double y : {mesh.low.y, mesh.high.y}) {
                for (const double z : {mesh.low.z, mesh.high.z}) {
                    lowest = std::min(lowest, transformPoint(visual.linkFromMesh, {x, y, z}).z);
                }
            }
        }
    }
    return lowest;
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

ArmCollision::ArmCollision(const Arm& arm, const MeshFiles& meshFiles)
    : platformTopZ(lowestPointOfBase(arm, meshFiles)), arm_(arm), self_(arm.robot, meshFiles) {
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

double ArmCollision::surfaceHeightAt(double x, double y) const {
    const bool onPlatform = std::fabs(x - kPlatformCentreX) <= kPlatformWidth / 2 && std::fabs(y) <= kPlatformDepth / 2;
    return onPlatform ? platformTopZ : platformTopZ - kPlatformHeight;
}

double ArmCollision::surfacePenetrationMetres(const std::vector<Mat4>& linkPoses) const {
    return surfacePenetrationWithMarginMetres(linkPoses) - kSurfaceMarginMetres;
}

SelfCollision::Nearest ArmCollision::nearestParts(const std::vector<Mat4>& linkPoses) const {
    return self_.nearest(linkPoses);
}

double ArmCollision::penetrationWithMarginMetres(const std::vector<double>& modelJoints) const {
    const std::vector<Mat4> linkPoses = forwardKinematics(arm_.robot, modelJoints);
    return std::max(surfacePenetrationWithMarginMetres(linkPoses), selfPenetrationWithMarginMetres(linkPoses));
}

double ArmCollision::surfacePenetrationWithMarginMetres(const std::vector<Mat4>& linkPoses) const {
    double deepest = -std::numeric_limits<double>::infinity();
    for (const LinkOutline& outline : outlines_) {
        const bool standsOnTable = outline.link == arm_.robot.root;
        if (standsOnTable) continue;
        for (const Vec3& point : outline.points) {
            const Vec3 p = transformPoint(linkPoses[outline.link], point);
            deepest = std::max(deepest, surfaceHeightAt(p.x, p.y) + kSurfaceMarginMetres - p.z);
        }
    }
    return deepest;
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
