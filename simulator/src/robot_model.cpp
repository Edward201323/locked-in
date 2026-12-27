#include "robot_model.h"

#include "kinematics.h"
#include "pathtracer/parallel.h"
#include "styles/studio/geometry.h"

namespace {

const int kOutlineDirections = 160;

template <typename Made>
std::shared_future<std::map<std::string, Made>> madeOfEach(const MeshFiles& meshes, Made (*make)(const Mesh&)) {
    return std::async(std::launch::async, [&meshes, make] {
        std::vector<const MeshFiles::value_type*> files;
        for (const MeshFiles::value_type& file : meshes) files.push_back(&file);
        std::vector<Made> made(files.size());
        const int kLeaveRoomForTheWindow = 4;
        pathtracer::inParallel(static_cast<int>(files.size()), kLeaveRoomForTheWindow,
                               [&](int i) { made[i] = make(files[i]->second); });
        std::map<std::string, Made> madeOfFile;
        for (size_t i = 0; i < files.size(); ++i) madeOfFile[files[i]->first] = std::move(made[i]);
        return madeOfFile;
    }).share();
}

std::shared_ptr<const Solid> solidOf(const Mesh& mesh) {
    return std::make_shared<const Solid>(studio::makeWelded(mesh));
}

physics::Hull hullOf(const Mesh& mesh) {
    std::vector<Vec3> points;
    for (size_t v = 0; v < mesh.vertices.size(); v += kFloatsPerVertex) {
        points.push_back({mesh.vertices[v], mesh.vertices[v + 1], mesh.vertices[v + 2]});
    }
    return physics::hullAround(std::move(points));
}

}

std::vector<Mat4> RobotModel::linkPoses(const std::vector<double>& joints) const {
    return forwardKinematics(*robot, joints);
}

std::shared_ptr<const RobotModel> makeRobotModel(const Robot& robot, const MeshFiles& meshes,
                                                 const std::vector<double>& foldedJoints) {
    auto model = std::make_shared<RobotModel>();
    model->robot = &robot;
    model->foldedJoints = foldedJoints;
    for (size_t link = 0; link < robot.links.size(); ++link) {
        for (const Visual& visual : robot.links[link].visuals) {
            model->pieces.push_back(
                {static_cast<int>(link), visual.linkFromMesh, visual.meshPath, visual.material == "sts3215"});
            if (static_cast<int>(link) != robot.root) continue;
            for (const Vec3& point : outermostPoints(meshes.at(visual.meshPath), kOutlineDirections)) {
                model->baseOutline.push_back(transformPoint(visual.linkFromMesh, point));
            }
        }
    }
    model->solids = madeOfEach(meshes, solidOf);
    model->hulls = madeOfEach(meshes, hullOf);
    model->armPieces = std::async(std::launch::async, [&robot, &meshes, foldedJoints] {
        return armPiecesOf(robot, meshes, foldedJoints);
    }).share();
    return model;
}

std::vector<Mat4> inWorld(const Mat4& worldFromRobot, std::vector<Mat4> linkPoses) {
    for (Mat4& pose : linkPoses) pose = worldFromRobot * pose;
    return linkPoses;
}
