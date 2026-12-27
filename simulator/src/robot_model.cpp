#include "robot_model.h"

#include "kinematics.h"
#include "pathtracer/parallel.h"
#include "styles/studio/geometry.h"

namespace {

const int kOutlineDirections = 160;

using Solids = std::map<std::string, std::shared_ptr<const Solid>>;

Solids solidsOf(const MeshFiles& meshes) {
    std::vector<const MeshFiles::value_type*> files;
    for (const MeshFiles::value_type& file : meshes) files.push_back(&file);
    std::vector<std::shared_ptr<const Solid>> made(files.size());
    const int kLeaveRoomForTheWindow = 4;
    pathtracer::inParallel(static_cast<int>(files.size()), kLeaveRoomForTheWindow,
                           [&](int i) { made[i] = std::make_shared<const Solid>(studio::makeWelded(files[i]->second)); });
    Solids solidOfFile;
    for (size_t i = 0; i < files.size(); ++i) solidOfFile[files[i]->first] = std::move(made[i]);
    return solidOfFile;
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
    model->solids = std::async(std::launch::async, [&meshes] { return solidsOf(meshes); }).share();
    model->armPieces = std::async(std::launch::async, [&robot, &meshes, foldedJoints] {
        return armPiecesOf(robot, meshes, foldedJoints);
    }).share();
    return model;
}

std::vector<Mat4> inWorld(const Mat4& worldFromRobot, std::vector<Mat4> linkPoses) {
    for (Mat4& pose : linkPoses) pose = worldFromRobot * pose;
    return linkPoses;
}
