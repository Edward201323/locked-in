#pragma once

#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "arm_body.h"
#include "math3d.h"
#include "solids/solid.h"
#include "stl.h"
#include "urdf.h"

using MeshFiles = std::map<std::string, Mesh>;

struct RobotModel {
    struct Piece {
        int link;
        Mat4 linkFromMesh;
        std::string meshPath;
        bool isServo;
    };

    const std::shared_ptr<const Solid>& solidOf(const Piece& piece) const { return solids.get().at(piece.meshPath); }
    bool solidsAreReady() const { return solids.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }
    std::vector<Mat4> linkPoses(const std::vector<double>& joints) const;

    const Robot* robot = nullptr;
    std::vector<Piece> pieces;
    std::vector<Vec3> baseOutline;
    std::vector<double> foldedJoints;
    std::shared_future<std::map<std::string, std::shared_ptr<const Solid>>> solids;
    std::shared_future<ArmPieces> armPieces;
};

std::shared_ptr<const RobotModel> makeRobotModel(const Robot& robotThatOutlivesModel, const MeshFiles& meshesThatOutliveModel,
                                                 const std::vector<double>& foldedJoints);

std::vector<Mat4> inWorld(const Mat4& worldFromRobot, std::vector<Mat4> linkPoses);
