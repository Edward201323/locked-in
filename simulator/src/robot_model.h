#pragma once

#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "arm_body.h"
#include "math3d.h"
#include "physics/hull.h"
#include "solids/solid.h"
#include "stl.h"
#include "urdf.h"

using MeshFiles = std::map<std::string, Mesh>;

// An SO-101 as a thing in a scene. All that are in it share this one.
struct RobotModel {
    struct Piece {
        int link;
        Mat4 linkFromMesh;
        std::string meshPath;
        bool isServo;
    };

    // Waits for the solids if they are not done yet.
    const std::shared_ptr<const Solid>& solidOf(const Piece& piece) const { return solids.get().at(piece.meshPath); }
    const physics::Hull& hullOf(const Piece& piece) const { return hulls.get().at(piece.meshPath); }
    bool solidsAreReady() const { return solids.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }
    std::vector<Mat4> linkPoses(const std::vector<double>& joints) const;

    const Robot* robot = nullptr;
    std::vector<Piece> pieces;
    std::vector<Vec3> baseOutline;     // What stands on the table. In the robot's own frame, as all else here.
    std::vector<double> foldedJoints;  // At rest.
    // Worked out beside the window's thread.
    std::shared_future<std::map<std::string, std::shared_ptr<const Solid>>> solids;
    std::shared_future<std::map<std::string, physics::Hull>> hulls;
    std::shared_future<ArmPieces> armPieces;  // For the one that moves.
};

// The robot and the meshes have to outlive it.
std::shared_ptr<const RobotModel> makeRobotModel(const Robot& robot, const MeshFiles& meshes,
                                                 const std::vector<double>& foldedJoints);

std::vector<Mat4> inWorld(const Mat4& worldFromRobot, std::vector<Mat4> linkPoses);
