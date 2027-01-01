#pragma once

#include <map>
#include <string>
#include <vector>

#include "arm_motors.h"
#include "physics/world.h"
#include "stl.h"
#include "urdf.h"

struct ArmPieces {
    std::vector<std::vector<physics::Piece>> ofLink;
    struct Pair {
        int linkA, pieceA, linkB, pieceB;
    };
    std::vector<Pair> passing;
};
ArmPieces armPiecesOf(const Robot& robot, const std::map<std::string, Mesh>& meshes, const std::vector<double>& foldedJoints);

struct Stops {
    double lowest, highest;
};
Stops stopsOf(const Joint& joint);

struct ArmInWorld {
    int base = -1;
    std::vector<int> bodyOfLink;
    std::vector<int> hingeOfJoint;
    int jawJoint = -1;
    int supply = -1;
};
ArmInWorld addArm(physics::World& world, const Robot& robot, const ArmPieces& pieces, const physics::Pose& base,
                  const std::vector<double>& jointValues, const ArmMotors& motors = kArmMotors,
                  physics::Motion motionOfBase = physics::Motion::Still);
