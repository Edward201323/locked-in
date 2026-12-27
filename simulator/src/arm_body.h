#pragma once

#include <map>
#include <string>
#include <vector>

#include "arm_motors.h"
#include "physics/world.h"
#include "stl.h"
#include "urdf.h"

// The arm as bodies on hinges with motors, from its URDF.

// What can touch of the arm: a few convex pieces for each link, in its axes.
struct ArmPieces {
    std::vector<std::vector<physics::Piece>> ofLink;
    // The arm rests folded on itself. Pieces that are in each other there in the model, or almost, never touch.
    struct Pair {
        int linkA, pieceA, linkB, pieceB;
    };
    std::vector<Pair> passing;
};
// `meshes` has the file of every visual, `foldedJoints` one angle for each joint.
ArmPieces armPiecesOf(const Robot& robot, const std::map<std::string, Mesh>& meshes, const std::vector<double>& foldedJoints);

struct ArmInWorld {
    int base = -1;                  // The body of its root.
    std::vector<int> bodyOfLink;    // Links that are fixed to each other are one body.
    std::vector<int> hingeOfJoint;  // -1 for a joint that is fixed.
    int jawHinge = -1;              // The one that opens and closes its fingers, if it has any.
    int supply = -1;                // That feeds all of its motors.
};
// Its root is at `base`, where it stands still or is free. `jointValues` has one angle for each joint of the robot, and the
// motors hold them.
ArmInWorld addArm(physics::World& world, const Robot& robot, const ArmPieces& pieces, const physics::Pose& base,
                  const std::vector<double>& jointValues, const ArmMotors& motors = kArmMotors,
                  physics::Motion motionOfBase = physics::Motion::Still);
