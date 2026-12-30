#include "arm_body.h"

#include <algorithm>

#include "kinematics.h"
#include "materials.h"
#include "physics/hull.h"
#include "physics/nearest.h"

namespace {

using physics::Pose;

const char* const kGripperJoint = "gripper";

// How much farther the joints turn than the URDF says. Its angles and those of the real arm agree to about 3 degrees
// (joint_map.txt): at rest the real shoulder is 1.8 degrees past the URDF's stop. And the real gripper opens to 112 degrees
// where the URDF says 100, but closes no farther.
struct ExtraTravelDegrees {
    double below, above;  // Degrees.
};
const ExtraTravelDegrees kExtraTravel{3, 3}, kExtraTravelOfGripper{0, 12.5};

// Parts of which the hull would fill a gap that must stay open are cut in two, across an axis of the file at a place in
// metres: the two fingers, each from what holds it.
struct CutAcrossGap {
    const char* file;
    Vec3 normal;
    double at;
};
const CutAcrossGap kCutsThatFreeTheFingers[] = {{"wrist_roll_follower_so101_v1.stl", {0, 0, 1}, 0.039}, {"moving_jaw_so101_v1.stl", {0, 1, 0}, -0.022}};

bool endsWith(const std::string& text, const std::string& end) {
    return text.size() >= end.size() && text.compare(text.size() - end.size(), end.size(), end) == 0;
}

std::vector<Vec3> cornersOf(const Mesh& mesh) {
    std::vector<Vec3> corners;
    for (size_t i = 0; i < mesh.vertices.size(); i += kFloatsPerVertex) {
        corners.push_back({mesh.vertices[i], mesh.vertices[i + 1], mesh.vertices[i + 2]});
    }
    return corners;
}

// The corners of the triangles on one side of a cut, and where it goes through their sides.
std::vector<Vec3> cornersBeyond(const std::vector<Vec3>& corners, const CutAcrossGap& cut, double sign) {
    const auto depth = [&](Vec3 p) { return sign * (dot(cut.normal, p) - cut.at); };
    std::vector<Vec3> found;
    for (size_t t = 0; t < corners.size(); t += 3) {
        for (int k = 0; k < 3; ++k) {
            const Vec3 from = corners[t + k], to = corners[t + (k + 1) % 3];
            const double a = depth(from), b = depth(to);
            if (a >= 0) found.push_back(from);
            if ((a < 0) != (b < 0)) found.push_back(from + (to - from) * (a / (a - b)));
        }
    }
    return found;
}

// Turns z into the axis.
physics::Quat turnFromZTo(Vec3 axis) {
    const Vec3 z = normalize(axis), across = std::fabs(z.x) < 0.6 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    if (z.z == 1) return {};
    const Vec3 y = normalize(cross(z, across));
    return physics::quatOf({cross(y, z), y, z});
}

}

// All of the arm is printed plastic, and so has the friction of every other plastic part: 0.4 on a table top. That is an
// estimate, and it decides when a loose arm slides. Printed on printed plastic was measured at 0.12 to 0.38, by how it lay
// (doi.org/10.1177/1464420720978997), and nothing was found for printed plastic on a table. To measure this arm's: tilt a board
// under it, folded, until it slides. The tangent of that angle is the friction.
ArmPieces armPiecesOf(const Robot& robot, const std::map<std::string, Mesh>& meshes, const std::vector<double>& foldedJoints) {
    ArmPieces pieces;
    pieces.ofLink.resize(robot.links.size());
    for (size_t link = 0; link < robot.links.size(); ++link) {
        for (const Visual& visual : robot.links[link].visuals) {
            const std::vector<Vec3> corners = cornersOf(meshes.at(visual.meshPath));
            std::vector<std::vector<Vec3>> parts{corners};
            for (const CutAcrossGap& cut : kCutsThatFreeTheFingers) {
                if (endsWith(visual.meshPath, cut.file)) parts = {cornersBeyond(corners, cut, 1), cornersBeyond(corners, cut, -1)};
            }
            for (std::vector<Vec3>& part : parts) {
                for (Vec3& corner : part) corner = transformPoint(visual.linkFromMesh, corner);
                const physics::Hull hull = physics::hullAround(std::move(part));
                pieces.ofLink[link].push_back({physics::shapeOf(hull), {hull.middle, {}}, physicsOf(kPlastic)});
            }
        }
    }
    const double kClearanceMetres = 0.001;
    const std::vector<Mat4> poses = forwardKinematics(robot, foldedJoints);
    const auto placed = [&](size_t link, const physics::Piece& piece) {
        const Pose at = physics::poseOf(poses[link]) * piece.pose;
        return physics::Placed{piece.shape.get(), at.position, mat3Of(at.turn)};
    };
    for (size_t a = 0; a < poses.size(); ++a) {
        for (size_t b = a + 1; b < poses.size(); ++b) {
            for (size_t i = 0; i < pieces.ofLink[a].size(); ++i) {
                for (size_t k = 0; k < pieces.ofLink[b].size(); ++k) {
                    if (nearest(placed(a, pieces.ofLink[a][i]), placed(b, pieces.ofLink[b][k]), {}).gap > kClearanceMetres) continue;
                    pieces.passing.push_back({static_cast<int>(a), static_cast<int>(i), static_cast<int>(b), static_cast<int>(k)});
                }
            }
        }
    }
    return pieces;
}

ArmInWorld addArm(physics::World& world, const Robot& robot, const ArmPieces& pieces, const Pose& base,
                  const std::vector<double>& jointValues, const ArmMotors& motors, physics::Motion motionOfBase) {
    const int links = static_cast<int>(robot.links.size());
    // Each link's place in the body that it is a part of. The joints come in the order in which they hang on each other.
    std::vector<int> leader(links);
    std::vector<Pose> inBody(links);
    std::vector<int> firstPiece(links);  // Of the link, in that body.
    for (int link = 0; link < links; ++link) leader[link] = link;
    for (const Joint& joint : robot.joints) {
        if (joint.type != JointType::Fixed) continue;
        leader[joint.child] = leader[joint.parent];
        inBody[joint.child] = inBody[joint.parent] * physics::poseOf(joint.origin);
    }

    std::vector<physics::BodyPlan> plans(links);
    std::vector<physics::Mass> masses(links);
    for (int link = 0; link < links; ++link) {
        firstPiece[link] = static_cast<int>(plans[leader[link]].pieces.size());
        for (const physics::Piece& piece : pieces.ofLink[link]) {
            plans[leader[link]].pieces.push_back({piece.shape, inBody[link] * piece.pose, piece.material});
        }
        const physics::Mass& own = robot.links[link].mass;
        if (own.kg > 0) masses[leader[link]] = physics::together(masses[leader[link]], physics::movedBy(own, inBody[link]));
    }

    ArmInWorld arm{-1, std::vector<int>(links, -1), std::vector<int>(robot.joints.size(), -1)};
    arm.supply = world.addSupply({motors.volts, motors.supplyOhms});
    const auto addBody = [&](int link) {
        if (masses[link].kg > 0) plans[link].mass = masses[link];
        const int body = world.add(plans[link]);
        for (int k = 0; k < links; ++k) {
            if (leader[k] == link) arm.bodyOfLink[k] = body;
        }
    };
    plans[robot.root].motion = motionOfBase;
    plans[robot.root].pose = base;
    addBody(robot.root);
    arm.base = arm.bodyOfLink[robot.root];
    for (size_t i = 0; i < robot.joints.size(); ++i) {
        const Joint& joint = robot.joints[i];
        if (joint.type != JointType::Revolute) continue;
        addBody(joint.child);
        const ExtraTravelDegrees more = joint.name == kGripperJoint ? kExtraTravelOfGripper : kExtraTravel;
        const physics::Quat turn = turnFromZTo(joint.axis);
        physics::HingePlan hinge;
        hinge.bodyA = arm.bodyOfLink[joint.parent];
        hinge.bodyB = arm.bodyOfLink[joint.child];
        hinge.inA = inBody[joint.parent] * physics::poseOf(joint.origin) * Pose{{}, turn};
        hinge.inB = {{}, turn};
        hinge.lowest = joint.lower - more.below * kRadiansPerDegree;
        hinge.highest = joint.upper + more.above * kRadiansPerDegree;
        hinge.angle = jointValues[i];
        for (const JointGear& gear : motors.gears) {
            if (joint.name != gear.joint) continue;
            const Servo servo = servoOf(motors.kind, motors.volts, gear.gear);
            hinge.motor = servo.motor;
            hinge.friction = servo.friction;
            hinge.supply = arm.supply;
        }
        arm.hingeOfJoint[i] = world.addHinge(hinge);
        if (joint.name == kGripperJoint) arm.jawJoint = static_cast<int>(i);
    }
    for (const ArmPieces::Pair& pair : pieces.passing) {
        world.letPass(arm.bodyOfLink[pair.linkA], firstPiece[pair.linkA] + pair.pieceA, arm.bodyOfLink[pair.linkB],
                      firstPiece[pair.linkB] + pair.pieceB);
    }
    return arm;
}
