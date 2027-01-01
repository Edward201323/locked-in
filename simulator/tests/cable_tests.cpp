#include "cable_tests.h"

#include <atomic>
#include <filesystem>
#include <memory>
#include <set>

#include "app/arm_session.h"
#include "app/scene_physics.h"
#include "arm_cables.h"
#include "scene_file.h"
#include "scene_with_arm.h"
#include "solids/touching.h"
#include "styles/studio/geometry.h"

namespace {

const double kMayBeInsideMetres = 0.0002;
const Vec3 kPlugInServo{-0.0016, 0.0052, -0.0193};
const std::map<std::string, Pose> kPoses = {
    {"folded", kFoldedPose},
    {"photo", {0, -0.9, 0.75, -1.0, 0, 0.1}},
    {"reaching", {0.3, 0.4, -0.2, 0.6, 0, 0.5}},
    {"up", {0, 0, -1.4, 0, 0.8, 0.3}},
    {"down", {-0.6, -0.3, 0.7, 1.1, -0.7, 0.6}},
};

// Past the limits of the model the arm itself covers plugs, so there no wire can stay out of it.
enum class Travel { OfModel, OfSliders };

struct ArmWithCables {
    SceneWithArm scene{true};
    std::shared_ptr<const ArmCables> cables;
    std::shared_ptr<const RobotModel> robot;

    ArmWithCables() {
        std::string error;
        cables = ArmCables::load(std::filesystem::path(TEST_URDF).parent_path() / "cables.txt", error);
        CHECK_MSG(cables != nullptr, error);
        robot = scene.layout.arm()->robot;
    }

    ServoPlaces servosAt(const std::vector<double>& joints) const {
        const std::vector<Mat4> links = robot->linkPoses(joints);
        ServoPlaces servos;
        size_t found = 0;
        for (const RobotModel::Piece& piece : robot->pieces) {
            if (piece.isServo) servos.at(found++) = links[piece.link] * piece.linkFromMesh;
        }
        CHECK(found == servos.size());
        return servos;
    }

    std::vector<double> randomJoints(Random& random, Travel travel) const {
        std::vector<double> joints = robot->foldedJoints;
        for (int k = 0; k < kJointCount; ++k) {
            const auto [low, high] = travelOf(k, travel);
            joints[scene.arm.jointMaps[k].modelJoint] = random.between(low, high);
        }
        return joints;
    }

    std::vector<double> jointsAtEnd(bool isLowest) const {
        std::vector<double> joints = robot->foldedJoints;
        for (int k = 0; k < kJointCount; ++k) joints[scene.arm.jointMaps[k].modelJoint] = isLowest ? travelOf(k, Travel::OfSliders).first : travelOf(k, Travel::OfSliders).second;
        return joints;
    }

    std::pair<double, double> travelOf(int k, Travel travel) const {
        const ArmToModelJoint& map = scene.arm.jointMaps[k];
        const Joint& joint = robot->robot->joints[map.modelJoint];
        if (travel == Travel::OfModel) return {joint.lower, joint.upper};
        return {std::min(joint.lower, map.offsetRadians + map.scale * scene.arm.lowestTold[k]),
                std::max(joint.upper, map.offsetRadians + map.scale * scene.arm.highestTold[k])};
    }
};

const ArmWithCables& arm() {
    static const ArmWithCables made;
    return made;
}

// The middle of a wire, thinner than the wire by what may be inside: if this touches plastic, the wire is in too deep.
std::shared_ptr<const Solid> coreOfWire(double lengthMetres) {
    const double radius = kWireRadiusMetres - kMayBeInsideMetres;
    Mesh mesh;
    for (const Triangle& t : cylinderTriangles(radius, lengthMetres, 10)) {
        for (const Vec3& p : t) {
            for (const double value : {p.x, p.y, p.z, 0.0, 0.0, 0.0}) mesh.vertices.push_back(static_cast<float>(value));
        }
    }
    setFacetNormalsAndBounds(mesh);
    return std::make_shared<const Solid>(studio::makeWelded(mesh));
}

struct Depths {
    int poses = 0;
    std::array<int, kCablesOfArm> posesInside{};
    std::array<std::string, kCablesOfArm> where;
};

bool isPlugInUpperArm(int cable, int piece, const std::string& mesh, const std::vector<double>& joints) {
    const double kUpperArmCoversPlugBelowDegrees = -102;
    return cable == 1 && piece < 2 && mesh.find("upper_arm") != std::string::npos && joints[arm().scene.arm.jointMaps[1].modelJoint] < kUpperArmCoversPlugBelowDegrees * kRadiansPerDegree;
}

void lookForWiresInPlastic(const std::vector<double>& joints, const std::string& pose, Depths& depths) {
    static std::map<int, std::shared_ptr<const Solid>> coreOfLength;
    const double kStartsBeyondPlugMetres = 0.0015;
    const std::vector<Mat4> links = arm().robot->linkPoses(joints);
    std::vector<Body> parts;
    for (const RobotModel::Piece& piece : arm().robot->pieces) {
        Body body;
        body.add(PlacedSolid(arm().robot->solidOf(piece), links[piece.link] * piece.linkFromMesh));
        parts.push_back(body);
    }
    const std::vector<Mat4> pieces = arm().cables->roomFromPieces(arm().servosAt(joints));
    CHECK(pieces.size() == kCablesOfArm * kPiecesOfCable);
    std::array<bool, kCablesOfArm> isInside{};
    for (size_t i = 0; i < pieces.size(); ++i) {
        const int cable = static_cast<int>(i) / kPiecesOfCable, number = static_cast<int>(i) % kPiecesOfCable;
        const double metres = length(turned(pieces[i], {0, 0, 1}));
        const bool isFirst = number == 0, isLast = number == kPiecesOfCable - 1;
        const double from = isFirst ? kStartsBeyondPlugMetres : 0;
        const double to = metres - (isLast ? kStartsBeyondPlugMetres : 0);
        std::shared_ptr<const Solid>& core = coreOfLength[static_cast<int>(std::lround((to - from) / 0.0001))];
        if (!core) core = coreOfWire(to - from);
        const Mat4 rigid = pieces[i] * scaling({1, 1, 1 / metres});
        for (const int wire : {-1, 0, 1}) {
            Body body;
            body.add(PlacedSolid(core, rigid * translation({wire * kBetweenWiresMetres, 0, from})));
            for (size_t part = 0; part < parts.size(); ++part) {
                const std::string& mesh = arm().robot->pieces[part].meshPath;
                if (isPlugInUpperArm(cable, number, mesh, joints) || !areInsideEachOther(body, parts[part])) continue;
                isInside[cable] = true;
                if (depths.where[cable].size() < 600) {
                    depths.where[cable] += "\n        " + pose + ": piece " + std::to_string(number) + " in " +
                                           std::filesystem::path(mesh).filename().string();
                }
            }
        }
    }
    ++depths.poses;
    for (int cable = 0; cable < kCablesOfArm; ++cable) depths.posesInside[cable] += isInside[cable];
}

void checkMostPosesInside(const Depths& depths, const std::array<double, kCablesOfArm>& mostShares) {
    for (int cable = 0; cable < kCablesOfArm; ++cable) {
        CHECK_MSG(depths.posesInside[cable] <= mostShares[cable] * depths.poses,
                  "cable " + std::to_string(cable + 1) + " in " + std::to_string(depths.posesInside[cable]) + " of " +
                      std::to_string(depths.poses) + " poses" + depths.where[cable]);
    }
}

bool canArmTake(const std::vector<double>& joints) {
    static const ArmCollision collision = [] {
        ArmCollision made(arm().scene.arm, arm().scene.meshes, arm().scene.layout);
        made.ignoreContactsAlreadyIn(arm().robot->linkPoses(arm().robot->foldedJoints));
        return made;
    }();
    const double kSlidersLetItInMetres = 0.0005;
    return collision.nearestParts(arm().robot->linkPoses(joints)).distanceMetres > -kSlidersLetItInMetres;
}

void testStayingOutOfPlastic() {
    test("cables: no wire is more than 0.2 mm inside the arm while each joint goes through all of its travel that the arm lets it, in five poses");
    const int kAngles = 187;
    Depths depths;
    std::set<std::string> swept;
    for (const auto& [name, pose] : kPoses) {
        CHECK_MSG(canArmTake(modelJointsFor(arm().scene.arm, pose)), name);
        for (int moved = 0; moved < kJointCount; ++moved) {
            const int joint = arm().scene.arm.jointMaps[moved].modelJoint;
            const auto travel = arm().travelOf(moved, Travel::OfModel);
            const std::vector<double> inPose = modelJointsFor(arm().scene.arm, pose);
            const double low = std::min(travel.first, inPose[joint]), high = std::max(travel.second, inPose[joint]);
            for (int i = 0; i < kAngles; ++i) {
                std::vector<double> joints = inPose;
                joints[joint] = low + (high - low) * i / (kAngles - 1);
                if (!canArmTake(joints)) continue;
                swept.insert(name + ", " + kStreamedJointNames[moved]);
                lookForWiresInPlastic(joints, name + ", " + kStreamedJointNames[moved] + " " + number(joints[joint] / kRadiansPerDegree), depths);
            }
        }
    }
    CHECK(swept.size() == kPoses.size() * kJointCount);
    CHECK_MSG(depths.poses > 4000, std::to_string(depths.poses));
    checkMostPosesInside(depths, {0, 0, 0, 0, 0});

    test("cables: nor in random poses that the arm can take, apart from the wrist roll's, which touches in up to 3 of 10");
    Random random(1331);
    Depths anywhere;
    while (anywhere.poses < 1000) {
        const std::vector<double> joints = arm().randomJoints(random, Travel::OfModel);
        if (canArmTake(joints)) lookForWiresInPlastic(joints, "random pose " + std::to_string(anywhere.poses), anywhere);
    }
    checkMostPosesInside(anywhere, {0, 0, 0, 0, 0.3});
}

double lengthOf(const CableLine& line) {
    double metres = 0;
    for (int i = 0; i < kPiecesOfCable; ++i) metres += length(line.points[i + 1] - line.points[i]);
    return metres;
}

double farFromPlug(const Mat4& roomFromServo, double side, Vec3 point) {
    return length(point - transformPoint(roomFromServo, {kPlugInServo.x, side * kPlugInServo.y, kPlugInServo.z}));
}

double sideOfPlug(const Mat4& roomFromServo, Vec3 point) {
    return farFromPlug(roomFromServo, 1, point) < farFromPlug(roomFromServo, -1, point) ? 1 : -1;
}

void testLengthAndPlugs() {
    test("cables: each keeps its length and stays at both plugs folded, at both ends of the travel and in random poses, wherever the arm stands");
    Random random(7);
    const std::array<CableLine, kCablesOfArm> folded = arm().cables->linesInRoom(arm().servosAt(arm().robot->foldedJoints));
    const ServoPlaces foldedServos = arm().servosAt(arm().robot->foldedJoints);
    for (int i = 0; i < 500; ++i) {
        ServoPlaces servos = arm().servosAt(i == 0 ? arm().robot->foldedJoints : i < 3 ? arm().jointsAtEnd(i == 1) : arm().randomJoints(random, Travel::OfSliders));
        const Mat4 place = translation(random.direction() * 0.5) * rotationAboutAxis(random.direction(), random.between(0, 6));
        for (Mat4& servo : servos) servo = place * servo;
        const std::array<CableLine, kCablesOfArm> lines = arm().cables->linesInRoom(servos);
        for (int cable = 0; cable < kCablesOfArm; ++cable) {
            CHECK_NEAR(lengthOf(lines[cable]) / lengthOf(folded[cable]), 1, 0.01);
            const double first = sideOfPlug(foldedServos[cable], folded[cable].points.front());
            const double last = sideOfPlug(foldedServos[cable + 1], folded[cable].points.back());
            CHECK(farFromPlug(servos[cable], first, lines[cable].points.front()) < 0.0002);
            CHECK(farFromPlug(servos[cable + 1], last, lines[cable].points.back()) < 0.0002);
        }
    }

    test("cables: no two share a plug");
    for (int cable = 0; cable + 1 < kCablesOfArm; ++cable) CHECK(length(folded[cable].points.back() - folded[cable + 1].points.front()) > 0.005);
}

void testNoJumps() {
    test("cables: when all joints move a little, no wire jumps");
    Random random(99);
    for (int i = 0; i < 400; ++i) {
        const std::vector<double> from = arm().randomJoints(random, Travel::OfSliders), towards = arm().randomJoints(random, Travel::OfSliders);
        const double kLargestTurn = 0.002, kMostMetresPerRadian = 1.2;
        std::vector<double> to = from;
        double turnedInAll = 0;
        for (size_t k = 0; k < to.size(); ++k) {
            const double turn = std::clamp(towards[k] - from[k], -kLargestTurn, kLargestTurn);
            to[k] += turn;
            turnedInAll += std::fabs(turn);
        }
        const auto before = arm().cables->linesInRoom(arm().servosAt(from)), after = arm().cables->linesInRoom(arm().servosAt(to));
        for (int cable = 0; cable < kCablesOfArm; ++cable) {
            for (int k = 0; k <= kPiecesOfCable; ++k) {
                const auto outerWire = [&](const CableLine& line) { return line.points[k] + line.acrossWires[k] * kBetweenWiresMetres; };
                const double moved = length(outerWire(after[cable]) - outerWire(before[cable]));
                CHECK_MSG(moved < turnedInAll * kMostMetresPerRadian, "cable " + std::to_string(cable + 1) + " moved " + number(moved * 1000) + " mm");
            }
        }
    }
}

void testShapesFile(const std::string& folder) {
    test("cables: a file of shapes that is missing or cut short is refused with its name");
    const std::string whole = readFile(std::filesystem::path(TEST_URDF).parent_path() / "cables.txt");
    const std::string path = folder + "/cables.txt";
    std::string error;
    CHECK(!ArmCables::load(path, error) && contains(error, path));
    for (const double share : {0.0, 0.01, 0.5, 0.99}) {
        writeFile(path, whole.substr(0, static_cast<size_t>(share * whole.size())));
        error.clear();
        CHECK(!ArmCables::load(path, error) && contains(error, path));
    }
    writeFile(path, whole);
    CHECK(ArmCables::load(path, error) != nullptr);
}

SceneLayout withCables(SceneLayout layout) {
    for (Part& part : layout.parts) part.hasCables = part.robot != nullptr;
    return layout;
}

void testSavingWithWorld(const std::string& folder) {
    test("cables: they are saved with the world and off in a world from before");
    const std::atomic<bool> kNotCancelled{false};
    const auto savedAndRead = [&](const SceneLayout& layout, const std::string& name) {
        std::string error;
        SavedScene saved, read;
        saved.layout = layout;
        CHECK_MSG(saveScene(folder + "/" + name, saved, error), error);
        CHECK_MSG(openScene(folder + "/" + name, layout.arm()->robot, 1, kNotCancelled, read, error), error);
        return read.layout;
    };
    const SceneLayout without = arm().scene.layout;
    CHECK(savedAndRead(withCables(without), "with").arm()->hasCables);
    CHECK(!savedAndRead(without, "without").arm()->hasCables);
    CHECK(!contains(readFile(folder + "/without/scene.xml"), "cables"));
    CHECK(!(withCables(without) == without));
}

void testPhysicsWithoutThem() {
    test("cables: physics gives the same numbers to the last digit with them");
    const SceneLayout without = arm().scene.layout;
    const auto played = [&](const SceneLayout& layout) {
        ScenePhysics physics;
        std::vector<double> goal = arm().scene.joints({20, -40, 30, 20, 60, 0.5});
        physics.leadArm({goal, false});
        physics.play(layout);
        std::vector<double> all;
        for (int picture = 0; picture < 120; ++picture) {
            physics.letTimePass(1.0 / 60);
            const std::optional<std::vector<double>> joints = physics.armJoints();
            if (joints) all.insert(all.end(), joints->begin(), joints->end());
        }
        return all;
    };
    const std::vector<double> plain = played(without);
    CHECK(plain.size() == 120 * arm().robot->foldedJoints.size());
    CHECK(plain == played(withCables(without)));
}

}

void testCables(const std::string& folder) {
    testShapesFile(folder);
    testLengthAndPlugs();
    testNoJumps();
    testStayingOutOfPlastic();
    testSavingWithWorld(folder);
    testPhysicsWithoutThem();
}
