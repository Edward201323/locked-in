#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "app/command_checks.h"
#include "app/options.h"
#include "app/run_window.h"
#include "arm_cables.h"
#include "pathtracer/room_photo.h"
#include "robot_model.h"
#include "scene_layout.h"

namespace {

int failWith(const std::string& error) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
}

}

int main(int argc, char** argv) {
    Options options;
    useBundledFilesWhereDefaultsAreMissing(options);
    putPythonOnPath();
    if (!parseOptions(argc, argv, options)) return 2;
    std::signal(SIGPIPE, SIG_IGN);
    pathtracer::useRoomPhoto(options.roomPhoto);

    std::string error;
    setenv("SO101_JOINT_MAP", std::filesystem::absolute(options.jointMap).string().c_str(), 1);
    Arm arm;
    if (!loadArm(options.urdf, options.jointMap, options.calibration, arm, error)) return failWith(error);
    if (options.dumpForwardKinematics) return dumpForwardKinematics(arm, options.fixedPose.value_or(Pose{}));
    if (options.inverseKinematicsTrials > 0) {
        return checkInverseKinematics(arm, options.inverseKinematicsTrials, options.urdf);
    }

    const std::filesystem::path cables = std::filesystem::path(options.urdf).parent_path() / "cables.txt";
    if (std::filesystem::exists(cables)) {
        arm.cables = ArmCables::load(cables, error);
        if (!arm.cables) return failWith(error);
    }

    MeshFiles meshFiles;
    if (!loadArmMeshes(arm, options.normals, meshFiles, error)) return failWith(error);
    const std::shared_ptr<const RobotModel> robot =
        makeRobotModel(arm.robot, meshFiles, modelJointsFor(arm, kFoldedPose));
    SceneLayout layout = startingLayout(robot);
    for (Part& part : layout.parts) part.hasGrid = options.tableGrid && part.shape == PartShape::Table;
    ArmCollision collision(arm, meshFiles, layout);
    if (!options.checkTableRecording.empty()) {
        return checkRecording(arm, collision, Obstacle::Table, options.checkTableRecording, options.streamerDir);
    }
    if (!options.checkSelfRecording.empty()) {
        return checkRecording(arm, collision, Obstacle::ArmItself, options.checkSelfRecording, options.streamerDir);
    }
    return runWindow(options, arm, meshFiles, collision, layout);
}
