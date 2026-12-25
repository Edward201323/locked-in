#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "../math3d.h"
#include "../pathtracer/engine.h"
#include "../pretend_arm.h"

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegrees = kPi / 180;

struct Point {
    double x = 0;
    double y = 0;
};

struct PointerDrag {
    Point from;
    Point to;
};

enum class ObjectKind { Box, Ball };

struct SceneObject {
    ObjectKind kind;
    double x;
    double y;
};

struct CameraPlacement {
    Vec3 eye;
    Vec3 lookAt;
    double verticalFovDegrees;
};

struct TestInputOptions {
    std::vector<Point> clicks;
    std::vector<PointerDrag> drags;
    std::string pressKeys;
    std::string typeText;
    double scrollNotches = 0;
    std::string script;
};

struct Options {
    std::string urdf = DEFAULT_URDF;
    std::string jointMap = DEFAULT_JOINT_MAP;
    std::string font = DEFAULT_FONT;
    std::string normals = DEFAULT_NORMALS;
    std::string streamerDir = DEFAULT_STREAMER_DIR;
    std::string screenshotsDir;
    std::string videosDir;
    int port = 18400;

    bool followLiveArm = false;
    std::string playRecording;
    std::optional<Pose> fixedPose;
    double viewAzimuthDegrees = -55;
    double viewElevationDegrees = 17;
    std::optional<CameraPlacement> cameraPlacement;
    std::string style;
    bool menuHidden = false;
    bool tableGrid = false;
    int windowWidth = 1280;
    int windowHeight = 800;
    std::vector<SceneObject> objects;

    bool dumpForwardKinematics = false;
    int inverseKinematicsTrials = 0;
    std::string checkTable;
    std::string checkSelf;
    std::string screenshot;
    double screenshotAfterSeconds = 0;
    int benchFrames = 0;
    std::string frameLog;
    std::string traced;
    std::string traceLinear;
    bool traceOnCpu = false;
    pathtracer::Settings trace;

    TestInputOptions testInput;
};

void useBundledFilesWhereDefaultsAreMissing(Options& options);
void putPythonOnPath();
bool parseOptions(int argc, char** argv, Options& options);
Pose poseFromDegrees(Pose pose);
