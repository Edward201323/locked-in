#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "../math3d.h"
#include "../pathtracer/engine.h"
#include "../simulated_arm.h"

constexpr int kSmallestWindowWidth = 400;
constexpr int kSmallestWindowHeight = 300;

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
    double xMetres;
    double yMetres;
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
    std::string calibration = DEFAULT_CALIBRATION;
    std::string font = DEFAULT_FONT;
    std::string normals = DEFAULT_NORMALS;
    std::string roomPhoto = DEFAULT_ROOM_PHOTO;
    std::string defaultWorlds = DEFAULT_WORLDS;
    std::string wristCamerasDir = DEFAULT_WRIST_CAMERAS;
    std::string wristCamera;
    std::string streamerDir = DEFAULT_STREAMER_DIR;
    std::vector<std::string> armCableFiles{"/dev/tty.usbmodem*", "/dev/ttyACM*"};
    std::string screenshotsDir;
    std::string videosDir;
    std::optional<std::filesystem::path> settingsFolder;
    int port = 18400;

    bool followLiveArm = false;
    std::string playRecordingName;
    std::optional<Pose> fixedPose;
    double viewAzimuthDegrees = -55;
    double viewElevationDegrees = 17;
    std::optional<CameraPlacement> cameraPlacement;
    std::string style;
    bool menuHidden = false;
    bool tableGrid = false;
    int lightRigIndex = 0;
    int windowWidth = 1280;
    int windowHeight = 800;
    std::vector<SceneObject> objects;

    bool dumpForwardKinematics = false;
    int inverseKinematicsTrials = 0;
    std::string checkTableRecording;
    std::string checkSelfRecording;
    std::string screenshotPath;
    double screenshotAfterSeconds = 0;
    int benchFrames = 0;
    std::string frameLogPath;
    std::string tracedPath;
    std::string traceLinearPath;
    bool traceOnCpu = false;
    pathtracer::Settings traceSettings;

    TestInputOptions testInput;
};

void useBundledFilesWhereDefaultsAreMissing(Options& options);
std::filesystem::path projectDir(const Options& options);
void putPythonOnPath();
bool parseOptions(int argc, char** argv, Options& options);
