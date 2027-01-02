#include "options.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <set>
#include <system_error>

#include <mach-o/dyld.h>

#include "../styles/studio/light_rig.h"
#include "../styles/style.h"
#include "arm_model.h"

namespace {

const char* const kUsage = R"(Usage: simulator [options]
  (no options)             draw the arm and move it from the socket; pick a source from the menu
                           (W A S D or the arrow keys move the camera, with Shift twice as fast, dragging the mouse turns it;
                           1 to 5 pick a view, G switches the grid on what is picked, P saves a picture, Space
                           plays or pauses, Tab hides or shows the menu, Esc lets go of what is picked)
  --live                   start following the real arm at once, as Show it here in the menu does
  --play NAME              start playing streamer/recordings/NAME.txt at once, as clicking it does
  --port N                 UDP port on 127.0.0.1 to listen on (default 18400)
  --pose P L E W R G       hold one pose and ignore the socket: shoulder pan, shoulder lift,
                           elbow flex, wrist flex, wrist roll in degrees, then gripper 0-1
  --view AZIMUTH ELEVATION where the camera starts, in degrees around and above the arm (default -55 17)
  --style NAME             how the scene is drawn, whatever Settings remembers; the styles in this build are listed below
  --light NAME             what lights the scene, as the View page picks it; listed below as well
  --wrist-camera NAME      the camera that the wrist view shows, as Settings picks it: Plain view, or the name in
                           one of the files of --wrist-cameras
  --wrist-cameras FOLDER   where the files of the wrist cameras are (default simulator/wrist_cameras)
  --hide-menu              start with the menu hidden, as the Tab key hides it
  --grid                   start with a 10 cm grid on the table, as the G key switches on
  --object KIND X Y        put a thing next to the arm, X and Y in metres from its base: box (red plastic, 4 cm) or
                           ball (polished steel, 4 cm); may be given several times. Only drawn: the arm goes through it
  --screenshot FILE.png    save one frame and quit; in the traced style the finished picture,
                           or the best there is if the graphics chip gives up on that
  --after SECONDS          with --screenshot: run this long first
  --camera EX EY EZ LX LY LZ FOV  put the camera at E looking at L, in metres, with this vertical
                           field of view in degrees (for matching a photo); overrides --view
  --click X Y              pretend the mouse was clicked there (window points); may be given several
                           times, and the clicks then come 1.5 seconds apart. For testing the menu
  --type TEXT              pretend TEXT was typed, then Enter, once the pretend clicks are done. In it
                           "<" is Backspace, "^" is select all, "[" is the left arrow and "{" is
                           Shift with the left arrow. For testing the menu
  --scroll N               pretend the mouse wheel was turned N notches over the list of recordings
                           (negative scrolls down). For testing the menu
  --drag X0 Y0 X1 Y1       pretend the mouse was pressed at the first point, dragged to the second over a
                           second or so, and let go; may be given several times. Comes after the pretend
                           clicks. For testing the gripper target
  --press KEYS             pretend these shortcut keys were pressed, 1.5 seconds apart, once the pretend
                           clicks and drags are done: 1 2 3 4 5 p g and the space as themselves, P for
                           Shift-P, "<" for Delete, "!" for Enter, "~" for Esc, "|" for Tab. For testing the menu
  --do "STEP; STEP; ..."   work the menu from a list of steps, a quarter of a second apart, for testing:
                             click-on LABEL   click the button, row, tick box or section with that label. CAPTION: LABEL
                                              tells which is meant where two are called the same, as in Light: Studio
                             tick LABEL       tick the box with that label, whether it is on or off, and
                             untick LABEL     take the tick away. Both fail if the box cannot be changed and is the other way
                             slide LABEL F    drag that slider to F, from 0 to 1
                             seek F           drag the playback bar to F, from 0 to 1
                             key NAME         space, delete, enter, esc, tab, 1 to 5, keypad-1 to keypad-5, g, p, P (Shift-P), cmd-z,
                                              cmd-s, or r, which does nothing
                             step             go on by one picture of physics and pause there, also if it was off
                             hold KEY SECONDS  keep w, a, s, d, up, left, down, right, shift, right-shift or cmd down that long,
                                              while the other steps go on. Several can be held at once
                             focus N          give text box N the keyboard (2 a recording's name, 200 scene, 201 part,
                                              202 the Explorer's search, 203 the Toolbox's)
                             type TEXT        type TEXT; the special characters are those of --type
                             click X Y [KEY]  press the mouse at that point of the window, and that key in the same picture
                             drag X0 Y0 X1 Y1 press there, drag to the second point, let go
                             dragball DX DY   drag the gripper's ball that far across the window
                             dragpart NAME DX DY  drag that part of the scene that far across the window
                             liftpart POINTS  drag the arrows above the picked part that far up the window
                             draghandle NAME DX DY  drag that handle of the tool that far across the window.
                                              The state file has their names
                             drop PATH        drop that file on the window, or several with | between them
                             scroll N         turn the wheel N notches over the list
                             wheel X Y N [S]  turn it N notches with the mouse at that point of the window, and with S
                                              again in every frame for S seconds, as a flick on a trackpad does
                             wait SECONDS     do nothing for that long
                             wait-for KEY VALUE SECONDS  wait until "state" would write KEY=VALUE, at most that long
                             pose P L E W R G put the arm on screen there, as --pose does, until a sample arrives
                             resize W H       make the window that big, in points
                             minimize         put the window away, and
                             restore          bring it back
                             state FILE       write what the menu shows and holds to FILE
                             shot FILE.png    save a picture of the whole window
                             close            close the window, as its red button does
                             quit             stop at once
  --frame-log FILE.csv     write one line per frame: when it started, how long it lasted, how long the
                           program worked on it, the age of the sample it drew, and which traced picture was
                           on screen (they are numbered as they are asked for) and how many pixels wide it is
  --bench N                after the steps of --do, draw N frames as fast as they will go, the camera and the arm turning a
                           little each time, say how long the 3D view took on the graphics chip, and quit. In the
                           traced style that is the time from asking for a picture to having it on screen
  --traced FILE.png        path-trace the view instead of drawing it, however long that takes, save the picture and
                           quit. The view is that of --pose, --camera or --view, --size and --grid
                           Most of the next ones also hold for the finished pictures of the traced style:
  --trace-samples N        trace exactly N paths for each pixel (default: until the picture is clean)
  --trace-noise X          how clean that is: how much noise may be left, in steps of the picture's 255 (default 1)
  --trace-seed N           which random numbers to use (default 0); another number gives other noise
  --trace-independent      let chance alone say where samples go, instead of spreading them evenly
  --trace-bounces N        the most surfaces a path may go by (default 24)
  --trace-threads N        how many threads to trace with (default: one for each processor)
  --trace-linear FILE.pfm  save the light itself as well: linear, before glow, film curve and grain
  --trace-engine NAME      which path tracer --traced uses: metal, on the graphics chip, or cpu, the reference (default:
                           metal, or cpu on a Mac that cannot do it, or where SO101_NO_METAL is set)
  --trace-raw              leave whatever noise there is in the picture, to measure how it converges
  --size W H               the window's size in points (default 1280 800)
  --screenshots DIR        where the P key saves its pictures (default: screenshots/ in the project folder)
  --videos DIR             where the V key saves its films of the window (default: videos/ in the project folder)
  --settings FOLDER        where the choices of the Settings page are kept for the next start (default: the folder
                           physics sim in ~/Library/Application Support). With an option for testing and without this one,
                           nothing is kept and nothing that was kept is used
  --streamer DIR           folder holding stream_angles.py, drive_arm.py and recordings/
  --arm-cable PATTERN      which file is there while the real arm is plugged in, for testing. It is only looked for and
                           never opened
  --dump-fk                print every link's transform for the pose and quit (no window)
  --check-table FILE       say whether a recording ever puts the model of the arm into the table, and how
                           far, and quit (no window). FILE is a recording's file, or its name
  --check-self FILE        the same, for one part of the arm going into another
  --check-ik N             try the inverse kinematics on N random poses, say how close it gets, and quit
                           (no window)
  --urdf FILE              robot description to load
  --joint-map FILE         table matching measured values to the model's joints (default simulator/joint_map.txt)
  --calibration FILE       calibration whose ends of travel the arm's joints have (default
                           streamer/reference_calibration.txt)
)";

struct OptionRule {
    const char* name;
    int valueCount;
    void (*apply)(Options& options, char** values);
    std::string (*problemWith)(const std::string& firstValue) = nullptr;
};

std::string problemWithStyle(const std::string& name) {
    if (findStyle(name)) return "";
    return "There is no style called " + name + ". The styles are: " + styleNames() + ".";
}

std::string lightNames() {
    std::string names;
    for (const studio::LightRig& rig : studio::lightRigs()) {
        if (!names.empty()) names += ", ";
        names += rig.name;
    }
    return names;
}

std::string problemWithLight(const std::string& name) {
    if (studio::lightRigNamed(name) >= 0) return "";
    return "There is no light called " + name + ". There are: " + lightNames() + ".";
}

std::string problemWithObject(const std::string& kind) {
    if (kind == "box" || kind == "ball") return "";
    return "There is no object called " + kind + ". There are: box, ball.";
}

std::string problemWithTraceEngine(const std::string& name) {
    if (name == "cpu" || name == "metal" || name == "auto") return "";
    return "There is no path tracer called " + name + ". There are: metal, cpu.";
}

CameraPlacement cameraPlacementFrom(char** values) {
    CameraPlacement camera;
    camera.eye = {std::atof(values[0]), std::atof(values[1]), std::atof(values[2])};
    camera.lookAt = {std::atof(values[3]), std::atof(values[4]), std::atof(values[5])};
    camera.verticalFovDegrees = std::atof(values[6]);
    return camera;
}

Pose poseFrom(char** values) {
    Pose typed;
    for (int k = 0; k < kJointCount; ++k) typed[k] = std::atof(values[k]);
    return poseFromDegrees(typed);
}

SceneObject sceneObjectFrom(char** values) {
    const ObjectKind kind = std::string(values[0]) == "box" ? ObjectKind::Box : ObjectKind::Ball;
    return {kind, std::atof(values[1]), std::atof(values[2])};
}

const OptionRule kOptionRules[] = {
    {"--port", 1, [](Options& o, char** v) { o.port = std::atoi(v[0]); }},
    {"--pose", 6, [](Options& o, char** v) { o.fixedPose = poseFrom(v); }},
    {"--view", 2,
     [](Options& o, char** v) {
         o.viewAzimuthDegrees = std::atof(v[0]);
         o.viewElevationDegrees = std::atof(v[1]);
     }},
    {"--screenshot", 1, [](Options& o, char** v) { o.screenshotPath = v[0]; }},
    {"--camera", 7, [](Options& o, char** v) { o.cameraPlacement = cameraPlacementFrom(v); }},
    {"--after", 1, [](Options& o, char** v) { o.screenshotAfterSeconds = std::atof(v[0]); }},
    {"--dump-fk", 0, [](Options& o, char**) { o.dumpForwardKinematics = true; }},
    {"--check-table", 1, [](Options& o, char** v) { o.checkTableRecording = v[0]; }},
    {"--check-self", 1, [](Options& o, char** v) { o.checkSelfRecording = v[0]; }},
    {"--check-ik", 1, [](Options& o, char** v) { o.inverseKinematicsTrials = std::atoi(v[0]); }},
    {"--urdf", 1, [](Options& o, char** v) { o.urdf = v[0]; }},
    {"--joint-map", 1, [](Options& o, char** v) { o.jointMap = v[0]; }},
    {"--calibration", 1, [](Options& o, char** v) { o.calibration = v[0]; }},
    {"--live", 0, [](Options& o, char**) { o.followLiveArm = true; }},
    {"--play", 1, [](Options& o, char** v) { o.playRecordingName = v[0]; }},
    {"--click", 2, [](Options& o, char** v) { o.testInput.clicks.push_back({std::atof(v[0]), std::atof(v[1])}); }},
    {"--type", 1, [](Options& o, char** v) { o.testInput.typeText = v[0]; }},
    {"--drag", 4,
     [](Options& o, char** v) {
         const Point from{std::atof(v[0]), std::atof(v[1])};
         const Point to{std::atof(v[2]), std::atof(v[3])};
         o.testInput.drags.push_back({from, to});
     }},
    {"--press", 1, [](Options& o, char** v) { o.testInput.pressKeys = v[0]; }},
    {"--do", 1, [](Options& o, char** v) { o.testInput.script = v[0]; }},
    {"--frame-log", 1, [](Options& o, char** v) { o.frameLogPath = v[0]; }},
    {"--style", 1, [](Options& o, char** v) { o.style = v[0]; }, problemWithStyle},
    {"--light", 1, [](Options& o, char** v) { o.lightRigIndex = studio::lightRigNamed(v[0]); }, problemWithLight},
    {"--wrist-camera", 1, [](Options& o, char** v) { o.wristCamera = v[0]; }},
    {"--wrist-cameras", 1, [](Options& o, char** v) { o.wristCamerasDir = v[0]; }},
    {"--hide-menu", 0, [](Options& o, char**) { o.menuHidden = true; }},
    {"--grid", 0, [](Options& o, char**) { o.tableGrid = true; }},
    {"--bench", 1, [](Options& o, char** v) { o.benchFrames = std::atoi(v[0]); }},
    {"--object", 3, [](Options& o, char** v) { o.objects.push_back(sceneObjectFrom(v)); }, problemWithObject},
    {"--traced", 1, [](Options& o, char** v) { o.tracedPath = v[0]; }},
    {"--trace-samples", 1,
     [](Options& o, char** v) { o.traceSettings.samplesPerPixel = std::max(1, std::atoi(v[0])); }},
    {"--trace-noise", 1,
     [](Options& o, char** v) {
         o.traceSettings.allowedNoiseOutOf255 = std::max(0.01f, static_cast<float>(std::atof(v[0])));
     }},
    {"--trace-seed", 1,
     [](Options& o, char** v) { o.traceSettings.seed = static_cast<unsigned int>(std::strtoul(v[0], nullptr, 10)); }},
    {"--trace-bounces", 1, [](Options& o, char** v) { o.traceSettings.mostBounces = std::max(0, std::atoi(v[0])); }},
    {"--trace-threads", 1, [](Options& o, char** v) { o.traceSettings.threads = std::max(0, std::atoi(v[0])); }},
    {"--trace-linear", 1, [](Options& o, char** v) { o.traceLinearPath = v[0]; }},
    {"--trace-engine", 1, [](Options& o, char** v) { o.traceOnCpu = std::string(v[0]) == "cpu"; },
     problemWithTraceEngine},
    {"--trace-independent", 0, [](Options& o, char**) { o.traceSettings.usesBlueNoise = false; }},
    {"--trace-raw", 0, [](Options& o, char**) { o.traceSettings.skipsNoiseFilter = true; }},
    {"--size", 2,
     [](Options& o, char** v) {
         o.windowWidth = std::max(kSmallestWindowWidth, std::atoi(v[0]));
         o.windowHeight = std::max(kSmallestWindowHeight, std::atoi(v[1]));
     }},
    {"--screenshots", 1, [](Options& o, char** v) { o.screenshotsDir = v[0]; }},
    {"--videos", 1, [](Options& o, char** v) { o.videosDir = v[0]; }},
    {"--scroll", 1, [](Options& o, char** v) { o.testInput.scrollNotches = std::atof(v[0]); }},
    {"--settings", 1, [](Options& o, char** v) { o.settingsFolder = v[0]; }},
    {"--streamer", 1, [](Options& o, char** v) { o.streamerDir = v[0]; }},
    {"--arm-cable", 1, [](Options& o, char** v) { o.armCableFiles = {v[0]}; }},
};

const OptionRule* findOptionRule(const std::string& name) {
    for (const OptionRule& rule : kOptionRules) {
        if (name == rule.name) return &rule;
    }
    return nullptr;
}

// Adding an option that a test or script uses by itself would let it change what the user has set.
const std::set<std::string> kOptionsOfSomeoneAtTheWindow = {
    "--port", "--live", "--play", "--view", "--camera", "--style", "--light", "--wrist-camera", "--wrist-cameras", "--hide-menu", "--grid",
    "--object", "--size", "--screenshots", "--videos",
};

std::optional<std::filesystem::path> usualSettingsFolder() {
    const char* const home = std::getenv("HOME");
    if (!home || !*home) return std::nullopt;
    return std::filesystem::path(home) / "Library" / "Application Support" / "physics sim";
}

void printUsage(std::FILE* out) {
    std::fputs(kUsage, out);
    std::fprintf(out, "Styles: %s. The first is the default.\n", styleNames().c_str());
    std::fprintf(out, "Lights: %s. The first is the default.\n", lightNames().c_str());
}

}

void useBundledFilesWhereDefaultsAreMissing(Options& options) {
    char executable[4096];
    uint32_t size = sizeof executable;
    if (_NSGetExecutablePath(executable, &size) != 0) return;

    std::error_code ignored;
    const std::filesystem::path program = std::filesystem::canonical(executable, ignored);
    const std::filesystem::path resources = program.parent_path().parent_path() / "Resources";
    const auto useBundledIfMissing = [&](std::string& file, const char* bundledName) {
        const std::filesystem::path bundled = resources / bundledName;
        if (std::filesystem::exists(file, ignored) || !std::filesystem::exists(bundled, ignored)) return;
        file = bundled.string();
    };
    useBundledIfMissing(options.urdf, "model/so101_new_calib.urdf");
    useBundledIfMissing(options.jointMap, "joint_map.txt");
    useBundledIfMissing(options.calibration, "reference_calibration.txt");
    useBundledIfMissing(options.font, "assets/font.pgm");
    useBundledIfMissing(options.normals, "normals.bin");
    useBundledIfMissing(options.roomPhoto, "assets/small_empty_room_1_white_2k.hdr");
    useBundledIfMissing(options.defaultWorlds, "default_worlds");
    useBundledIfMissing(options.wristCamerasDir, "wrist_cameras");
}

std::filesystem::path projectDir(const Options& options) {
    std::filesystem::path streamerDir = options.streamerDir;
    if (!streamerDir.has_filename()) streamerDir = streamerDir.parent_path();
    return streamerDir.parent_path();
}

void putPythonOnPath() {
    const std::string pythonDir = DEFAULT_PYTHON_DIR;
    const char* const pathVariable = std::getenv("PATH");
    const std::string path = pathVariable ? pathVariable : "";
    const bool alreadyThere = (":" + path + ":").find(":" + pythonDir + ":") != std::string::npos;
    if (pythonDir.empty() || alreadyThere) return;
    setenv("PATH", (pythonDir + ":" + path).c_str(), 1);
}

bool parseOptions(int argc, char** argv, Options& options) {
    int next = 1;
    bool isSomeoneAtTheWindow = true;
    while (next < argc) {
        const std::string name = argv[next];
        char** const values = argv + next + 1;
        const int valuesLeft = argc - next - 1;
        const OptionRule* const rule = findOptionRule(name);
        if (!rule || valuesLeft < rule->valueCount) {
            const bool helpWanted = name == "--help" || name == "-h";
            printUsage(helpWanted ? stdout : stderr);
            return false;
        }
        const std::string problem = rule->problemWith ? rule->problemWith(values[0]) : "";
        if (!problem.empty()) {
            std::fprintf(stderr, "%s\n", problem.c_str());
            return false;
        }
        rule->apply(options, values);
        isSomeoneAtTheWindow = isSomeoneAtTheWindow && kOptionsOfSomeoneAtTheWindow.count(name) > 0;
        next += 1 + rule->valueCount;
    }
    if (!options.settingsFolder && isSomeoneAtTheWindow) options.settingsFolder = usualSettingsFolder();
    return true;
}
