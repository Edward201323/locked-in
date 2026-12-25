#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <GLFW/glfw3.h>
#include <OpenGL/gl3.h>
#include <mach-o/dyld.h>

#include "camera.h"
#include "ik.h"
#include "jointmap.h"
#include "kinematics.h"
#include "math3d.h"
#include "normalstore.h"
#include "pathtracer/exposure.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/studio_set.h"
#include "png.h"
#include "pretend_arm.h"
#include "process.h"
#include "renderer.h"
#include "selfcollision.h"
#include "shapes.h"
#include "stl.h"
#include "udp.h"
#include "ui.h"
#include "urdf.h"
#include "video.h"

namespace {

const double kPi = 3.14159265358979323846;
const double kDegrees = kPi / 180;

const char* const kStreamJoints[6] = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                                      "wrist_flex",   "wrist_roll",    "gripper"};

struct Options {
    std::string urdf = DEFAULT_URDF;
    std::string jointMap = DEFAULT_JOINT_MAP;
    std::string font = DEFAULT_FONT;
    std::string normals = DEFAULT_NORMALS;
    std::string streamerDir = DEFAULT_STREAMER_DIR;
    bool live = false;
    std::string play;
    std::vector<std::pair<double, double>> clicks;
    double scroll = 0;
    std::string type;
    std::vector<std::array<double, 4>> drags;
    std::string press;
    std::string script;
    std::string frameLog;
    std::string screenshots;
    std::string videos;
    int port = 18400;
    bool fixedPose = false;
    double pose[6] = {};
    double azimuth = -55, elevation = 17;
    std::string screenshot;
    double after = 0;
    bool placed = false;
    double camera[7] = {};
    bool dumpFk = false;
    int checkIk = 0;
    std::string checkTable;
    std::string checkSelf;
    std::string style;  // empty: the first there is
    bool menuHidden = false;
    bool grid = false;
    int size[2] = {1280, 800};
    int bench = 0;
    struct Object {
        std::string kind;
        double x, y;
    };
    std::vector<Object> objects;
    std::string traced;
    std::string traceLinear;
    std::string traceEngine = "auto";
    pathtracer::Settings trace;
};

const char* const kUsage =
    "Usage: simulator [options]\n"
    "  (no options)             draw the arm and move it from the socket; pick a source from the menu\n"
    "                           (W A S D or the arrow keys move the camera, dragging the mouse turns it;\n"
    "                           R, 1, 2, 3 pick a view, G switches the grid on the table, P saves a picture, Space plays\n"
    "                           or pauses, Tab hides or shows the menu, Esc quits)\n"
    "  --live                   start following the real arm at once, as the menu's Live arm button does\n"
    "  --play NAME              start playing streamer/recordings/NAME.txt at once, as clicking it does\n"
    "  --port N                 UDP port on 127.0.0.1 to listen on (default 18400)\n"
    "  --pose P L E W R G       hold one pose and ignore the socket: shoulder pan, shoulder lift,\n"
    "                           elbow flex, wrist flex, wrist roll in degrees, then gripper 0-1\n"
    "  --view AZIMUTH ELEVATION where the camera starts, in degrees around and above the arm (default -55 17)\n"
    "  --style NAME             how the scene is drawn; the styles in this build are listed below\n"
    "  --hide-menu              start with the menu hidden, as the Tab key hides it\n"
    "  --grid                   start with a 10 cm grid on the table, as the G key switches on\n"
    "  --object KIND X Y        put a thing next to the arm, X and Y in metres from its base: box (red plastic, 4 cm) or\n"
    "                           ball (polished steel, 4 cm); may be given several times. Only drawn: the arm goes through it\n"
    "  --screenshot FILE.png    save one frame and quit; in the traced style the finished picture,\n"
    "                           or the best there is if the graphics chip gives up on that\n"
    "  --after SECONDS          with --screenshot: run this long first\n"
    "  --camera EX EY EZ LX LY LZ FOV  put the camera at E looking at L, in metres, with this vertical\n"
    "                           field of view in degrees (for matching a photo); overrides --view\n"
    "  --click X Y              pretend the mouse was clicked there (window points); may be given several\n"
    "                           times, and the clicks then come 1.5 seconds apart. For testing the menu\n"
    "  --type TEXT              pretend TEXT was typed, then Enter, once the pretend clicks are done. In it\n"
    "                           \"<\" is Backspace, \"^\" is select all, \"[\" is the left arrow and \"{\" is\n"
    "                           Shift with the left arrow. For testing the menu\n"
    "  --scroll N               pretend the mouse wheel was turned N notches over the list of recordings\n"
    "                           (negative scrolls down). For testing the menu\n"
    "  --drag X0 Y0 X1 Y1       pretend the mouse was pressed at the first point, dragged to the second over a\n"
    "                           second or so, and let go; may be given several times. Comes after the pretend\n"
    "                           clicks. For testing the gripper target\n"
    "  --press KEYS             pretend these shortcut keys were pressed, 1.5 seconds apart, once the pretend\n"
    "                           clicks and drags are done: r 1 2 3 p g and the space as themselves, P for Shift-P,\n"
    "                           \"<\" for Delete, \"!\" for Enter, \"~\" for Esc, \"|\" for Tab. For testing the menu\n"
    "  --do \"STEP; STEP; ...\"   work the menu from a list of steps, a quarter of a second apart, for testing:\n"
    "                             click-on LABEL   click the button, row, tick box or section with that label\n"
    "                             slide LABEL F    drag that slider to F, from 0 to 1\n"
    "                             seek F           drag the playback bar to F, from 0 to 1\n"
    "                             key NAME         space, delete, enter, esc, tab, r, 1, 2, 3, g, p or P (Shift-P)\n"
    "                             hold KEY SECONDS  keep w, a, s or d down that long, while the other steps go on\n"
    "                             focus N          give text box N the keyboard (1 new name, 2 rename)\n"
    "                             type TEXT        type TEXT; the special characters are those of --type\n"
    "                             click X Y        press the mouse at that point of the window\n"
    "                             drag X0 Y0 X1 Y1 press there, drag to the second point, let go\n"
    "                             dragball DX DY   drag the gripper's ball that far across the window\n"
    "                             scroll N         turn the wheel N notches over the list\n"
    "                             wheel X Y N [S]  turn it N notches with the mouse at that point of the window, and with S\n"
    "                                              again in every frame for S seconds, as a flick on a trackpad does\n"
    "                             wait SECONDS     do nothing for that long\n"
    "                             wait-for KEY VALUE SECONDS  wait until \"state\" would write KEY=VALUE, at most that long\n"
    "                             pose P L E W R G put the arm on screen there, as --pose does, until a sample arrives\n"
    "                             resize W H       make the window that big, in points\n"
    "                             minimize         put the window away, and\n"
    "                             restore          bring it back\n"
    "                             state FILE       write what the menu shows and holds to FILE\n"
    "                             shot FILE.png    save a picture of the whole window\n"
    "                             close            close the window, as its red button does\n"
    "                             quit             stop at once\n"
    "  --frame-log FILE.csv     write one line per frame: when it started, how long it lasted, how long the\n"
    "                           program worked on it, the age of the sample it drew, and which traced picture was\n"
    "                           on screen (they are numbered as they are asked for) and how many pixels wide it is\n"
    "  --bench N                draw N frames as fast as they will go, the camera and the arm turning a little each\n"
    "                           time, say how long the 3D view took on the graphics chip, and quit. In the traced style\n"
    "                           that is the time from asking for a picture to having it on screen\n"
    "  --traced FILE.png        path-trace the view instead of drawing it, however long that takes, save the picture and\n"
    "                           quit. The view is that of --pose, --camera or --view, --size and --grid\n"
    "                           Most of the next ones also hold for the finished pictures of the traced style:\n"
    "  --trace-samples N        trace exactly N paths for each pixel (default: until the picture is clean)\n"
    "  --trace-noise X          how clean that is: how much noise may be left, in steps of the picture's 255 (default 1)\n"
    "  --trace-seed N           which random numbers to use (default 0); another number gives other noise\n"
    "  --trace-independent      let chance alone say where samples go, instead of spreading them evenly\n"
    "  --trace-bounces N        the most surfaces a path may go by (default 24)\n"
    "  --trace-threads N        how many threads to trace with (default: one for each processor)\n"
    "  --trace-linear FILE.pfm  save the light itself as well: linear, before glow, film curve and grain\n"
    "  --trace-engine NAME      which path tracer --traced uses: metal, on the graphics chip, or cpu, the reference (default:\n"
    "                           metal, or cpu on a Mac that cannot do it, or where SO101_NO_METAL is set)\n"
    "  --trace-raw              leave whatever noise there is in the picture, to measure how it converges\n"
    "  --size W H               the window's size in points (default 1280 800)\n"
    "  --screenshots DIR        where the P key saves its pictures (default: screenshots/ in the project folder)\n"
    "  --videos DIR             where the V key saves its films of the window (default: videos/ in the project folder)\n"
    "  --streamer DIR           folder holding stream_angles.py, drive_arm.py and recordings/\n"
    "  --dump-fk                print every link's transform for the pose and quit (no window)\n"
    "  --check-table FILE       say whether a recording ever puts the model of the arm into the table, and how\n"
    "                           far, and quit (no window). FILE is a recording's file, or its name\n"
    "  --check-self FILE        the same, for one part of the arm going into another\n"
    "  --check-ik N             try the inverse kinematics on N random poses, say how close it gets, and quit\n"
    "                           (no window)\n"
    "  --urdf FILE              robot description to load\n"
    "  --joint-map FILE         table matching measured values to the model's joints (default simulator/joint_map.txt)\n";

bool parseOptions(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string flag = argv[i];
        int left = argc - i - 1;
        if (flag == "--port" && left >= 1) {
            options.port = std::atoi(argv[++i]);
        } else if (flag == "--pose" && left >= 6) {
            options.fixedPose = true;
            for (int k = 0; k < 6; ++k) options.pose[k] = std::atof(argv[++i]) * (k < 5 ? kDegrees : 1);
        } else if (flag == "--view" && left >= 2) {
            options.azimuth = std::atof(argv[++i]);
            options.elevation = std::atof(argv[++i]);
        } else if (flag == "--screenshot" && left >= 1) {
            options.screenshot = argv[++i];
        } else if (flag == "--camera" && left >= 7) {
            options.placed = true;
            for (double& value : options.camera) value = std::atof(argv[++i]);
        } else if (flag == "--after" && left >= 1) {
            options.after = std::atof(argv[++i]);
        } else if (flag == "--dump-fk") {
            options.dumpFk = true;
        } else if (flag == "--check-table" && left >= 1) {
            options.checkTable = argv[++i];
        } else if (flag == "--check-self" && left >= 1) {
            options.checkSelf = argv[++i];
        } else if (flag == "--check-ik" && left >= 1) {
            options.checkIk = std::atoi(argv[++i]);
        } else if (flag == "--urdf" && left >= 1) {
            options.urdf = argv[++i];
        } else if (flag == "--joint-map" && left >= 1) {
            options.jointMap = argv[++i];
        } else if (flag == "--live") {
            options.live = true;
        } else if (flag == "--play" && left >= 1) {
            options.play = argv[++i];
        } else if (flag == "--click" && left >= 2) {
            const double x = std::atof(argv[++i]);
            options.clicks.push_back({x, std::atof(argv[++i])});
        } else if (flag == "--type" && left >= 1) {
            options.type = argv[++i];
        } else if (flag == "--drag" && left >= 4) {
            std::array<double, 4> drag{};
            for (double& value : drag) value = std::atof(argv[++i]);
            options.drags.push_back(drag);
        } else if (flag == "--press" && left >= 1) {
            options.press = argv[++i];
        } else if (flag == "--do" && left >= 1) {
            options.script = argv[++i];
        } else if (flag == "--frame-log" && left >= 1) {
            options.frameLog = argv[++i];
        } else if (flag == "--style" && left >= 1) {
            options.style = argv[++i];
            if (!findStyle(options.style)) {
                std::fprintf(stderr, "There is no style called %s. The styles are: %s.\n", options.style.c_str(), styleNames().c_str());
                return false;
            }
        } else if (flag == "--hide-menu") {
            options.menuHidden = true;
        } else if (flag == "--grid") {
            options.grid = true;
        } else if (flag == "--bench" && left >= 1) {
            options.bench = std::atoi(argv[++i]);
        } else if (flag == "--object" && left >= 3) {
            const std::string kind = argv[++i];
            const double x = std::atof(argv[++i]), y = std::atof(argv[++i]);
            if (kind != "box" && kind != "ball") {
                std::fprintf(stderr, "There is no object called %s. There are: box, ball.\n", kind.c_str());
                return false;
            }
            options.objects.push_back({kind, x, y});
        } else if (flag == "--traced" && left >= 1) {
            options.traced = argv[++i];
        } else if (flag == "--trace-samples" && left >= 1) {
            options.trace.samples = std::max(1, std::atoi(argv[++i]));
        } else if (flag == "--trace-noise" && left >= 1) {
            options.trace.noise = std::max(0.01f, static_cast<float>(std::atof(argv[++i])));
        } else if (flag == "--trace-seed" && left >= 1) {
            options.trace.seed = static_cast<unsigned int>(std::strtoul(argv[++i], nullptr, 10));
        } else if (flag == "--trace-bounces" && left >= 1) {
            options.trace.mostBounces = std::max(0, std::atoi(argv[++i]));
        } else if (flag == "--trace-threads" && left >= 1) {
            options.trace.threads = std::max(0, std::atoi(argv[++i]));
        } else if (flag == "--trace-linear" && left >= 1) {
            options.traceLinear = argv[++i];
        } else if (flag == "--trace-engine" && left >= 1) {
            options.traceEngine = argv[++i];
            if (options.traceEngine != "cpu" && options.traceEngine != "metal" && options.traceEngine != "auto") {
                std::fprintf(stderr, "There is no path tracer called %s. There are: metal, cpu.\n", options.traceEngine.c_str());
                return false;
            }
        } else if (flag == "--trace-independent") {
            options.trace.evenly = false;
        } else if (flag == "--trace-raw") {
            options.trace.raw = true;
        } else if (flag == "--size" && left >= 2) {
            options.size[0] = std::max(400, std::atoi(argv[++i]));
            options.size[1] = std::max(300, std::atoi(argv[++i]));
        } else if (flag == "--screenshots" && left >= 1) {
            options.screenshots = argv[++i];
        } else if (flag == "--videos" && left >= 1) {
            options.videos = argv[++i];
        } else if (flag == "--scroll" && left >= 1) {
            options.scroll = std::atof(argv[++i]);
        } else if (flag == "--streamer" && left >= 1) {
            options.streamerDir = argv[++i];
        } else {
            std::FILE* const out = flag == "--help" || flag == "-h" ? stdout : stderr;
            std::fputs(kUsage, out);
            std::fprintf(out, "Styles: %s. The first is the default.\n", styleNames().c_str());
            return false;
        }
    }
    return true;
}

double unixNow() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

double recordingSeconds(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    auto timeOf = [](const std::string& line, double& t) {
        return !line.empty() && line[0] != '#' && std::sscanf(line.c_str(), "%*s %lf", &t) == 1;
    };
    std::string line;
    double first = 0, last = 0;
    bool found = false;
    while (!found && std::getline(file, line)) found = timeOf(line, first);
    if (!found) return 0;
    file.clear();
    file.seekg(0, std::ios::end);
    const std::streamoff size = file.tellg(), from = std::max<std::streamoff>(0, size - 1024);
    file.seekg(from);
    if (from > 0) std::getline(file, line);
    last = first;
    while (std::getline(file, line)) timeOf(line, last);
    return std::max(0.0, last - first);
}

std::string clockTime(double seconds) {
    const int whole = static_cast<int>(std::max(0.0, seconds));
    char words[32];
    std::snprintf(words, sizeof words, "%d:%02d", whole / 60, whole % 60);
    return words;
}

// For --traced: takes the picture and says what it cost.
bool traceToFile(const Options& options, const Scene& scene, const std::vector<DrawItem>& items, const std::vector<SceneMesh>& meshes, int width,
                 int height) {
    using Clock = std::chrono::steady_clock;
    auto msSince = [](Clock::time_point from) { return std::chrono::duration<double, std::milli>(Clock::now() - from).count(); };
    const Clock::time_point preparing = Clock::now();
    pathtracer::glossTable();
    const double tables = msSince(preparing);
    std::string why;
    const bool metal = options.traceEngine != "cpu" && pathtracer::MetalExposure::available(&why);
    if (options.traceEngine != "cpu" && !metal) std::fprintf(stderr, "Tracing on the processor instead: %s.\n", why.c_str());
    const double shaders = msSince(preparing) - tables;
    pathtracer::StudioSet set;
    const std::shared_ptr<const pathtracer::World> first = set.arrange(items, meshes, scene.tableGrid);
    if (metal) pathtracer::MetalExposure::prepare(*first);
    std::printf("Prepared: meshes %.0f ms, tables %.0f ms, shaders %.0f ms\n", msSince(preparing) - tables - shaders, tables, shaders);

    const Clock::time_point started = Clock::now();
    const std::shared_ptr<const pathtracer::World> world = set.arrange(items, meshes, scene.tableGrid);
    const pathtracer::View view = pathtracer::viewOf(scene.eye, scene.target, scene.verticalFov, width, height);
    std::unique_ptr<pathtracer::Engine> exposure;
    if (metal) exposure = std::make_unique<pathtracer::MetalExposure>(world, view, options.trace);
    else exposure = std::make_unique<pathtracer::Exposure>(world, view, options.trace);
    const double built = msSince(started);
    const Clock::time_point sampling = Clock::now();
    while (exposure->expose(16)) {}
    double sampled = msSince(sampling);
    Clock::time_point developing = Clock::now();
    std::vector<unsigned char> print = exposure->print();
    if (const std::string failure = exposure->failure(); !failure.empty()) {
        std::fprintf(stderr, "Tracing on the processor instead: %s.\n", failure.c_str());
        exposure = std::make_unique<pathtracer::Exposure>(world, view, options.trace);
        while (exposure->expose(16)) {}
        sampled = msSince(sampling), developing = Clock::now();
        print = exposure->print();
    }
    double denoised = 0, developed = msSince(developing);
    const double total = msSince(started);
    if (const auto* onChip = dynamic_cast<const pathtracer::MetalExposure*>(exposure.get())) {
        const pathtracer::MetalExposure::Times chip = onChip->times();
        denoised = options.trace.raw ? 0 : chip.filter, developed -= denoised;
        std::printf("On the chip: samples %.1f ms, filter %.1f ms, developing %.1f ms\n", chip.samples, chip.filter, chip.develop);
    }
    std::printf("Traced %dx%d, %.0f samples, %s: total %.0f ms (build %.1f, sample %.0f, denoise %.0f, develop %.0f)\n", width, height,
                exposure->samplesPerPixel(), dynamic_cast<const pathtracer::MetalExposure*>(exposure.get()) ? "metal" : "cpu", total, built, sampled, denoised, developed);
    if (exposure->lost()) std::fprintf(stderr, "%lld samples were not a number and were left out.\n", exposure->lost());
    if (!options.traceLinear.empty() && !pathtracer::writePfm(options.traceLinear, exposure->picture())) {
        std::fprintf(stderr, "Could not save %s\n", options.traceLinear.c_str());
        return false;
    }
    if (!writePng(options.traced, width, height, print)) {
        std::fprintf(stderr, "Could not save %s\n", options.traced.c_str());
        return false;
    }
    std::printf("Saved %s\n", options.traced.c_str());
    return true;
}

double g_scrolled = 0;
// After a flick on a trackpad macOS goes on sending wheel events for a second or so. Without a gap they are all of one scrolling.
double g_scrolledAt = -1, g_scrollBeganAt = -1;

void onScroll(GLFWwindow*, double, double vertical) {
    const double now = glfwGetTime();
    if (now - g_scrolledAt > 0.1) g_scrollBeganAt = now;
    g_scrolledAt = now;
    g_scrolled += vertical;
}

std::vector<KeyPress> g_presses;
bool g_enter = false, g_escape = false;
bool g_editing = false;
std::vector<std::pair<int, bool>> g_shortcuts;

void onCharacter(GLFWwindow*, unsigned int character) {
    if (character >= 32 && character <= 126) g_presses.push_back({Key::Type, false, false, static_cast<char>(character)});
}

void onKey(GLFWwindow* window, int key, int, int action, int modifiers) {
    if (action == GLFW_RELEASE) return;
    const bool shift = modifiers & GLFW_MOD_SHIFT, option = modifiers & GLFW_MOD_ALT;
    const bool command = modifiers & (GLFW_MOD_SUPER | GLFW_MOD_CONTROL);
    if (key == GLFW_KEY_LEFT) g_presses.push_back({command ? Key::Home : Key::Left, shift, option});
    if (key == GLFW_KEY_RIGHT) g_presses.push_back({command ? Key::End : Key::Right, shift, option});
    if (key == GLFW_KEY_HOME || key == GLFW_KEY_UP) g_presses.push_back({Key::Home, shift});
    if (key == GLFW_KEY_END || key == GLFW_KEY_DOWN) g_presses.push_back({Key::End, shift});
    if (key == GLFW_KEY_BACKSPACE) g_presses.push_back({Key::Backspace, false, option});
    if (key == GLFW_KEY_DELETE) g_presses.push_back({Key::Delete, false, option});
    if (command && key == GLFW_KEY_A) g_presses.push_back({Key::SelectAll});
    if (command && key == GLFW_KEY_C) g_presses.push_back({Key::Copy});
    if (command && key == GLFW_KEY_X) g_presses.push_back({Key::Cut});
    if (command && key == GLFW_KEY_V) {
        if (const char* pasted = glfwGetClipboardString(window)) {
            for (const char* c = pasted; *c; ++c) g_presses.push_back({Key::Type, false, false, *c});
        }
    }
    if (action != GLFW_PRESS) return;
    if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) g_enter = true;
    if (g_editing) {
        if (key == GLFW_KEY_ESCAPE) g_escape = true;
        return;
    }
    if (command) return;
    if (key == GLFW_KEY_KP_ENTER) key = GLFW_KEY_ENTER;
    if (key == GLFW_KEY_BACKSPACE) key = GLFW_KEY_DELETE;
    for (int shortcut : {GLFW_KEY_ESCAPE, GLFW_KEY_ENTER, GLFW_KEY_SPACE, GLFW_KEY_DELETE, GLFW_KEY_R, GLFW_KEY_P,
                         GLFW_KEY_1, GLFW_KEY_2, GLFW_KEY_3, GLFW_KEY_V, GLFW_KEY_G, GLFW_KEY_TAB}) {
        if (key == shortcut) g_shortcuts.push_back({key, shift});
    }
}

}

int main(int argc, char** argv) {
    Options options;
    {
        char path[4096];
        uint32_t size = sizeof path;
        std::error_code failed;
        if (_NSGetExecutablePath(path, &size) == 0) {
            const std::filesystem::path inside = std::filesystem::canonical(path, failed).parent_path().parent_path() / "Resources";
            auto fallBack = [&](std::string& file, const char* bundled) {
                if (!std::filesystem::exists(file, failed) && std::filesystem::exists(inside / bundled, failed)) file = (inside / bundled).string();
            };
            fallBack(options.urdf, "model/so101_new_calib.urdf");
            fallBack(options.jointMap, "joint_map.txt");
            fallBack(options.font, "assets/font.pgm");
            fallBack(options.normals, "normals.bin");
        }
        const std::string python = DEFAULT_PYTHON_DIR, paths = std::getenv("PATH") ? std::getenv("PATH") : "";
        if (!python.empty() && (":" + paths + ":").find(":" + python + ":") == std::string::npos) {
            setenv("PATH", (python + ":" + paths).c_str(), 1);
        }
    }
    if (!parseOptions(argc, argv, options)) return 2;
    if (options.style.empty()) options.style = allStyles().front().name;
    std::signal(SIGPIPE, SIG_IGN);

    std::string error;
    Robot robot;
    if (!loadUrdf(options.urdf, robot, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }

    JointMap maps[6];
    for (int k = 0; k < 6; ++k) {
        maps[k].joint = robot.findJoint(kStreamJoints[k]);
        if (maps[k].joint < 0) {
            std::fprintf(stderr, "%s has no joint named '%s'\n", options.urdf.c_str(), kStreamJoints[k]);
            return 1;
        }
    }
    if (!loadJointMap(options.jointMap, kStreamJoints, maps, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }

    std::vector<double> jointValues(robot.joints.size(), 0.0);
    auto applySample = [&](const double streamed[6]) {
        for (int k = 0; k < 6; ++k) jointValues[maps[k].joint] = maps[k].offset + maps[k].scale * streamed[k];
    };
    Sample sample;
    std::copy(options.pose, options.pose + 6, sample.values);
    applySample(sample.values);

    if (options.dumpFk) {
        std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        for (size_t i = 0; i < robot.links.size(); ++i) {
            std::printf("%s\n", robot.links[i].name.c_str());
            for (int row = 0; row < 4; ++row) {
                std::printf("%.9f %.9f %.9f %.9f\n", world[i].at(row, 0), world[i].at(row, 1), world[i].at(row, 2),
                            world[i].at(row, 3));
            }
        }
        return 0;
    }

    int tipLink = -1;
    for (size_t i = 0; i < robot.links.size(); ++i) {
        if (robot.links[i].name == "gripper_frame_link") tipLink = static_cast<int>(i);
    }
    const int kIkJoints = 4;

    if (options.checkIk > 0) {
        if (tipLink < 0) {
            std::fprintf(stderr, "%s has no link named gripper_frame_link to aim with.\n", options.urdf.c_str());
            return 1;
        }
        std::vector<IkJoint> chain;
        for (int k = 0; k < kIkJoints; ++k) {
            const Joint& joint = robot.joints[maps[k].joint];
            chain.push_back({maps[k].joint, joint.lower, joint.upper});
        }
        unsigned long long state = 184;
        auto random01 = [&]() {
            state = state * 6364136223846793005ULL + 1442695040888963407ULL;
            return static_cast<double>(state >> 11) / 9007199254740992.0;
        };
        auto randomPose = [&]() {
            std::vector<double> values(robot.joints.size(), 0.0);
            for (const IkJoint& j : chain) values[j.joint] = j.lower + random01() * (j.upper - j.lower);
            return values;
        };
        auto tipOf = [&](const std::vector<double>& values) {
            const Mat4 tip = forwardKinematics(robot, values)[tipLink];
            return Vec3{tip.at(0, 3), tip.at(1, 3), tip.at(2, 3)};
        };
        auto insideLimits = [&](const std::vector<double>& values) {
            for (const IkJoint& j : chain) {
                if (values[j.joint] < j.lower - 1e-9 || values[j.joint] > j.upper + 1e-9) return false;
            }
            return true;
        };
        const int trials = options.checkIk;

        int followed = 0;
        double worstOnPath = 0;
        for (int trial = 0; trial < trials; ++trial) {
            const std::vector<double> from = randomPose(), to = randomPose();
            std::vector<double> values = from, along = from;
            double worstHere = 0;
            const int steps = 400;
            for (int step = 1; step <= steps; ++step) {
                for (const IkJoint& j : chain) along[j.joint] = from[j.joint] + (to[j.joint] - from[j.joint]) * step / steps;
                worstHere = std::max(worstHere, solveIk(robot, values, chain, tipLink, tipOf(along), 12));
                if (!insideLimits(values)) {
                    std::fprintf(stderr, "A joint was left outside its limits.\n");
                    return 1;
                }
            }
            if (worstHere < 1e-3) ++followed;
            worstOnPath = std::max(worstOnPath, worstHere);
        }
        std::printf("Inverse kinematics, %d random trials of each kind. No joint ever left its limits.\n", trials);
        std::printf("  Following a moving target: stayed within 1 mm all the way in %d (%.1f%%); furthest behind %.1f mm\n",
                    followed, 100.0 * followed / trials, worstOnPath * 1000);

        int solved = 0, solvedAnywhere = 0;
        for (int trial = 0; trial < trials; ++trial) {
            const Vec3 target = tipOf(randomPose());
            const std::vector<double> start = randomPose();
            std::vector<double> values = start;
            if (solveIk(robot, values, chain, tipLink, target, 300) < 1e-3) ++solved;
            std::vector<double> again = start;
            if (solveIkAnywhere(robot, again, chain, tipLink, target) < 1e-3) ++solvedAnywhere;
            if (!insideLimits(values) || !insideLimits(again)) {
                std::fprintf(stderr, "A joint was left outside its limits.\n");
                return 1;
            }
        }
        std::printf("  Jumping to a far-off target: within 1 mm in %d (%.1f%%) from the starting shape alone,\n"
                    "  and in %d (%.1f%%) when other starting shapes are tried as well\n",
                    solved, 100.0 * solved / trials, solvedAnywhere, 100.0 * solvedAnywhere / trials);
        return followed >= 0.9 * trials && solvedAnywhere >= 0.98 * trials ? 0 : 1;
    }

    std::map<std::string, Mesh> meshFiles;
    size_t triangles = 0, parts = 0;
    for (const Link& link : robot.links) {
        for (const Visual& visual : link.visuals) meshFiles[visual.meshPath];
    }
    int computed = 0;
    if (!loadParts(meshFiles, NormalStore(options.normals), computed, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    for (const Link& link : robot.links) {
        for (const Visual& visual : link.visuals) {
            triangles += meshFiles[visual.meshPath].triangleCount();
            ++parts;
        }
    }

    double floorZ = 0;
    for (const Visual& visual : robot.links[robot.root].visuals) {
        const Mesh& mesh = meshFiles[visual.meshPath];
        for (int corner = 0; corner < 8; ++corner) {
            const Vec3 point{corner & 1 ? mesh.high.x : mesh.low.x, corner & 2 ? mesh.high.y : mesh.low.y,
                             corner & 4 ? mesh.high.z : mesh.low.z};
            floorZ = std::min(floorZ, transformPoint(visual.origin, point).z);
        }
    }
    const double kPlatformWidth = 0.52, kPlatformDepth = 0.40, kPlatformHeight = 0.03;
    const double kPlatformX = 0.09;
    auto floorAt = [&](double x, double y) {
        const bool onPlatform = std::fabs(x - kPlatformX) <= kPlatformWidth / 2 && std::fabs(y) <= kPlatformDepth / 2;
        return onPlatform ? floorZ : floorZ - kPlatformHeight;
    };
    struct BodyPoints {
        int link;
        std::vector<Vec3> points;
    };
    std::vector<BodyPoints> body;
    {
        std::map<std::string, std::vector<Vec3>> outlines;
        for (size_t i = 0; i < robot.links.size(); ++i) {
            BodyPoints part{static_cast<int>(i), {}};
            for (const Visual& visual : robot.links[i].visuals) {
                if (!outlines.count(visual.meshPath)) outlines[visual.meshPath] = outermostPoints(meshFiles[visual.meshPath], 160);
                for (const Vec3& point : outlines[visual.meshPath]) part.points.push_back(transformPoint(visual.origin, point));
            }
            if (!part.points.empty()) body.push_back(part);
        }
    }
    const double kClearance = 0.001;
    auto tableDepthAt = [&](const std::vector<Mat4>& placed) {
        double deepest = -1e300;
        for (const BodyPoints& part : body) {
            if (part.link == robot.root) continue;  // it stands on the table
            for (const Vec3& point : part.points) {
                const Vec3 p = transformPoint(placed[part.link], point);
                deepest = std::max(deepest, floorAt(p.x, p.y) + kClearance - p.z);
            }
        }
        return deepest;
    };
    SelfCollision self(robot, meshFiles);
    const double kSelfClearance = 0.0015;
    auto selfDepthAt = [&](const std::vector<Mat4>& placed) { return kSelfClearance - self.nearest(placed, kSelfClearance).distance; };
    auto depthOf = [&](const std::vector<double>& values) {
        const std::vector<Mat4> placed = forwardKinematics(robot, values);
        return std::max(tableDepthAt(placed), selfDepthAt(placed));
    };

    std::printf("Loaded %s: %zu links, %zu joints, %zu parts from %zu mesh files, %zu triangles.\n",
                robot.name.c_str(), robot.links.size(), robot.joints.size(), parts, meshFiles.size(), triangles);
    if (computed) std::printf("%s has no normals that fit %d of the mesh files, so they were worked out now.\n", options.normals.c_str(), computed);

    if (!options.checkTable.empty() || !options.checkSelf.empty()) {
        const bool table = !options.checkTable.empty();
        const std::string& asked = table ? options.checkTable : options.checkSelf;
        const char* const what = table ? "the table" : "itself";
        std::string path = asked;
        if (!std::filesystem::exists(path)) path = options.streamerDir + "/recordings/" + asked + ".txt";
        std::ifstream file(path);
        if (!file) {
            std::fprintf(stderr, "No recording at %s\n", path.c_str());
            return 1;
        }
        std::string line;
        long long samples = 0, inside = 0;
        double deepest = -1e300, deepestAt = 0, first = 0;
        SelfCollision::Nearest deepestLinks;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#') continue;
            long long seq = 0;
            double t = 0, pose[6];
            if (std::sscanf(line.c_str(), "%lld %lf %lf %lf %lf %lf %lf %lf", &seq, &t, &pose[0], &pose[1], &pose[2], &pose[3],
                            &pose[4], &pose[5]) != 8) {
                continue;
            }
            if (!samples) first = t;
            std::vector<double> values(robot.joints.size(), 0.0);
            for (int k = 0; k < 6; ++k) values[maps[k].joint] = maps[k].offset + maps[k].scale * pose[k];
            const std::vector<Mat4> placed = forwardKinematics(robot, values);
            double depth = 0;
            if (table) {
                depth = tableDepthAt(placed) - kClearance;
            } else {
                if (!samples) self.forgive(placed, kSelfClearance);
                const SelfCollision::Nearest nearest = self.nearest(placed);
                depth = -nearest.distance;
                if (depth > deepest) deepestLinks = nearest;
            }
            if (depth > deepest) deepest = depth, deepestAt = t - first;
            if (depth > 0) ++inside;
            ++samples;
        }
        if (!samples) {
            std::fprintf(stderr, "%s has no samples.\n", path.c_str());
            return 1;
        }
        std::string where;
        if (!table && deepestLinks.linkA >= 0) {
            where = ", " + robot.links[deepestLinks.linkA].name + " and " + robot.links[deepestLinks.linkB].name;
        }
        if (deepest > 0) {
            std::printf("%s: the arm is in %s in %lld of %lld samples, deepest %.1f mm at %.1f s%s.\n", path.c_str(), what, inside,
                        samples, deepest * 1000, deepestAt, where.c_str());
        } else {
            std::printf("%s: the arm stays clear of %s in all %lld samples; nearest %.1f mm at %.1f s%s.\n", path.c_str(), what,
                        samples, -deepest * 1000, deepestAt, where.c_str());
        }
        return deepest > 0 ? 1 : 0;
    }

    // Without a menu, a source or a window to look at: only the arm in the pose of --pose.
    const bool stillPicture = options.fixedPose || !options.traced.empty();
    UdpReceiver receiver;
    if (!stillPicture) {
        if (!receiver.open(options.port, error)) {
            std::fprintf(stderr, "%s\nIs another simulator or `stream_angles.py listen` running?\n", error.c_str());
            return 1;
        }
        std::printf("Listening on 127.0.0.1:%d. Pick a source from the menu in the window.\n", options.port);
    }

    if (!glfwInit()) {
        std::fprintf(stderr, "Could not start GLFW.\n");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    int windowAt[2];
    const char* const windowPos = std::getenv("SO101_WINDOW_POS");
    const bool placeWindow = windowPos && std::sscanf(windowPos, "%d,%d", &windowAt[0], &windowAt[1]) == 2;
    const bool hidden = std::getenv("SO101_HIDDEN") != nullptr || !options.traced.empty();
    if (placeWindow || hidden) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    if (hidden) glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);
    GLFWwindow* window = glfwCreateWindow(options.size[0], options.size[1], "SO-101 Simulator", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Could not open an OpenGL 4.1 window.\n");
        glfwTerminate();
        return 1;
    }
    if (placeWindow && !hidden) {
        glfwSetWindowPos(window, windowAt[0], windowAt[1]);
        glfwShowWindow(window);
    } else if (hidden) {
        // Nobody sees where it is. On the screen with the finest pixels, pictures do not get smaller when another one is plugged in.
        int count = 0, x = 0, y = 0;
        float finest = 0;
        GLFWmonitor** const monitors = glfwGetMonitors(&count);
        for (int i = 0; i < count; ++i) {
            float scale = 0, vertical = 0;
            glfwGetMonitorContentScale(monitors[i], &scale, &vertical);
            if (scale > finest) finest = scale, glfwGetMonitorPos(monitors[i], &x, &y);
        }
        if (count > 0) glfwSetWindowPos(window, x + 40, y + 60);
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(options.bench > 0 ? 0 : 1);
    glfwSetKeyCallback(window, onKey);
    glfwSetScrollCallback(window, onScroll);
    glfwSetCharCallback(window, onCharacter);
    std::printf("W A S D or the arrow keys move the camera; drag with the mouse to turn it. R, 1, 2, 3 pick a view,\n"
                "P saves a picture, Space plays or pauses, Tab hides or shows the menu. Esc quits.\n");

    Renderer renderer(options.trace);
    if (!renderer.setStyle(options.style, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    Ui ui;
    if (!ui.init(options.font, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    struct Part {
        int link, mesh;
        Mat4 origin;
        Role role;
    };
    std::map<std::string, int> meshIds;
    for (const auto& [path, mesh] : meshFiles) meshIds[path] = renderer.addMesh(mesh);
    std::vector<Part> partsToDraw;
    for (size_t i = 0; i < robot.links.size(); ++i) {
        for (const Visual& visual : robot.links[i].visuals) {
            const Role role = visual.material == "sts3215" ? Role::Servo : Role::Printed;
            partsToDraw.push_back({static_cast<int>(i), meshIds[visual.meshPath], visual.origin, role});
        }
    }

    DrawItem platform;
    platform.mesh = renderer.addMesh(makeSlab(kPlatformWidth, kPlatformDepth, kPlatformHeight, 0.03, 0.003));
    platform.model = translation({kPlatformX, 0, floorZ});
    platform.role = Role::Platform;

    std::vector<DrawItem> objects;
    for (const Options::Object& wanted : options.objects) {
        const double size = 0.04, bevel = 0.001, floor = floorAt(wanted.x, wanted.y);
        DrawItem object;
        object.role = Role::Object;
        if (wanted.kind == "box") {
            object.mesh = renderer.addMesh(makeSlab(size, size, size, 2 * bevel, bevel));
            object.model = translation({wanted.x, wanted.y, floor + size});  // a slab's origin is in the middle of its top
            object.material = {{0.75, 0.13, 0.10}, 0.45, 0};
        } else {
            object.mesh = renderer.addMesh(makeSphere(size / 2, 64));
            object.model = translation({wanted.x, wanted.y, floor + size / 2});
            object.material = {{0.80, 0.79, 0.77}, 0.12, 1};
        }
        objects.push_back(object);
    }

    const double kMarkerRadius = 0.011;
    DrawItem marker;
    marker.mesh = renderer.addMesh(makeSphere(kMarkerRadius));
    marker.material.roughness = 0.35;
    marker.role = Role::Marker;

    Scene scene;
    const Vec3 lookedAt{0.07, 0, 0.12};
    const double kMoveSpeed = 0.5;
    const double kTurnPerPixel = 0.2 * kDegrees;
    const double kLowestEye = floorZ - kPlatformHeight + 0.02;
    const double startAzimuth = options.azimuth * kDegrees, startElevation = options.elevation * kDegrees;
    scene.eye = lookedAt + Vec3{std::cos(startElevation) * std::cos(startAzimuth),
                                std::cos(startElevation) * std::sin(startAzimuth), std::sin(startElevation)};
    double heading = std::atan2(lookedAt.y - scene.eye.y, lookedAt.x - scene.eye.x);
    double pitch = -startElevation;
    scene.verticalFov = 38 * kDegrees;
    if (options.placed) {
        const double* c = options.camera;
        scene.eye = {c[0], c[1], c[2]};
        const Vec3 toward = normalize(Vec3{c[3], c[4], c[5]} - scene.eye);
        heading = std::atan2(toward.y, toward.x);
        pitch = std::asin(toward.z);
        scene.verticalFov = c[6] * kDegrees;
    }
    const CameraPose home{scene.eye, heading, pitch};
    auto lookFrom = [&](double azimuth, double elevation) {
        const double a = azimuth * kDegrees, e = elevation * kDegrees;
        const Vec3 eye = lookedAt + Vec3{std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
        return CameraPose{eye, std::atan2(lookedAt.y - eye.y, lookedAt.x - eye.x), -e};
    };
    auto placeCamera = [&](const CameraPose& pose) { scene.eye = pose.eye, heading = pose.heading, pitch = pose.pitch; };
    // The camera is on its way to a view, until it is there or somebody takes over. The arm reaches 0.46 m from lookedAt at most.
    std::optional<CameraGlide> glide;
    double glideStartedAt = 0;
    const CameraRoom cameraRoom{lookedAt, 0.6, floorZ + 0.02};
    const bool cameraGlides = options.screenshot.empty() && options.traced.empty() && options.bench == 0;  // else nobody watches it
    enum View { kHome, kFront, kSide, kTop };
    auto setView = [&](int view) {
        const CameraPose from{scene.eye, heading, pitch};
        const CameraPose to = view == kHome ? home : view == kFront ? lookFrom(0, 12) : view == kSide ? lookFrom(-90, 12) : lookFrom(-90, 89);
        if (!cameraGlides) return placeCamera(to);
        if (glide && glide->end() == to) return;
        if (from == to) return glide.reset();
        std::vector<Vec3> arm;
        const std::vector<Mat4> placed = forwardKinematics(robot, jointValues);
        for (const BodyPoints& part : body) for (const Vec3& point : part.points) arm.push_back(transformPoint(placed[part.link], point));
        glide.emplace(from, to, cameraRoom, arm);
        glideStartedAt = glfwGetTime();
    };

    struct CameraAxes {
        Vec3 forward, right, up;
    };
    auto cameraAxes = [&]() {
        const Vec3 forward{std::cos(pitch) * std::cos(heading), std::cos(pitch) * std::sin(heading), std::sin(pitch)};
        const Vec3 right{std::sin(heading), -std::cos(heading), 0};
        return CameraAxes{forward, right, cross(right, forward)};
    };
    auto rayThrough = [&](double px, double py, double viewWidth, double viewHeight) {
        const CameraAxes axes = cameraAxes();
        const double reach = std::tan(scene.verticalFov / 2);
        const double across = (2 * px / viewWidth - 1) * reach * viewWidth / viewHeight, upwards = (1 - 2 * py / viewHeight) * reach;
        return normalize(axes.forward + axes.right * across + axes.up * upwards);
    };
    auto toView = [&](Vec3 point, double viewWidth, double viewHeight, double& px, double& py, double& depth) {
        const CameraAxes axes = cameraAxes();
        const Vec3 from = point - scene.eye;
        depth = dot(from, axes.forward);
        if (depth < 0.03) return false;
        const double reach = std::tan(scene.verticalFov / 2);
        px = (dot(from, axes.right) / (depth * reach * viewWidth / viewHeight) + 1) / 2 * viewWidth;
        py = (1 - dot(from, axes.up) / (depth * reach)) / 2 * viewHeight;
        return true;
    };

    std::filesystem::path shotsDir = options.screenshots;
    if (options.screenshots.empty()) {
        std::filesystem::path scripts = options.streamerDir;
        if (!scripts.has_filename()) scripts = scripts.parent_path();
        shotsDir = scripts.parent_path() / "screenshots";
    }
    auto stampedName = [&](const std::filesystem::path& folder, const std::string& ending) {
        std::error_code ignored;
        std::filesystem::create_directories(folder, ignored);
        const std::time_t now = std::time(nullptr);
        std::tm local{};
        localtime_r(&now, &local);
        char stamp[40];
        std::strftime(stamp, sizeof stamp, "so101-%Y%m%d-%H%M%S", &local);
        std::string name = std::string(stamp) + ending;
        for (int copy = 2; std::filesystem::exists(folder / name); ++copy) {
            name = std::string(stamp) + "-" + std::to_string(copy) + ending;
        }
        return name;
    };
    auto savePicture = [&](int w, int h) {
        const std::string name = stampedName(shotsDir, ".png");
        if (!writePng((shotsDir / name).string(), w, h, renderer.readPixels(w, h))) {
            std::fprintf(stderr, "Could not save %s\n", (shotsDir / name).string().c_str());
            return std::string();
        }
        std::printf("Saved %s\n", (shotsDir / name).string().c_str());
        return name;
    };
    int wantPicture = 0;
    std::string toast;
    double toastUntil = 0;

    std::filesystem::path videosDir = options.videos;
    if (options.videos.empty()) videosDir = shotsDir.parent_path() / "videos";
    VideoWriter video;
    const double kVideoRate = 60;
    bool wantVideo = false;
    std::string videoName;
    double videoStartedAt = 0, videoPictureAt = 0;
    int videoWidth = 0, videoHeight = 0;
    std::vector<unsigned char> videoPixels;
    auto stopVideo = [&](const std::string& why) {
        std::string problem;
        const double length = glfwGetTime() - videoStartedAt;
        const long pictures = video.frames();
        if (video.finish(problem)) {
            std::printf("Saved %s (%.1f s, %ld pictures)%s\n", (videosDir / videoName).string().c_str(), length, pictures, why.c_str());
            toast = "Saved videos/" + videoName + " (" + clockTime(length) + ")";
        } else {
            std::fprintf(stderr, "Could not save %s: %s\n", (videosDir / videoName).string().c_str(), problem.c_str());
            toast = "Could not save the video";
        }
        toastUntil = glfwGetTime() + 4;
    };
    auto startVideo = [&](int w, int h) {
        videoName = stampedName(videosDir, ".mp4");
        std::string problem;
        if (!video.start((videosDir / videoName).string(), w, h, problem)) {
            std::fprintf(stderr, "Could not record a video: %s\n", problem.c_str());
            toast = "Could not record a video";
            toastUntil = glfwGetTime() + 4;
            return;
        }
        videoWidth = w, videoHeight = h;
        videoStartedAt = glfwGetTime();
        videoPictureAt = -1;
        std::printf("Recording a video of the window to %s\n", (videosDir / videoName).string().c_str());
    };

    // What the window showed when a traced picture was asked for. They come later than that, and `state` says what the one on screen is of.
    struct TracedMoment {
        long number;
        double heading, pitch, joints[6];
        Vec3 eye;
        bool grid;
        int width, height;
    };
    std::deque<TracedMoment> tracedMoments;  // from the one on screen to the newest
    long tracesStarted = 0;
    auto tracedOnScreen = [&]() -> const TracedMoment* {
        const Progress* const progress = renderer.progress();
        for (const TracedMoment& moment : tracedMoments) if (progress && moment.number == progress->moment) return &moment;
        return nullptr;
    };
    auto tracingEnded = [&]() {  // or there is nothing to wait for
        const Progress* const progress = renderer.progress();
        return !progress || progress->state == Progress::State::Done || progress->state == Progress::State::Failed || progress->stuck;
    };
    bool othersReady = false;

    double movedAt = glfwGetTime();
    double mouseX = 0, mouseY = 0;
    bool dragging = false;

    const bool menuShown = !stillPicture;
    // The menu is a rail of icons down the right edge, and beside it the page of the one that is picked, which can be hidden.
    const double kRailWidth = 68, kPageWidth = 272;
    bool menuOpen = !options.menuHidden;
    // The rail's icons, from the top. What each one's page draws is in the list `sections` further down.
    enum SectionId { kArm, kRecordings, kView, kKeys, kSectionCount };
    int shown = kArm;
    double noteHeight = 80;
    auto viewAcross = [&]() {
        int w = 1, h = 1;
        glfwGetWindowSize(window, &w, &h);
        return menuShown ? std::max(w - kRailWidth - (menuOpen ? kPageWidth : 0), 1.0) : w;
    };
    bool wasHeld = false, menuHolds = false;
    enum class Source {
        None,
        Live,
        Recording,
        Record,
        Compose,
        Pose,
        Edit,
        ArmPlayback,
    };
    Source source = Source::None;
    enum class Page { Main, Recording, NewRecording, ConfirmEdit, ConfirmArmPlayback, ConfirmDelete };
    Page page = Page::Main;
    std::string chosen;
    std::string playing;
    std::string notice;
    std::string shownStatus, shownFollowing;
    bool shownWarning = false;
    bool noticeIsError = false;
    ChildProcess streamer;
    const std::string recordingsDir = options.streamerDir + "/recordings";
    const std::string port = std::to_string(options.port);
    std::vector<std::string> recordings;
    std::map<std::string, std::pair<std::filesystem::file_time_type, double>> lengths;
    double playSpeed = 1;
    bool playLoop = false;
    bool playPaused = false;
    double playAt = 0, playTotal = 0;
    double playHeardAt = 0;
    double toldAt = -10;
    double liveVolts = 0, lowestVolts = 0;
    const double kLowVolts = 4.2;
    double scannedAt = -10, recordStartedAt = 0;
    const double kCountdown = 3;
    double countdownUntil = 0;
    std::string pendingCompose;
    bool recLive = false;
    bool finishing = false;
    long long samplesAtGo = 0;
    size_t firstShown = 0;
    double scrollLeftOver = options.scroll;
    bool withRealArm = true;
    bool recordRealArm = true;
    bool editRealArm = true;
    std::string nameTyped;
    bool renaming = false;
    const size_t kLongestName = 22;
    auto trimmed = [](std::string name) {
        while (!name.empty() && name.back() == ' ') name.pop_back();
        while (!name.empty() && name.front() == ' ') name.erase(name.begin());
        return name;
    };

    const char* const kJointLabels[6] = {"Shoulder pan", "Shoulder lift", "Elbow", "Wrist flex", "Wrist roll", "Gripper"};
    bool haveRanges = false;
    bool askedToFinish = false;
    bool quitWhenAtRest = false;
    bool needsGoAhead = false;
    bool backAtRest = false;
    std::vector<std::string> farJoints;
    double sliderLow[6] = {}, sliderHigh[6] = {}, sliderGoal[6] = {};
    std::string armStatus, armProblem, armVoltage;
    auto motorsOn = [&]() { return source == Source::Edit || source == Source::ArmPlayback; };
    // Whether something is going on that has to be finished, or answered, before anything else can be started.
    auto busy = [&]() {
        return motorsOn() || countdownUntil > 0 || source == Source::Record || source == Source::Compose || source == Source::Pose ||
               page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback || page == Page::ConfirmDelete;
    };
    auto busySection = [&]() {
        return source == Source::Edit || source == Source::Pose || (!motorsOn() && page == Page::ConfirmEdit) ? kArm : kRecordings;
    };
    auto sendGoal = [&]() {
        char line[160];
        std::snprintf(line, sizeof line, "%.5f %.5f %.5f %.5f %.5f %.5f\n", sliderGoal[0], sliderGoal[1], sliderGoal[2],
                      sliderGoal[3], sliderGoal[4], sliderGoal[5]);
        streamer.send(line);
    };

    PretendArm led;               // the arm on screen while the sliders lead it
    std::vector<Pose> wayBack;    // once it is told to finish: the poses still ahead of it, the last of them rest
    double restPose[6] = {};
    bool ledReady = false;
    bool quitSent = false;
    double ledAt = 0, finishAskedAt = 0;
    double stuckSince = -1;
    auto asModel = [&](const double* pose) {
        std::vector<double> values(robot.joints.size(), 0.0);
        for (int k = 0; k < 6; ++k) values[maps[k].joint] = maps[k].offset + maps[k].scale * pose[k];
        return values;
    };
    auto asPose = [](const double* values) {
        Pose pose;
        std::copy(values, values + 6, pose.begin());
        return pose;
    };
    const PoseDepth ledDepth = [&](const Pose& pose) { return depthOf(asModel(pose.data())); };
    auto beginFinish = [&]() {
        if (finishing) return;
        finishing = true;
        finishAskedAt = glfwGetTime();
        if (ledReady) wayBack = wayHome(led, asPose(restPose), ledDepth);
    };

    Vec3 ikTarget;
    Vec3 ikGrabOffset;
    bool ikGrabbed = false;
    bool ikHover = false;
    bool ikShown = false;
    double ikMiss = 0;
    auto goalAsModel = [&]() { return asModel(sliderGoal); };
    auto ikChain = [&]() {
        std::vector<IkJoint> chain;
        for (int k = 0; k < kIkJoints; ++k) {
            const double a = maps[k].offset + maps[k].scale * sliderLow[k], b = maps[k].offset + maps[k].scale * sliderHigh[k];
            chain.push_back({maps[k].joint, std::min(a, b), std::max(a, b)});
        }
        return chain;
    };
    auto adoptGoal = [&](const std::vector<double>& values) {
        for (int k = 0; k < kIkJoints; ++k) {
            const double wanted = (values[maps[k].joint] - maps[k].offset) / maps[k].scale;
            sliderGoal[k] = std::min(std::max(wanted, sliderLow[k]), sliderHigh[k]);
        }
    };

    auto start = [&](Source kind, const std::string& name, const std::vector<std::string>& command) {
        notice.clear();
        noticeIsError = false;
        haveRanges = askedToFinish = needsGoAhead = backAtRest = false;
        farJoints.clear();
        armStatus = "Connecting to the arm...";
        armProblem.clear();
        armVoltage.clear();
        playPaused = false;
        playAt = playTotal = liveVolts = lowestVolts = 0;
        recLive = finishing = false;
        ledReady = quitSent = false;
        wayBack.clear();
        stuckSince = -1;
        std::string problem;
        const bool withMotors = kind == Source::Edit || kind == Source::ArmPlayback;
        if (streamer.start(command, problem, withMotors)) {
            source = kind;
            playing = name;
        } else {
            source = Source::None;
            notice = problem;
            noticeIsError = true;
        }
    };
    auto startSource = [&](Source kind, const std::string& name) {
        const std::string scripts = options.streamerDir;
        if (kind == Source::Live) {
            start(kind, name, {scripts + "/stream_angles.py", "--udp-port", port, "live"});
        } else if (kind == Source::Recording) {
            std::vector<std::string> command = {scripts + "/stream_angles.py", "--udp-port", port, "replay",
                                                recordingsDir + "/" + name + ".txt", "--controls", "--speed",
                                                std::to_string(playSpeed)};
            if (playLoop) command.push_back("--loop");
            start(kind, name, command);
        } else if (kind == Source::Record) {
            start(kind, name, {scripts + "/record.py", name, "--udp-port", port, "--armed"});
        } else if (kind == Source::Compose) {
            start(kind, name, {scripts + "/record_sliders.py", name, "--udp-port", port, "--exact"});
        } else if (kind == Source::Pose) {
            start(kind, name, {scripts + "/record_sliders.py", "--no-save", "--udp-port", port, "--exact"});
        } else if (kind == Source::Edit) {
            start(kind, name, {scripts + "/drive_arm.py", "--udp-port", port});
        } else if (kind == Source::ArmPlayback) {
            start(kind, name, {scripts + "/play_on_arm.py", name, "--udp-port", port, "--from-anywhere"});
            streamer.send("\n");
        }
    };
    auto askToFinish = [&]() {
        if (!motorsOn() || askedToFinish) return;
        if (source == Source::Edit) {
            streamer.send("q\n");
        } else {
            streamer.interrupt();
        }
        askedToFinish = true;
        playTotal = 0;
        armStatus = "Going back to rest...";
    };
    auto cancelCountdown = [&]() {
        countdownUntil = 0;
        if (!pendingCompose.empty()) {
            pendingCompose.clear();
            notice = "Cancelled. Nothing was recorded.";
            noticeIsError = false;
        } else if (source == Source::Record) {
            streamer.stop();
        }
    };
    auto togglePause = [&]() {
        playPaused = !playPaused;
        toldAt = glfwGetTime();
        streamer.send(playPaused ? "pause\n" : "resume\n");
    };
    auto nextTakeName = [&]() {
        for (int number = 1;; ++number) {
            char name[32];
            std::snprintf(name, sizeof name, "take-%02d", number);
            if (!std::filesystem::exists(recordingsDir + "/" + name + ".txt")) return std::string(name);
        }
    };
    double shownRate = 0;
    double shownFps = 0;
    double shownLatency = 0;
    if (menuShown && options.live) startSource(Source::Live, "");
    if (menuShown && !options.live && !options.play.empty()) startSource(Source::Recording, options.play);
    scene.tableGrid = options.grid;
    std::vector<DrawItem> items;

    long long frames = 0, framesAtStatus = 0, samplesAtStatus = 0, fresh = 0;
    double latencySum = 0, latencyTotal = 0;
    long long latencyCount = 0, latencyTotalCount = 0;
    const double started = glfwGetTime();
    double statusAt = started;
    bool saved = false;
    std::vector<double> frameTimes, benchTimes;
    const int kBenchWarmUp = 20;
    int benchWidth = 0, benchHeight = 0;
    double lastFrameStart = -1, workMs = 0, drawnAge = 0;
    long long drawnSeq = -1;
    long drawnMoment = 0;
    int drawnWidth = 0;
    std::FILE* frameLog = nullptr;
    if (!options.frameLog.empty()) {
        frameLog = std::fopen(options.frameLog.c_str(), "w");
        if (!frameLog) {
            std::fprintf(stderr, "Could not write %s\n", options.frameLog.c_str());
            glfwTerminate();
            return 1;
        }
        std::fprintf(frameLog, "t_s,frame_ms,work_ms,sample_seq,sample_age_ms,traced,traced_width\n");
    }
    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    const GLFWvidmode* screen = monitor ? glfwGetVideoMode(monitor) : nullptr;
    const double framePeriod = 1.0 / (screen && screen->refreshRate > 0 ? screen->refreshRate : 60);

    std::vector<std::pair<std::string, std::string>> steps;
    {
        std::istringstream in(options.script);
        std::string step;
        while (std::getline(in, step, ';')) {
            const size_t from = step.find_first_not_of(" \t\n");
            if (from == std::string::npos) continue;
            step = step.substr(from, step.find_last_not_of(" \t\n") - from + 1);
            const size_t space = step.find(' ');
            steps.push_back({step.substr(0, space), space == std::string::npos ? "" : step.substr(space + 1)});
        }
    }
    size_t stepsDone = 0;
    double nextStepAt = 0.5;
    bool scriptQuit = false, scriptFailed = false;
    std::string shotPath;
    struct ScriptDrag {
        double from[2], to[2], startedAt = -10;
    } scriptDrag;
    bool scriptClick = false;
    double scriptClickAt[2] = {};
    bool scriptWheel = false;
    double scriptWheelAt[2] = {0, 0}, scriptNotches = 0, scriptWheelsUntil = 0;
    int scriptHolds = 0;
    double scriptHoldsUntil = 0;

    const char* const kPageNames[] = {"Main", "Recording", "NewRecording", "ConfirmEdit", "ConfirmArmPlayback", "ConfirmDelete"};
    const char* const kSourceNames[] = {"None", "Live", "Recording", "Record", "Compose", "Pose", "Edit", "ArmPlayback"};
    std::string waitingFor;  // a line of the state, and until when
    double waitUntil = 0, waitCheckedAt = 0;
    auto describe = [&](std::ostream& out) {
        out.precision(9);
        auto six = [&](const char* name, const double* values) {
            out << name << "=";
            for (int k = 0; k < 6; ++k) out << (k ? " " : "") << values[k];
            out << "\n";
        };
        const double now = glfwGetTime();
        out << "time=" << now - started << "\n";
        out << "page=" << kPageNames[static_cast<int>(page)] << "\n";
        out << "source=" << kSourceNames[static_cast<int>(source)] << "\n";
        out << "status=" << shownStatus << "\n";
        out << "status_is_warning=" << shownWarning << "\n";
        out << "following=" << shownFollowing << "\n";
        out << "toast=" << (now < toastUntil ? toast : "") << "\n";
        out << "controls=";
        for (size_t i = 0; i < ui.drawn().size(); ++i) out << (i ? "|" : "") << ui.drawn()[i];
        out << "\n";
        out << "recordings=";
        for (size_t i = 0; i < recordings.size(); ++i) {
            out << (i ? "|" : "") << recordings[i] << ":" << (lengths.count(recordings[i]) ? lengths[recordings[i]].second : -1.0);
        }
        out << "\n";
        out << "first_shown=" << firstShown << "\n";
        out << "chosen=" << chosen << "\nplaying=" << playing << "\nname_typed=" << nameTyped << "\n";
        out << "editing=" << g_editing << "\n";
        out << "with_real_arm=" << withRealArm << "\nrecord_real_arm=" << recordRealArm << "\nedit_real_arm=" << editRealArm << "\n";
        out << "play_at=" << playAt << "\nplay_total=" << playTotal << "\nplay_paused=" << playPaused << "\n";
        out << "play_speed=" << playSpeed << "\nplay_loop=" << playLoop << "\n";
        out << "countdown_left=" << (countdownUntil > 0 ? countdownUntil - now : 0.0) << "\n";
        out << "rec_live=" << recLive << "\nrec_seconds=" << (recLive ? now - recordStartedAt : 0.0) << "\nfinishing=" << finishing << "\n";
        out << "have_ranges=" << haveRanges << "\n";
        six("slider_goal", sliderGoal);
        six("slider_low", sliderLow);
        six("slider_high", sliderHigh);
        six("led_pose", led.pose.data());
        six("rest_pose", restPose);
        out << "ik_shown=" << ikShown << "\nik_grabbed=" << ikGrabbed << "\nik_miss=" << ikMiss << "\n";
        out << "ik_target=" << ikTarget.x << " " << ikTarget.y << " " << ikTarget.z << "\n";
        double ballX = -1, ballY = -1, depth = 0;
        int w = 1, h = 1;
        glfwGetWindowSize(window, &w, &h);
        if (ikShown) toView(ikTarget, viewAcross(), h, ballX, ballY, depth);
        out << "ik_ball_at=" << ballX << " " << ballY << "\n";
        const std::vector<Mat4> placed = forwardKinematics(robot, jointValues);
        out << "arm_depth=" << tableDepthAt(placed) - kClearance << "\n";
        out << "self_depth=" << -self.nearest(placed).distance << "\n";
        out << "supply_now=" << liveVolts << "\nsupply_lowest=" << lowestVolts << "\n";
        out << "motors_on=" << motorsOn() << "\nasked_to_finish=" << askedToFinish << "\nback_at_rest=" << backAtRest << "\n";
        out << "style=" << renderer.style() << "\n";
        const char* const sectionNames[] = {"Arm", "Recordings", "View", "Keys"};
        static_assert(sizeof sectionNames / sizeof *sectionNames == kSectionCount, "every page has a name");
        out << "menu_open=" << menuOpen << "\nshown=" << sectionNames[shown] << "\nview_width=" << viewAcross() << "\n";
        out << "table_grid=" << scene.tableGrid << "\n";
        out << "eye=" << scene.eye.x << " " << scene.eye.y << " " << scene.eye.z << "\n";
        out << "heading_deg=" << heading / kDegrees << "\npitch_deg=" << pitch / kDegrees << "\ngliding=" << glide.has_value() << "\n";
        out << "samples_received=" << receiver.received << "\nsamples_lost=" << receiver.lost << "\nsamples_malformed=" << receiver.malformed << "\n";
        out << "samples_per_second=" << shownRate << "\nfps=" << shownFps << "\nlatency_ms=" << shownLatency << "\n";
        six("last_sample", sample.values);
        out << "frames=" << frames << "\nwindow=" << w << " " << h << "\n";
        out << "filming=" << video.filming() << "\nvideo_pictures=" << video.frames() << "\n";
        // How far tracing has got, and then what the traced picture on screen shows: nothing after the "=" if there is none.
        const char* const tracedNames[] = {"waiting", "moving", "refining", "done", "failed"};
        const Progress* const progress = renderer.progress();
        const TracedMoment* const traced = tracedOnScreen();
        out << "traced=" << (progress ? tracedNames[static_cast<int>(progress->state)] : "off") << "\n";
        out << "traced_trouble=" << (progress ? progress->trouble : "") << "\ntraces_started=" << tracesStarted << "\n";
        if (traced) {
            out << "traced_moment=" << traced->number << "\ntraced_samples=" << progress->samples << "\ntraced_ms=" << progress->ms << "\n";
            out << "traced_eye=" << traced->eye.x << " " << traced->eye.y << " " << traced->eye.z << "\n";
            out << "traced_heading_deg=" << traced->heading / kDegrees << "\ntraced_pitch_deg=" << traced->pitch / kDegrees << "\n";
            six("traced_joints", traced->joints);
            out << "traced_grid=" << traced->grid << "\ntraced_size=" << traced->width << " " << traced->height << "\n";
        } else {
            for (const char* key : {"moment", "samples", "ms", "eye", "heading_deg", "pitch_deg", "joints", "grid", "size"}) out << "traced_" << key << "=\n";
        }
    };
    auto writeState = [&](const std::string& path) {
        std::ofstream out(path);
        if (out) describe(out);
        return static_cast<bool>(out);
    };

    while (true) {
        if (scriptQuit) break;
        if (glfwWindowShouldClose(window)) {
            // Not while the motors are on, nor in the middle of a recording that has to end at rest.
            if ((!motorsOn() && source != Source::Compose) || quitWhenAtRest) break;
            quitWhenAtRest = true;
            motorsOn() ? askToFinish() : beginFinish();
            glfwSetWindowShouldClose(window, GLFW_FALSE);
        }
        const double frameStart = glfwGetTime();
        if (lastFrameStart >= 0) {
            const double frameMs = (frameStart - lastFrameStart) * 1000;
            frameTimes.push_back(frameMs);
            if (frameLog) {
                std::fprintf(frameLog, "%.4f,%.3f,%.3f,", lastFrameStart - started, frameMs, workMs);
                if (drawnSeq >= 0) {
                    std::fprintf(frameLog, "%lld,%.3f,", drawnSeq, drawnAge * 1000);
                } else {
                    std::fprintf(frameLog, ",,");
                }
                if (drawnMoment > 0) {
                    std::fprintf(frameLog, "%ld,%d\n", drawnMoment, drawnWidth);
                } else {
                    std::fprintf(frameLog, ",\n");
                }
            }
        }
        lastFrameStart = frameStart;
        drawnSeq = -1;

        glfwPollEvents();

        std::vector<std::pair<int, bool>> shortcuts;
        shortcuts.swap(g_shortcuts);
        static size_t pressesDone = 0;
        if (pressesDone < options.press.size() &&
            frameStart - started >= 1.0 + 1.5 * (options.clicks.size() + pressesDone) + 2.0 * options.drags.size()) {
            const char c = options.press[pressesDone++];
            const std::map<char, int> keys = {{'r', GLFW_KEY_R}, {'1', GLFW_KEY_1}, {'2', GLFW_KEY_2},      {'3', GLFW_KEY_3}, {'v', GLFW_KEY_V}, {'g', GLFW_KEY_G},
                                              {'|', GLFW_KEY_TAB},
                                              {'p', GLFW_KEY_P}, {'P', GLFW_KEY_P}, {' ', GLFW_KEY_SPACE},  {'<', GLFW_KEY_DELETE},
                                              {'!', GLFW_KEY_ENTER}, {'~', GLFW_KEY_ESCAPE}};
            if (keys.count(c)) shortcuts.push_back({keys.at(c), c == 'P'});
        }
        if (!waitingFor.empty() && frameStart - waitCheckedAt > 0.03) {
            waitCheckedAt = frameStart;
            std::ostringstream now;
            describe(now);
            const bool there = ("\n" + now.str()).find("\n" + waitingFor + "\n") != std::string::npos;
            if (!there && frameStart > waitUntil) {
                std::fprintf(stderr, "[do] waited in vain for %s\n", waitingFor.c_str());
                scriptFailed = true;
            }
            if (there || frameStart > waitUntil) waitingFor.clear();
        }
        if (stepsDone < steps.size() && frameStart - started >= nextStepAt && waitingFor.empty()) {
            const std::string& verb = steps[stepsDone].first;
            const std::string& rest = steps[stepsDone].second;
            ++stepsDone;
            nextStepAt = frameStart - started + 0.25;
            std::istringstream numbers(rest);
            double a = 0, b = 0, c = 0, d = 0;
            bool understood = true;
            if (verb == "wait") {
                understood = static_cast<bool>(numbers >> a);
                nextStepAt = frameStart - started + a;
            } else if (verb == "wait-for") {
                const size_t first = rest.find(' '), last = rest.rfind(' ');
                understood = first != std::string::npos && last > first;
                if (understood) {
                    waitingFor = rest.substr(0, first) + "=" + rest.substr(first + 1, last - first - 1);
                    waitUntil = frameStart + std::atof(rest.c_str() + last);
                }
            } else if (verb == "pose") {
                double pose[6];
                for (double& value : pose) understood = understood && numbers >> value;
                for (int k = 0; k < 6 && understood; ++k) sample.values[k] = pose[k] * (k < 5 ? kDegrees : 1);
                if (understood) applySample(sample.values);
            } else if (verb == "resize") {
                understood = static_cast<bool>(numbers >> a >> b);
                if (understood) glfwSetWindowSize(window, std::max(400, static_cast<int>(a)), std::max(300, static_cast<int>(b)));
            } else if (verb == "minimize") {
                glfwIconifyWindow(window);
            } else if (verb == "restore") {
                glfwRestoreWindow(window);
            } else if (verb == "click-on") {
                ui.pretendClick(rest);
            } else if (verb == "slide") {
                const size_t space = rest.find_last_of(' ');
                understood = space != std::string::npos;
                if (understood) ui.pretendSlide(rest.substr(0, space), std::atof(rest.c_str() + space + 1));
            } else if (verb == "seek") {
                understood = static_cast<bool>(numbers >> a);
                ui.pretendSeek(a);
            } else if (verb == "key") {
                const std::map<std::string, int> keys = {{"space", GLFW_KEY_SPACE}, {"delete", GLFW_KEY_DELETE}, {"enter", GLFW_KEY_ENTER},
                                                         {"esc", GLFW_KEY_ESCAPE},  {"r", GLFW_KEY_R},           {"1", GLFW_KEY_1},
                                                         {"2", GLFW_KEY_2},         {"3", GLFW_KEY_3},           {"p", GLFW_KEY_P},
                                                         {"v", GLFW_KEY_V},         {"g", GLFW_KEY_G},           {"tab", GLFW_KEY_TAB},
                                                         {"P", GLFW_KEY_P}};
                understood = keys.count(rest) > 0;
                if (understood && g_editing) {
                    if (rest == "enter") g_enter = true;
                    if (rest == "esc") g_escape = true;
                } else if (understood) {
                    shortcuts.push_back({keys.at(rest), rest == "P"});
                }
            } else if (verb == "hold") {
                std::string name;
                const std::map<std::string, int> keys = {{"w", GLFW_KEY_W}, {"a", GLFW_KEY_A}, {"s", GLFW_KEY_S}, {"d", GLFW_KEY_D}};
                understood = numbers >> name >> a && keys.count(name);
                if (understood) scriptHolds = keys.at(name), scriptHoldsUntil = frameStart + a;
            } else if (verb == "focus") {
                understood = static_cast<bool>(numbers >> a);
                ui.focus(static_cast<int>(a));
            } else if (verb == "type") {
                for (char letter : rest) {
                    if (letter == '<') {
                        g_presses.push_back({Key::Backspace});
                    } else if (letter == '^') {
                        g_presses.push_back({Key::SelectAll});
                    } else if (letter == '[') {
                        g_presses.push_back({Key::Left});
                    } else if (letter == '{') {
                        g_presses.push_back({Key::Left, true});
                    } else {
                        g_presses.push_back({Key::Type, false, false, letter});
                    }
                }
            } else if (verb == "click") {
                understood = static_cast<bool>(numbers >> scriptClickAt[0] >> scriptClickAt[1]);
                scriptClick = understood;
            } else if (verb == "wheel") {
                understood = static_cast<bool>(numbers >> scriptWheelAt[0] >> scriptWheelAt[1] >> scriptNotches);
                scriptWheel = understood;
                scriptWheelsUntil = numbers >> a ? frameStart + a : frameStart;
            } else if (verb == "drag" || verb == "dragball") {
                if (verb == "drag") {
                    understood = static_cast<bool>(numbers >> a >> b >> c >> d);
                } else {
                    int w = 1, h = 1;
                    glfwGetWindowSize(window, &w, &h);
                    double depth = 0;
                    understood = static_cast<bool>(numbers >> c >> d) && ikShown && toView(ikTarget, viewAcross(), h, a, b, depth);
                    c += a, d += b;
                }
                if (understood) {
                    scriptDrag.from[0] = a, scriptDrag.from[1] = b, scriptDrag.to[0] = c, scriptDrag.to[1] = d;
                    scriptDrag.startedAt = frameStart;
                }
            } else if (verb == "scroll") {
                understood = static_cast<bool>(numbers >> a);
                scrollLeftOver += a;
            } else if (verb == "state") {
                understood = writeState(rest);
            } else if (verb == "shot") {
                shotPath = rest;
            } else if (verb == "close") {
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            } else if (verb == "quit") {
                scriptQuit = true;
            } else {
                understood = false;
            }
            if (!understood) {
                std::fprintf(stderr, "[do] could not do \"%s %s\"\n", verb.c_str(), rest.c_str());
                scriptFailed = true;
            }
        }
        bool keySpace = false, keyDelete = false, keyEnter = false, keyEscape = false;
        for (const auto& [key, shift] : shortcuts) {
            if (key == GLFW_KEY_R) setView(kHome);
            if (key == GLFW_KEY_1) setView(kFront);
            if (key == GLFW_KEY_2) setView(kSide);
            if (key == GLFW_KEY_3) setView(kTop);
            if (key == GLFW_KEY_P) wantPicture = shift ? 2 : 1;
            if (key == GLFW_KEY_V) wantVideo = true;
            if (key == GLFW_KEY_G) scene.tableGrid = !scene.tableGrid;
            if (key == GLFW_KEY_TAB) menuOpen = !menuOpen;
            keySpace = keySpace || key == GLFW_KEY_SPACE;
            keyDelete = keyDelete || key == GLFW_KEY_DELETE;
            keyEnter = keyEnter || key == GLFW_KEY_ENTER;
            keyEscape = keyEscape || key == GLFW_KEY_ESCAPE;
        }

        double x = 0, y = 0;
        glfwGetCursorPos(window, &x, &y);
        bool held = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS, pretendDrag = false;
        int windowWidth = 1, windowHeight = 1;
        glfwGetWindowSize(window, &windowWidth, &windowHeight);
        const double afterClicks = 1.0 + 1.5 * options.clicks.size();
        for (size_t k = 0; k < options.drags.size(); ++k) {
            const double since = frameStart - started - (afterClicks + 2.0 * k);
            if (since >= 0 && since < 1.3) {
                const std::array<double, 4>& drag = options.drags[k];
                const double along = std::min(since / 1.2, 1.0);
                x = drag[0] + (drag[2] - drag[0]) * along, y = drag[1] + (drag[3] - drag[1]) * along;
                held = pretendDrag = true;
            }
        }
        if (frameStart - scriptDrag.startedAt < 1.3) {
            const double along = std::min((frameStart - scriptDrag.startedAt) / 1.2, 1.0);
            x = scriptDrag.from[0] + (scriptDrag.to[0] - scriptDrag.from[0]) * along;
            y = scriptDrag.from[1] + (scriptDrag.to[1] - scriptDrag.from[1]) * along;
            held = pretendDrag = true;
        }
        const bool pressedNow = held && !wasHeld;
        auto onMenu = [&](double px, double py) { return menuShown && ui.over(px, py); };
        bool clicked = false;
        if (held && !wasHeld && onMenu(x, y)) clicked = menuHolds = true;
        if (!held) menuHolds = false;
        wasHeld = held;
        static size_t clicksDone = 0;
        bool pretendHeld = false;
        if (clicksDone < options.clicks.size() && frameStart - started >= 1.0 + 1.5 * clicksDone) {
            x = options.clicks[clicksDone].first, y = options.clicks[clicksDone].second;
            clicked = pretendHeld = onMenu(x, y);
            ++clicksDone;
        }
        if (scriptClick) {
            x = scriptClickAt[0], y = scriptClickAt[1];
            clicked = pretendHeld = onMenu(x, y);
            scriptClick = false;
        }
        if (scriptWheel) {
            x = scriptWheelAt[0], y = scriptWheelAt[1];
            onScroll(window, 0, scriptNotches);
            if (frameStart >= scriptWheelsUntil) scriptWheel = false;
        }
        double wheel = std::exchange(g_scrolled, 0);  // what nobody has a use for in this frame is not kept for the next

        if (glide) {
            placeCamera(glide->at(frameStart - glideStartedAt));
            const bool scrolling = wheel != 0 && g_scrollBeganAt > glideStartedAt && !onMenu(x, y);
            if (frameStart - glideStartedAt >= CameraGlide::kSeconds || scrolling) glide.reset();
        }

        const double viewPoints = viewAcross();
        const bool ikOn = menuShown && tipLink >= 0 && haveRanges && !finishing && !askedToFinish &&
                          (source == Source::Pose || source == Source::Compose || source == Source::Edit);
        const bool ikLetGo = ikGrabbed && (!held || !ikOn);
        if (ikLetGo) ikGrabbed = false;
        ikHover = false;
        if (ikOn && ikShown && !onMenu(x, y) && !dragging) {
            double ballX = 0, ballY = 0, depth = 0;
            if (toView(ikTarget, viewPoints, windowHeight, ballX, ballY, depth)) {
                const double radius = kMarkerRadius / (depth * std::tan(scene.verticalFov / 2)) * windowHeight / 2;
                const double grabWithin = std::max(14.0, 1.6 * radius);
                ikHover = (x - ballX) * (x - ballX) + (y - ballY) * (y - ballY) <= grabWithin * grabWithin;
                if (ikHover && pressedNow) {
                    ikGrabbed = true;
                    const Vec3 forward = cameraAxes().forward, ray = rayThrough(x, y, viewPoints, windowHeight);
                    ikGrabOffset = ikTarget - (scene.eye + ray * (dot(ikTarget - scene.eye, forward) / dot(ray, forward)));
                }
            }
        }
        const bool turning = held && !menuHolds && !ikGrabbed;
        if (turning || ikGrabbed) glide.reset();
        if (turning != dragging) {
            glfwSetInputMode(window, GLFW_CURSOR, turning ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
            if (!pretendDrag) glfwGetCursorPos(window, &x, &y);  // it may have been put elsewhere
        } else if (turning) {
            heading -= (x - mouseX) * kTurnPerPixel;
            pitch -= (y - mouseY) * kTurnPerPixel;
            pitch = std::max(-89 * kDegrees, std::min(89 * kDegrees, pitch));
        }
        dragging = turning, mouseX = x, mouseY = y;

        auto down = [&](int letter, int arrow) {
            return glfwGetKey(window, letter) == GLFW_PRESS || glfwGetKey(window, arrow) == GLFW_PRESS ||
                   (letter == scriptHolds && frameStart < scriptHoldsUntil);
        };
        const Vec3 facing{std::cos(pitch) * std::cos(heading), std::cos(pitch) * std::sin(heading), std::sin(pitch)};
        const Vec3 sideways{std::sin(heading), -std::cos(heading), 0};
        const double step = g_editing ? 0 : kMoveSpeed * std::min(frameStart - movedAt, 0.1);
        movedAt = frameStart;
        const bool ahead = down(GLFW_KEY_W, GLFW_KEY_UP), back = down(GLFW_KEY_S, GLFW_KEY_DOWN);
        const bool right = down(GLFW_KEY_D, GLFW_KEY_RIGHT), left = down(GLFW_KEY_A, GLFW_KEY_LEFT);
        if (!g_editing && (ahead || back || right || left)) glide.reset();
        scene.eye = scene.eye + facing * (step * (ahead - back)) + sideways * (step * (right - left));
        scene.eye.z = std::max(scene.eye.z, kLowestEye);
        scene.target = scene.eye + facing;
        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        if (width == 0 || height == 0) {
            glfwWaitEventsTimeout(0.1);
            lastFrameStart = -1;
            continue;
        }

        // From when a picture is due nothing moves any more, or a traced one would never be finished. Never before the first few frames,
        // so that it is of what arrives and not of the arm before anything did.
        const bool pictureDue = !options.screenshot.empty() && frames >= 3 && frameStart - started >= options.after;
        if (!stillPicture && !pictureDue && receiver.drain(sample) > 0) {
            applySample(sample.values);
            drawnAge = unixNow() - sample.t;
            drawnSeq = sample.seq;
            latencySum += drawnAge;
            ++latencyCount;
            ++fresh;
        }

        ikShown = false;
        if (ikOn) {
            const std::vector<IkJoint> chain = ikChain();
            std::vector<double> goal = goalAsModel();
            auto tipOf = [&](const std::vector<double>& values) {
                const Mat4 tip = forwardKinematics(robot, values)[tipLink];
                return Vec3{tip.at(0, 3), tip.at(1, 3), tip.at(2, 3)};
            };
            if (ikGrabbed) {
                const Vec3 ray = rayThrough(x, y, viewPoints, windowHeight);
                const Vec3 held3d = ikTarget - ikGrabOffset;
                ikTarget = scene.eye + ray * (dot(held3d - scene.eye, facing) / dot(ray, facing)) + ikGrabOffset;
                ikTarget = ikTarget + facing * (wheel * 0.01);
                wheel = 0;
                ikTarget.z = std::max(ikTarget.z, floorAt(ikTarget.x, ikTarget.y) + 0.005);
                ikMiss = solveIk(robot, goal, chain, tipLink, ikTarget, 20, depthOf);
                double before[6];
                std::copy(sliderGoal, sliderGoal + 6, before);
                adoptGoal(goal);
                if (source == Source::Edit && !std::equal(before, before + 6, sliderGoal)) sendGoal();
            } else {
                if (ikLetGo && ikMiss > 0.003 && source != Source::Edit) {
                    if (solveIkAnywhere(robot, goal, chain, tipLink, ikTarget, 16, depthOf) < 0.003 && depthOf(goal) <= 0) adoptGoal(goal);
                    goal = goalAsModel();
                }
                ikTarget = tipOf(goal);
                ikMiss = 0;
            }
            ikShown = true;
        }

        const double sinceLed = std::min(std::max(frameStart - ledAt, 0.0), 1.0 / 30);
        ledAt = frameStart;
        if (menuShown && ledReady && !quitSent && (source == Source::Pose || source == Source::Compose)) {
            if (!wayBack.empty()) std::copy(wayBack.front().begin(), wayBack.front().end(), sliderGoal);
            const ArmStep step = stepToward(led, asPose(sliderGoal), sinceLed, ledDepth);
            if (step.moved) {
                char line[160];
                std::snprintf(line, sizeof line, "%.5f %.5f %.5f %.5f %.5f %.5f\n", led.pose[0], led.pose[1], led.pose[2], led.pose[3],
                              led.pose[4], led.pose[5]);
                streamer.send(line);
            }
            if (step.moved || !step.blocked) {
                stuckSince = -1;
            } else if (stuckSince < 0) {
                stuckSince = frameStart;
            }
            if (step.blocked && !finishing) {
                const std::vector<Mat4> refused = forwardKinematics(robot, asModel(step.refused.data()));
                const bool byItself = selfDepthAt(refused) > std::max(tableDepthAt(refused), 0.0);
                toast = byItself ? "The arm is in its own way" : "The table is in the way";
                toastUntil = frameStart + 1.2;
            }
            const bool stuck = stuckSince >= 0 && frameStart - stuckSince > 0.4;
            if (stuck && !finishing && !ikGrabbed) {
                std::copy(led.pose.begin(), led.pose.end(), sliderGoal);
                stuckSince = -1;
            }
            if (finishing) {
                // The way back was rehearsed, but not with these very frames, so it can still jam. Then there is another from here.
                if (step.arrived && !wayBack.empty()) wayBack.erase(wayBack.begin());
                if (stuck) wayBack = wayHome(led, asPose(restPose), ledDepth), stuckSince = -1;
                if (wayBack.empty() || frameStart - finishAskedAt > 60) {
                    streamer.send("q\n");
                    quitSent = true;
                }
            }
        } else if (finishing && !quitSent && (source == Source::Pose || source == Source::Compose)) {
            streamer.send("q\n");
            quitSent = true;
        }

        const std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        items.clear();
        items.push_back(platform);
        items.insert(items.end(), objects.begin(), objects.end());
        if (ikShown) {
            marker.material.color = ikMiss > 0.003 ? Vec3{0.86, 0.16, 0.12} : ikGrabbed || ikHover ? Vec3{1.0, 0.66, 0.22} : Vec3{0.96, 0.45, 0.10};
            marker.model = translation(ikTarget);
            items.push_back(marker);
        }
        for (const Part& part : partsToDraw) {
            items.push_back({part.mesh, world[part.link] * part.origin, {}, part.role});
        }
        const int viewWidth = std::max(static_cast<int>(std::lround(viewPoints * width / windowWidth)), 1);
        if (!options.traced.empty()) {
            const bool traced = traceToFile(options, scene, items, renderer.meshes(), viewWidth, height);
            glfwTerminate();
            return traced ? 0 : 1;
        }
        if (options.bench > 0) {
            benchWidth = viewWidth, benchHeight = height;
            glFinish();
            const double benchFrom = glfwGetTime();
            renderer.render(viewWidth, height, frameStart - started, scene, items);
            // A picture taken in the background is looked for again and again until it is there.
            for (const Progress* p = renderer.progress(); p && p->state != Progress::State::Failed && p->moment != p->asked;) {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
                renderer.render(viewWidth, height, frameStart - started, scene, items);
            }
            glFinish();
            benchTimes.push_back((glfwGetTime() - benchFrom) * 1000);
            heading += 0.2 * kDegrees;
            for (int k = 0; k < 5; ++k) jointValues[maps[k].joint] += (benchTimes.size() % 100 < 50 ? 0.2 : -0.2) * kDegrees;
            if (static_cast<int>(benchTimes.size()) >= options.bench + kBenchWarmUp) scriptQuit = true;
        } else if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) && !video.filming() && !wantPicture && shotPath.empty() && options.screenshot.empty()) {
            renderer.rest();  // nobody sees a window that is put away
        } else {
            renderer.render(viewWidth, height, frameStart - started, scene, items);
            if (menuShown && !othersReady && frameStart - started > 0.5) {
                renderer.getReady(viewWidth, height, scene, items);
                othersReady = true;
            }
        }
        drawnMoment = 0;
        if (const Progress* const progress = renderer.progress()) {
            if (progress->asked != tracesStarted) {
                tracesStarted = progress->asked;
                tracedMoments.push_back({tracesStarted, heading, pitch, {}, scene.eye, scene.tableGrid, viewWidth, height});
                std::copy(sample.values, sample.values + 6, tracedMoments.back().joints);
            }
            while (tracedMoments.size() > 1000 || (!tracedMoments.empty() && tracedMoments.front().number < progress->moment)) tracedMoments.pop_front();
            drawnMoment = progress->moment, drawnWidth = progress->width;
        }
        if (wantPicture == 1) {
            const std::string name = savePicture(viewWidth, height);
            toast = name.empty() ? "Could not save the picture" : "Saved screenshots/" + name;
            toastUntil = frameStart + 3;
            wantPicture = 0;
        }
        if (keyEscape && !menuShown) glfwSetWindowShouldClose(window, GLFW_TRUE);

        if (menuShown) {
            auto startsWith = [](const std::string& line, const char* prefix) { return line.rfind(prefix, 0) == 0; };
            auto hear = [&](std::string line) {
                if (startsWith(line, "Press Enter")) {
                    const size_t asked = line.find("... ");
                    line = asked == std::string::npos ? "" : line.substr(asked + 4);
                    if (line.empty()) return;
                }
                std::istringstream in(line);
                std::string first;
                in >> first;
                if (first == "RANGES") {
                    for (int k = 0; k < 6; ++k) in >> sliderLow[k] >> sliderHigh[k];
                    return;
                }
                if (first == "POSE") {
                    for (int k = 0; k < 6; ++k) in >> sliderGoal[k];
                    haveRanges = true;
                    led = {asPose(sliderGoal), {}};
                    std::copy(sliderGoal, sliderGoal + 6, restPose);
                    self.forgive(forwardKinematics(robot, asModel(sliderGoal)), kSelfClearance);
                    ledReady = true;
                    return;
                }
                if (first == "SUPPLY") {
                    in >> liveVolts >> lowestVolts;
                    return;
                }
                if (first == "AT") {
                    double where = 0, total = 0;
                    in >> where >> total;
                    if (frameStart - toldAt > 0.15) playAt = where, playHeardAt = frameStart;
                    if (!askedToFinish) playTotal = total;
                    return;
                }
                if (!motorsOn()) return;
                std::printf("[arm] %s\n", line.c_str());
                if (first == "Supply") {
                    armVoltage = line;
                } else if (line.find("has to turn") != std::string::npos) {
                    farJoints.push_back(line.substr(line.find_first_not_of(' ')));
                } else if (startsWith(line, "The arm will move there slowly first")) {
                    streamer.send("\n");
                    armStatus = "Moving slowly to where the recording starts...";
                } else if (first != "Torque" && !startsWith(line, "The recording starts with the arm")) {
                    const bool routine = first == "Motors" || first == "Going" || first == "Back" || first == "Fold" ||
                                         first == "Playing" || first == "Recording:" || first == "Press" ||
                                         first == "They" ||
                                         (askedToFinish && first == "Stopping");
                    if (first == "Back") backAtRest = true;
                    if (first == "Going") playTotal = 0;
                    if (!askedToFinish || first != "Motors") armStatus = line;
                    if (!routine) armProblem = line;
                }
            };
            if (motorsOn() || source == Source::Compose || source == Source::Pose || source == Source::Recording) {
                for (const std::string& line : streamer.takeLines()) hear(line);
            }
            if (source != Source::None && !streamer.running()) {
                noticeIsError = streamer.exitCode() != 0;
                if (motorsOn()) {
                    for (const std::string& line : streamer.takeLines()) hear(line);
                    const std::string atRest = "The arm is back at rest and its motors are off. ";
                    if (!noticeIsError) {
                        notice = (source == Source::Edit ? "" : "Played " + playing + ". ") + atRest + armVoltage;
                    } else if (backAtRest && armProblem.empty()) {
                        notice = "Stopped early. " + atRest + armVoltage;
                        noticeIsError = false;
                    } else if (backAtRest) {
                        notice = armProblem + " " + atRest + armVoltage;
                    } else {
                        notice = (armProblem.empty() ? streamer.lastLine() : armProblem) + " The arm did NOT get back to rest.";
                    }
                    std::printf("[arm] finished with exit code %d\n", streamer.exitCode());
                    if (quitWhenAtRest) break;
                } else if (source == Source::Recording) {
                    notice = noticeIsError ? "Could not play " + playing + ": " + streamer.lastLine()
                                           : "Finished " + playing + ". The arm is back at rest.";
                } else if (source == Source::Pose) {
                    notice = noticeIsError ? "Edit servos stopped: " + streamer.lastLine() : "";
                } else if (source == Source::Record || source == Source::Compose) {
                    const std::string file = recordingsDir + "/" + playing + ".txt";
                    if (noticeIsError) {
                        notice = "Could not record: " + streamer.lastLine();
                    } else if (!std::filesystem::exists(file)) {
                        notice = "Cancelled. Nothing was recorded.";
                    } else {
                        const std::string length = clockTime(recordingSeconds(file));
                        notice = "Recording stopped. Saved " + playing + ", " + length + " long.";
                        if (source == Source::Compose && led.pose != asPose(restPose)) notice += " It does not end at rest: the arm found no clear way back.";
                        toast = "Stopped: saved " + playing + " (" + length + ")";
                        toastUntil = frameStart + 4;
                    }
                    countdownUntil = 0;
                    recLive = finishing = false;
                    scannedAt = -10;
                    if (quitWhenAtRest) break;
                } else {
                    notice = noticeIsError ? "Live stopped: " + streamer.lastLine() : "Live stopped.";
                }
                source = Source::None;
            }
            if (frameStart - scannedAt > 2) {
                scannedAt = frameStart;
                std::vector<std::pair<std::filesystem::file_time_type, std::string>> found;
                std::error_code ignored;
                for (const auto& entry : std::filesystem::directory_iterator(recordingsDir, ignored)) {
                    if (entry.path().extension() == ".txt") {
                        found.push_back({entry.last_write_time(ignored), entry.path().stem().string()});
                    }
                }
                std::sort(found.rbegin(), found.rend());
                recordings.clear();
                for (const auto& [written, name] : found) {
                    recordings.push_back(name);
                    auto known = lengths.find(name);
                    if (known == lengths.end() || known->second.first != written) {
                        lengths[name] = {written, recordingSeconds(recordingsDir + "/" + name + ".txt")};
                    }
                }
            }
            if (countdownUntil > 0 && frameStart >= countdownUntil) {
                countdownUntil = 0;
                if (!pendingCompose.empty()) {
                    const std::string name = pendingCompose;
                    pendingCompose.clear();
                    startSource(Source::Compose, name);
                } else if (source == Source::Record) {
                    streamer.send("go\n");
                    samplesAtGo = receiver.received;
                }
            }
            if (!recLive && countdownUntil == 0 &&
                ((source == Source::Record && receiver.received > samplesAtGo) || (source == Source::Compose && haveRanges))) {
                recLive = true;
                recordStartedAt = frameStart;
            }
            const double countdownLeft = countdownUntil > 0 ? countdownUntil - frameStart : 0;
            const std::string countingFor = !pendingCompose.empty() ? pendingCompose : playing;

            if (keySpace && source == Source::Recording) {
                togglePause();
            } else if (keySpace && source == Source::ArmPlayback && !needsGoAhead) {
                askToFinish();
            }
            const bool idleOnRecording = page == Page::Recording && shown == kRecordings && source == Source::None && !renaming;
            auto playChosen = [&]() {
                if (withRealArm) {
                    page = Page::ConfirmArmPlayback;
                } else {
                    startSource(Source::Recording, chosen);
                }
            };
            if (keySpace && idleOnRecording) playChosen();
            if (keyDelete && idleOnRecording && menuOpen) page = Page::ConfirmDelete;  // but not one that cannot be seen
            if (keyEscape) {
                if (countdownUntil > 0) {
                    cancelCountdown();
                } else if (!motorsOn() && page == Page::ConfirmEdit) {
                    page = Page::Main;
                } else if (!motorsOn() && (page == Page::ConfirmArmPlayback || page == Page::ConfirmDelete)) {
                    page = Page::Recording;
                } else {
                    glfwSetWindowShouldClose(window, GLFW_TRUE);
                }
            }

            static bool typedYet = false;
            if (!options.type.empty() && !typedYet && frameStart - started >= 1.0 + 1.5 * options.clicks.size()) {
                typedYet = true;
                for (char c : options.type) {
                    if (c == '<') {
                        g_presses.push_back({Key::Backspace});
                    } else if (c == '^') {
                        g_presses.push_back({Key::SelectAll});
                    } else if (c == '[') {
                        g_presses.push_back({Key::Left});
                    } else if (c == '{') {
                        g_presses.push_back({Key::Left, true});
                    } else {
                        g_presses.push_back({Key::Type, false, false, c});
                    }
                }
                g_enter = true;
            }
            ui.keys(g_presses, g_enter, g_escape);
            g_presses.clear();
            g_enter = g_escape = false;
            ui.begin(width, height, static_cast<double>(width) / windowWidth, dragging ? -1 : x, dragging ? -1 : y, clicked,
                     menuHolds || pretendHeld);
            // What is going on, in words: at the top of every page, and over the view when the menu is hidden.
            const char* const kMotorWarning = "This switches the real arm's motors on, and the arm goes stiff. If it is not"
                                              " folded at rest it folds itself there first. Keep your hands clear.";
            char rate[64];
            std::snprintf(rate, sizeof rate, "%.0f samples a second", shownRate);
            std::string status;
            bool warn = false;
            if (page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback) {
                status = kMotorWarning;
                warn = true;
            } else if (page == Page::ConfirmDelete) {
                status = "Delete the recording " + chosen + "? This cannot be undone.";
                warn = true;
            } else if (motorsOn()) {
                if (quitWhenAtRest) {
                    status = "Going back to rest, then quitting. Close the window again to quit now.";
                } else if (needsGoAhead && !askedToFinish) {
                    status = "The recording does not start at rest. The arm will first move there slowly:";
                    for (const std::string& joint : farJoints) status += " " + joint + ".";
                    warn = true;
                } else {
                    status = armStatus;
                }
            } else if (countdownUntil > 0) {
                status = "Recording " + countingFor + " starts in " + std::to_string(static_cast<int>(std::ceil(countdownLeft))) + "." +
                         (source == Source::Record ? " Get your hands on the arm; nothing is saved until the count reaches zero."
                                                   : " The sliders appear when the count reaches zero.");
            } else if (source == Source::Record && !recLive) {
                status = "Recording " + playing + ": connecting to the arm...";
            } else if (source == Source::Record) {
                status = "Recording " + playing + ", " + clockTime(frameStart - recordStartedAt) +
                         ". Move the arm by hand. Start and finish folded at rest if you will play it on the real arm.";
            } else if (source == Source::Compose && finishing) {
                status = "Finishing " + playing + ": the arm on screen goes back to rest, then it is saved" +
                         (quitWhenAtRest ? " and the simulator quits. Close the window again to quit now." : ".");
            } else if (source == Source::Compose) {
                status = "Recording " + playing + (recLive ? ", " + clockTime(frameStart - recordStartedAt) : "") +
                         ". The sliders move the arm on screen; the real arm is not touched.";
            } else if (source == Source::Pose && finishing) {
                status = "Going back to rest...";
            } else if (source == Source::Pose) {
                status = "Edit servos, on screen only. Move the sliders or drag the orange ball; the real arm is not touched.";
            } else if (!notice.empty()) {
                status = notice;
                warn = noticeIsError;
            } else if (source == Source::Live) {
                status = shownRate > 0 ? std::string("Live: following the real arm, ") + rate + "." : "Live: connecting to the arm...";
            } else if (source == Source::Recording) {
                status = (playPaused ? "Paused " : "Playing ") + playing + " on screen only.";
            } else if (shownRate > 0) {
                status = std::string("Receiving ") + rate + " from a streamer started outside this window.";
            } else {
                status = "Nothing is arriving. Pick a source.";
            }
            shownStatus = status, shownWarning = warn;

            // The column being filled: where it starts, how wide it is, and how far down it has got.
            double left = 0, inner = 0, at = 0;
            const double buttonHeight = 28, rowHeight = 26, gap = 6;
            auto wide = [&](const std::string& words, bool active = false) {
                const bool pressed = ui.button(left, at, inner, buttonHeight, words, active);
                at += buttonHeight + gap;
                return pressed;
            };
            auto half = [&]() { return (inner - gap) / 2; };
            auto heading = [&](const std::string& words) {
                ui.heading(left, at, 24, words);
                at += 28;
            };
            auto caption = [&](const std::string& words) {
                ui.caption(left, at, words);
                at += 19;
            };
            auto stopSource = [&]() {
                streamer.stop();
                source = Source::None;
            };

            auto drawStatus = [&]() {
                const double lineHeight = 12.5 * 1.35, words = ui.paragraphHeight(inner - 38, status, 12.5);
                const double box = std::max(2 * lineHeight, words) + 16, top = at + (box - words) / 2;
                const bool running = source != Source::None || busy() || shownRate > 0;
                ui.rect(left, at, inner, box, theme::field, 4);
                ui.rect(left + 12, top + lineHeight / 2 - 3, 7, 7, warn ? theme::warning : running ? theme::accent : theme::faint, 3.5);
                ui.paragraph(left + 27, top, inner - 38, status, 12.5, warn ? theme::warning : theme::text);
                at += box + 10;
                if (!motorsOn()) return;
                ui.textIn(left, at, 20, "Supply", 12, theme::label);
                if (liveVolts > 0) {
                    char now[32], lowest[48];
                    std::snprintf(now, sizeof now, "%.1f V", liveVolts);
                    std::snprintf(lowest, sizeof lowest, "lowest %.1f V", lowestVolts);
                    ui.textIn(left + 60, at, 20, now, 12, liveVolts < kLowVolts ? theme::warning : theme::strong);
                    ui.textIn(left + inner - ui.textWidth(lowest, 12), at, 20, lowest, 12, lowestVolts < kLowVolts ? theme::warning : theme::faint);
                } else {
                    ui.textIn(left + 60, at, 20, "-", 12, theme::faint);
                }
                at += 28;
            };

            auto drawSliders = [&]() {
                heading("Servos");
                bool moved = false;
                for (int k = 0; k < 6; ++k) {
                    double fraction = (sliderGoal[k] - sliderLow[k]) / (sliderHigh[k] - sliderLow[k]);
                    char value[32];
                    if (k == 5) {
                        std::snprintf(value, sizeof value, "%.0f%%", sliderGoal[k] * 100);
                    } else {
                        std::snprintf(value, sizeof value, "%+.0f deg", sliderGoal[k] / kDegrees);
                    }
                    if (ui.slider(k, left, at, inner, kJointLabels[k], value, fraction)) {
                        sliderGoal[k] = sliderLow[k] + fraction * (sliderHigh[k] - sliderLow[k]);
                        moved = true;
                    }
                    at += 27;
                }
                if (moved && source == Source::Edit) sendGoal();
                at += 8;
            };
            auto drawTarget = [&]() {
                if (!ikShown) return;
                heading("Gripper target");
                char place[64], reach[48] = "on target";
                std::snprintf(place, sizeof place, "x %.1f  y %.1f  z %.1f cm", ikTarget.x * 100, ikTarget.y * 100, ikTarget.z * 100);
                if (ikMiss > 0.003) std::snprintf(reach, sizeof reach, "%.1f cm out of reach", ikMiss * 100);
                ui.textIn(left, at, 20, "Position", 12, theme::label);
                ui.textIn(left + 72, at, 20, place, 12, theme::strong);
                ui.textIn(left, at + 22, 20, "Reach", 12, theme::label);
                ui.textIn(left + 72, at + 22, 20, reach, 12, ikMiss > 0.003 ? theme::warning : theme::strong);
                at += 48;
                at += ui.paragraph(left, at, inner,
                                   "Drag the orange ball at the gripper in the 3D view: the arm works out its own joint"
                                   " angles (inverse kinematics). Scroll while dragging to push it away or pull it nearer.",
                                   11.5, theme::label) + 12;
            };

            auto drawNewRecording = [&]() {
                ui.textIn(left, at, 28, "Name", 12.5, theme::label);
                const bool entered = ui.textField(1, left + 60, at, inner - 60, nameTyped, kLongestName) == 1;
                at += 36;
                ui.toggle(left, at, inner, "Use the real arm", recordRealArm);
                at += 28;
                ui.paragraph(left, at, inner,
                             recordRealArm ? "Move the arm by hand. Its motors stay off."
                                           : "Move sliders on screen. The real arm is not touched.",
                             11.5, theme::label);
                at += 2 * 11.5 * 1.35 + 8;
                if (!wide("Start", true) && !entered) return;
                const std::string name = trimmed(nameTyped);
                if (name.empty()) {
                    notice = "Give the recording a name first.";
                    noticeIsError = true;
                } else if (std::filesystem::exists(recordingsDir + "/" + name + ".txt")) {
                    notice = "There is already a recording called " + name + ". Pick another name.";
                    noticeIsError = true;
                } else {
                    page = Page::Main;
                    notice.clear();
                    if (recordRealArm) {
                        startSource(Source::Record, name);
                        if (source == Source::Record) countdownUntil = frameStart + kCountdown;
                    } else {
                        pendingCompose = name;
                        countdownUntil = frameStart + kCountdown;
                    }
                }
            };
            auto onScreen = [&]() { return source == Source::Recording && playing == chosen; };
            auto drawRecordingPage = [&]() {
                ui.textIn(left, at, 28, "Name", 12.5, theme::label);
                if (source == Source::None) {
                    const int key = ui.textField(2, left + 60, at, inner - 60, nameTyped, kLongestName);
                    at += 34;
                    const std::string name = trimmed(nameTyped);
                    renaming = ui.typingIn(2) || name != chosen;
                    bool save = key == 1, cancel = key == -1;
                    if (renaming) {
                        save = ui.button(left, at, half(), buttonHeight, "Save name", true) || save;
                        cancel = ui.button(left + half() + gap, at, half(), buttonHeight, "Cancel", false) || cancel;
                        at += buttonHeight + gap;
                    }
                    if (cancel || (save && name == chosen)) {
                        nameTyped = chosen;
                    } else if (save && name.empty()) {
                        notice = "A recording needs a name.";
                        noticeIsError = true;
                    } else if (save && std::filesystem::exists(recordingsDir + "/" + name + ".txt")) {
                        notice = "There is already a recording called " + name + ". Pick another name.";
                        noticeIsError = true;
                    } else if (save) {
                        std::error_code failed;
                        std::filesystem::rename(recordingsDir + "/" + chosen + ".txt", recordingsDir + "/" + name + ".txt", failed);
                        notice = failed ? "Could not rename " + chosen + ": " + failed.message() : "Renamed " + chosen + " to " + name + ".";
                        noticeIsError = static_cast<bool>(failed);
                        if (!failed) chosen = name;
                        nameTyped = chosen;
                        scannedAt = -10;
                    }
                } else {
                    ui.textIn(left + 60, at, 28, chosen, 13, theme::strong);
                    at += 34;
                }
                ui.textIn(left, at, 24, "Length", 12.5, theme::label);
                ui.textIn(left + 60, at, 24, lengths.count(chosen) ? clockTime(lengths[chosen].second) : "-", 12.5, theme::text);
                at += 28;
                ui.toggle(left, at, inner, "Move the real arm", withRealArm, source == Source::None);
                at += 32;
                if (onScreen()) {
                    double fraction = playTotal > 0 ? std::min(playAt / playTotal, 1.0) : 0;
                    if (ui.progress(100, left, at, inner, fraction, playTotal > 0)) {
                        playAt = fraction * playTotal;
                        toldAt = frameStart;
                        char line[48];
                        std::snprintf(line, sizeof line, "seek %.2f\n", playAt);
                        streamer.send(line);
                    }
                    at += 16;
                    const std::string total = clockTime(playTotal);
                    ui.text(left, at, clockTime(playAt), 11.5, theme::label);
                    ui.text(left + inner - ui.textWidth(total, 11.5), at, total, 11.5, theme::label);
                    at += 22;
                    if (ui.button(left, at, half(), buttonHeight, playPaused ? "Resume" : "Pause", true)) togglePause();
                    if (ui.button(left + half() + gap, at, half(), buttonHeight, "Stop", false)) stopSource();
                    at += buttonHeight + gap;
                } else if (wide("Play", true)) {
                    playChosen();
                }
                if (onScreen() || !withRealArm) {
                    at += 4;
                    ui.textIn(left, at, 26, "Speed", 12.5, theme::label);
                    const double speeds[4] = {0.25, 0.5, 1, 2};
                    const int picked = ui.choice(left + 60, at, inner - 60, 26, {"0.25x", "0.5x", "1x", "2x"},
                                                 static_cast<int>(std::find(speeds, speeds + 4, playSpeed) - speeds));
                    if (picked >= 0 && playSpeed != speeds[picked]) {
                        playSpeed = speeds[picked];
                        if (onScreen()) streamer.send("speed " + std::to_string(playSpeed) + "\n");
                    }
                    at += 32;
                    if (ui.toggle(left, at, inner, "Loop", playLoop) && onScreen()) streamer.send(playLoop ? "loop 1\n" : "loop 0\n");
                    at += 30;
                }
                if (source == Source::None && !renaming) {
                    at += 6;
                    if (ui.button(left, at, half(), buttonHeight, "Rename", false)) {
                        notice.clear();
                        ui.focus(2);
                    }
                    if (ui.button(left + half() + gap, at, half(), buttonHeight, "Delete", false)) page = Page::ConfirmDelete;
                    at += buttonHeight + gap;
                }
            };

            // Whatever is being done or asked right now, in place of the section it was started from. With `answersOnly` it
            // is just the buttons that stop it or answer it, for where there is no room for the rest or it is out of sight.
            auto drawTask = [&](bool answersOnly) {
                if (motorsOn()) {
                    if (askedToFinish) {
                    } else if (source == Source::ArmPlayback && needsGoAhead) {
                        if (wide("Go ahead", true)) {
                            streamer.send("\n");
                            needsGoAhead = false;
                        }
                        if (wide("Cancel")) askToFinish();
                    } else if (source == Source::ArmPlayback) {
                        if (wide("Stop: back to rest", true)) askToFinish();
                    } else if (haveRanges) {
                        if (!answersOnly) drawSliders(), drawTarget();
                        if (wide("Done", true)) askToFinish();
                    }
                } else if (page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback) {
                    const bool edit = page == Page::ConfirmEdit;
                    if (wide(edit ? "Switch the motors on" : "Switch the motors on and play", true)) {
                        page = edit ? Page::Main : Page::Recording;
                        startSource(edit ? Source::Edit : Source::ArmPlayback, edit ? "" : chosen);
                    }
                    if (wide("Cancel")) page = edit ? Page::Main : Page::Recording;
                } else if (page == Page::ConfirmDelete) {
                    if (wide("Delete", true) || keyEnter) {
                        if (onScreen()) stopSource();
                        std::error_code failed;
                        std::filesystem::remove(recordingsDir + "/" + chosen + ".txt", failed);
                        notice = failed ? "Could not delete " + chosen + ": " + failed.message() : "Deleted " + chosen + ".";
                        noticeIsError = static_cast<bool>(failed);
                        scannedAt = -10;
                        page = Page::Main;
                    }
                    if (wide("Cancel")) page = Page::Recording;
                } else if (countdownUntil > 0) {
                    if (wide("Cancel")) cancelCountdown();
                } else if (source == Source::Record) {
                    if (wide("Stop and save (Space)", true) || keySpace) streamer.stop();
                } else if (source == Source::Compose || source == Source::Pose) {
                    if (finishing) return;
                    if (!answersOnly) {
                        if (haveRanges) drawSliders();
                        drawTarget();
                    }
                    const bool compose = source == Source::Compose;
                    if (wide(compose ? "Stop and save (Space)" : "Done", true) || (compose && keySpace)) beginFinish();
                } else if (page == Page::NewRecording || page == Page::Recording) {
                    if (ui.button(left, at, 62, 24, "< Back", false)) page = Page::Main;
                    ui.heading(left + 74, at, 24, page == Page::Recording ? "Recording" : "New recording");
                    at += 34;
                    page == Page::Recording ? drawRecordingPage() : drawNewRecording();
                }
            };
            auto taskUp = [&]() { return busy() || page != Page::Main; };

            auto openNewRecording = [&]() {
                nameTyped = nextTakeName();
                notice.clear();
                page = Page::NewRecording;
            };
            auto drawList = [&]() {
                const size_t most = 14;
                const size_t hidden = recordings.size() > most ? recordings.size() - most : 0;
                const size_t rows = std::min(most, recordings.size());
                const double listTop = at, listHeight = std::max<size_t>(rows, 1) * rowHeight + 4;
                ui.rect(left, listTop, inner, listHeight, theme::field, 4);
                if (hidden && ui.hovering(left, listTop, inner, listHeight)) scrollLeftOver += wheel, wheel = 0;
                const int whole = static_cast<int>(scrollLeftOver);
                scrollLeftOver -= whole;
                const long wanted = static_cast<long>(firstShown) - whole;
                firstShown = static_cast<size_t>(std::max(0L, std::min(static_cast<long>(hidden), wanted)));
                const double rowWidth = inner - 4 - (hidden ? 8 : 0);
                if (recordings.empty()) ui.textIn(left + 12, listTop + 2, rowHeight, "None yet", 12.5, theme::faint);
                for (size_t i = 0; i < rows; ++i) {
                    const std::string& name = recordings[firstShown + i];
                    const bool current = source == Source::Recording && playing == name;
                    const double rowTop = listTop + 2 + i * rowHeight;
                    const std::string length = clockTime(lengths[name].second);
                    const Color ink = current ? theme::onAccent : theme::faint;
                    if (ui.row(left + 2, rowTop, rowWidth, rowHeight, name, current)) {
                        chosen = nameTyped = name;
                        renaming = false;
                        page = Page::Recording;
                    }
                    ui.icon(Icon::Right, left + rowWidth - 9, rowTop + rowHeight / 2, 10, ink);
                    ui.textIn(left + rowWidth - 22 - ui.textWidth(length, 12), rowTop, rowHeight, length, 12, ink);
                }
                if (hidden) {
                    const double barHeight = listHeight - 8, thumb = barHeight * most / recordings.size();
                    ui.rect(left + inner - 7, listTop + 4 + (barHeight - thumb) * firstShown / hidden, 4, thumb, theme::faint, 2);
                }
                at += listHeight + 8;
            };

            auto drawArm = [&]() {
                if (wide("Live arm", source == Source::Live) && source != Source::Live) startSource(Source::Live, "");
                if (wide("Edit servos / move gripper")) {
                    if (editRealArm) {
                        page = Page::ConfirmEdit;
                    } else {
                        startSource(Source::Pose, "");
                    }
                }
                ui.toggle(left, at, inner, "Move the real arm", editRealArm, source == Source::None);
                at += 30;
            };
            auto drawRecordings = [&]() {
                if (wide("+ New recording")) openNewRecording();
                drawList();
            };
            auto drawView = [&]() {
                caption("Camera");
                const char* const names[4] = {"Home (R)", "Front (1)", "Side (2)", "Top (3)"};
                const double each = (inner - 3 * 4) / 4;
                for (int view = 0; view < 4; ++view) {
                    if (ui.button(left + view * (each + 4), at, each, 26, names[view], false)) setView(view);
                }
                at += 26 + 10;
                caption("Style");
                const std::vector<StyleEntry> styles = allStyles();
                std::vector<std::string> labels;
                int current = 0;
                for (const StyleEntry& style : styles) {
                    if (renderer.style() == style.name) current = static_cast<int>(labels.size());
                    labels.push_back(style.label);
                }
                if (const int picked = ui.choice(left, at, inner, 26, labels, current); picked >= 0 && picked != current) {
                    if (std::string problem; !renderer.setStyle(styles[picked].name, problem)) {
                        std::fprintf(stderr, "%s\n", problem.c_str());
                        toast = std::string("Could not switch to ") + styles[picked].label;
                        toastUntil = frameStart + 4;
                    }
                }
                at += 26 + 4;
                ui.toggle(left, at, inner, "10 cm grid on the table (G)", scene.tableGrid);
                at += 24 + 10;
                caption("Save");
                if (ui.button(left, at, half(), 26, "Picture (P)", false)) wantPicture = 1;
                if (ui.button(left + half() + gap, at, half(), 26, video.filming() ? "Stop video (V)" : "Video (V)", video.filming())) wantVideo = true;
                at += 26 + 8;
            };
            auto drawKeys = [&]() {
                const std::pair<const char*, const char*> keys[] = {
                    {"W A S D", "Move the camera"},       {"Drag", "Look around"},              {"Space", "Play or pause"},
                    {"Tab", "Hide or show the menu"},     {"Shift P", "Save the whole window"}, {"Esc", "Quit"}};
                for (const auto& [key, does] : keys) {
                    const double keyWidth = ui.textWidth(key, 11.5) + 14;
                    ui.rect(left, at + 2, keyWidth, 20, theme::field, 4);
                    ui.textIn(left + 7, at + 2, 20, key, 11.5, theme::text);
                    ui.textIn(left + 78, at + 2, 20, does, 12, theme::label);
                    at += 25;
                }
                at += 4;
            };

            // The menu's sections. A new kind of thing to do, such as placing blocks, is one more entry here and in SectionId.
            struct Section {
                const char* name;
                Icon icon;
                bool whileBusy;  // whether it can still be used while something else has to be finished first
                bool running;
                std::function<void()> draw;
            };
            const bool recordingRuns = source == Source::Recording || source == Source::Record || source == Source::Compose || source == Source::ArmPlayback;
            const std::vector<Section> sections = {
                {"Arm", Icon::Arm, false, source != Source::None && !recordingRuns, drawArm},
                {"Recordings", Icon::Recordings, false, recordingRuns || countdownUntil > 0, drawRecordings},
                {"View", Icon::View, true, video.filming(), drawView},
                {"Keys", Icon::Keys, true, false, drawKeys},
            };

            static bool wasBusy = false;
            if (busy() && !wasBusy) shown = busySection();
            wasBusy = busy();

            // The message, and under it the way to stop or answer whatever is going on, unless that is in sight below anyway.
            auto drawNow = [&](bool taskBelow) {
                drawStatus();
                const bool playerBelow = taskBelow && page == Page::Recording && onScreen();
                if (busy() && !taskBelow) {
                    drawTask(true);
                } else if ((source == Source::Live || source == Source::Recording) && !busy() && !playerBelow) {
                    if (wide("Stop")) stopSource();
                }
            };
            auto taskInSight = [&]() { return taskUp() && shown == busySection(); };

            // Over the view: what is followed, the readings, the count and the light of a recording, the axes.
            std::string following = "Idle";
            if (source == Source::Live) following = "Live arm";
            if (source == Source::Recording) following = (playPaused ? "Paused " : "Playing ") + playing;
            if (source == Source::Record || source == Source::Compose) following = "Recording " + playing;
            if (countdownUntil > 0) following = "Getting ready: " + countingFor;
            if (source == Source::Edit) following = "Edit servos";
            if (source == Source::Pose) following = "Edit servos, on screen";
            if (source == Source::ArmPlayback) following = "Playing " + playing + " on the arm";
            shownFollowing = following;
            double chipLeft = 10;
            std::vector<std::string> chips = {"Perspective", following};
            if (frameStart < toastUntil) chips.push_back(toast);
            for (const std::string& words : chips) {
                const double chipWidth = ui.textWidth(words, 12) + 20;
                ui.rect(chipLeft, 10, chipWidth, 24, theme::overlay, 4);
                ui.textIn(chipLeft + 10, 10, 24, words, 12, theme::text);
                chipLeft += chipWidth + 6;
            }
            {
                char words[3][48];
                std::snprintf(words[0], sizeof words[0], "FPS: %.0f", shownFps);
                std::snprintf(words[1], sizeof words[1], "Samples: %.0f/s", shownRate);
                std::snprintf(words[2], sizeof words[2], "Latency: %.1f ms", shownLatency);
                const int lines = shownRate > 0 ? 3 : 1;
                for (int i = 0; i < lines && shownFps > 0; ++i) {
                    const double textLeft = viewPoints - 14 - ui.textWidth(words[i], 12);
                    ui.text(textLeft + 1, 12 + i * 17 + 1, words[i], 12, {0, 0, 0, 0.55f});
                    ui.text(textLeft, 12 + i * 17, words[i], 12, {1, 1, 1, 1});
                }
            }
            if (const Progress* const progress = renderer.progress(); progress && !progress->trouble.empty()) {
                const std::string words = "This is the Studio style. It cannot be traced: " + progress->trouble + ".";
                const double noteWidth = std::min(270.0, viewPoints - 20), noteLeft = viewPoints - 10 - noteWidth, noteTop = 70;
                ui.rect(noteLeft, noteTop, noteWidth, ui.paragraphHeight(noteWidth - 20, words, 12) + 14, theme::overlay, 4);
                ui.paragraph(noteLeft + 10, noteTop + 7, noteWidth - 20, words, 12, theme::warning);
            }
            if (countdownUntil > 0) {
                const double middleX = viewPoints / 2, middleY = windowHeight / 2.0, box = 150, size = 84;
                const std::string count = std::to_string(static_cast<int>(std::ceil(countdownLeft)));
                const std::string caption = "Recording starts in";
                ui.rect(middleX - box / 2, middleY - box / 2, box, box, theme::overlay, 18);
                ui.text(middleX - ui.textWidth(caption, 12) / 2, middleY - box / 2 + 14, caption, 12, theme::text);
                ui.text(middleX - ui.textWidth(count, size) / 2, middleY - size * 1.36 / 2 + 10, count, size, theme::strong);
            } else if (source == Source::Record || source == Source::Compose) {
                std::string words = "REC  " + clockTime(frameStart - recordStartedAt);
                Color back{0.80f, 0.12f, 0.10f, 0.95f}, ink{1, 1, 1, 1};
                if (finishing) {
                    words = "Finishing...";
                    back = {0.62f, 0.42f, 0.08f, 0.95f};
                } else if (!recLive) {
                    words = "Connecting...";
                    back = theme::overlay, ink = theme::text;
                }
                const bool dot = recLive && !finishing;
                const double chipWidth = ui.textWidth(words, 13) + (dot ? 44 : 24), chipX = viewPoints / 2 - chipWidth / 2;
                ui.rect(chipX, 10, chipWidth, 28, back, 5);
                if (dot && std::fmod(frameStart, 1.0) < 0.6) ui.rect(chipX + 11, 10 + 9, 10, 10, ink, 5);
                ui.text(chipX + (dot ? 32 : 12), 10 + (28 - 13 * 1.36) / 2, words, 13, ink);
            }
            if (ikShown) {
                const Vec3 tip{world[tipLink].at(0, 3), world[tipLink].at(1, 3), world[tipLink].at(2, 3)};
                double fromX = 0, fromY = 0, toX = 0, toY = 0, depth = 0;
                if (length(ikTarget - tip) > 0.004 && toView(tip, viewPoints, windowHeight, fromX, fromY, depth) &&
                    toView(ikTarget, viewPoints, windowHeight, toX, toY, depth)) {
                    ui.line(fromX, fromY, toX, toY, 1.5, ikMiss > 0.003 ? Color{1.0f, 0.74f, 0.30f, 1} : Color{1, 1, 1, 0.7f});
                }
            }
            if (playTotal > 0 && (source == Source::Recording || source == Source::ArmPlayback)) {
                double shownAt = source == Source::ArmPlayback ? playAt + (frameStart - playHeardAt) : playAt;
                shownAt = std::max(0.0, std::min(shownAt, playTotal));
                const double stripWidth = std::min(440.0, viewPoints - 240), stripTop = windowHeight - 42;
                if (stripWidth > 160) {
                    const double stripLeft = (viewPoints - stripWidth) / 2;
                    const std::string total = clockTime(playTotal);
                    ui.rect(stripLeft, stripTop, stripWidth, 26, theme::overlay, 4);
                    ui.text(stripLeft + 12, stripTop + (26 - 12 * 1.36) / 2, clockTime(shownAt), 12, theme::text);
                    ui.text(stripLeft + stripWidth - 12 - ui.textWidth(total, 12), stripTop + (26 - 12 * 1.36) / 2, total, 12, theme::text);
                    double fraction = shownAt / playTotal;
                    ui.progress(101, stripLeft + 52, stripTop + 5, stripWidth - 104, fraction, false);
                }
            }
            {
                const Vec3 above = cross(sideways, facing);
                struct Axis {
                    Vec3 direction;
                    Color color;
                    const char* name;
                };
                Axis axes[3] = {{{1, 0, 0}, {0.90f, 0.27f, 0.24f, 1}, "X"},
                                {{0, 1, 0}, {0.50f, 0.76f, 0.16f, 1}, "Y"},
                                {{0, 0, 1}, {0.26f, 0.56f, 0.93f, 1}, "Z"}};
                std::sort(axes, axes + 3, [&](const Axis& a, const Axis& b) { return dot(a.direction, facing) > dot(b.direction, facing); });
                const double originX = 54, originY = windowHeight - 54, reach = 36;
                for (const Axis& axis : axes) {
                    const double dx = dot(axis.direction, sideways) * reach, dy = -dot(axis.direction, above) * reach;
                    ui.line(originX, originY, originX + dx, originY + dy, 2.2, axis.color);
                    ui.text(originX + dx * 1.28 - 4, originY + dy * 1.28 - 8, axis.name, 12, axis.color);
                }
            }
            // The menu, on top of that. It goes by how things were when the frame began, as the 3D view did.
            const bool open = menuOpen;
            const double railLeft = windowWidth - kRailWidth;
            if (open) {
                const double x = railLeft - kPageWidth, margin = 14, title = 44;
                ui.panel(x, 0, kPageWidth, windowHeight, theme::panel);
                ui.rect(x - 1, 0, 1, windowHeight, theme::edge);
                left = x + margin, inner = kPageWidth - 2 * margin;
                ui.textIn(left, 0, title, sections[shown].name, 15, theme::strong);
                at = title;
                drawNow(taskInSight());
                at += 4;
                // The title and the message stay; what is under them scrolls if it does not fit.
                const double top = at, start = top - ui.beginScroll(shown, x, top, kPageWidth, windowHeight - 6 - top);
                at = start;
                if (taskInSight()) {
                    drawTask(false);
                } else {
                    sections[shown].draw();
                }
                ui.endScroll(at - start, wheel);
            }
            ui.panel(railLeft, 0, kRailWidth, windowHeight, theme::rail);
            for (int i = 0; i < kSectionCount; ++i) {
                const bool enabled = sections[i].whileBusy || !busy() || i == busySection();
                const Tab tab{sections[i].name, sections[i].icon, open && shown == i, sections[i].running, enabled};
                if (!ui.tab(railLeft + 4, 8 + i * 58, kRailWidth - 8, 54, tab)) continue;
                menuOpen = !(open && shown == i);  // the one that is open already closes
                shown = i;
            }
            if (ui.iconButton(railLeft + (kRailWidth - 28) / 2, windowHeight - 40, 28, open ? Icon::Hide : Icon::Show, open ? "Hide menu" : "Show menu")) {
                menuOpen = !open;
            }
            // With the menu away, whatever is running or went wrong still says so, and can still be stopped.
            if (!open && (source != Source::None || busy() || warn)) {
                const double x = 10, top = 42;
                ui.panel(x, top, 300, noteHeight, theme::panel, 6);
                left = x + 8, inner = 300 - 16, at = top + 8;
                drawNow(false);
                noteHeight = at - top;
            }
            ui.end();
            if (const std::string label = ui.takeUnanswered(); !label.empty()) {
                std::fprintf(stderr, "[do] nothing on screen is labelled \"%s\"\n", label.c_str());
                scriptFailed = true;
            }
            if (wantPicture == 2) {
                const std::string name = savePicture(width, height);
                toast = name.empty() ? "Could not save the picture" : "Saved screenshots/" + name;
                toastUntil = frameStart + 3;
                wantPicture = 0;
            }
            g_editing = ui.editing();
            if (const std::string copied = ui.takeCopied(); !copied.empty()) glfwSetClipboardString(window, copied.c_str());
        }
        if (wantVideo) {
            wantVideo = false;
            if (video.filming()) {
                stopVideo("");
            } else {
                startVideo(width, height);
            }
        }
        if (video.filming()) {
            if (width != videoWidth || height != videoHeight) {
                stopVideo(": the window changed size");
            } else if (frameStart - videoPictureAt >= 1 / kVideoRate - 0.002) {
                renderer.readForFilm(width, height, videoPixels);
                video.add(videoPixels.data(), frameStart - videoStartedAt);
                videoPictureAt = frameStart;
            }
        }
        ++frames;
        if (!shotPath.empty()) {
            if (!writePng(shotPath, width, height, renderer.readPixels(width, height))) {
                std::fprintf(stderr, "[do] could not save %s\n", shotPath.c_str());
                scriptFailed = true;
            }
            shotPath.clear();
        }

        const double now = glfwGetTime();
        if (!options.screenshot.empty() && frames >= 3 && now - started >= options.after && tracingEnded()) {
            saved = writePng(options.screenshot, width, height, renderer.readPixels(width, height));
            if (const Progress* const progress = renderer.progress(); progress && progress->stuck) {
                std::fprintf(stderr, "The graphics chip gave up on the finished picture. This is the best there was, with %.1f samples for each pixel.\n", progress->samples);
            }
            break;
        }
        workMs = (glfwGetTime() - frameStart) * 1000;
        glfwSwapBuffers(window);
        if (options.bench <= 0 && glfwGetTime() - frameStart < 0.9 * framePeriod) {
            std::this_thread::sleep_for(std::chrono::duration<double>(frameStart + framePeriod - glfwGetTime()));
        }

        if (now - statusAt >= 1) {
            char title[200];
            const double seconds = now - statusAt;
            const double fps = (frames - framesAtStatus) / seconds;
            if (options.fixedPose) {
                std::snprintf(title, sizeof title, "SO-101 Simulator | fixed pose | %.0f fps", fps);
            } else if (receiver.received == samplesAtStatus) {
                std::snprintf(title, sizeof title, "SO-101 Simulator | no samples arriving | %.0f fps", fps);
            } else {
                std::snprintf(title, sizeof title,
                              "SO-101 Simulator | %.0f samples/s in | %.0f fps | latency %.1f ms | lost %lld",
                              (receiver.received - samplesAtStatus) / seconds, fps,
                              latencyCount ? latencySum / latencyCount * 1000 : 0.0, receiver.lost);
            }
            const std::string shown = video.filming() ? std::string(title) + " | recording video " + clockTime(now - videoStartedAt) : title;
            glfwSetWindowTitle(window, shown.c_str());
            latencyTotal += latencySum;
            latencyTotalCount += latencyCount;
            shownRate = (receiver.received - samplesAtStatus) / seconds;
            shownFps = fps;
            shownLatency = latencyCount ? latencySum / latencyCount * 1000 : 0;
            statusAt = now, framesAtStatus = frames, samplesAtStatus = receiver.received;
            latencySum = 0, latencyCount = 0;
        }
    }

    if (video.filming()) stopVideo(": the simulator was closed");
    const double seconds = glfwGetTime() - started;
    latencyTotal += latencySum;
    latencyTotalCount += latencyCount;
    std::printf("Drew %lld frames in %.1f s (%.1f fps).\n", frames, seconds, frames / seconds);
    if (frameTimes.size() >= 2) {
        std::vector<double> sorted = frameTimes;
        std::sort(sorted.begin(), sorted.end());
        const double median = sorted[sorted.size() / 2], high = sorted[static_cast<size_t>(0.95 * (sorted.size() - 1))];
        std::printf("Frame time: median %.2f ms (%.0f fps), 95th percentile %.2f ms, longest %.2f ms.\n", median,
                    1000 / median, high, sorted.back());
    }
    if (static_cast<int>(benchTimes.size()) > kBenchWarmUp) {
        std::vector<double> sorted(benchTimes.begin() + kBenchWarmUp, benchTimes.end());
        std::sort(sorted.begin(), sorted.end());
        std::printf("Bench %s, %d x %d pixels, %zu frames: median %.2f ms, 95th percentile %.2f ms, longest %.2f ms.\n",
                    renderer.style().c_str(), benchWidth, benchHeight, sorted.size(), sorted[sorted.size() / 2],
                    sorted[static_cast<size_t>(0.95 * (sorted.size() - 1))], sorted.back());
    }
    if (const Progress* const progress = renderer.progress(); progress && !progress->trouble.empty()) {
        std::printf("What was drawn is the Studio style. It could not be traced: %s.\n", progress->trouble.c_str());
    }
    if (frameLog) {
        std::fclose(frameLog);
        std::printf("Wrote %zu frames to %s\n", frameTimes.size(), options.frameLog.c_str());
    }
    if (!options.fixedPose) {
        std::printf("Received %lld samples (%.1f per second), %lld lost, %lld unreadable.\n", receiver.received,
                    receiver.received / seconds, receiver.lost, receiver.malformed);
        if (latencyTotalCount) {
            std::printf("Sample age when a frame picked it up: %.2f ms on average over %lld frames.\n",
                        latencyTotal / latencyTotalCount * 1000, fresh);
            std::printf("Last sample: seq %lld,", sample.seq);
            for (int k = 0; k < 5; ++k) std::printf(" %s %+.1f deg,", kStreamJoints[k], sample.values[k] / kDegrees);
            std::printf(" gripper %.0f%%\n", sample.values[5] * 100);
        }
    }
    glfwTerminate();
    if (scriptFailed) return 3;
    if (!options.screenshot.empty()) {
        if (!saved) {
            std::fprintf(stderr, "Could not save %s\n", options.screenshot.c_str());
            return 1;
        }
        std::printf("Saved %s\n", options.screenshot.c_str());
    }
    return 0;
}
