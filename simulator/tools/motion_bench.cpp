// Measures the traced style's pictures of things that move: renders a scripted movement at the pace of the window and saves
// chosen moments of it, each with the finished still picture of the same moment. tools/motion_report.py compares them.
//   cmake --build simulator/build --target motion_bench
//   simulator/build/motion_bench OUT_DIR STILLS_DIR SCENARIO WIDTH HEIGHT FRAMES KEPT,KEPT,... [realtime|asap] [nostills] [rested]

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "app/arm_collision.h"
#include "app/arm_model.h"
#include "kinematics.h"
#include "pathtracer/exposure.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"
#include "pathtracer/studio_set.h"
#include "shapes.h"

namespace {

using Clock = std::chrono::steady_clock;

const double kPi = 3.14159265358979323846;
const double kFramesPerSecond = 60;
const double kMovingPreviewBudgetMs = 12;

double msSince(Clock::time_point from) {
    return std::chrono::duration<double, std::milli>(Clock::now() - from).count();
}

double wave(double t, double periodSeconds, double phase = 0) { return std::sin(2 * kPi * (t / periodSeconds + phase)); }

struct Moment {
    Pose poseDegrees;
    Vec3 eye, lookAt;
    double turnDegrees = 0, pitchDegrees = 0;
    double verticalFovDegrees = 38;
};

struct Scenario {
    std::function<Moment(double t)> at;
    bool hasObjects = false;
};

const Pose kWorkingPose{0, -20, 30, 45, 20, 0.45};

Pose movingArm(Pose pose, double t, double share = 1) {
    pose[0] += share * 12 * wave(t, 3.0);
    pose[1] += share * 6 * wave(t, 2.6, 0.2);
    pose[2] += share * 8 * wave(t, 3.4, 0.1);
    pose[3] += share * 10 * wave(t, 2.0, 0.3);
    pose[4] += share * 30 * wave(t, 3.2);
    pose[5] += share * 0.3 * wave(t, 1.7);
    return pose;
}

Moment closeUp() { return {kWorkingPose, {0.42, -0.20, 0.27}, {0.27, -0.01, 0.17}}; }
Moment wholeArm() {
    const double azimuth = -55 * kPi / 180, elevation = 17 * kPi / 180;
    const Vec3 centre{0.07, 0, 0.12};
    return {kWorkingPose,
            centre + Vec3{std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
                          std::sin(elevation)},
            centre};
}
Moment servoCloseUp() { return {{25, -50, 60, 40, -30, 0.2}, {-0.16, -0.27, 0.17}, {0.03, 0.0, 0.09}}; }
Moment heldOut() { return {{-35, 5, -10, 70, 60, 0.7}, {0.16, 0.44, 0.30}, {0.10, -0.05, 0.13}, 0, 0, 38}; }

Moment turning(Moment moment, double t) {
    moment.turnDegrees = 7 * wave(t, 2.8);
    moment.pitchDegrees = 2.5 * wave(t, 2.1);
    return moment;
}

Moment circling(Moment moment, double t, double degrees) {
    const double angle = degrees * kPi / 180 * wave(t, 4.0);
    const Vec3 out = moment.eye - moment.lookAt;
    moment.eye = moment.lookAt + Vec3{std::cos(angle) * out.x - std::sin(angle) * out.y,
                                      std::sin(angle) * out.x + std::cos(angle) * out.y, out.z};
    return moment;
}

Moment walkingSideways(Moment moment, double t) {
    const Vec3 forward = normalize(moment.lookAt - moment.eye);
    const Vec3 right = normalize(cross(forward, Vec3{0, 0, 1}));
    const double triangle = std::abs(std::fmod(t + 0.25, 1.0) - 0.5) * 4 - 1;
    const Vec3 by = right * (triangle * 0.125);
    moment.eye = moment.eye + by;
    moment.lookAt = moment.lookAt + by;
    return moment;
}

Moment withMovingArm(Moment moment, double t, double share = 1) {
    moment.poseDegrees = movingArm(moment.poseDegrees, t, share);
    return moment;
}

const std::map<std::string, Scenario>& scenarios() {
    static const std::map<std::string, Scenario> all = {
        {"close-turn", {[](double t) { return turning(closeUp(), t); }}},
        {"close-circle", {[](double t) { return circling(closeUp(), t, 25); }}},
        {"close-walk", {[](double t) { return walkingSideways(closeUp(), t); }}},
        {"close-arm", {[](double t) { return withMovingArm(closeUp(), t, 0.5); }}},
        {"close-slow", {[](double t) { return turning(closeUp(), t * 0.12); }}},
        {"servo-turn", {[](double t) { return turning(servoCloseUp(), t); }}},
        {"servo-arm", {[](double t) { return withMovingArm(servoCloseUp(), t, 0.5); }}},
        {"whole-turn", {[](double t) { return turning(wholeArm(), t); }}},
        {"whole-circle", {[](double t) { return circling(wholeArm(), t, 25); }}},
        {"whole-arm", {[](double t) { return withMovingArm(wholeArm(), t); }}},
        {"held-turn", {[](double t) { return turning(heldOut(), t); }, true}},
        {"held-circle", {[](double t) { return circling(heldOut(), t, 25); }, true}},
        {"held-arm", {[](double t) { return withMovingArm(heldOut(), t); }, true}},
        {"close-still", {[](double) { return closeUp(); }}},
    };
    return all;
}

struct ArmPart {
    int link, mesh;
    Mat4 linkFromMesh;
    Role role;
};

class Stage {
public:
    Stage(const Arm& arm, const MeshFiles& files, double tableTopZ, bool hasObjects) : arm_(arm) {
        std::map<std::string, int> meshOfFile;
        for (const auto& [path, mesh] : files) meshOfFile[path] = add(mesh);
        for (size_t link = 0; link < arm.robot.links.size(); ++link) {
            for (const Visual& visual : arm.robot.links[link].visuals) {
                parts_.push_back({static_cast<int>(link), meshOfFile[visual.meshPath], visual.linkFromMesh,
                                  visual.material == "sts3215" ? Role::Servo : Role::Printed});
            }
        }
        Slab slab{kPlatformWidth, kPlatformDepth, kPlatformHeight, kTableCornerRadiusMetres, 0.003};
        DrawItem table;
        table.meshIndex = add(makeSlab(slab));
        table.model = translation({kPlatformCentreX, 0, tableTopZ});
        table.role = Role::Platform;
        fixed_.push_back(table);
        if (!hasObjects) return;
        fixed_.push_back({add(makeSlab({0.04, 0.04, 0.04, 0.002, 0.001})), translation({0.20, 0.12, tableTopZ + 0.04}),
                          {{0.75, 0.13, 0.10}, 0.45, 0}, Role::Object});
        fixed_.push_back({add(makeSphere(0.02, 64)), translation({0.12, 0.16, tableTopZ + 0.02}),
                          {{0.80, 0.79, 0.77}, 0.12, 1}, Role::Object});
    }

    std::shared_ptr<const pathtracer::World> at(const Moment& moment) {
        const std::vector<Mat4> links = forwardKinematics(arm_.robot, modelJointsFor(arm_, poseFromDegrees(moment.poseDegrees)));
        std::vector<DrawItem> items = fixed_;
        for (const ArmPart& part : parts_) items.push_back({part.mesh, links[part.link] * part.linkFromMesh, {}, part.role});
        return set_.arrange(items, meshes_, false);
    }

private:
    int add(Mesh mesh) {
        meshes_.push_back(std::move(mesh));
        return static_cast<int>(meshes_.size()) - 1;
    }

    const Arm& arm_;
    std::vector<Mesh> meshes_;
    std::vector<ArmPart> parts_;
    std::vector<DrawItem> fixed_;
    pathtracer::StudioSet set_;
};

pathtracer::View viewAt(const Moment& moment, int width, int height) {
    const Vec3 toward = normalize(moment.lookAt - moment.eye);
    const double heading = std::atan2(toward.y, toward.x) + moment.turnDegrees * kPi / 180;
    const double pitch = std::asin(toward.z) + moment.pitchDegrees * kPi / 180;
    const Vec3 forward{std::cos(pitch) * std::cos(heading), std::cos(pitch) * std::sin(heading), std::sin(pitch)};
    return pathtracer::viewOf(moment.eye, moment.eye + forward, moment.verticalFovDegrees * kPi / 180, width, height);
}

bool save(const std::filesystem::path& path, const void* bytes, size_t count) {
    std::FILE* const file = std::fopen(path.c_str(), "wb");
    if (!file) return false;
    const bool written = std::fwrite(bytes, 1, count, file) == count;
    return std::fclose(file) == 0 && written;
}

std::string numbered(const char* name, int frame, int width, int height, const char* extension) {
    char text[100];
    std::snprintf(text, sizeof text, "%s-%04d-%dx%d.%s", name, frame, width, height, extension);
    return text;
}

}

int main(int argc, char** argv) {
    if (argc < 8 || !scenarios().count(argv[3])) {
        std::fprintf(stderr, "motion_bench OUT_DIR STILLS_DIR SCENARIO WIDTH HEIGHT FRAMES KEPT,KEPT,... [realtime|asap] [nostills] [rested]\n");
        return 2;
    }
    const std::filesystem::path out = argv[1], stills = std::filesystem::path(argv[2]) / argv[3];
    const Scenario& scenario = scenarios().at(argv[3]);
    const int width = std::atoi(argv[4]), height = std::atoi(argv[5]), frames = std::atoi(argv[6]);
    std::set<int> kept;
    std::istringstream list(argv[7]);
    for (std::string number; std::getline(list, number, ',');) kept.insert(std::atoi(number.c_str()));
    std::string options;
    for (int i = 8; i < argc; ++i) options += std::string(argv[i]) + " ";
    const bool realtime = options.find("asap") == std::string::npos;
    const bool makesStills = options.find("nostills") == std::string::npos;
    std::filesystem::create_directories(out);
    std::filesystem::create_directories(stills);

    std::string error;
    Arm arm;
    MeshFiles files;
    if (!loadArm(DEFAULT_URDF, DEFAULT_JOINT_MAP, arm, error) || !loadArmMeshes(arm, DEFAULT_NORMALS, files, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    const ArmCollision collision(arm, files);
    Stage stage(arm, files, collision.platformTopZ, scenario.hasObjects);
    const auto momentOf = [&](int frame) { return scenario.at(frame / kFramesPerSecond); };
    std::string why;
    if (!pathtracer::MetalExposure::available(&why)) {
        std::fprintf(stderr, "%s\n", why.c_str());
        return 1;
    }
    pathtracer::MetalExposure::loadShapes(*stage.at(momentOf(0)));

    const pathtracer::Settings settings;
    pathtracer::MetalPreview preview;
    std::FILE* const times = std::fopen((out / "times.csv").c_str(), "w");
    std::fprintf(times, "frame,ms,late_ms,width,height\n");
    std::vector<unsigned char> print;
    int failures = 0;
    if (options.find("cold") == std::string::npos) {
        const double kStandingStillBudgetMs = 45;
        preview.render(stage.at(momentOf(0)), viewAt(momentOf(0), width, height), settings, kStandingStillBudgetMs,
                       pathtracer::PreviewKind::StandingStill, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }
    const Clock::time_point began = Clock::now();
    for (int frame = 0; frame < frames; ++frame) {
        const auto due = began + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(frame / kFramesPerSecond));
        if (realtime) std::this_thread::sleep_until(due);
        const Clock::time_point started = Clock::now();
        const std::shared_ptr<const pathtracer::World> world = stage.at(momentOf(frame));
        const bool rendered = preview.render(world, viewAt(momentOf(frame), width, height), settings, kMovingPreviewBudgetMs,
                                             pathtracer::PreviewKind::WhileMoving, nullptr);
        if (!rendered) {
            ++failures;
            std::fprintf(stderr, "frame %d: %s\n", frame, preview.failure().c_str());
            continue;
        }
        print.resize(static_cast<size_t>(preview.width()) * preview.height() * 4);
        std::memcpy(print.data(), preview.bgra(), print.size());
        std::fprintf(times, "%d,%.3f,%.3f,%d,%d\n", frame, msSince(started), realtime ? std::chrono::duration<double, std::milli>(started - due).count() : 0.0,
                     preview.width(), preview.height());
        if (kept.count(frame)) save(out / numbered("moving", frame, preview.width(), preview.height(), "bgra"), print.data(), print.size());
    }
    std::fclose(times);
    std::printf("%s: %d frames, %d failures, last width %d\n", argv[3], frames, failures, preview.width());

    for (const int frame : kept) {
        const std::filesystem::path path = stills / numbered("still", frame, width, height, "bgra");
        if (!makesStills || std::filesystem::exists(path)) continue;
        pathtracer::MetalExposure engine(stage.at(momentOf(frame)), viewAt(momentOf(frame), width, height), settings);
        while (engine.expose(16)) {
        }
        if (!engine.failure().empty() || !engine.developBgra(print) || !save(path, print.data(), print.size())) {
            std::fprintf(stderr, "still %d: %s\n", frame, engine.failure().c_str());
            return 1;
        }
    }
    return failures ? 1 : 0;
}
