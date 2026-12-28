// Saves the traced view's pictures of a moving arm, and the finished picture of each of the same moments. No window.
// tools/moving_report.py compares them.
//   moving_pictures moving|finished|surfaces <folder> <scene> [--light 0] [--size 2560x1600] [--keep 45+3,75+3]
//                   [--scale 0.5 | --budget 12] [--rate 60] [--seed 0] [--table new|small]
// With --scale each picture is traced at that size, so that the result does not hang on how busy the Mac is. With
// --budget the tracer picks the size itself, as it does in the window. The table is that of a new world, or the small dark one.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "app/arm_model.h"
#include "kinematics.h"
#include "materials.h"
#include "mesh_list.h"
#include "normalstore.h"
#include "part_looks.h"
#include "pathtracer/exposure.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"
#include "pathtracer/parallel.h"
#include "pathtracer/studio_set.h"
#include "robot_model.h"
#include "scene_layout.h"
#include "shapes.h"
#include "table_form.h"

namespace {

using Clock = std::chrono::steady_clock;

const double kSamplesASecond = 120;

struct Options {
    std::string what, folder, scene;
    int light = 0, width = 2560, height = 1600;
    std::vector<int> kept;
    double scale = 0, budgetMs = 12, rate = 60;
    int seed = 0;
    bool hasSmallTable = false;
};

struct Camera {
    Vec3 eye, target, up{0, 0, 1};
    double verticalFovDegrees = 38;
};

struct Scene {
    bool isFromWrist;
    double demoFrom;                                        // Seconds into the demo recording.
    double azimuth = -55, elevation = 17, distance = 1.0;   // Of the camera, where it is not on the wrist.
    double cameraTurnDegrees = 0;                           // To and fro.
    bool armStands = false;
    bool hasMetalParts = false;
    int arms = 1;
};

// The parts of the demo in which the wrist looks along the table, swings, rolls fast and looks down at it.
const std::map<std::string, Scene> kScenes = {
    {"wrist-along", {true, 3.6}},
    {"wrist-swing", {true, 12.2}},
    {"wrist-roll", {true, 33.3}},
    {"wrist-down", {true, 24.6}},
    {"wrist-away", {true, 36.6}},
    {"wrist-lift", {true, 30.4}},
    {"home-work", {false, 5.0}},
    {"home-swing", {false, 12.2}},
    {"side-swing", {false, 15.4, -90, 12}},
    {"front-work", {false, 5.0, 0, 12}},
    {"top-work", {false, 5.0, -90, 89}},
    {"near-turn", {false, 24.6, -35, 24, 0.5, 9, true}},
    {"close-turn", {false, 24.6, -35, 24, 0.2, 9, true}},
    {"metal-work", {false, 5.0, -35, 24, 0.6, 0, false, true}},
    {"four-arms", {false, 5.0, -35, 24, 1.4, 0, false, false, 4}},
};

double msSince(Clock::time_point from) {
    return std::chrono::duration<double, std::milli>(Clock::now() - from).count();
}

std::vector<std::array<double, 1 + kJointCount>> readDemo() {
    std::vector<std::array<double, 1 + kJointCount>> rows;
    std::ifstream file(DEMO_RECORDING);
    for (std::string line; std::getline(file, line);) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream in(line);
        double number;
        std::array<double, 1 + kJointCount> row;
        in >> number;
        for (double& value : row) in >> value;
        rows.push_back(row);
    }
    return rows;
}

Part tableOf(const Options& options) {
    Part table;
    table.shape = PartShape::Table;
    table.isPainted = false;
    giveUsualMaterial(table);
    table.sizeMetres = kNewTableMetres;
    table.xMetres = 0.20;  // As kFirstTable in src/scene_layout.cpp.
    if (options.hasSmallTable) {
        table.sizeMetres = {0.52, 0.40, 0.03};
        table.xMetres = 0.09;
        makeOf(table, kTableTop);
    }
    return table;
}

class Stage {
public:
    Stage(const Arm& arm, const MeshFiles& files, const Scene& scene, const Options& options)
        : arm_(arm), light_(options.light), demo_(readDemo()) {
        std::map<std::string, int> meshOfFile;
        for (const auto& [path, mesh] : files) meshOfFile[path] = meshes_.add(mesh);
        const std::vector<Mat4> links = forwardKinematics(arm.robot, modelJointsFor(arm, kFoldedPose));
        double lowest = 0;
        for (size_t link = 0; link < arm.robot.links.size(); ++link) {
            for (const Visual& visual : arm.robot.links[link].visuals) {
                const int mesh = meshOfFile[visual.meshPath];
                parts_.push_back({static_cast<int>(link), mesh, visual.linkFromMesh,
                                  visual.material == "sts3215" ? Role::Servo : Role::Printed});
                if (link > 0) continue;
                const Mat4 place = links[link] * visual.linkFromMesh;
                const std::vector<float>& vertices = meshes_[mesh].vertices;
                for (size_t i = 0; i < vertices.size(); i += kFloatsPerVertex) {
                    lowest = std::min(lowest, transformPoint(place, {vertices[i], vertices[i + 1], vertices[i + 2]}).z);
                }
            }
        }
        // As src/app/scene_items.cpp draws a table (makeGroundTable, standOf) and the paper around it (makeRoom).
        const Part table = tableOf(options);
        const double floorZ = lowest - table.sizeMetres.z;
        const Mat4 place = worldFromPart(table, floorZ);
        DrawItem top;
        top.role = Role::Platform;
        top.meshIndex = meshes_.add(makeMeshFor(meshKeyOf(table)));
        top.model = place * translation(tableFormOf(table.sizeMetres).top.middle);
        top.material = materialOfGround(table);
        still_.push_back(top);
        for (const PartLook& look : looksOf(table)) {
            if (look.mesh.piece != PieceOfPart::Stand) continue;
            DrawItem legs;
            legs.role = Role::TableStand;
            legs.meshIndex = meshes_.add(makeMeshFor(look.mesh));
            legs.model = place * look.partFromMesh;
            legs.material = look.material;
            still_.push_back(legs);
        }
        const Vec3 half = options.hasSmallTable ? Vec3{0.26, 0.20, 0} : Vec3{std::sqrt(0.5), std::sqrt(0.5), 0};
        Mesh room;
        room.low = Vec3{0.09, 0, floorZ} - half;
        room.high = Vec3{0.09, 0, lowest} + half;
        DrawItem paper;
        paper.role = Role::Platform;
        paper.meshIndex = meshes_.add(room);
        still_.push_back(paper);
        const auto addObject = [&](Mesh mesh, Vec3 place, Material material) {
            DrawItem object;
            object.role = Role::Object;
            object.meshIndex = meshes_.add(std::move(mesh));
            object.model = translation(place);
            object.material = material;
            still_.push_back(object);
        };
        if (!scene.hasMetalParts) {
            addObject(makeSlab({0.04, 0.04, 0.04, 0.002, 0.001, 0}), {0.24, 0.03, lowest + 0.04}, {{0.75, 0.13, 0.10}, 0.45, 0});
            return;
        }
        const Material steel{kMetal.look.bareColor, kMetal.look.roughness, kMetal.look.metallic, kMetal.look.pattern, {1, 0, 0}};
        addObject(makeSlab({0.04, 0.04, 0.04, 0.002, 0.001, 0}), {0.24, 0.03, lowest + 0.04}, steel);
        addObject(makeSlab({0.008, 0.12, 0.008, 0.001, 0.001, 0}), {0.19, -0.04, lowest + 0.008}, steel);
        addObject(makeSphere(0.02), {0.13, -0.10, lowest + 0.02}, steel);
    }

    std::shared_ptr<const pathtracer::World> at(const Scene& scene, double t) {
        const std::vector<Mat4> links = linksAt(scene, t);
        std::vector<DrawItem> items = still_;
        const double kMetresApart = 0.32;
        for (int arm = 0; arm < scene.arms; ++arm) {
            const Mat4 aside = translation({0, (arm - (scene.arms - 1) / 2.0) * kMetresApart, 0});
            for (const Piece& piece : parts_) {
                items.push_back({piece.mesh, aside * links[piece.link] * piece.linkFromMesh, {}, piece.role, nullptr});
            }
        }
        return set_.arrange(items, meshes_, light_);
    }

    pathtracer::View viewAt(const Scene& scene, double t, int width, int height) const {
        const Camera camera = scene.isFromWrist ? onWrist(linksAt(scene, t)[arm_.gripperLink]) : beside(scene, t);
        return pathtracer::viewOf(camera.eye, camera.target, camera.verticalFovDegrees * kRadiansPerDegree, width,
                                  height, camera.up);
    }

private:
    struct Piece {
        int link, mesh;
        Mat4 linkFromMesh;
        Role role;
    };

    std::vector<Mat4> linksAt(const Scene& scene, double t) const {
        const double second = scene.demoFrom + (scene.armStands ? 0 : std::floor(t * kSamplesASecond + 1e-6) / kSamplesASecond);
        const double at = demo_.front()[0] + second;
        const auto after = std::find_if(demo_.begin() + 1, demo_.end() - 1, [&](const auto& row) { return row[0] >= at; });
        const auto before = after - 1;
        const double share = std::clamp((at - (*before)[0]) / ((*after)[0] - (*before)[0]), 0.0, 1.0);
        Pose pose{};
        for (int joint = 0; joint < kJointCount; ++joint) {
            pose[joint] = (*before)[joint + 1] * (1 - share) + (*after)[joint + 1] * share;
        }
        return forwardKinematics(arm_.robot, modelJointsFor(arm_, pose));
    }

    // As kWristCamera in src/app/view_camera.cpp.
    static Camera onWrist(const Mat4& roomFromGripper) {
        const auto inRoom = [&](Vec3 point) { return transformPoint(roomFromGripper, point); };
        return {inRoom({-0.0079, -0.070, 0.010}), inRoom({-0.0079, -0.0002, -0.0981}), inRoom({0, -1, 0}) - inRoom({}), 60};
    }

    static Camera beside(const Scene& scene, double t) {
        const double turn = scene.cameraTurnDegrees * std::sin(2 * M_PI * t / 2.4) * kRadiansPerDegree;
        const double azimuth = scene.azimuth * kRadiansPerDegree, elevation = scene.elevation * kRadiansPerDegree;
        const Vec3 middle = scene.distance < 1 ? Vec3{0.04, 0, 0.04} : Vec3{0.07, 0, 0.12};
        const Vec3 out{std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
        const Vec3 forward{-std::cos(elevation) * std::cos(azimuth + turn), -std::cos(elevation) * std::sin(azimuth + turn),
                           -std::sin(elevation)};
        const Vec3 eye = middle + out * scene.distance;
        return {eye, eye + forward};
    }

    const Arm& arm_;
    const int light_;
    const std::vector<std::array<double, 1 + kJointCount>> demo_;
    MeshList meshes_;
    std::vector<Piece> parts_;
    std::vector<DrawItem> still_;
    pathtracer::StudioSet set_;
};

std::string pathOf(const Options& options, const char* kind, int picture, int width, int height, const char* ending) {
    char name[100];
    std::snprintf(name, sizeof name, "%s-%04d-%dx%d.%s", kind, picture, width, height, ending);
    return (std::filesystem::path(options.folder) / (options.scene + "-" + std::to_string(options.light)) / name).string();
}

bool save(const std::string& path, const void* bytes, size_t count) {
    std::filesystem::create_directories(std::filesystem::path(path).parent_path());
    std::FILE* const file = std::fopen(path.c_str(), "wb");
    if (!file) return false;
    const bool written = std::fwrite(bytes, 1, count, file) == count;
    return std::fclose(file) == 0 && written;
}

bool saveFinished(const Options& options, const Scene& scene, Stage& stage) {
    std::vector<unsigned char> bgra;
    for (const int picture : options.kept) {
        const std::string path = pathOf(options, "f", picture, options.width, options.height, "bgra");
        if (std::filesystem::exists(path)) continue;
        const double t = picture / options.rate;
        pathtracer::MetalExposure exposure(stage.at(scene, t), stage.viewAt(scene, t, options.width, options.height), {});
        while (exposure.expose(16)) {
        }
        if (!exposure.failure().empty() || !exposure.developBgra(bgra) || !save(path, bgra.data(), bgra.size())) return false;
    }
    return true;
}

// For each pixel the thing that is there and its kind: 1 paper, 2 table, 3 dark, 4 white plastic, 5 metal, 6 other.
bool saveSurfaces(const Options& options, const Scene& scene, Stage& stage) {
    for (const int picture : options.kept) {
        const double t = picture / options.rate;
        const std::shared_ptr<const pathtracer::World> world = stage.at(scene, t);
        const pathtracer::View view = stage.viewAt(scene, t, options.width, options.height);
        std::vector<unsigned char> thingAndKind(static_cast<size_t>(options.width) * options.height * 2);
        pathtracer::inParallel(options.height, 0, [&](int y) {
            for (int x = 0; x < options.width; ++x) {
                pathtracer::Ray ray;
                ray.origin = view.eye;
                const float across = (x + 0.5f) / options.width * 2 - 1, up = 1 - (y + 0.5f) / options.height * 2;
                ray.direction = simd::normalize(view.forward + view.right * across + view.up * up);
                pathtracer::Found found;
                const pathtracer::Placement* placement = nullptr;
                unsigned char* const out = &thingAndKind[2 * (static_cast<size_t>(y) * options.width + x)];
                out[1] = 1;
                if (!world->nearestPoint(ray, found, placement)) continue;
                const pathtracer::Look& look = placement->look;
                out[0] = static_cast<unsigned char>(std::min(found.thing + 1, 255));
                out[1] = look.scatterDistanceMetres > 0 ? 4 : look.metallic > 0.5f ? 5 : found.thing == 0 ? 2 : look.kind == pathtracer::kServo ? 3 : 6;
            }
        });
        if (!save(pathOf(options, "m", picture, options.width, options.height, "u8"), thingAndKind.data(), thingAndKind.size())) return false;
    }
    return true;
}

bool saveMoving(const Options& options, const Scene& scene, Stage& stage) {
    const std::set<int> kept(options.kept.begin(), options.kept.end());
    pathtracer::MetalPreview preview;
    pathtracer::Settings settings;
    settings.seed = options.seed;
    const auto viewAt = [&](double t) { return stage.viewAt(scene, t, options.width, options.height); };
    for (int i = 0; i < 2; ++i) {
        preview.render(stage.at(scene, 0), viewAt(0), settings, 45, pathtracer::PreviewKind::StandingStill, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(800));  // Apple's enlarger is made meanwhile.
    }
    // While things stand still, the tracer takes this many ms for a pixel until it has learnt better from movement.
    const double kAssumedMsPerPixel = 6e-6;
    const bool sizeIsGiven = options.scale > 0;
    const double budgetMs = sizeIsGiven
                                ? options.scale * options.scale * options.width * options.height * kAssumedMsPerPixel
                                : options.budgetMs;
    const auto kind = sizeIsGiven ? pathtracer::PreviewKind::StandingStill : pathtracer::PreviewKind::WhileMoving;
    std::vector<double> times, raysPerPixel;
    int failures = 0;
    for (int picture = 0; picture <= *kept.rbegin(); ++picture) {
        const double t = picture / options.rate;
        const auto world = stage.at(scene, t);
        const Clock::time_point started = Clock::now();
        if (!preview.render(world, viewAt(t), settings, budgetMs, kind, nullptr)) {
            ++failures;
            continue;
        }
        times.push_back(msSince(started));
        raysPerPixel.push_back(preview.tracedSamples() / options.width / options.height);
        if (!kept.count(picture)) continue;
        const std::string path = pathOf(options, "f", picture, preview.width(), preview.height(), "bgra");
        if (!save(path, preview.bgra(), static_cast<size_t>(preview.width()) * preview.height() * 4)) return false;
    }
    // The chip runs faster once it is warm.
    const size_t kFirstCounted = std::min<size_t>(20, times.size() / 2);
    std::vector<double> sorted(times.begin() + kFirstCounted, times.end());
    std::sort(sorted.begin(), sorted.end());
    std::printf("%s-%d %zu pictures, %d failures, %dx%d, ms middle %.2f, 95%% %.2f, longest %.2f, rays a pixel %.3f\n",
                options.scene.c_str(), options.light, times.size(), failures, preview.width(), preview.height(),
                sorted[sorted.size() / 2], sorted[sorted.size() * 95 / 100], sorted.back(),
                raysPerPixel[raysPerPixel.size() / 2]);
    return failures == 0;
}

bool parse(int argc, char** argv, Options& options) {
    if (argc < 4) return false;
    options.what = argv[1], options.folder = argv[2], options.scene = argv[3];
    std::string kept = "45+3,75+3,105+3";
    for (int i = 4; i + 1 < argc; i += 2) {
        const std::string name = argv[i], value = argv[i + 1];
        if (name == "--light") options.light = std::stoi(value);
        else if (name == "--size") { if (std::sscanf(value.c_str(), "%dx%d", &options.width, &options.height) != 2) return false; }
        else if (name == "--keep") kept = value;
        else if (name == "--scale") options.scale = std::stod(value);
        else if (name == "--budget") options.budgetMs = std::stod(value);
        else if (name == "--rate") options.rate = std::stod(value);
        else if (name == "--seed") options.seed = std::stoi(value);
        else if (name == "--table" && (value == "new" || value == "small")) options.hasSmallTable = value == "small";
        else return false;
    }
    std::istringstream list(kept);
    for (std::string part; std::getline(list, part, ',');) {
        int first = 0, count = 1;
        std::sscanf(part.c_str(), "%d+%d", &first, &count);
        for (int i = 0; i < count; ++i) options.kept.push_back(first + i);
    }
    return !options.kept.empty() && kScenes.count(options.scene) != 0;
}

}

int main(int argc, char** argv) {
    Options options;
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr, "See the top of tools/moving_pictures.cpp. The scenes:");
        for (const auto& [name, scene] : kScenes) std::fprintf(stderr, " %s", name.c_str());
        std::fprintf(stderr, "\n");
        return 2;
    }
    std::string error;
    Arm arm;
    if (!loadArm(TEST_URDF, TEST_JOINT_MAP, arm, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    MeshFiles files;
    for (const Link& link : arm.robot.links) {
        for (const Visual& visual : link.visuals) files[visual.meshPath];
    }
    int partsNotInStore = 0;
    if (!loadParts(files, NormalStore(NORMALS), partsNotInStore, error) || partsNotInStore) {
        std::fprintf(stderr, "%s %d parts without normals\n", error.c_str(), partsNotInStore);
        return 1;
    }
    std::string why;
    if (!pathtracer::MetalExposure::available(&why)) {
        std::fprintf(stderr, "%s\n", why.c_str());
        return 1;
    }
    const Scene& scene = kScenes.at(options.scene);
    Stage stage(arm, files, scene, options);
    pathtracer::MetalExposure::loadShapes(*stage.at(scene, 0));
    const auto work = options.what == "moving" ? saveMoving : options.what == "finished" ? saveFinished : saveSurfaces;
    return work(options, scene, stage) ? 0 : 1;
}
