// Films the physics: runs a scene, traces a picture for each frame and writes a video. No window.
//   physics_film <folder> [drop|slope|stack|push|open] [--size 960x540] [--samples 64] [--picture <seconds>]
// Without a name it films all five. With --picture it only saves that moment, as a PNG.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <thread>

#include "arm_opens.h"
#include "materials.h"
#include "mesh_list.h"
#include "pathtracer/exposure.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/studio_set.h"
#include "physics/world.h"
#include "png.h"
#include "scene.h"
#include "shapes.h"
#include "video.h"

namespace {

using physics::Motion;
using physics::Pose;

const double kFramesPerSecond = 60;
const Vec3 kTableSize{0.8, 0.5, 0.03};  // Its top is at z = 0.

const Vec3 kRed{0.62, 0.07, 0.05}, kBlue{0.05, 0.16, 0.50}, kYellow{0.75, 0.45, 0.04}, kGreen{0.06, 0.32, 0.12},
    kWhite{0.72, 0.71, 0.68}, kGrey{0.20, 0.21, 0.22};

struct FilmOptions {
    std::string folder, only;
    int width = 960, height = 540, samples = 64;
    double pictureAt = -1;
};

struct Shown {
    int body;
    DrawItem item;
    Mat4 bodyFromMesh;
};

struct Film {
    std::string name;
    double seconds = 4;
    SceneView view{{0.05, -0.95, 0.42}, {0, 0, 0.09}, 0.55, false};
    physics::World world;
    std::function<void(physics::World&)> beforeStep;
    MeshList meshes;
    std::vector<Shown> shown;

    void addTable() {
        world.add(physics::bodyOf(physics::floorBelow(), {{0, 0, -kTableSize.z}, {}}, physicsOf(kTableTop), Motion::Still));
        const Pose tablePose{{0, 0, -kTableSize.z / 2}, {}};
        const int body = world.add(physics::bodyOf(physics::table(kTableSize, kTableCornerRadiusMetres), tablePose,
                                                   physicsOf(kTableTop), Motion::Still));
        showTable(body, kTableSize, translation({0, 0, kTableSize.z / 2}));
    }
    // Its middle is in the middle of its top.
    void showTable(int body, Vec3 size, const Mat4& bodyFromMesh) {
        Shown table;
        table.body = body;
        table.item.role = Role::Platform;
        table.item.material.pattern = Pattern::Linoleum;
        table.item.handleIfAny = meshes.addWhileUsed(makeSlab({size.x, size.y, size.z, kTableCornerRadiusMetres, 0.003, 0}));
        table.bodyFromMesh = bodyFromMesh;
        show(table);
    }

    int add(const physics::BodyPlan& plan, Vec3 color) {
        const int body = world.add(plan);
        showPieces(body, plan, color);
        return body;
    }
    void showPieces(int body, const physics::BodyPlan& plan, Vec3 color) {
        for (const physics::Piece& piece : plan.pieces) {
            const physics::Shape& shape = *piece.shape;
            const Vec3 size = shape.half * 2;
            const double bevel = std::min(0.001, 0.1 * shape.smallestSide);
            Shown thing;
            thing.body = body;
            thing.item.role = Role::Object;
            thing.item.material = {color, 0.45, 0};
            thing.bodyFromMesh = physics::matrixOf(piece.pose) * translation({0, 0, size.z / 2});
            if (shape.kind == physics::Shape::Kind::Ball) {
                thing.item.handleIfAny = meshes.addWhileUsed(makeSphere(size.x / 2, 64));
                thing.bodyFromMesh = physics::matrixOf(piece.pose);
            } else {
                const bool isRound = shape.kind == physics::Shape::Kind::Cylinder;
                thing.item.handleIfAny =
                    meshes.addWhileUsed(makeSlab({size.x, size.y, size.z, isRound ? size.x / 2 : 2 * bevel, bevel, bevel}));
            }
            show(thing);
        }
    }

    void show(Shown thing) {
        thing.item.meshIndex = *thing.item.handleIfAny;
        shown.push_back(thing);
    }
};

physics::Material with(double friction, double restitution) {
    physics::Material material;
    material.friction = friction, material.restitution = restitution;
    return material;
}
Vec3 cube(double side) { return {side, side, side}; }
physics::Quat turned(Vec3 axis, double degrees) { return physics::turnAlong(axis * (degrees * kRadiansPerDegree)); }

void makeDrop(Film& film) {
    film.addTable();
    film.seconds = 3.5;
    film.view.eye = {0.05, -1.05, 0.40}, film.view.target = {0, 0, 0.15};
    film.add(physics::bodyOf(physics::ball(cube(0.05)), {{-0.24, 0, 0.325}, {}}, with(0.4, 0.8)), kRed);
    film.add(physics::bodyOf(physics::ball(cube(0.05)), {{-0.12, 0, 0.325}, {}}, with(0.4, 0.5)), kYellow);
    film.add(physics::bodyOf(physics::ball(cube(0.05)), {{0, 0, 0.325}, {}}, with(0.4, 0)), kBlue);
    film.add(physics::bodyOf(physics::box(cube(0.05)), {{0.12, 0, 0.32}, turned({0.6, 0.8, 0}, 35)}, with(0.4, 0.3)), kGreen);
    film.add(physics::bodyOf(physics::cylinder({0.05, 0.05, 0.07}), {{0.25, 0, 0.32}, turned({0, 1, 0}, 25)}, with(0.4, 0.3)), kWhite);
}

void makeSlope(Film& film) {
    film.addTable();
    film.seconds = 4;
    film.view.eye = {0.10, -1.15, 0.46}, film.view.target = {0.06, 0, 0.06};
    const physics::Quat slope = turned({0, 1, 0}, 20);
    const Vec3 up = physics::mat3Of(slope).z, along = physics::mat3Of(slope).x, across{0, 1, 0};
    const Vec3 middle{-0.10, 0, 0.09};
    film.add(physics::bodyOf(physics::box({0.42, 0.36, 0.02}), {middle, slope}, with(0.4, 0), Motion::Still), kGrey);
    const auto onSlope = [&](double x, double y, double height) {
        return Pose{middle + along * x + across * y + up * (0.01 + height / 2), slope};
    };
    // tan(20 degrees) is 0.36, so of these the first holds and the others slide, the last one soonest.
    film.add(physics::bodyOf(physics::box(cube(0.05)), onSlope(-0.15, 0.13, 0.05), with(0.4, 0)), kGreen);
    film.add(physics::bodyOf(physics::box(cube(0.05)), onSlope(-0.15, 0.045, 0.05), with(0.27, 0)), kYellow);
    film.add(physics::bodyOf(physics::box(cube(0.05)), onSlope(-0.15, -0.04, 0.05), with(0.08, 0)), kRed);
    film.add(physics::bodyOf(physics::ball(cube(0.05)), onSlope(-0.15, -0.125, 0.05), with(0.4, 0.3)), kBlue);
}

void makeStack(Film& film) {
    film.addTable();
    film.seconds = 4;
    film.view.eye = {0.35, -1.0, 0.36}, film.view.target = {0, 0, 0.12};
    const Vec3 colors[] = {kRed, kWhite, kBlue, kWhite, kYellow};
    for (int i = 0; i < 5; ++i) {
        film.add(physics::bodyOf(physics::box(cube(0.05)), {{0.02, 0, (i + 0.5) * 0.05}, {}}), colors[i]);
    }
    physics::BodyPlan thrown = physics::bodyOf(physics::ball(cube(0.05)), {{-0.9, 0.01, 0.2}, {}}, physicsOf(kRubber));
    thrown.velocity = {2, 0, 2.04};
    film.add(thrown, kGreen);
}

void makePush(Film& film) {
    film.addTable();
    film.seconds = 6;
    film.view.eye = {0.1, -1.0, 0.55}, film.view.target = {0, 0, 0.03};
    physics::BodyPlan pusher = physics::bodyOf(physics::box({0.03, 0.2, 0.06}), {}, with(0.4, 0), Motion::OnPath);
    pusher.path = [](double seconds) {
        const double there = 0.5 - 0.5 * std::cos(std::min(std::max(seconds - 0.7, 0.0) / 4, 1.0) * M_PI);
        return Pose{{-0.32 + 0.42 * there, 0, 0.031}, turned({0, 0, 1}, 25 * there)};
    };
    film.add(pusher, kGrey);
    film.add(physics::bodyOf(physics::box(cube(0.05)), {{-0.18, -0.05, 0.025}, {}}), kRed);
    film.add(physics::bodyOf(physics::cylinder({0.05, 0.05, 0.08}), {{-0.17, 0.05, 0.04}, {}}), kYellow);
    film.add(physics::bodyOf(physics::ball(cube(0.05)), {{-0.05, 0.01, 0.025}, {}}), kBlue);
    for (int i = 0; i < 3; ++i) {
        film.add(physics::bodyOf(physics::box(cube(0.04)), {{0.06, -0.06, (i + 0.5) * 0.04}, {}}), i % 2 ? kWhite : kGreen);
    }
    film.add(physics::bodyOf(physics::cylinder({0.04, 0.04, 0.12}), {{0.05, 0.08, 0.02}, turned({1, 0, 0}, 90)}), kWhite);
}

// The SO-101 opens a drawer, a door and a lid. All of them stand loose, and only its motors' goals are set.
void makeOpen(Film& film) {
    const auto arm = std::make_shared<ArmOpens>();
    film.seconds = arm->secondsInAll();
    film.view = {{-0.44, -0.30, 0.52}, {0.17, 0.03, 0.06}, 0.62, false};
    film.world = arm->scene.world;
    film.beforeStep = [arm](physics::World& world) { arm->aim(world); };
    film.showTable(arm->scene.floor, {1.0, 0.9, 0.03}, translation({0.12, 0, 0}));
    const std::vector<Link>& links = armFiles().arm.robot.links;
    for (size_t link = 0; link < links.size(); ++link) {
        for (const Visual& visual : links[link].visuals) {
            Mesh mesh;
            std::string error;
            if (!loadStl(visual.meshPath, mesh, error)) std::fprintf(stderr, "%s\n", error.c_str()), std::exit(1);
            Shown part;
            part.body = arm->scene.arm.bodyOfLink[link];
            part.item.role = visual.material == "sts3215" ? Role::Servo : Role::Printed;
            part.item.handleIfAny = film.meshes.addWhileUsed(std::move(mesh));
            part.bodyFromMesh = visual.linkFromMesh;
            film.show(part);
        }
    }
    const Vec3 fronts[] = {kBlue, kGreen, kRed}, loads[] = {kYellow, kRed, kBlue};
    for (size_t i = 0; i < arm->things.size(); ++i) {
        film.showPieces(arm->things[i].inWorld.frame, arm->things[i].plan.frame, kWhite);
        film.showPieces(arm->things[i].inWorld.moving, arm->things[i].plan.moving, fronts[i]);
    }
    for (size_t i = 0; i < arm->loads.size(); ++i) film.showPieces(arm->loads[i].first, arm->loads[i].second, loads[i % 3]);
}

// Top row first, three bytes a pixel.
bool trace(const std::vector<DrawItem>& items, const Film& film, pathtracer::StudioSet& set, const FilmOptions& options,
           bool usesChip, std::vector<unsigned char>& rgb) {
    pathtracer::Settings settings;
    settings.samplesPerPixel = options.samples;
    const bool kTableGrid = false;
    const int kStudioLight = 0;
    const auto world = set.arrange(items, film.meshes, kTableGrid, kStudioLight);
    const auto view = pathtracer::viewOf(film.view.eye, film.view.target, film.view.verticalFovRadians, options.width, options.height);
    std::unique_ptr<pathtracer::Engine> engine;
    if (usesChip) engine = std::make_unique<pathtracer::MetalExposure>(world, view, settings);
    else engine = std::make_unique<pathtracer::Exposure>(world, view, settings);
    while (engine->expose(16)) {
    }
    rgb = engine->developedRgb();
    if (engine->failure().empty()) return true;
    std::fprintf(stderr, "The tracer failed: %s\n", engine->failure().c_str());
    return false;
}

std::vector<unsigned char> bottomUpBgraOf(const std::vector<unsigned char>& rgb, int width, int height) {
    std::vector<unsigned char> bgra(static_cast<size_t>(width) * height * 4);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const unsigned char* from = &rgb[(static_cast<size_t>(y) * width + x) * 3];
            unsigned char* to = &bgra[(static_cast<size_t>(height - 1 - y) * width + x) * 4];
            to[0] = from[2], to[1] = from[1], to[2] = from[0], to[3] = 255;
        }
    }
    return bgra;
}

// The encoder takes pictures only as fast as it can.
bool addWhenReady(VideoWriter& video, const std::vector<unsigned char>& bgra, double seconds) {
    for (int tries = 0; tries < 2000; ++tries) {
        if (video.add(bgra.data(), seconds)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

bool make(Film& film, const FilmOptions& options, bool usesChip) {
    const std::string path = options.folder + "/physics-" + film.name;
    const auto began = std::chrono::steady_clock::now();
    std::string error;
    VideoWriter video;
    const bool onlyPicture = options.pictureAt >= 0;
    if (!onlyPicture && !video.start(path + ".mp4", options.width, options.height, error)) {
        std::fprintf(stderr, "Could not start %s.mp4: %s\n", path.c_str(), error.c_str());
        return false;
    }
    pathtracer::StudioSet set;
    physics::Playback playback(film.world);
    if (onlyPicture) playback.advance(options.pictureAt, film.beforeStep);
    const int frames = onlyPicture ? 1 : static_cast<int>(film.seconds * kFramesPerSecond);
    std::vector<DrawItem> items;
    std::vector<unsigned char> rgb;
    for (int frame = 0; frame < frames; ++frame) {
        items.clear();
        for (const Shown& thing : film.shown) {
            items.push_back(thing.item);
            items.back().model = physics::matrixOf(playback.shownPose(thing.body)) * thing.bodyFromMesh;
        }
        if (!trace(items, film, set, options, usesChip, rgb)) return false;
        if (onlyPicture) return writePng(path + ".png", options.width, options.height, rgb);
        if (!addWhenReady(video, bottomUpBgraOf(rgb, options.width, options.height), frame / kFramesPerSecond)) {
            std::fprintf(stderr, "The encoder did not take picture %d.\n", frame);
            return false;
        }
        playback.advance(1 / kFramesPerSecond, film.beforeStep);
    }
    if (!video.finish(error)) {
        std::fprintf(stderr, "Could not finish %s.mp4: %s\n", path.c_str(), error.c_str());
        return false;
    }
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    std::printf("Saved %s.mp4: %d pictures in %.0f s\n", path.c_str(), frames, took);
    return true;
}

bool parse(int argc, char** argv, FilmOptions& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string word = argv[i];
        const char* const next = i + 1 < argc ? argv[i + 1] : "";
        if (word == "--size" && std::sscanf(next, "%dx%d", &options.width, &options.height) == 2) ++i;
        else if (word == "--samples" && std::atoi(next) > 0) options.samples = std::atoi(next), ++i;
        else if (word == "--picture" && *next) options.pictureAt = std::atof(next), ++i;
        else if (word[0] == '-') return false;
        else if (options.folder.empty()) options.folder = word;
        else options.only = word;
    }
    return !options.folder.empty() && options.width > 0 && options.height > 0;
}

}

int main(int argc, char** argv) {
    FilmOptions options;
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr, "physics_film <folder> [drop|slope|stack|push|open] [--size 960x540] [--samples 64] [--picture <seconds>]\n");
        return 2;
    }
    std::error_code ignored;
    std::filesystem::create_directories(options.folder, ignored);
    std::string why;
    const bool usesChip = pathtracer::MetalExposure::available(&why);
    if (!usesChip) std::fprintf(stderr, "Tracing on the processor, which is slow: %s.\n", why.c_str());
    const std::pair<const char*, void (*)(Film&)> films[] = {
        {"drop", makeDrop}, {"slope", makeSlope}, {"stack", makeStack}, {"push", makePush}, {"open", makeOpen}};
    int made = 0;
    for (const auto& [name, arrange] : films) {
        if (!options.only.empty() && options.only != name) continue;
        Film film;
        film.name = name;
        arrange(film);
        if (!make(film, options, usesChip)) return 1;
        ++made;
    }
    if (made == 0) std::fprintf(stderr, "There is no film called %s.\n", options.only.c_str());
    return made > 0 ? 0 : 1;
}
