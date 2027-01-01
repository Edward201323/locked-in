#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "math3d.h"
#include "pathtracer/camera_ray.h"
#include "pathtracer/exposure.h"
#include "pathtracer/job.h"
#include "pathtracer/parallel.h"
#include "pathtracer/path.h"
#include "pathtracer/studio_set.h"
#include "pathtracer/world.h"
#include "shapes.h"
#include "stl.h"
#include "styles/studio/light_rig.h"

using namespace pathtracer;

const int kThreads = 6;
inline Settings fewThreads() {
    Settings settings;
    settings.threads = kThreads;
    return settings;
}

inline const double kTwoPi = 6.283185307179586;
inline const double kAllowedStandardErrors = 5.5;

inline int g_checks = 0;
inline int g_failures = 0;
inline int g_testChecks = 0;
inline int g_testFailures = 0;
inline int g_tests = 0;
inline int g_testsFailed = 0;
inline std::string g_test;
inline std::string g_only;

inline double seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline void check(bool ok, const char* what, int line, const std::string& detail = "") {
    ++g_checks;
    ++g_testChecks;
    if (ok) return;
    ++g_failures;
    ++g_testFailures;
    if (g_testFailures > 4) return;
    std::printf("FAIL    %s: line %d: %s%s%s\n", g_test.c_str(), line, what, detail.empty() ? "" : " | ",
                detail.c_str());
}

inline void test(const std::string& name, const std::function<void()>& body) {
    if (!g_only.empty() && name.find(g_only) == std::string::npos) return;
    g_test = name;
    g_testChecks = 0;
    g_testFailures = 0;
    const double started = seconds();
    body();
    std::printf("%s  %s (%d checks, %.1f s)\n", g_testFailures ? "FAIL" : "ok  ", name.c_str(), g_testChecks,
                seconds() - started);
    std::fflush(stdout);
    ++g_tests;
    g_testsFailed += g_testFailures > 0;
}

inline std::string number(double value) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", value);
    return text;
}

inline void checkNear(double got, double wanted, double within, const char* what, int line,
                      const std::string& where = "") {
    check(std::fabs(got - wanted) <= within, what, line,
          where + "got " + number(got) + ", wanted " + number(wanted) + " within " + number(within));
}

struct Tally {
    double sum = 0, squares = 0;
    long long count = 0;
    void add(double x) {
        sum += x;
        squares += x * x;
        ++count;
    }
    void add(const Tally& other) {
        sum += other.sum;
        squares += other.squares;
        count += other.count;
    }
    double mean() const { return sum / count; }
    double standardError() const {
        return std::sqrt(std::max(squares / count - mean() * mean(), 0.0) / std::max(count - 1, 1LL));
    }
};

inline void checkMean(const Tally& tally, double wanted, double within, const char* what, int line,
                      const std::string& where = "") {
    check(tally.standardError() * 3 <= within, "enough samples to tell", line,
          where + "standard error " + number(tally.standardError()) + " for a tolerance of " + number(within));
    check(std::fabs(tally.mean() - wanted) <= within + kAllowedStandardErrors * tally.standardError(), what, line,
          where + "got " + number(tally.mean()) + " +- " + number(tally.standardError()) + ", wanted " +
              number(wanted) + " within " + number(within));
}

#define CHECK(condition) check((condition), #condition, __LINE__)
#define CHECK_MSG(condition, detail) check((condition), #condition, __LINE__, (detail))
#define CHECK_NEAR(got, wanted, within, where) \
    checkNear((got), (wanted), (within), #got " ~ " #wanted, __LINE__, (where))
#define CHECK_MEAN(tally, wanted, within, where) \
    checkMean((tally), (wanted), (within), #tally " ~ " #wanted, __LINE__, (where))

struct IndependentDice {
    uint64_t state;
    explicit IndependentDice(uint64_t seed) : state(seed * 2862933555777941757ULL + 3037000493ULL) {
        next();
        next();
    }
    double next() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        uint64_t x = state ^ (state >> 32);
        x *= 0xd6e8feb86659fd93ULL;
        x ^= x >> 32;
        return static_cast<double>(x >> 11) / 9007199254740992.0;
    }
    float between(double low, double high) { return static_cast<float>(low + next() * (high - low)); }
    float3 inBox(float size) { return vec3(between(-size, size), between(-size, size), between(-size, size)); }
    float3 direction() {
        const double z = 2 * next() - 1, turn = kTwoPi * next(), r = std::sqrt(1 - z * z);
        return vec3(static_cast<float>(r * std::cos(turn)), static_cast<float>(r * std::sin(turn)),
                    static_cast<float>(z));
    }
};

struct TriangleSoup {
    std::vector<float> vertices;
    std::vector<uint32_t> indices;

    uint32_t addCorner(float3 p, float3 n) {
        vertices.insert(vertices.end(), {p.x, p.y, p.z, n.x, n.y, n.z});
        return static_cast<uint32_t>(vertices.size() / kFloatsPerVertex - 1);
    }
    void addTriangle(float3 a, float3 b, float3 c) {
        const float3 across = simd::cross(b - a, c - a);
        const float3 n = simd::length(across) > 0 ? simd::normalize(across) : vec3(0, 0, 1);
        const uint32_t first = addCorner(a, n);
        addCorner(b, n);
        addCorner(c, n);
        indices.insert(indices.end(), {first, first + 1, first + 2});
    }
    void addQuad(float3 a, float3 b, float3 c, float3 d) {
        addTriangle(a, b, c);
        addTriangle(a, c, d);
    }
    void flipNormalsOfLastTriangle() {
        for (size_t corner = vertices.size() - kFloatsPerTriangle; corner < vertices.size();
             corner += kFloatsPerVertex) {
            for (size_t k = kFloatsBeforeNormal; k < kFloatsPerVertex; ++k) vertices[corner + k] *= -1;
        }
    }
    std::shared_ptr<const Shape> shape() const { return std::make_shared<Shape>(vertices, kFloatsPerVertex, indices); }
};

enum class Normals { Smooth, Flat };
enum class Facing { Outward, Inward };

inline TriangleSoup ball(float radius, int rows, double openShare = 0, Normals normals = Normals::Smooth,
                         Facing facing = Facing::Outward) {
    TriangleSoup soup;
    const int columns = 2 * rows;
    const double openingAngle = std::acos(1 - 2 * openShare);
    const auto pointAt = [&](int row, int column) {
        const double z = std::cos(openingAngle + (kTwoPi / 2 - openingAngle) * row / rows);
        const double r = std::sqrt(std::max(1 - z * z, 0.0)), turn = kTwoPi * (column % columns) / columns;
        return vec3(static_cast<float>(r * std::cos(turn)), static_cast<float>(r * std::sin(turn)),
                    static_cast<float>(z));
    };
    const auto addFace = [&](float3 a, float3 b, float3 c) {
        if (simd::length(simd::cross(b - a, c - a)) < 1e-9f) return;
        if (normals == Normals::Flat) {
            soup.addTriangle(a * radius, b * radius, c * radius);
            if (facing == Facing::Inward) soup.flipNormalsOfLastTriangle();
            return;
        }
        const float side = facing == Facing::Inward ? -1.0f : 1.0f;
        const uint32_t first = soup.addCorner(a * radius, a * side);
        soup.addCorner(b * radius, b * side);
        soup.addCorner(c * radius, c * side);
        soup.indices.insert(soup.indices.end(), {first, first + 1, first + 2});
    };
    for (int row = 0; row < rows; ++row) {
        for (int column = 0; column < columns; ++column) {
            const float3 a = pointAt(row, column), b = pointAt(row + 1, column);
            const float3 c = pointAt(row + 1, column + 1), d = pointAt(row, column + 1);
            addFace(a, b, c);
            addFace(a, c, d);
        }
    }
    return soup;
}

inline Shape shapeLike(const Mesh& mesh) {
    std::vector<uint32_t> indices(mesh.vertices.size() / kFloatsPerVertex);
    for (size_t i = 0; i < indices.size(); ++i) indices[i] = static_cast<uint32_t>(i);
    return Shape(mesh.vertices, kFloatsPerVertex, indices);
}

inline TriangleSoup randomSoup(int count, uint64_t seed, float reach, float size) {
    IndependentDice dice(seed);
    TriangleSoup soup;
    for (int i = 0; i < count; ++i) {
        const float3 middle = dice.inBox(reach);
        soup.addTriangle(middle + dice.inBox(size), middle + dice.inBox(size), middle + dice.inBox(size));
    }
    return soup;
}

inline TriangleSoup trianglesBackToBack(IndependentDice& dice) {
    TriangleSoup soup;
    for (int i = 0; i < 200; ++i) {
        const float3 a = dice.inBox(1), b = dice.inBox(1), c = dice.inBox(1);
        soup.addTriangle(a, b, c);
        soup.addTriangle(c, b, a);
    }
    return soup;
}

inline TriangleSoup flatGrid() {
    TriangleSoup soup;
    for (int i = 0; i < 20; ++i) {
        for (int j = 0; j < 20; ++j) {
            soup.addQuad(vec3(i, j, 0), vec3(i + 1, j, 0), vec3(i + 1, j + 1, 0), vec3(i, j + 1, 0));
        }
    }
    return soup;
}

inline Ray trickyRay(const Shape& shape, IndependentDice& dice) {
    enum Trick { AnyDirection, ToCorner, ToEdge, AlongAxis, AlongAxisThroughCorner, FromCorner, FromInsideTriangle };
    const int kTricks = 7;
    const Box& box = shape.box();
    const float3 middle = (box.low + box.high) * 0.5f, half = simd::max((box.high - box.low) * 0.5f, vec3(1e-6f));
    Ray ray;
    ray.origin = middle + dice.inBox(1.6f) * half;
    const size_t triangle = static_cast<size_t>(dice.next() * shape.triangleCount());
    const uint32_t* cornerNumbers = &shape.indices()[3 * std::min(triangle, shape.triangleCount() - 1)];
    const float3 a = shape.corners()[cornerNumbers[0]].position;
    const float3 b = shape.corners()[cornerNumbers[1]].position;
    const float3 c = shape.corners()[cornerNumbers[2]].position;
    switch (static_cast<Trick>(static_cast<int>(dice.next() * kTricks))) {
        case AnyDirection:
            ray.direction = dice.direction();
            break;
        case ToCorner:
            ray.direction = a - ray.origin;
            break;
        case ToEdge:
            ray.direction = a + (b - a) * static_cast<float>(dice.next()) - ray.origin;
            break;
        case AlongAxis:
            ray.direction = vec3(0);
            ray.direction[static_cast<int>(dice.next() * 3)] = dice.next() < 0.5 ? -1.0f : 1.0f;
            break;
        case AlongAxisThroughCorner: {
            const int axis = static_cast<int>(dice.next() * 3);
            ray.origin = a;
            ray.origin[axis] = box.low[axis] - half[axis];
            ray.direction = vec3(0);
            ray.direction[axis] = 1;
            break;
        }
        case FromCorner:
            ray.origin = a;
            ray.direction = dice.direction();
            break;
        case FromInsideTriangle:
            ray.origin = (a + b + c) / 3.0f;
            ray.direction = dice.direction();
            break;
    }
    if (simd::length(ray.direction) == 0) ray.direction = vec3(0, 0, 1);
    return ray;
}

enum class AimFromInside { AtCorner, AtMiddleOfEdge, AtPlaceOnEdge, Anywhere };

inline AimFromInside aimOfRay(size_t number) { return static_cast<AimFromInside>(number % 4); }

inline Ray rayFromInsideUnitBall(const Shape& ball, AimFromInside aim, IndependentDice& dice) {
    const float3 from = dice.inBox(0.5f);
    const size_t firstIndex = 3 * static_cast<size_t>(dice.next() * ball.triangleCount());
    const float3 a = ball.corners()[ball.indices()[firstIndex]].position;
    const float3 b = ball.corners()[ball.indices()[firstIndex + 1]].position;
    float3 to = a;
    if (aim == AimFromInside::AtMiddleOfEdge) to = (a + b) * 0.5f;
    if (aim == AimFromInside::AtPlaceOnEdge) to = a + (b - a) * static_cast<float>(dice.next());
    if (aim == AimFromInside::Anywhere) to = from + dice.direction();
    return {from, simd::normalize(to - from)};
}

inline const Look kGreyPlastic = {vec3(0.5f), vec3(0), 0.5f, 0, kPlain};
inline const Look kLightPlastic = {vec3(0.8f), vec3(0), 0.5f, 0, kPlain};
inline const Look kPureWhitePlastic = {vec3(1), vec3(0), 0.5f, 0, kPlain};

inline World worldInManyPlaces(IndependentDice& dice) {
    World world;
    const int round = world.add(ball(0.2f, 6).shape()), soup = world.add(randomSoup(60, 8, 0.2f, 0.16f).shape());
    for (int i = 0; i < 80; ++i) {
        const Mat4 where =
            translation({dice.between(-1, 1), dice.between(-1, 1), dice.between(-1, 1)}) *
            rotationAboutAxis({dice.next() - 0.5, dice.next() - 0.5, dice.next() + 0.1}, dice.next() * kTwoPi);
        world.place(i % 2 ? round : soup, where, kGreyPlastic);
    }
    world.finish();
    return world;
}

inline Ray rayAmongManyPlaces(int number, IndependentDice& dice) {
    const float3 alongAxis = number % 2 ? vec3(0, 0, -1) : vec3(1, 0, 0);
    return {dice.inBox(1.2f), number % 3 ? dice.direction() : alongAxis};
}

inline void addSoftbox(World& world, const Softbox& box) {
    world.room.softboxes[world.room.softboxCount] = box;
    ++world.room.softboxCount;
}

inline void lightRoomEvenly(World& world, float level) {
    world.room.skyColor = vec3(1);
    world.room.skyBrightnessAtHorizon = level;
    world.room.skyBrightnessAddedOverhead = 0;
}

inline void addPaperFloor(World& world, float color) {
    const float kClearOfRoundingMetres = 0.001f;
    Room& room = world.room;
    room.hasPaper = true;
    room.paperColor = vec3(color);
    room.tableCentreMetres = vec2(0, 0);
    room.tableHalfSizeMetres = vec2(0, 0);
    room.paperFloorZMetres = 0;
    room.tableTopZMetres = 0;
    room.paperFlatRadiusMetres = 100;
    room.paperCurveRadiusMetres = 100;
    room.paperWallHeightMetres = kClearOfRoundingMetres;
    room.wallLampBrightness = 0;
}

inline View viewOfPoint(Vec3 at, Vec3 from) { return viewOf(from, at, 0.0005, 4, 4); }

inline Softbox softboxAt(Vec3 centre, double halfWidth, double halfHeight, Vec3 radiance, double spotShareOfPower,
                         double spotSigmaOverHalfSize) {
    const Vec3 toward = normalize(centre), across = normalize(cross({0, 0, 1}, toward)), up = cross(toward, across);
    return makeSoftbox(centre, across * halfWidth, up * halfHeight, radiance, spotShareOfPower, spotSigmaOverHalfSize);
}

inline Softbox evenSoftboxAbove(double heightMetres, double radiance = 1) {
    return makeSoftbox({0, 0, heightMetres}, {0.5, 0, 0}, {0, 0.3, 0}, {radiance, radiance, radiance}, 0, 0.3);
}

inline const float kFloorColor = 0.5f;
inline const double kFloorBrdf = 0.5 / 3.14159265;
inline const double kPolygonLightUnderSoftbox = 0.4911567;

inline World floorUnderSoftbox(double heightMetres, double radiance = 1) {
    World world;
    addPaperFloor(world, kFloorColor);
    addSoftbox(world, evenSoftboxAbove(heightMetres, radiance));
    return world;
}

inline const double kRoundLampRadius = 0.5;

inline World floorUnderLampOfPowerFour(double heightMetres, bool isRound) {
    World world;
    addPaperFloor(world, kFloorColor);
    addSoftbox(world, makeSoftbox({0, 0, heightMetres}, {kRoundLampRadius, 0, 0}, {0, kRoundLampRadius, 0},
                                  {4, 4, 4}, 0, 0.3, isRound));
    return world;
}

inline double lambertDiscLight(double x, double lampHeight, double sheetHeight) {
    const int kRings = 1000, kSpokes = 1000;
    const double kDiscRadiance = 4 / (kTwoPi / 2 * kRoundLampRadius * kRoundLampRadius);
    double light = 0;
    for (int ring = 0; ring < kRings; ++ring) {
        const double radius = (ring + 0.5) / kRings * kRoundLampRadius;
        const double area = radius * (kRoundLampRadius / kRings) * (kTwoPi / kSpokes);
        for (int spoke = 0; spoke < kSpokes; ++spoke) {
            const double turn = kTwoPi * (spoke + 0.5) / kSpokes;
            const double lampX = radius * std::cos(turn), lampY = radius * std::sin(turn);
            const bool isBehindSheet = sheetHeight > 0 && x + (lampX - x) * sheetHeight / lampHeight < 0;
            if (isBehindSheet) continue;
            const double distance2 = (lampX - x) * (lampX - x) + lampY * lampY + lampHeight * lampHeight;
            light += kDiscRadiance * area * lampHeight * lampHeight / (distance2 * distance2);
        }
    }
    return light;
}

inline void coverLeftHalfOfFloor(World& world, float sheetHeightMetres) {
    const float z = sheetHeightMetres;
    TriangleSoup sheet;
    sheet.addQuad(vec3(-20, -20, z), vec3(0, -20, z), vec3(0, 20, z), vec3(-20, 20, z));
    world.place(world.add(sheet.shape()), Mat4(), kGreyPlastic);
}

inline World whiteHollowBallInEvenRoom() {
    World world;
    lightRoomEvenly(world, 1);
    world.place(world.add(ball(1, 60, 0.1, Normals::Flat, Facing::Inward).shape()), Mat4(), kPureWhitePlastic);
    world.finish();
    return world;
}

inline View viewFromMiddleOfBall(int pixels) { return viewOf({0, 0, 0}, {0.3, 1, -0.4}, 1.2, pixels, pixels); }

inline World tinyClosedBallUnderSoftbox() {
    World world = floorUnderSoftbox(2);
    const TriangleSoup tinyBall = ball(0.002f, 24, 0, Normals::Smooth, Facing::Inward);
    world.place(world.add(tinyBall.shape()), translation({0, 0, 1}), kGreyPlastic);
    world.finish();
    return world;
}

inline View viewFromMiddleOfTinyBall(int pixels) {
    return viewOf({0, 0, 1}, {0.001, 0.0005, 0.9992}, 1.2, pixels, pixels);
}

inline std::shared_ptr<World> emptyStudio(float skyBrightness) {
    auto world = std::make_shared<World>();
    addPaperFloor(*world, 0.385f);
    lightRoomEvenly(*world, skyBrightness);
    return world;
}

inline const double kFloorOfPhotoRoom = -0.7324;

inline std::shared_ptr<const World> photoRoomWith(std::vector<DrawItem> things, MeshList& meshes) {
    Mesh around;
    around.low = {-0.4, -0.5, kFloorOfPhotoRoom};
    around.high = {0.58, 0.5, 0};
    DrawItem room;
    room.meshIndex = meshes.add(around);
    room.role = Role::Platform;
    things.push_back(room);
    return StudioSet().arrange(things, meshes, studio::lightRigNamed("Room"));
}

inline std::shared_ptr<const World> photoRoom() {
    MeshList meshes;
    return photoRoomWith({}, meshes);
}

inline Softbox studioSoftbox() { return softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2); }

inline std::shared_ptr<World> studioWithPattern(LookKind kind, const Mat4& placeOfThing) {
    const auto world = emptyStudio(0.25f);
    const float isMetal = kind == kBrushedMetal ? 1.0f : 0.0f;
    const Look look{vec3(0.55f, 0.35f, 0.18f), vec3(1, 0, 0), 0.4f, isMetal, kind};
    static const std::shared_ptr<const Shape> thing = ball(0.03f, 48).shape();
    world->place(world->add(thing), placeOfThing, look);
    addSoftbox(*world, studioSoftbox());
    world->finish();
    return world;
}

inline std::shared_ptr<World> smallStudio() {
    const auto world = emptyStudio(0.25f);
    const TriangleSoup closedBall = ball(0.1f, 24);
    const TriangleSoup openBall = ball(0.1f, 24, 0.2, Normals::Flat, Facing::Inward);
    const int solid = world->add(closedBall.shape()), cup = world->add(openBall.shape());
    world->place(solid, translation({0, 0, 0.1}), kLightPlastic);
    world->place(solid, translation({0.22, 0, 0.1}), {vec3(0.62f), vec3(0), 0.34f, 1, kPlain});
    world->place(cup, translation({-0.22, 0, 0.1}), kLightPlastic);
    addSoftbox(*world, studioSoftbox());
    world->finish();
    return world;
}

inline View viewOfSmallStudio(int width = 1280, int height = 800) {
    return viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, width, height);
}
