#pragma once

// What the tests of the path tracer share: checks, statistics, dice, shapes, rays and scenes.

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
#include "pathtracer/exposure.h"
#include "pathtracer/job.h"
#include "pathtracer/parallel.h"
#include "pathtracer/studio_set.h"
#include "pathtracer/world.h"
#include "shapes.h"
#include "stl.h"

using namespace pathtracer;

// The tests leave some processors free, so that the computer stays usable while they run.
const int kThreads = 6;
inline Settings fewThreads() {
    Settings settings;
    settings.threads = kThreads;
    return settings;
}

inline const double kTurn = 6.283185307179586;
inline const double kSure = 5.5;

inline int g_checks = 0, g_failures = 0, g_testChecks = 0, g_testFailures = 0, g_tests = 0, g_testsFailed = 0;
inline std::string g_test, g_only;

inline double seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

inline void check(bool ok, const char* what, int line, const std::string& detail = "") {
    ++g_checks, ++g_testChecks;
    if (ok) return;
    ++g_failures, ++g_testFailures;
    if (g_testFailures <= 4) std::printf("FAIL    %s: line %d: %s%s%s\n", g_test.c_str(), line, what, detail.empty() ? "" : " | ", detail.c_str());
}

inline void test(const std::string& name, const std::function<void()>& body) {
    if (!g_only.empty() && name.find(g_only) == std::string::npos) return;
    g_test = name, g_testChecks = g_testFailures = 0;
    const double started = seconds();
    body();
    std::printf("%s  %s (%d checks, %.1f s)\n", g_testFailures ? "FAIL" : "ok  ", name.c_str(), g_testChecks, seconds() - started);
    std::fflush(stdout);
    ++g_tests, g_testsFailed += g_testFailures > 0;
}

inline std::string number(double value) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", value);
    return text;
}

inline void checkNear(double got, double wanted, double within, const char* what, int line, const std::string& where = "") {
    check(std::fabs(got - wanted) <= within, what, line, where + "got " + number(got) + ", wanted " + number(wanted) + " within " + number(within));
}

// The average of numbers that chance made, each from a seed of its own.
struct Tally {
    double sum = 0, squares = 0;
    long long count = 0;
    void add(double x) { sum += x, squares += x * x, ++count; }
    void add(const Tally& other) { sum += other.sum, squares += other.squares, count += other.count; }
    double mean() const { return sum / count; }
    double error() const { return std::sqrt(std::max(squares / count - mean() * mean(), 0.0) / std::max(count - 1, 1LL)); }
};

inline void checkMean(const Tally& tally, double wanted, double within, const char* what, int line, const std::string& where = "") {
    check(tally.error() * 3 <= within, "enough samples to tell", line, where + "standard error " + number(tally.error()) + " for a tolerance of " + number(within));
    check(std::fabs(tally.mean() - wanted) <= within + kSure * tally.error(), what, line,
          where + "got " + number(tally.mean()) + " +- " + number(tally.error()) + ", wanted " + number(wanted) + " within " + number(within));
}

#define CHECK(condition) check((condition), #condition, __LINE__)
#define CHECK_MSG(condition, detail) check((condition), #condition, __LINE__, (detail))
#define CHECK_NEAR(got, wanted, within, where) checkNear((got), (wanted), (within), #got " ~ " #wanted, __LINE__, (where))
#define CHECK_MEAN(tally, wanted, within, where) checkMean((tally), (wanted), (within), #tally " ~ " #wanted, __LINE__, (where))

// Not the path tracer's own random numbers: those are being tested.
struct Dice {
    uint64_t state;
    explicit Dice(uint64_t seed) : state(seed * 2862933555777941757ULL + 3037000493ULL) { next(), next(); }
    double next() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        uint64_t x = state ^ (state >> 32);
        x *= 0xd6e8feb86659fd93ULL, x ^= x >> 32;
        return static_cast<double>(x >> 11) / 9007199254740992.0;
    }
    float between(double low, double high) { return static_cast<float>(low + next() * (high - low)); }
    float3 inBox(float size) { return vec3(between(-size, size), between(-size, size), between(-size, size)); }
    float3 direction() {
        const double z = 2 * next() - 1, turn = kTurn * next(), r = std::sqrt(1 - z * z);
        return vec3(static_cast<float>(r * std::cos(turn)), static_cast<float>(r * std::sin(turn)), static_cast<float>(z));
    }
};

// ---- Shapes to throw rays at ------------------------------------------------------------------------------------------

struct Soup {
    std::vector<float> vertices;
    std::vector<uint32_t> indices;

    uint32_t corner(float3 p, float3 n) {
        vertices.insert(vertices.end(), {p.x, p.y, p.z, n.x, n.y, n.z});
        return static_cast<uint32_t>(vertices.size() / 6 - 1);
    }
    void triangle(float3 a, float3 b, float3 c) {
        const float3 across = simd::cross(b - a, c - a), n = simd::length(across) > 0 ? simd::normalize(across) : vec3(0, 0, 1);
        const uint32_t first = corner(a, n);
        corner(b, n), corner(c, n);
        indices.insert(indices.end(), {first, first + 1, first + 2});
    }
    void quad(float3 a, float3 b, float3 c, float3 d) { triangle(a, b, c), triangle(a, c, d); }
    std::shared_ptr<const Shape> shape() const { return std::make_shared<Shape>(vertices, 6, indices); }
};

// A ball of `across` x 2 `across` patches. `opening`: the part of its surface missing at the top, `flat`: normals of the
// triangles instead of the round ones, `inside`: normals to the middle.
inline Soup ball(float radius, int across, double opening = 0, bool flat = false, bool inside = false) {
    Soup soup;
    const int around = 2 * across;
    auto at = [&](int i, int j) {
        const double top = 1 - 2 * opening, z = std::cos(std::acos(top) + (kTurn / 2 - std::acos(top)) * i / across);
        const double r = std::sqrt(std::max(1 - z * z, 0.0)), turn = kTurn * (j % around) / around;
        return vec3(static_cast<float>(r * std::cos(turn)), static_cast<float>(r * std::sin(turn)), static_cast<float>(z));
    };
    auto add = [&](float3 a, float3 b, float3 c) {
        if (simd::length(simd::cross(b - a, c - a)) < 1e-9f) return;
        if (flat) {
            soup.triangle(a * radius, b * radius, c * radius);
            if (inside) for (size_t i = soup.vertices.size() - 18; i < soup.vertices.size(); i += 6) for (int k = 3; k < 6; ++k) soup.vertices[i + k] *= -1;
            return;
        }
        const float side = inside ? -1.0f : 1.0f;
        const uint32_t first = soup.corner(a * radius, a * side);
        soup.corner(b * radius, b * side), soup.corner(c * radius, c * side);
        soup.indices.insert(soup.indices.end(), {first, first + 1, first + 2});
    };
    for (int i = 0; i < across; ++i) {
        for (int j = 0; j < around; ++j) {
            const float3 a = at(i, j), b = at(i + 1, j), c = at(i + 1, j + 1), d = at(i, j + 1);
            add(a, b, c), add(a, c, d);
        }
    }
    return soup;
}

inline Soup randomSoup(int count, uint64_t seed, float reach, float size) {
    Dice dice(seed);
    Soup soup;
    for (int i = 0; i < count; ++i) {
        const float3 middle = dice.inBox(reach);
        soup.triangle(middle + dice.inBox(size), middle + dice.inBox(size), middle + dice.inBox(size));
    }
    return soup;
}

// Rays that are likely to go wrong: at corners, along edges, from the faces of the box, square to the axes.
inline Ray trickyRay(const Shape& shape, Dice& dice) {
    const Box& box = shape.box();
    const float3 middle = (box.low + box.high) * 0.5f, half = simd::max((box.high - box.low) * 0.5f, vec3(1e-6f));
    Ray ray;
    ray.origin = middle + dice.inBox(1.6f) * half;
    const size_t triangle = static_cast<size_t>(dice.next() * shape.triangleCount());
    const uint32_t* at = &shape.indices()[3 * std::min(triangle, shape.triangleCount() - 1)];
    const float3 a = shape.corners()[at[0]].position, b = shape.corners()[at[1]].position, c = shape.corners()[at[2]].position;
    switch (static_cast<int>(dice.next() * 7)) {
        case 0: ray.direction = dice.direction(); break;
        case 1: ray.direction = a - ray.origin; break;                                             // at a corner
        case 2: ray.direction = a + (b - a) * static_cast<float>(dice.next()) - ray.origin; break;  // at an edge
        case 3: {                                                                                   // square to two axes
            ray.direction = vec3(0);
            ray.direction[static_cast<int>(dice.next() * 3)] = dice.next() < 0.5 ? -1.0f : 1.0f;
            break;
        }
        case 4: {                                                                                   // square, through a corner
            const int axis = static_cast<int>(dice.next() * 3);
            ray.origin = a, ray.origin[axis] = box.low[axis] - half[axis];
            ray.direction = vec3(0), ray.direction[axis] = 1;
            break;
        }
        case 5: ray.origin = a, ray.direction = dice.direction(); break;                            // from a corner
        default: ray.origin = (a + b + c) / 3.0f, ray.direction = dice.direction(); break;          // from a face
    }
    if (simd::length(ray.direction) == 0) ray.direction = vec3(0, 0, 1);
    return ray;
}

// ---- Scenes ---------------------------------------------------------------------------------------------------------

inline void evenRoom(World& world, float level) {
    world.room.domeColor = vec3(1), world.room.domeLevel = level, world.room.domeRise = 0;
}

// A matte floor at z = 0, flat for a hundred metres around: the paper, without the table.
// It ends a millimetre higher up, not at 0, or rounding would decide whether a ray that lands on it finds it.
inline void floorOf(World& world, float color) {
    Room& room = world.room;
    room.hasPaper = true, room.paperColor = vec3(color), room.tableCentre = room.tableHalf = vec2(0, 0);
    room.paperHeight = 0, room.tableTop = 0, room.paperFlat = 100, room.paperCurve = 100, room.paperTop = 0.001f, room.wallLamps = 0;
}

// The camera a little above a point of the floor, looking straight at it through a narrow lens: all pixels see that point.
inline View pointView(Vec3 at, Vec3 from) { return viewOf(from, at, 0.0005, 4, 4); }

inline Softbox softboxAt(Vec3 centre, double halfWidth, double halfHeight, Vec3 radiance, double lamp, double spread) {
    const Vec3 toward = normalize(centre), across = normalize(cross({0, 0, 1}, toward)), up = cross(toward, across);
    return makeSoftbox(centre, across * halfWidth, up * halfHeight, radiance, lamp, spread);
}

inline std::shared_ptr<World> smallStudio() {
    auto world = std::make_shared<World>();
    floorOf(*world, 0.385f);
    evenRoom(*world, 0.25f);
    Soup things = ball(0.1f, 24);
    Soup hollow = ball(0.1f, 24, 0.2, true, true);
    const int solid = world->add(things.shape()), cup = world->add(hollow.shape());
    world->place(solid, translation({0, 0, 0.1}), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain});
    world->place(solid, translation({0.22, 0, 0.1}), {vec3(0.62f), vec3(0), 0.34f, 1, kPlain});
    world->place(cup, translation({-0.22, 0, 0.1}), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain});
    world->room.boxes[world->room.boxCount++] = softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2);
    world->finish();
    return world;
}
