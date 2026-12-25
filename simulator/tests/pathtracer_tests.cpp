// The path tracer held against answers that were worked out without it: rays through the trees against asking every
// triangle, light against closed formulas, and what is random against statistics. No window and no graphics chip needed.
//
// A test of something random says "wrong" only if chance would say so less than once in a million tests (kSure standard
// errors), and first makes sure that its own noise is small enough to see the error it looks for.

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

namespace {

using namespace pathtracer;

const double kTurn = 6.283185307179586;
const double kSure = 5.5;

int g_checks = 0, g_failures = 0, g_testChecks = 0, g_testFailures = 0, g_tests = 0, g_testsFailed = 0;
std::string g_test, g_only;

double seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

void check(bool ok, const char* what, int line, const std::string& detail = "") {
    ++g_checks, ++g_testChecks;
    if (ok) return;
    ++g_failures, ++g_testFailures;
    if (g_testFailures <= 4) std::printf("FAIL    %s: line %d: %s%s%s\n", g_test.c_str(), line, what, detail.empty() ? "" : " | ", detail.c_str());
}

void test(const std::string& name, const std::function<void()>& body) {
    if (!g_only.empty() && name.find(g_only) == std::string::npos) return;
    g_test = name, g_testChecks = g_testFailures = 0;
    const double started = seconds();
    body();
    std::printf("%s  %s (%d checks, %.1f s)\n", g_testFailures ? "FAIL" : "ok  ", name.c_str(), g_testChecks, seconds() - started);
    std::fflush(stdout);
    ++g_tests, g_testsFailed += g_testFailures > 0;
}

std::string number(double value) {
    char text[40];
    std::snprintf(text, sizeof text, "%.6g", value);
    return text;
}

void checkNear(double got, double wanted, double within, const char* what, int line, const std::string& where = "") {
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

void checkMean(const Tally& tally, double wanted, double within, const char* what, int line, const std::string& where = "") {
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
Soup ball(float radius, int across, double opening = 0, bool flat = false, bool inside = false) {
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

Soup randomSoup(int count, uint64_t seed, float reach, float size) {
    Dice dice(seed);
    Soup soup;
    for (int i = 0; i < count; ++i) {
        const float3 middle = dice.inBox(reach);
        soup.triangle(middle + dice.inBox(size), middle + dice.inBox(size), middle + dice.inBox(size));
    }
    return soup;
}

// ---- 1. The trees against asking every triangle --------------------------------------------------------------------------

// Rays that are likely to go wrong: at corners, along edges, from the faces of the box, square to the axes.
Ray trickyRay(const Shape& shape, Dice& dice) {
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

// `allowed`: how many rays may go wrong, for triangles so thin that the distance to them is mostly rounding.
void compareWithAll(const Shape& shape, int rays, uint64_t seed, const std::string& where, int allowed = 0) {
    const float size = brightest(simd::max(abs(shape.box().low), abs(shape.box().high)));
    std::atomic<int> wrong{0}, wrongBlocked{0}, hit{0};
    inParallel(64, 0, [&](int part) {
        Dice dice(seed * 1000 + part);
        for (int i = 0; i < rays / 64 + 1; ++i) {
            const Ray ray = trickyRay(shape, dice);
            Shape::Hit fast, slow;
            const bool a = shape.nearest(ray, fast), b = shape.nearestOfAll(ray, slow);
            // A ray that starts on a triangle hits it or not, as the last digit has it; surfaces keep clear of that by clearance().
            if (std::min(fast.away, slow.away) * simd::length(ray.direction) < 1e-6f * size) continue;
            // Where triangles meet, either is right, and their distances can differ by a rounding.
            const float rounding = 2e-6f * (slow.away + brightest(abs(ray.origin)) / simd::length(ray.direction));
            if (a != b || (a && std::fabs(fast.away - slow.away) > rounding)) ++wrong;
            if (b) {
                ++hit;
                const float before = slow.away - 2 * rounding, past = slow.away + 2 * rounding;
                if ((before > 0 && shape.blocked(ray, before)) || !shape.blocked(ray, past)) ++wrongBlocked;
            } else if (shape.blocked(ray, kFar)) {
                ++wrongBlocked;
            }
        }
    });
    CHECK_MSG(wrong <= allowed, where + number(wrong) + " of " + number(rays) + " rays found something else than asking every triangle does");
    CHECK_MSG(wrongBlocked <= allowed, where + number(wrongBlocked) + " shadow rays disagree");
    CHECK_MSG(hit > rays / 20, where + "only " + number(hit) + " rays hit anything, so this tested little");
}

void testTrees(const std::string& meshes) {
    test("rays: through the tree or asking every triangle, the same is hit", [] {
        compareWithAll(*randomSoup(3000, 1, 1, 0.08f).shape(), 200000, 1, "small triangles: ");
        compareWithAll(*randomSoup(300, 2, 1, 1.0f).shape(), 200000, 2, "big triangles that cut each other: ");
        compareWithAll(*ball(1, 24).shape(), 200000, 3, "a ball: ");
    });
    test("rays: shapes that are hard to split", [] {
        Soup same, line, slivers, twice, grid;
        for (int i = 0; i < 500; ++i) same.triangle(vec3(-1, -1, 0), vec3(1, -1, 0), vec3(0, 2, 0));
        for (int i = 0; i < 500; ++i) line.triangle(vec3(i, 0, 0), vec3(i + 0.5f, 0, 0), vec3(i, 1, 0));
        Dice dice(5);
        for (int i = 0; i < 500; ++i) {
            const float3 from = dice.inBox(1), to = dice.inBox(1);
            slivers.triangle(from, to, from + dice.inBox(1e-5f));
        }
        for (int i = 0; i < 200; ++i) {
            const float3 a = dice.inBox(1), b = dice.inBox(1), c = dice.inBox(1);
            twice.triangle(a, b, c), twice.triangle(c, b, a);
        }
        for (int i = 0; i < 20; ++i) for (int j = 0; j < 20; ++j) grid.quad(vec3(i, j, 0), vec3(i + 1, j, 0), vec3(i + 1, j + 1, 0), vec3(i, j + 1, 0));
        compareWithAll(*same.shape(), 50000, 11, "500 times the same triangle: ");
        compareWithAll(*line.shape(), 50000, 12, "a long flat row: ");
        compareWithAll(*slivers.shape(), 100000, 13, "slivers: ", 3);
        compareWithAll(*twice.shape(), 100000, 14, "every triangle twice, back to back: ");
        compareWithAll(*grid.shape(), 100000, 15, "a flat grid in the plane of its box: ");
        Soup one;
        one.triangle(vec3(-1, -1, 0), vec3(1, -1, 0), vec3(0, 2, 0));
        compareWithAll(*one.shape(), 20000, 16, "one triangle: ");
    });
    test("rays: tiny, huge and far away", [] {
        for (float size : {1e-4f, 1e4f}) {
            Soup soup = randomSoup(1000, 3, size, 0.1f * size);
            compareWithAll(*soup.shape(), 100000, 21, "size " + number(size) + ": ");
        }
        Soup far = randomSoup(1000, 4, 1, 0.1f);
        for (size_t i = 0; i < far.vertices.size(); i += 6) far.vertices[i] += 1000;
        compareWithAll(*far.shape(), 100000, 22, "a kilometre from the origin: ");
    });
    test("rays: triangles without an area, and none at all, are never hit", [] {
        Soup nothing, flat;
        flat.triangle(vec3(0), vec3(0), vec3(0));
        flat.triangle(vec3(-1, 0, 0), vec3(0, 0, 0), vec3(1, 0, 0));
        Dice dice(6);
        for (const auto& shape : {nothing.shape(), flat.shape()}) {
            for (int i = 0; i < 1000; ++i) {
                Shape::Hit hit;
                const Ray ray{dice.inBox(1), i % 2 ? dice.direction() : vec3(1, 0, 0)};
                CHECK(!shape->nearest(ray, hit) && !shape->blocked(ray, kFar));
            }
        }
        World world;
        world.add(nothing.shape());
        world.place(0, Mat4(), {vec3(1), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        World::Hit hit;
        CHECK(!world.nearest({vec3(0, 0, 1), vec3(0, 0, -1)}, hit));
        World empty;
        empty.finish();
        CHECK(!empty.nearest({vec3(0, 0, 1), vec3(0, 0, -1)}, hit) && !empty.blocked({vec3(0, 0, 1), vec3(0, 0, -1)}, kFar));
    });
    test("rays: a closed ball is closed, also exactly at its corners and edges", [] {
        const auto shape = ball(1, 40).shape();
        std::atomic<int> escaped{0};
        inParallel(64, 0, [&](int part) {
            Dice dice(700 + part);
            for (int i = 0; i < 20000; ++i) {
                const float3 from = dice.inBox(0.5f);
                const size_t t = 3 * static_cast<size_t>(dice.next() * shape->triangleCount());
                const float3 a = shape->corners()[shape->indices()[t]].position, b = shape->corners()[shape->indices()[t + 1]].position;
                const float3 to = i % 4 == 0 ? a : i % 4 == 1 ? (a + b) * 0.5f : i % 4 == 2 ? a + (b - a) * static_cast<float>(dice.next()) : from + dice.direction();
                Shape::Hit hit;
                escaped += !shape->nearest({from, simd::normalize(to - from)}, hit);
            }
        });
        CHECK_MSG(escaped == 0, number(escaped) + " of 1280000 rays got out");
    });
    test("rays: things in many places, turned and scaled", [] {
        World world;
        const int round = world.add(ball(0.2f, 6).shape()), soup = world.add(randomSoup(60, 8, 0.2f, 0.16f).shape());
        Dice dice(9);
        for (int i = 0; i < 80; ++i) {
            const Mat4 where = translation({dice.between(-1, 1), dice.between(-1, 1), dice.between(-1, 1)}) *
                               rotationAboutAxis({dice.next() - 0.5, dice.next() - 0.5, dice.next() + 0.1}, dice.next() * kTurn);
            world.place(i % 2 ? round : soup, where, {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        }
        world.finish();
        int wrong = 0, hits = 0;
        for (int i = 0; i < 20000; ++i) {
            const Ray ray{dice.inBox(1.2f), i % 3 ? dice.direction() : i % 2 ? vec3(0, 0, -1) : vec3(1, 0, 0)};
            World::Hit fast, slow;
            const bool a = world.nearest(ray, fast), b = world.nearestOfAll(ray, slow);
            wrong += a != b || (a && std::fabs(fast.away - slow.away) > 1e-5f);
            wrong += world.blocked(ray, 0.7f) != world.blockedByAny(ray, 0.7f);
            hits += b;
        }
        CHECK_MSG(wrong == 0, number(wrong) + " rays differ");
        CHECK_MSG(hits > 5000, number(hits));
    });
    if (meshes.empty()) return;
    test("rays: the real parts of the arm", [&] {
        for (const char* name : {"upper_arm_so101_v1", "sts3215_03a_v1", "moving_jaw_so101_v1"}) {
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(meshes + "/" + name + ".stl", mesh, error), error);
            std::vector<uint32_t> indices(mesh.vertices.size() / 6);
            for (size_t i = 0; i < indices.size(); ++i) indices[i] = static_cast<uint32_t>(i);
            compareWithAll(Shape(mesh.vertices, 6, indices), 20000, 31, std::string(name) + ": ");
        }
    });
}

// ---- 2. How surfaces send light back --------------------------------------------------------------------------------------

// The part of the light that a rough mirror of colour 1 sends back at the first go, by cosine: GGX with the height-correlated
// Smith term, alpha = roughness squared. Integrated with NumPy in two different ways that agree to 0.002.
struct Gloss {
    double roughness, at[7];
};
const double kGlossCosines[7] = {1.0, 0.9, 0.7, 0.5, 0.3, 0.1, 0.03};
const Gloss kExactGloss[] = {
    {0.10, {1.00000, 0.99999, 0.99997, 0.99981, 0.99941, 0.99418, 0.94462}}, {0.27, {0.99407, 0.99327, 0.99054, 0.98389, 0.96222, 0.88965, 0.92554}},
    {0.34, {0.98403, 0.98190, 0.97475, 0.95911, 0.92171, 0.88383, 0.94382}}, {0.42, {0.96009, 0.95514, 0.94005, 0.91367, 0.87530, 0.88980, 0.95336}},
    {0.50, {0.91581, 0.90738, 0.88534, 0.85726, 0.83791, 0.89162, 0.95510}}, {0.54, {0.88422, 0.87452, 0.85147, 0.82751, 0.82129, 0.88946, 0.95396}},
    {0.70, {0.69775, 0.69322, 0.69061, 0.70397, 0.74900, 0.86191, 0.94064}}, {1.00, {0.30685, 0.32751, 0.37889, 0.45069, 0.56010, 0.76021, 0.89392}},
};

Surface surfaceLike(float3 matte, float3 mirror, float roughness, float coat = 1) {
    Surface s;
    s.position = s.start = vec3(0), s.facet = s.normal = vec3(0, 0, 1);
    s.matte = matte, s.mirror = mirror, s.glow = vec3(0), s.roughness = roughness, s.coat = coat;
    return s;
}

float3 leaning(double cosine, double turn = 0) {
    const double sine = std::sqrt(std::max(1 - cosine * cosine, 0.0));
    return vec3(static_cast<float>(sine * std::cos(turn)), static_cast<float>(sine * std::sin(turn)), static_cast<float>(cosine));
}

const struct {
    const char* name;
    float3 matte, mirror;
} kStuffs[] = {{"white plastic", vec3(1), vec3(0.04f)}, {"the arm's plastic", vec3(0.80f, 0.788f, 0.755f), vec3(0.04f)}, {"black plastic", vec3(0), vec3(0.04f)},
               {"white metal", vec3(0), vec3(1)}, {"steel", vec3(0), vec3(0.62f, 0.61f, 0.59f)}};

void testSurfaces() {
    const float2* gloss = glossTable().data();
    test("surfaces: the table of rough reflection is the exact one", [&] {
        for (const Gloss& row : kExactGloss) {
            for (int i = 0; i < 7; ++i) {
                const float2 got = glossAt(gloss, static_cast<float>(kGlossCosines[i]), static_cast<float>(row.roughness));
                CHECK_NEAR(got.x + got.y, row.at[i], 0.006, "roughness " + number(row.roughness) + ", cosine " + number(kGlossCosines[i]) + ": ");
            }
        }
    });
    test("surfaces: no more light comes back than went in, and from white all of it", [&] {
        for (const auto& stuff : kStuffs) {
            for (float roughness : {0.03f, 0.1f, 0.27f, 0.42f, 0.54f, 0.8f, 1.0f}) {
                for (double cosine : {1.0, 0.7, 0.3, 0.1, 0.02}) {
                    const Reflection r = reflectionOf(surfaceLike(stuff.matte, stuff.mirror, roughness), leaning(cosine), gloss);
                    std::vector<Tally> parts(32);
                    inParallel(32, 0, [&](int part) {
                        for (int i = 0; i < 6000; ++i) {
                            Random random = randomFor(static_cast<uint>(i), static_cast<uint>(part), 1, 77);
                            float chance = 0;
                            const float3 to = directionFrom(r, random), back = sentBack(r, to, gloss, chance);
                            parts[part].add(chance > 0 ? back.y / chance : 0.0);
                        }
                    });
                    Tally all;
                    for (const Tally& part : parts) all.add(part);
                    const std::string where = std::string(stuff.name) + ", roughness " + number(roughness) + ", cosine " + number(cosine) + ": ";
                    if (stuff.matte.y == 1 || stuff.mirror.y == 1) {
                        CHECK_MEAN(all, 1.0, 0.015, where);
                    } else {
                        CHECK_MSG(all.mean() <= 1 + kSure * all.error(), where + number(all.mean()));
                        CHECK_MSG(all.mean() > 0.012, where + number(all.mean()));
                    }
                }
            }
        }
    });
    test("surfaces: the same both ways", [&] {
        Dice dice(41);
        for (int i = 0; i < 20000; ++i) {
            const auto& stuff = kStuffs[i % 5];
            const Surface surface = surfaceLike(stuff.matte, stuff.mirror, dice.between(0.1, 1), i % 7 ? 1.0f : 0.0f);
            const float3 a = leaning(dice.between(0.05, 1), dice.next() * kTurn), b = leaning(dice.between(0.05, 1), dice.next() * kTurn);
            float unused;
            const float3 there = sentBack(reflectionOf(surface, a, gloss), b, gloss, unused) / b.z, back = sentBack(reflectionOf(surface, b, gloss), a, gloss, unused) / a.z;
            CHECK_MSG(std::fabs(there.y - back.y) <= 1e-3f * (there.y + back.y) + 1e-6f, number(there.y) + " and " + number(back.y));
        }
    });
    test("surfaces: directions come as often as they are said to", [&] {
        for (const auto& stuff : kStuffs) {
            for (float roughness : {0.2f, 0.42f, 0.8f}) {
                for (double cosine : {0.95, 0.5, 0.15}) {
                    const Reflection r = reflectionOf(surfaceLike(stuff.matte, stuff.mirror, roughness), leaning(cosine), gloss);
                    const int kUp = 16, kAround = 24, kFine = 60, kThrows = 400000;
                    std::vector<double> wanted(kUp * kAround + 1), got(kUp * kAround + 1);
                    double all = 0;
                    for (int up = 0; up < kUp * kFine; ++up) {
                        for (int around = 0; around < kAround * kFine; ++around) {
                            float chance = 0;
                            sentBack(r, leaning((up + 0.5) / (kUp * kFine), (around + 0.5) / (kAround * kFine) * kTurn), gloss, chance);
                            const double here = chance * kTurn / (kUp * kFine) / (kAround * kFine);
                            wanted[up / kFine * kAround + around / kFine] += here, all += here;
                        }
                    }
                    wanted.back() = std::max(1 - all, 0.0);  // what goes into the surface is thrown away
                    for (int i = 0; i < kThrows; ++i) {
                        Random random = randomFor(static_cast<uint>(i), 5, 0, 3);
                        const float3 to = directionFrom(r, random);
                        double turn = std::atan2(to.y, to.x) / kTurn;
                        turn -= std::floor(turn);
                        ++got[to.z <= 0 ? got.size() - 1 : std::min(static_cast<int>(to.z * kUp), kUp - 1) * kAround + std::min(static_cast<int>(turn * kAround), kAround - 1)];
                    }
                    double chi = 0, spareGot = 0, spareWanted = 0;
                    int cells = 0;
                    for (size_t i = 0; i < got.size(); ++i) {
                        const double expected = wanted[i] * kThrows;
                        if (expected < 25) {
                            spareGot += got[i], spareWanted += expected;
                            continue;
                        }
                        // The cells' own chances are summed up from few points, so half a hundredth is granted.
                        const double off = std::max(std::fabs(got[i] - expected) - 0.005 * expected, 0.0);
                        chi += off * off / expected, ++cells;
                    }
                    const double limit = cells + kSure * std::sqrt(2.0 * cells) + 15;
                    const std::string where = std::string(stuff.name) + ", roughness " + number(roughness) + ", cosine " + number(cosine) + ": ";
                    CHECK_MSG(chi < limit, where + "chi squared " + number(chi) + " over " + number(cells) + " cells, at most " + number(limit));
                    CHECK_MSG(std::fabs(spareGot - spareWanted) < 0.01 * kThrows, where + number(spareGot) + " in the rare cells, wanted " + number(spareWanted));
                    CHECK_MSG(all < 1.01, where + "the chances add up to " + number(all));
                }
            }
        }
    });
    test("surfaces: along the surface and straight on, every number is a number", [&] {
        Dice dice(43);
        int bad = 0;
        for (int i = 0; i < 300000; ++i) {
            const auto& stuff = kStuffs[i % 5];
            const float cosines[] = {1, 0.9999999f, 1e-3f, 1e-5f, 1e-8f, 0, -1e-6f};
            const float3 eye = leaning(cosines[static_cast<int>(dice.next() * 7)], dice.next() * kTurn), light = leaning(cosines[static_cast<int>(dice.next() * 7)], dice.next() * kTurn);
            const Reflection r = reflectionOf(surfaceLike(stuff.matte, stuff.mirror, dice.between(0, 1), i % 3 ? 1.0f : 0.0f), eye, gloss);
            float chance;
            const float3 back = sentBack(r, light, gloss, chance);
            Random random = randomFor(static_cast<uint>(i), 0, 0, 1);
            const float3 to = directionFrom(r, random);
            bad += !(isfinite(back.x) && isfinite(back.y) && isfinite(back.z) && back.x >= 0 && isfinite(chance) && chance >= 0 && std::fabs(simd::length(to) - 1) < 1e-3f);
        }
        CHECK_MSG(bad == 0, number(bad) + " of 300000");
    });
}

// ---- 3. Whole pictures with a known answer ----------------------------------------------------------------------------------

struct Shot {
    std::vector<Tally> pixels;  // of each pixel, over all samples: the brightness of the green
    long long lost = 0;
};

// Every sample on its own, so that the spread is known.
Shot shoot(const World& world, const View& view, int samples, int mostBounces, uint32_t seed = 5) {
    Shot shot;
    shot.pixels.resize(static_cast<size_t>(view.width) * view.height);
    const float2* gloss = glossTable().data();
    std::atomic<long long> lost{0};
    inParallel(view.height, 0, [&](int y) {
        for (int x = 0; x < view.width; ++x) {
            for (int i = 0; i < samples; ++i) {
                Random random = randomFor(static_cast<uint>(x), static_cast<uint>(y), static_cast<uint>(i), seed);
                const Ray ray = cameraRay(view, static_cast<uint>(x), static_cast<uint>(y), random);
                const float light = tracePath(world, world.room, gloss, ray, random, mostBounces).light.y;
                isfinite(light) ? shot.pixels[static_cast<size_t>(y) * view.width + x].add(light) : void(++lost);
            }
        }
    });
    shot.lost = lost;
    return shot;
}

void evenRoom(World& world, float level) {
    world.room.domeColor = vec3(1), world.room.domeLevel = level, world.room.domeRise = 0;
}

// A matte floor at z = 0, flat for a hundred metres around: the paper, without the table.
void floorOf(World& world, float color) {
    Room& room = world.room;
    room.hasPaper = true, room.paperColor = vec3(color), room.tableCentre = room.tableHalf = vec2(0, 0);
    room.paperHeight = 0, room.tableTop = 0, room.paperFlat = 100, room.paperCurve = 100, room.paperTop = 0, room.wallLamps = 0;
}

// The camera a little above a point of the floor, looking straight at it through a narrow lens: all pixels see that point.
View pointView(Vec3 at, Vec3 from) { return viewOf(from, at, 0.0005, 4, 4); }

Tally together(const Shot& shot) {
    Tally all;
    for (const Tally& pixel : shot.pixels) all.add(pixel);
    return all;
}

void testLight(const std::string& meshes) {
    test("furnace: white things disappear in an even room", [] {
        const struct {
            const char* name;
            Look look;
        } looks[] = {{"white plastic, rough 0.5", {vec3(1), vec3(0), 0.5f, 0, kPlain}}, {"white plastic, rough 0.1", {vec3(1), vec3(0), 0.1f, 0, kPlain}},
                     {"white metal, rough 0.1", {vec3(1), vec3(0), 0.1f, 1, kPlain}},   {"white metal, rough 0.42", {vec3(1), vec3(0), 0.42f, 1, kPlain}},
                     {"white metal, rough 1", {vec3(1), vec3(0), 1.0f, 1, kPlain}}};
        for (const auto& [name, look] : looks) {
            for (bool smooth : {false, true}) {
                World world;
                evenRoom(world, 1);
                world.place(world.add(ball(1, 60, 0, !smooth).shape()), Mat4(), look);
                world.finish();
                const Shot shot = shoot(world, viewOf({0, -6, 0}, {0, 0, 0}, 0.36, 40, 40), 400, 24);
                const std::string where = std::string(name) + (smooth ? ", round normals: " : ", flat normals: ");
                // Round normals on flat triangles cannot be exact: light that would go into the triangle is dropped.
                CHECK_MEAN(together(shot), 1.0, smooth ? 0.012 : 0.006, where);
                double worst = 0;
                for (const Tally& pixel : shot.pixels) worst = std::max(worst, std::fabs(pixel.mean() - 1) - kSure * pixel.error());
                CHECK_MSG(worst < (smooth ? 0.10 : 0.03), where + "one pixel is off by " + number(worst));
                CHECK(shot.lost == 0);
            }
        }
    });
    test("furnace: a white hollow ball fills up with light through its opening", [] {
        World world;
        evenRoom(world, 1);
        world.place(world.add(ball(1, 60, 0.1, true, true).shape()), Mat4(), {vec3(1), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        const View inside = viewOf({0, 0, 0}, {0.3, 1, -0.4}, 1.2, 24, 24);
        const Shot endless = shoot(world, inside, 600, 100000);
        CHECK_MEAN(together(endless), 1.0, 0.012, "to the end: ");
        // As many surfaces as a picture is allowed. What is missing is light the picture never gets: (1 - opening) ^ surfaces.
        const Shot usual = shoot(world, inside, 600, Settings().mostBounces);
        CHECK_MSG(together(usual).mean() > 0.90, "only " + number(together(usual).mean()) + " of the light is left with the usual most of " + number(Settings().mostBounces));
    });
    test("light: a rectangular softbox on a matte floor", [] {
        // A box of 1 x 0.6 m a metre above the floor, radiance 1. Lambert's formula of 1760 for the light from a polygon.
        const struct {
            const char* name;
            Vec3 at;
            double light;
        } cases[] = {{"under its middle", {0, 0, 0}, 0.4911567}, {"off to the side", {0.8, 0.2, 0}, 0.2282874}, {"far off", {4, 0, 0}, 0.0021653}};
        for (const auto& c : cases) {
            World world;
            floorOf(world, 0.5f);
            world.room.boxes[world.room.boxCount++] = makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3);
            world.finish();
            const Shot shot = shoot(world, pointView(c.at, c.at + Vec3{0.3, -0.2, 0.5}), 20000, 1);
            CHECK_MEAN(together(shot), 0.5 / 3.14159265 * c.light, 0.004 * 0.5 / 3.14159265 * c.light, std::string(c.name) + ": ");
        }
    });
    test("light: the edge of a softbox's shadow", [] {
        // The same box; a sheet 0.4 m above the floor covers all of x < 0. The camera is under the sheet, or above the open floor.
        const double at[][2] = {{-0.4, 0},         {-0.2, 0.0623402}, {-0.1, 0.1432000}, {0, 0.2455784},
                                {0.1, 0.3422521}, {0.2, 0.4063836},  {0.4, 0.4075065}};
        World world;
        floorOf(world, 0.5f);
        world.room.boxes[world.room.boxCount++] = makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3);
        Soup sheet;
        sheet.quad(vec3(-20, -20, 0.4f), vec3(0, -20, 0.4f), vec3(0, 20, 0.4f), vec3(-20, 20, 0.4f));
        world.place(world.add(sheet.shape()), Mat4(), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        for (const auto& [x, light] : at) {
            const Shot shot = shoot(world, pointView({x, 0, 0}, {x + 0.02, -0.1, 0.2}), 20000, 1);
            CHECK_MEAN(together(shot), 0.5 / 3.14159265 * light, 0.0003, "x = " + number(x) + ": ");
        }
    });
    test("light: a shadow from close under the lamp", [] {
        // The same light and a sheet over x < 0 again, 5 cm under the lamp this time. A shadow ray that ends too early misses it.
        const double at[][2] = {{-1, 0.0392621}, {0, 0.2455783}, {1, 0.1290069}};
        World world;
        floorOf(world, 0.5f);
        world.room.boxes[world.room.boxCount++] = makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3);
        Soup sheet;
        sheet.quad(vec3(-20, -20, 0.95f), vec3(0, -20, 0.95f), vec3(0, 20, 0.95f), vec3(-20, 20, 0.95f));
        world.place(world.add(sheet.shape()), Mat4(), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        for (const auto& [x, light] : at) {
            const Shot shot = shoot(world, pointView({x, 0, 0}, {x + 0.02, -0.1, 0.2}), 20000, 1);
            CHECK_MEAN(together(shot), 0.5 / 3.14159265 * light, 0.0003, "x = " + number(x) + ": ");
        }
    });
    test("light: a crooked surface does not shade itself", [] {
        // The light on a matte floor again, but all of it turned and moved to where no number is round, the floor made of many triangles.
        // Rays that start on the surface itself hit it here and there, which costs light.
        const float3 across = simd::normalize(vec3(0.61f, 0.34f, 0.27f)), up = simd::normalize(simd::cross(vec3(-0.2f, 0.3f, 0.9f), across)), out = simd::cross(across, up);
        const float3 middle = vec3(0.731f, -1.273f, 3.457f);
        auto put = [&](float x, float y, float z) { return middle + across * x + up * y + out * z; };
        auto vec = [](float3 p) { return Vec3{p.x, p.y, p.z}; };
        World world;
        floorOf(world, 0.5f);
        world.room.boxes[world.room.boxCount++] = makeSoftbox(vec(put(0, 0, 1)), vec(across * 0.5f), vec(up * 0.3f), {1, 1, 1}, 0, 0.3);
        CHECK_MSG(std::fabs(std::fabs(simd::dot(world.room.boxes[0].front, out)) - 1) < 1e-5f, "the lamp is not turned as the floor is");
        Soup soup;
        const int n = 60;
        for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
            const float a = i * 2.0f / n - 1, b = j * 2.0f / n - 1, step = 2.0f / n;
            soup.quad(put(a, b, 0), put(a + step, b, 0), put(a + step, b + step, 0), put(a, b + step, 0));
        }
        // The same white as in the furnace, whose answer for one reflection is found from a level floor below.
        world.place(world.add(soup.shape()), Mat4(), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        World level;
        floorOf(level, 0.5f);
        level.room.boxes[level.room.boxCount++] = makeSoftbox({0, 0, 2}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3);
        Soup flat;
        flat.quad(vec3(-1, -1, 1), vec3(1, -1, 1), vec3(1, 1, 1), vec3(-1, 1, 1));
        level.place(level.add(flat.shape()), Mat4(), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        level.finish();
        for (const auto& [x, y] : std::vector<std::pair<float, float>>{{0.013f, 0.007f}, {0.31f, -0.22f}, {-0.57f, 0.41f}}) {
            const Tally crooked = together(shoot(world, viewOf(vec(put(x + 0.3f, y - 0.2f, 0.5f)), vec(put(x, y, 0)), 0.05, 16, 16), 1500, 1));
            const Tally straight = together(shoot(level, viewOf({x + 0.3, y - 0.2, 1.5}, {x, y, 1}, 0.05, 16, 16), 1500, 1, 6));
            const double sure = 5.5 * std::sqrt(crooked.error() * crooked.error() + straight.error() * straight.error());
            CHECK_MSG(std::fabs(crooked.mean() - straight.mean()) <= 0.004 * straight.mean() + sure, "turned " + number(crooked.mean()) + ", level " + number(straight.mean()));
        }
    });
    test("light: no light gets into a tiny closed ball", [] {
        // 4 mm across, as small as a screw, in the full light of a lamp. Rays that start too far from a surface come out on the other side.
        World world;
        floorOf(world, 0.5f);
        world.room.boxes[world.room.boxCount++] = makeSoftbox({0, 0, 2}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3);
        world.place(world.add(ball(0.002f, 24, 0, false, true).shape()), translation({0, 0, 1}), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        const Shot shot = shoot(world, viewOf({0, 0, 1}, {0.001, 0.0005, 0.9992}, 1.2, 16, 16), 200, 8);
        CHECK_MSG(together(shot).mean() == 0, "light inside: " + number(together(shot).mean()));
    });
    test("light: the room's own light on the open floor", [] {
        // Radiance a + b * height gives 2 pi (a / 2 + b / 3) on level ground.
        World world;
        floorOf(world, 0.5f);
        world.room.paperFlat = 0.5f, world.room.paperCurve = 0.001f;  // no walls to speak of, so nothing hides the horizon
        world.room.domeColor = vec3(1), world.room.domeLevel = 0.17f, world.room.domeRise = 0.17f;
        world.finish();
        const Shot shot = shoot(world, pointView({0, 0, 0}, {0.05, -0.05, 0.3}), 5000, 1);
        CHECK_MEAN(together(shot), 0.5 * 2 * (0.17 / 2 + 0.17 / 3), 0.0015, "");
    });
    test("light: a softbox gives the power it says, wherever its lamp is", [] {
        for (const auto& [lamp, spread] : std::vector<std::pair<double, double>>{{0, 0.5}, {0.8, 0.2}, {0.35, 0.5}, {1, 0.3}}) {
            const Softbox box = makeSoftbox({0, 0, 0}, {0.3, 0, 0}, {0, 0.24, 0}, {2, 2, 2}, lamp, spread);
            double sum = 0;
            const int n = 400;
            const float side = box.front.z > 0 ? 1.0f : -1.0f;
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
                const float3 on = box.centre + box.across * ((i + 0.5f) / n * 2 - 1) + box.up * ((j + 0.5f) / n * 2 - 1);
                sum += softboxSeen(box, {on + vec3(0, 0, side), vec3(0, 0, -side)}).radiance.x / (n * n);
            }
            CHECK_NEAR(sum, 2.0, 0.02, "lamp " + number(lamp) + " spread " + number(spread) + ": ");
            // Picking points on it finds the solid angle it fills, and so does looking for it.
            const float3 from = vec3(0.2f, 0.3f, 1.0f) * side;
            Tally picked;
            Dice dice(51);
            for (int i = 0; i < 2000000; ++i) {
                Random random = randomFor(static_cast<uint>(i), 1, 2, 3);
                const LampLight light = softboxSample(box, from, random);
                picked.add(light.chance > 0 ? light.radiance.x / light.chance / light.radiance.x : 0);
                if (i % 200 || light.chance <= 0) continue;
                const LampLight seen = softboxSeen(box, {from, light.toward});
                CHECK_MSG(std::fabs(seen.chance / light.chance - 1) < 0.01f && std::fabs(seen.radiance.x / light.radiance.x - 1) < 0.01f && std::fabs(seen.distance - light.distance) < 1e-4f,
                          "picked and seen differ: " + number(light.chance) + " and " + number(seen.chance));
            }
            double angle = 0;
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
                const float3 to = box.centre + box.across * ((i + 0.5f) / n * 2 - 1) + box.up * ((j + 0.5f) / n * 2 - 1) - from;
                angle += 4.0 * 0.3 * 0.24 / (n * n) * std::fabs(to.z) / std::pow(simd::length(to), 3);
            }
            CHECK_MEAN(picked, angle, 0.02 * angle, "solid angle, lamp " + number(lamp) + ": ");
            CHECK_MSG(softboxSeen(box, {-from, simd::normalize(from)}).chance == 0, "it shines backwards");
            for (uint i = 0; i < 1000; ++i) {
                Random random = randomFor(i, 4, 5, 6);
                CHECK_MSG(softboxSample(box, -from, random).chance <= 0, "a point behind it is lit when a place on it is picked");
            }
        }
    });
    test("furnace: the arm's own parts, made white", [&] {
        if (meshes.empty()) return;
        for (const char* name : {"upper_arm_so101_v1", "sts3215_03a_v1"}) {
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(meshes + "/" + name + ".stl", mesh, error), error);
            smoothNormals(mesh, 35);
            std::vector<uint32_t> indices(mesh.vertices.size() / 6);
            for (size_t i = 0; i < indices.size(); ++i) indices[i] = static_cast<uint32_t>(i);
            const Vec3 middle = (mesh.low + mesh.high) * 0.5;
            const double size = length(mesh.high - mesh.low);
            for (int kind : {static_cast<int>(kPlain), static_cast<int>(kPrinted)}) {
                World world;
                evenRoom(world, 1);
                world.place(world.add(std::make_shared<Shape>(mesh.vertices, 6, indices)), Mat4(), {vec3(1), vec3(0, 0, 1), 0.5f, 0, kind});
                world.finish();
                const Shot shot = shoot(world, viewOf(middle + Vec3{1.2, -1.5, 0.9} * size, middle, 0.35, 96, 96), 200, 400);
                // Print lines tilt the normal by up to 9 degrees, and then some light goes into the surface. More than 3% would show.
                CHECK_MEAN(together(shot), 1.0, kind == kPlain ? 0.02 : 0.03, std::string(name) + (kind == kPlain ? ", plain: " : ", with print lines: "));
                CHECK(shot.lost == 0);
            }
        }
    });
    test("light: the same scene ten times bigger or smaller looks the same", [] {
        double usual = 0;
        for (double size : {1.0, 10.0, 0.1}) {
            World world;
            evenRoom(world, 0.3f);
            const float s = static_cast<float>(size);
            Soup things = ball(0.2f * s, 24);
            things.quad(vec3(-s, -s, -0.2f * s), vec3(s, -s, -0.2f * s), vec3(s, s, -0.2f * s), vec3(-s, s, -0.2f * s));
            world.place(world.add(things.shape()), Mat4(), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain});
            world.room.boxes[world.room.boxCount++] = makeSoftbox({0.5 * size, 0, 1.0 * size}, {0.1 * size, 0, 0}, {0, 0.1 * size, 0}, {20, 20, 20}, 0, 0.3);
            world.finish();
            const Tally all = together(shoot(world, viewOf(Vec3{1.5, -1.5, 1.0} * size, {0, 0, -0.05 * size}, 0.5, 48, 48), 1000, 24));
            if (size == 1) usual = all.mean();
            else CHECK_MEAN(all, usual, 0.01 * usual, "size " + number(size) + ": ");
        }
    });
}

// ---- 4. Taking the picture ------------------------------------------------------------------------------------------------

// A softbox that looks at the origin.
Softbox softboxAt(Vec3 centre, double halfWidth, double halfHeight, Vec3 radiance, double lamp, double spread) {
    const Vec3 toward = normalize(centre), across = normalize(cross({0, 0, 1}, toward)), up = cross(toward, across);
    return makeSoftbox(centre, across * halfWidth, up * halfHeight, radiance, lamp, spread);
}

std::shared_ptr<World> smallStudio() {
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

double averageOf(const Picture& picture) {
    double sum = 0;
    for (const float3& light : picture.light) sum += luminance(light);
    return sum / picture.light.size();
}

double distanceOf(const Picture& a, const Picture& b) {
    double sum = 0;
    for (size_t i = 0; i < a.light.size(); ++i) sum += square(luminance(a.light[i]) - luminance(b.light[i]));
    return std::sqrt(sum / a.light.size());
}

Picture taken(const std::shared_ptr<const World>& world, const View& view, Settings settings, int step = 16) {
    Exposure exposure(world, view, settings);
    while (exposure.expose(step)) {}
    return exposure.picture();
}

void testExposure() {
    const std::shared_ptr<const World> world = smallStudio();
    const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 96, 64);
    test("picture: the seed and nothing else decides the noise", [&] {
        Settings settings;
        settings.samples = 24, settings.seed = 3;
        const Picture usual = taken(world, view, settings);
        auto same = [&](const Picture& other) { return std::memcmp(usual.light.data(), other.light.data(), usual.light.size() * sizeof(float3)) == 0; };
        CHECK(same(taken(world, view, settings)));
        CHECK_MSG(same(taken(world, view, settings, 5)), "in other steps");
        settings.threads = 1;
        CHECK_MSG(same(taken(world, view, settings)), "with one thread");
        settings.seed = 4;
        CHECK(!same(taken(world, view, settings)));
        const std::vector<unsigned char> print = develop(usual), again = develop(usual, 1);
        CHECK(print.size() == static_cast<size_t>(3 * view.width * view.height) && print == again);
    });
    test("picture: four times the samples, half the noise, and never another brightness", [&] {
        Settings settings;
        settings.samples = 8192, settings.seed = 900;
        const Picture truth = taken(world, view, settings);
        std::vector<double> errors, counts;
        for (int samples : {4, 16, 64, 256}) {
            double squares = 0;
            Tally brightness;
            for (uint32_t seed = 1; seed <= 8; ++seed) {
                settings.samples = samples, settings.seed = seed;
                const Picture one = taken(world, view, settings);
                squares += square(static_cast<float>(distanceOf(one, truth)));
                brightness.add(averageOf(one));
            }
            errors.push_back(std::log2(std::sqrt(squares / 8))), counts.push_back(std::log2(samples));
            CHECK_NEAR(brightness.mean(), averageOf(truth), 7 * brightness.error() + 0.001 * averageOf(truth), number(samples) + " samples: ");
        }
        for (size_t i = 1; i < errors.size(); ++i) {
            const double slope = (errors[i] - errors[i - 1]) / (counts[i] - counts[i - 1]);
            CHECK_MSG(slope < -0.42 && slope > -1.05, "from " + number(std::exp2(counts[i - 1])) + " samples on the noise falls with the power " + number(slope) + ", wanted -0.5 or better");
        }
    });
    test("picture: stopping where it looks clean does not darken it", [&] {
        // A tile whose bright paths have not come up yet looks calm and would be left as it is, too dark.
        Settings settings;
        settings.samples = 4096, settings.seed = 77;
        const Picture truth = taken(world, view, settings);
        settings.samples = 0;
        Tally off;
        double noise = 0, spent = 0;
        for (uint32_t seed = 1; seed <= 6; ++seed) {
            settings.seed = seed;
            Exposure exposure(world, view, settings);
            while (exposure.expose(16)) {}
            const Picture one = exposure.picture();
            off.add(averageOf(one) / averageOf(truth) - 1);
            double squares = 0;
            for (size_t i = 0; i < one.light.size(); ++i) squares += square(255 * (onFilm(luminance(one.light[i])) - onFilm(luminance(truth.light[i]))));
            noise += std::sqrt(squares / one.light.size()) / 6, spent += exposure.samplesPerPixel() / 6;
            CHECK(exposure.done() && exposure.lost() == 0);
        }
        CHECK_MSG(std::fabs(off.mean()) < 0.003 + 7 * off.error(), "brightness off by " + number(100 * off.mean()) + "%");
        CHECK_MSG(noise < 1.6, "the picture that says it is clean is off by " + number(noise) + " levels, after " + number(spent) + " samples");
    });
    test("picture: bright light is not cut off", [] {
        // The softbox on the matte floor once more, ten thousand times as bright and through the whole of a picture's making. Cutting
        // bright samples off hides fireflies, and takes light away that nobody would miss until it is compared with the truth.
        const auto bright = std::make_shared<World>();
        floorOf(*bright, 0.5f);
        bright->room.boxes[bright->room.boxCount++] = makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1e4, 1e4, 1e4}, 0, 0.3);
        bright->finish();
        Settings settings;
        settings.samples = 4096, settings.mostBounces = 1;
        const double light = averageOf(taken(bright, viewOf({0.3, -0.2, 0.5}, {0, 0, 0}, 0.0005, 16, 16), settings)), exact = 1e4 * 0.5 / 3.14159265 * 0.4911567;
        CHECK_MSG(std::fabs(light / exact - 1) < 0.005, "the picture has " + number(light) + ", the exact answer is " + number(exact));
    });
    test("picture: light that seldom comes up is waited for", [] {
        // Inside a grey ball with a tiny opening one path in a thousand finds the light. A tile of which none has done so yet has no
        // noise at all, and is black if it is left at that.
        const auto dim = std::make_shared<World>();
        evenRoom(*dim, 0.17f);
        dim->place(dim->add(ball(1, 200, 0.001, true, true).shape()), Mat4(), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        dim->finish();
        const View inside = viewOf({0, 0, 0}, {0.3, 1, -0.4}, 1.2, 32, 32);
        Settings settings;
        settings.samples = 2048, settings.seed = 77;
        const double truth = averageOf(taken(dim, inside, settings));
        settings.samples = 0;
        Tally light;
        double spent = 0;
        for (uint32_t seed = 1; seed <= 4; ++seed) {
            settings.seed = seed;
            Exposure exposure(dim, inside, settings);
            while (exposure.expose(1)) {}
            light.add(averageOf(exposure.picture())), spent += exposure.samplesPerPixel() / 4;
        }
        CHECK_MSG(std::fabs(light.mean() / truth - 1) < 0.10, "stopping by itself gives " + number(light.mean()) + ", a fixed number of samples " + number(truth) + ", after " + number(spent) + " samples");
    });
    test("picture: told to stop, it stops at once and keeps what it has", [&] {
        Settings settings;
        settings.samples = 1 << 20;
        Exposure exposure(world, viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 1280, 800), settings);
        exposure.expose(1);
        std::atomic<bool> stop{false};
        double stopped = 0;
        std::thread other([&] {
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            stopped = seconds();
            stop = true;
        });
        exposure.expose(16, &stop);
        const double late = seconds() - stopped;
        other.join();
        CHECK_MSG(late < 0.1, number(1000 * late) + " ms after being told");
        CHECK(!exposure.done());
        for (const float3& light : exposure.picture().light) CHECK(isfinite(light.x) && light.x >= 0);
    });
    test("picture: one that was stopped is not handed out afterwards", [&] {
        // A picture that is being developed when it is stopped gets finished all the same. By then the window asks for another view.
        Dice dice(61);
        int late = 0, seen = 0;
        for (int i = 0; i < 30; ++i) {
            Job job;
            Job::Print print;
            job.start([&] { return world; }, viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 1280, 800), Settings(), 0);
            const double until = seconds() + 0.02 + 0.4 * dice.next();
            while (seconds() < until) {
                seen += job.take(print, 0);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            job.stop();
            late += job.take(print, 0);
        }
        CHECK_MSG(late == 0, number(late) + " of 30 stopped pictures were handed out afterwards");
        CHECK_MSG(seen > 0, "no picture came at all");
    });
    test("picture: things are where Studio's camera shows them", [&] {
        // main.cpp's toView(), which the mouse goes by, says where on the screen a point is.
        const Vec3 eye{0.62, -0.62, 0.40}, target{0.10, 0, 0.12};
        const double fov = 38 * kTurn / 360;
        const int width = 320, height = 200;
        const Vec3 forward = normalize(target - eye), right = normalize(cross(forward, {0, 0, 1})), up = cross(right, forward);
        for (const Vec3 at : {Vec3{0.1, 0, 0.12}, Vec3{0.25, 0.15, 0.2}, Vec3{-0.1, -0.1, 0.0}, Vec3{0.2, -0.25, 0.3}}) {
            World world2;
            world2.place(world2.add(ball(0.004f, 12).shape()), translation(at), {vec3(1), vec3(0), 0.5f, 0, kPlain});
            world2.finish();
            const View camera = viewOf(eye, target, fov, width, height);
            double sum = 0, sumX = 0, sumY = 0;
            for (int y = 0; y < height; ++y) for (int x = 0; x < width; ++x) for (int i = 0; i < 16; ++i) {
                Random random = randomFor(static_cast<uint>(x), static_cast<uint>(y), static_cast<uint>(i), 1);
                World::Hit hit;
                if (world2.nearest(cameraRay(camera, static_cast<uint>(x), static_cast<uint>(y), random), hit)) sum += 1, sumX += x + 0.5, sumY += y + 0.5;
            }
            const Vec3 from = at - eye;
            const double depth = dot(from, forward), reach = std::tan(fov / 2);
            CHECK(sum > 50);
            CHECK_NEAR(sumX / sum, (dot(from, right) / (depth * reach * width / height) + 1) / 2 * width, 0.25, "across: ");
            CHECK_NEAR(sumY / sum, (1 - dot(from, up) / (depth * reach)) / 2 * height, 0.25, "down: ");
        }
    });
    test("picture: looking straight down, and from inside a thing, every number is a number", [&] {
        for (const auto& [eye, target] : std::vector<std::pair<Vec3, Vec3>>{{{0, 0, 0.8}, {0, 0, 0}}, {{0, 0, 0.1}, {0.3, 0, 0.1}}, {{0, 0, -0.5}, {0, 0, 0}}}) {
            Settings settings;
            settings.samples = 8;
            Exposure exposure(world, viewOf(eye, target, 0.6, 48, 32), settings);
            while (exposure.expose(8)) {}
            CHECK_MSG(exposure.lost() == 0, number(exposure.lost()) + " samples lost, eye at " + number(eye.x) + ", " + number(eye.y) + ", " + number(eye.z));
        }
    });
}

}

int main(int argc, char** argv) {
    // simulator_tests-like use: pathtracer_tests [words that a test's name must contain]
    if (argc > 1) g_only = argv[1];
#ifdef TEST_MESHES
    const std::string meshes = TEST_MESHES;
#else
    const std::string meshes;
#endif
    const double started = seconds();
    testTrees(meshes);
    testSurfaces();
    testLight(meshes);
    testExposure();
    std::printf("\n%d tests, %d checks, %d failed, in %.1f s.\n", g_tests, g_checks, g_failures, seconds() - started);
    if (!g_tests) {
        std::printf("No test has that in its name.\n");
        return 1;
    }
    std::printf(g_failures ? "%d of the tests failed.\n" : "All path tracer tests passed.\n", g_testsFailed);
    return g_failures ? 1 : 0;
}
