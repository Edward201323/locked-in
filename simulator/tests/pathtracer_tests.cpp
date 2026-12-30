#include <array>
#include <filesystem>
#include <set>

#include "engine_tests.h"
#include "job_tests.h"
#include "normals.h"
#include "pathtracer/screws_and_pinholes.h"
#include "pathtracer_testing.h"

namespace {

void compareTreeWithBruteForce(const Shape& shape, int rays, uint64_t seed, const std::string& where,
                               int allowedRoundingMistakes = 0) {
    const float size = brightest(simd::max(abs(shape.box().low), abs(shape.box().high)));
    std::atomic<int> wrong{0}, wrongBlocked{0}, hit{0};
    inParallel(64, kThreads, [&](int part) {
        IndependentDice dice(seed * 1000 + part);
        for (int i = 0; i < rays / 64 + 1; ++i) {
            const Ray ray = trickyRay(shape, dice);
            Shape::Hit fast, slow;
            const bool isHitByTree = shape.nearest(ray, fast), isHitByAny = shape.nearestByBruteForce(ray, slow);
            if (std::min(fast.distance, slow.distance) * simd::length(ray.direction) < 1e-6f * size) continue;
            const float rounding = 2e-6f * (slow.distance + brightest(abs(ray.origin)) / simd::length(ray.direction));
            if (isHitByTree != isHitByAny || (isHitByTree && std::fabs(fast.distance - slow.distance) > rounding))
                ++wrong;
            if (isHitByAny) {
                ++hit;
                const float before = slow.distance - 2 * rounding, past = slow.distance + 2 * rounding;
                if ((before > 0 && shape.blocked(ray, before)) || !shape.blocked(ray, past)) ++wrongBlocked;
            } else if (shape.blocked(ray, kNoHitDistanceMetres)) {
                ++wrongBlocked;
            }
        }
    });
    CHECK_MSG(wrong <= allowedRoundingMistakes,
              where + number(wrong) + " of " + number(rays) +
              " rays found something else than asking every triangle does");
    CHECK_MSG(wrongBlocked <= allowedRoundingMistakes, where + number(wrongBlocked) + " shadow rays disagree");
    CHECK_MSG(hit > rays / 20, where + "only " + number(hit) + " rays hit anything, so this tested little");
}

void testTrees(const std::string& meshes) {
    test("rays: through the tree or asking every triangle, the same is hit", [] {
        compareTreeWithBruteForce(*randomSoup(3000, 1, 1, 0.08f).shape(), 200000, 1, "small triangles: ");
        compareTreeWithBruteForce(*randomSoup(300, 2, 1, 1.0f).shape(), 200000, 2,
                                  "big triangles that cut each other: ");
        compareTreeWithBruteForce(*ball(1, 24).shape(), 200000, 3, "a ball: ");
    });
    test("rays: shapes that are hard to split", [] {
        TriangleSoup same, line, slivers, twice, grid;
        for (int i = 0; i < 500; ++i) same.addTriangle(vec3(-1, -1, 0), vec3(1, -1, 0), vec3(0, 2, 0));
        for (int i = 0; i < 500; ++i) line.addTriangle(vec3(i, 0, 0), vec3(i + 0.5f, 0, 0), vec3(i, 1, 0));
        IndependentDice dice(5);
        for (int i = 0; i < 500; ++i) {
            const float3 from = dice.inBox(1), to = dice.inBox(1);
            slivers.addTriangle(from, to, from + dice.inBox(1e-5f));
        }
        for (int i = 0; i < 200; ++i) {
            const float3 a = dice.inBox(1), b = dice.inBox(1), c = dice.inBox(1);
            twice.addTriangle(a, b, c);
            twice.addTriangle(c, b, a);
        }
        for (int i = 0; i < 20; ++i) {
            for (int j = 0; j < 20; ++j) {
                grid.addQuad(vec3(i, j, 0), vec3(i + 1, j, 0), vec3(i + 1, j + 1, 0), vec3(i, j + 1, 0));
            }
        }
        compareTreeWithBruteForce(*same.shape(), 50000, 11, "500 times the same triangle: ");
        compareTreeWithBruteForce(*line.shape(), 50000, 12, "a long flat row: ");
        compareTreeWithBruteForce(*slivers.shape(), 100000, 13, "slivers: ", 3);
        compareTreeWithBruteForce(*twice.shape(), 100000, 14, "every triangle twice, back to back: ");
        compareTreeWithBruteForce(*grid.shape(), 100000, 15, "a flat grid in the plane of its box: ");
        TriangleSoup one;
        one.addTriangle(vec3(-1, -1, 0), vec3(1, -1, 0), vec3(0, 2, 0));
        compareTreeWithBruteForce(*one.shape(), 20000, 16, "one triangle: ");
    });
    test("rays: tiny, huge and far away", [] {
        for (float size : {1e-4f, 1e4f}) {
            TriangleSoup soup = randomSoup(1000, 3, size, 0.1f * size);
            compareTreeWithBruteForce(*soup.shape(), 100000, 21, "size " + number(size) + ": ");
        }
        TriangleSoup far = randomSoup(1000, 4, 1, 0.1f);
        for (size_t i = 0; i < far.vertices.size(); i += kFloatsPerVertex) far.vertices[i] += 1000;
        compareTreeWithBruteForce(*far.shape(), 100000, 22, "a kilometre from the origin: ");
    });
    test("rays: triangles without an area, and none at all, are never hit", [] {
        TriangleSoup nothing, flat;
        flat.addTriangle(vec3(0), vec3(0), vec3(0));
        flat.addTriangle(vec3(-1, 0, 0), vec3(0, 0, 0), vec3(1, 0, 0));
        IndependentDice dice(6);
        for (const auto& shape : {nothing.shape(), flat.shape()}) {
            for (int i = 0; i < 1000; ++i) {
                Shape::Hit hit;
                const Ray ray{dice.inBox(1), i % 2 ? dice.direction() : vec3(1, 0, 0)};
                CHECK(!shape->nearest(ray, hit) && !shape->blocked(ray, kNoHitDistanceMetres));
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
        CHECK(!empty.nearest({vec3(0, 0, 1), vec3(0, 0, -1)}, hit) &&
              !empty.blocked({vec3(0, 0, 1), vec3(0, 0, -1)}, kNoHitDistanceMetres));
    });
    test("rays: a closed ball is closed, also exactly at its corners and edges", [] {
        const auto shape = ball(1, 40).shape();
        std::atomic<int> escaped{0};
        inParallel(64, kThreads, [&](int part) {
            IndependentDice dice(700 + part);
            for (int i = 0; i < 20000; ++i) {
                const float3 from = dice.inBox(0.5f);
                const size_t t = 3 * static_cast<size_t>(dice.next() * shape->triangleCount());
                const float3 a = shape->corners()[shape->indices()[t]].position;
                const float3 b = shape->corners()[shape->indices()[t + 1]].position;
                float3 to = a;
                if (i % 4 == 1) to = (a + b) * 0.5f;
                if (i % 4 == 2) to = a + (b - a) * static_cast<float>(dice.next());
                if (i % 4 == 3) to = from + dice.direction();
                Shape::Hit hit;
                escaped += !shape->nearest({from, simd::normalize(to - from)}, hit);
            }
        });
        CHECK_MSG(escaped == 0, number(escaped) + " of 1280000 rays got out");
    });
    test("rays: things in many places, turned and scaled", [] {
        World world;
        const int round = world.add(ball(0.2f, 6).shape()), soup = world.add(randomSoup(60, 8, 0.2f, 0.16f).shape());
        IndependentDice dice(9);
        for (int i = 0; i < 80; ++i) {
            const Mat4 where =
                translation({dice.between(-1, 1), dice.between(-1, 1), dice.between(-1, 1)}) *
                rotationAboutAxis({dice.next() - 0.5, dice.next() - 0.5, dice.next() + 0.1}, dice.next() * kTwoPi);
            world.place(i % 2 ? round : soup, where, kGreyPlastic);
        }
        world.finish();
        int wrong = 0, hits = 0;
        for (int i = 0; i < 20000; ++i) {
            const float3 alongAxis = i % 2 ? vec3(0, 0, -1) : vec3(1, 0, 0);
            const Ray ray{dice.inBox(1.2f), i % 3 ? dice.direction() : alongAxis};
            World::Hit fast, slow;
            const bool a = world.nearest(ray, fast), b = world.nearestByBruteForce(ray, slow);
            wrong += a != b || (a && std::fabs(fast.distance - slow.distance) > 1e-5f);
            wrong += world.blocked(ray, 0.7f) != world.blockedByBruteForce(ray, 0.7f);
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
            compareTreeWithBruteForce(shapeLike(mesh), 20000, 31, std::string(name) + ": ");
        }
    });
}

int openEdges(const Mesh& mesh) {
    using Point = std::array<float, 3>;
    std::map<std::pair<Point, Point>, int> edges;
    for (size_t i = 0; i < mesh.vertices.size(); i += kFloatsPerTriangle) {
        Point p[3];
        for (int k = 0; k < 3; ++k) {
            for (int axis = 0; axis < 3; ++axis) p[k][axis] = mesh.vertices[i + kFloatsPerVertex * k + axis] + 0.0f;
        }
        for (int k = 0; k < 3; ++k) {
            const Point &a = p[k], &b = p[(k + 1) % 3];
            if (a < b) ++edges[{a, b}];
            if (b < a) --edges[{b, a}];
        }
    }
    int open = 0;
    for (const auto& [ends, balance] : edges) open += balance != 0;
    return open;
}

double cubicMillimetresOf(const Mesh& mesh) {
    double sum = 0;
    for (size_t i = 0; i < mesh.vertices.size(); i += kFloatsPerTriangle) {
        const float* const a = &mesh.vertices[i];
        const float* const b = a + kFloatsPerVertex;
        const float* const c = b + kFloatsPerVertex;
        sum += dot(Vec3{a[0], a[1], a[2]}, cross({b[0], b[1], b[2]}, {c[0], c[1], c[2]})) / 6 * 1e9;
    }
    return sum;
}

struct PinholeRow {
    const char* part;
    int count;
    Vec3 from, to, step;
    bool blind = false;
};
const PinholeRow kPinholeRowsMm[] = {
    {"moving_jaw_so101_v1", 4, {1.81, -28.84, -10.1}, {1.81, -28.84, 10.1}, {-1.053, -9.95, 0}},
    {"moving_jaw_so101_v1", 4, {-8.3, -22.89, 0}, {7.46, -24.55, 0}, {-1.057, -9.95, 0}},
    {"moving_jaw_so101_v1", 1, {-8.3, -59.03, 0}, {1.57, -63.85, 0}, {}},
    {"moving_jaw_so101_v1", 1, {-10.3, -67, 0}, {-5.3, -67, 0}, {}, true},
    {"moving_jaw_so101_v1", 1, {-2.82, -72.84, 0}, {-8.21, -70.2, 0}, {}, true},
    {"wrist_roll_follower_so101_v1", 5, {-27.3, -10.6, 50.74}, {-27.3, 10.6, 50.74}, {3.42, 0, 9.397}},
    {"wrist_roll_follower_so101_v1", 1, {-35.2, 0, 39.11}, {-15, 0, 39.11}, {}},
    {"wrist_roll_follower_so101_v1", 1, {-9.9, 0, 90.38}, {-14.9, 0, 90.38}, {}, true},
    {"wrist_roll_follower_so101_v1", 1, {-16.39, 0, 95.79}, {-10.75, 0, 93.74}, {}, true},
    {"wrist_roll_follower_so101_v1", 1, {-33.49, 0, 48.8}, {-15, 0, 42.08}, {}},
    {"wrist_roll_follower_so101_v1", 2, {-30.07, 0, 58.2}, {-13.3, 0, 52.1}, {3.42, 0, 9.4}},
    {"wrist_roll_follower_so101_v1", 2, {-23.23, 0, 77}, {-11.6, 0, 72.76}, {3.42, 0, 9.4}},
    {"rotation_pitch_so101_v1", 2, {-59.8, 21.25, -12.54}, {-53.8, 21.25, -12.54}, {0, 25.4, 0}, true},
    {"rotation_pitch_so101_v1", 2, {-59.8, 21.25, 12.86}, {-53.8, 21.25, 12.86}, {0, 25.4, 0}, true},
};

Ray rayInMillimetres(Vec3 from, Vec3 direction) {
    return {vec3(float(from.x), float(from.y), float(from.z)) / 1000,
            vec3(float(direction.x), float(direction.y), float(direction.z))};
}

double medianFaceDistanceMm(const Shape& part, Vec3 from, Vec3 direction) {
    const Vec3 side = normalize(cross(direction, std::fabs(direction.x) < 0.7 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
    const Vec3 other = cross(direction, side);
    std::vector<double> meansOfOppositeRays;
    for (int i = 0; i < 8; ++i) {
        const Vec3 offset = side * (1.1 * std::cos(kTwoPi * i / 16)) + other * (1.1 * std::sin(kTwoPi * i / 16));
        Shape::Hit one, two;
        const bool both = part.nearest(rayInMillimetres(from + offset, direction), one) &&
                          part.nearest(rayInMillimetres(from - offset, direction), two);
        meansOfOppositeRays.push_back(both ? (one.distance + two.distance) * 500 : 1e9);
    }
    std::sort(meansOfOppositeRays.begin(), meansOfOppositeRays.end());
    return (meansOfOppositeRays[3] + meansOfOppositeRays[4]) / 2;
}

void testPinholes(const std::string& meshes) {
    test("pinholes: closed in the three parts that have them, and every part is as whole as before", [&] {
        std::set<std::string> holed, seen;
        for (const PinholeRow& row : kPinholeRowsMm) holed.insert(row.part);
        for (const auto& file : std::filesystem::directory_iterator(meshes)) {
            if (file.path().extension() != ".stl") continue;
            const std::string name = file.path().stem().string();
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(file.path().string(), mesh, error), error);
            const Mesh made = closePinholes(mesh);
            CHECK_MSG(openEdges(made) == openEdges(mesh),
                      name + ": " + number(openEdges(made)) + " open edges, and " + number(openEdges(mesh)) +
                      " in the file");
            CHECK_MSG(shapeLike(made).closed() == shapeLike(mesh).closed(),
                      name + ": the tracer takes it for another kind of thing than before");
            if (!holed.count(name)) {
                CHECK_MSG(made.vertices == mesh.vertices, name + " has no pinholes, and yet it is changed");
                continue;
            }
            seen.insert(name);
            const Shape before = shapeLike(mesh), after = shapeLike(made);
            double filled = 0;
            for (const PinholeRow& row : kPinholeRowsMm) {
                if (name != row.part) continue;
                for (int i = 0; i < row.count; ++i) {
                    const Vec3 ends[2] = {row.from + row.step * i, row.to + row.step * i};
                    const Vec3 in = normalize(ends[1] - ends[0]);
                    const Vec3 ways[2] = {in, in * -1}, starts[2] = {ends[0] - in, ends[1] + in};
                    const double faces[2] = {medianFaceDistanceMm(before, starts[0], ways[0]),
                                             row.blind ? 1 : medianFaceDistanceMm(before, starts[1], ways[1])};
                    const double deep = length(starts[1] - starts[0]) - faces[0] - faces[1];
                    filled += kTwoPi / 2 * 0.75 * 0.75 * deep;
                    for (int end = 0; end < (row.blind ? 1 : 2); ++end) {
                        const std::string which = name + ", " + number(ends[end].x) + " " + number(ends[end].y) + " " +
                                                  number(ends[end].z) + ": ";
                        const Ray ray = rayInMillimetres(starts[end], ways[end]);
                        Shape::Hit hit;
                        const double open = before.nearest(ray, hit) ? hit.distance * 1000 - faces[end] : 1e9;
                        CHECK_MSG(row.blind ? std::fabs(open - deep) < 0.5 : open > deep,
                                  which + "no such hole in the file: plastic " + number(open) + " mm in, of " +
                                  number(deep));
                        hit = {};
                        const double plug = after.nearest(ray, hit) ? hit.distance * 1000 - faces[end] : 1e9;
                        CHECK_MSG(std::fabs(plug) < 0.5,
                                  which + "still open: plastic " + number(plug) + " mm behind the face");
                    }
                }
            }
            CHECK_NEAR(cubicMillimetresOf(made) - cubicMillimetresOf(mesh), filled, 0.2 * filled,
                       name + ", mm3 of plastic more: ");
        }
        CHECK_MSG(seen == holed, "only " + number(seen.size()) + " of the parts with pinholes are there");
    });
}

struct CoatReflectance {
    double roughness, at[7];
};
const double kCoatReflectanceCosines[7] = {1.0, 0.9, 0.7, 0.5, 0.3, 0.1, 0.03};
const CoatReflectance kGgxSmithReflectanceFromNumpy[] = {
    {0.10, {1.00000, 0.99999, 0.99997, 0.99981, 0.99941, 0.99418, 0.94462}},
    {0.27, {0.99407, 0.99327, 0.99054, 0.98389, 0.96222, 0.88965, 0.92554}},
    {0.34, {0.98403, 0.98190, 0.97475, 0.95911, 0.92171, 0.88383, 0.94382}},
    {0.42, {0.96009, 0.95514, 0.94005, 0.91367, 0.87530, 0.88980, 0.95336}},
    {0.50, {0.91581, 0.90738, 0.88534, 0.85726, 0.83791, 0.89162, 0.95510}},
    {0.54, {0.88422, 0.87452, 0.85147, 0.82751, 0.82129, 0.88946, 0.95396}},
    {0.70, {0.69775, 0.69322, 0.69061, 0.70397, 0.74900, 0.86191, 0.94064}},
    {1.00, {0.30685, 0.32751, 0.37889, 0.45069, 0.56010, 0.76021, 0.89392}},
};

Surface surfaceLike(float3 matte, float3 mirror, float roughness, float coat = 1.0f) {
    Surface s;
    s.position = vec3(0);
    s.rayStart = vec3(0);
    s.facetNormal = vec3(0, 0, 1);
    s.normal = vec3(0, 0, 1);
    s.matte = matte;
    s.mirror = mirror;
    s.glow = vec3(0);
    s.roughness = roughness;
    s.coat = coat;
    return s;
}

float3 directionAt(double cosine, double azimuth = 0) {
    const double sine = std::sqrt(std::max(1 - cosine * cosine, 0.0));
    return vec3(static_cast<float>(sine * std::cos(azimuth)), static_cast<float>(sine * std::sin(azimuth)),
                static_cast<float>(cosine));
}

const struct {
    const char* name;
    float3 matte, mirror;
} kMaterials[] = {{"white plastic", vec3(1), vec3(0.04f)},
                  {"the arm's plastic", vec3(0.80f, 0.788f, 0.755f), vec3(0.04f)},
                  {"black plastic", vec3(0), vec3(0.04f)},
                  {"white metal", vec3(0), vec3(1)},
                  {"steel", vec3(0), vec3(0.62f, 0.61f, 0.59f)}};

void testSurfaces() {
    const float2* coatReflectance = coatReflectanceTable().data();
    test("surfaces: the table of rough reflection is the exact one", [&] {
        for (const CoatReflectance& row : kGgxSmithReflectanceFromNumpy) {
            for (int i = 0; i < 7; ++i) {
                const float2 got =
                    coatReflectanceAt(coatReflectance, static_cast<float>(kCoatReflectanceCosines[i]),
                                      static_cast<float>(row.roughness));
                CHECK_NEAR(got.x + got.y, row.at[i], 0.006,
                           "roughness " + number(row.roughness) + ", cosine " + number(kCoatReflectanceCosines[i]) +
                           ": ");
            }
        }
    });
    test("surfaces: no more light comes back than went in, and from white all of it", [&] {
        for (const auto& material : kMaterials) {
            for (float roughness : {0.03f, 0.1f, 0.27f, 0.42f, 0.54f, 0.8f, 1.0f}) {
                for (double cosine : {1.0, 0.7, 0.3, 0.1, 0.02}) {
                    const Reflection r = reflectionOf(surfaceLike(material.matte, material.mirror, roughness),
                                                      directionAt(cosine), coatReflectance);
                    std::vector<Tally> parts(32);
                    inParallel(32, kThreads, [&](int part) {
                        for (int i = 0; i < 6000; ++i) {
                            Random random = randomFor(static_cast<uint>(i), static_cast<uint>(part), 1, 77);
                            const float3 to = randomReflectedDirection(r, random);
                            const ReflectedLight back = reflectedTowardEye(r, to, coatReflectance);
                            parts[part].add(back.probabilityDensity > 0 ? back.all.y / back.probabilityDensity : 0.0);
                        }
                    });
                    Tally all;
                    for (const Tally& part : parts) all.add(part);
                    const std::string where = std::string(material.name) + ", roughness " + number(roughness) +
                                              ", cosine " + number(cosine) + ": ";
                    if (material.matte.y == 1 || material.mirror.y == 1) {
                        CHECK_MEAN(all, 1.0, 0.015, where);
                    } else {
                        CHECK_MSG(all.mean() <= 1 + kAllowedStandardErrors * all.standardError(),
                                  where + number(all.mean()));
                        CHECK_MSG(all.mean() > 0.012, where + number(all.mean()));
                    }
                }
            }
        }
    });
    test("surfaces: the same both ways", [&] {
        IndependentDice dice(41);
        for (int i = 0; i < 20000; ++i) {
            const auto& material = kMaterials[i % 5];
            const Surface surface = surfaceLike(material.matte, material.mirror, dice.between(0.1, 1), i % 7 != 0);
            const float3 a = directionAt(dice.between(0.05, 1), dice.next() * kTwoPi);
            const float3 b = directionAt(dice.between(0.05, 1), dice.next() * kTwoPi);
            const Reflection towardA = reflectionOf(surface, a, coatReflectance);
            const Reflection towardB = reflectionOf(surface, b, coatReflectance);
            const float3 there = reflectedTowardEye(towardA, b, coatReflectance).all / b.z;
            const float3 back = reflectedTowardEye(towardB, a, coatReflectance).all / a.z;
            CHECK_MSG(std::fabs(there.y - back.y) <= 1e-3f * (there.y + back.y) + 1e-6f,
                      number(there.y) + " and " + number(back.y));
        }
    });
    test("surfaces: directions come as often as they are said to", [&] {
        for (const auto& material : kMaterials) {
            for (float roughness : {0.2f, 0.42f, 0.8f}) {
                for (double cosine : {0.95, 0.5, 0.15}) {
                    const Reflection r = reflectionOf(surfaceLike(material.matte, material.mirror, roughness),
                                                      directionAt(cosine), coatReflectance);
                    const int kHeightBins = 16, kAzimuthBins = 24, kStepsPerBin = 60, kSamples = 400000;
                    std::vector<double> wanted(kHeightBins * kAzimuthBins + 1), got(kHeightBins * kAzimuthBins + 1);
                    double totalProbability = 0;
                    for (int up = 0; up < kHeightBins * kStepsPerBin; ++up) {
                        for (int around = 0; around < kAzimuthBins * kStepsPerBin; ++around) {
                            const float3 to = directionAt((up + 0.5) / (kHeightBins * kStepsPerBin),
                                                          (around + 0.5) / (kAzimuthBins * kStepsPerBin) * kTwoPi);
                            const float density = reflectedTowardEye(r, to, coatReflectance).probabilityDensity;
                            const double probability =
                                density * kTwoPi / (kHeightBins * kStepsPerBin) / (kAzimuthBins * kStepsPerBin);
                            wanted[up / kStepsPerBin * kAzimuthBins + around / kStepsPerBin] += probability;
                            totalProbability += probability;
                        }
                    }
                    wanted.back() = std::max(1 - totalProbability, 0.0);
                    for (int i = 0; i < kSamples; ++i) {
                        Random random = randomFor(static_cast<uint>(i), 5, 0, 3);
                        const float3 to = randomReflectedDirection(r, random);
                        double azimuthShare = std::atan2(to.y, to.x) / kTwoPi;
                        azimuthShare -= std::floor(azimuthShare);
                        size_t cell = got.size() - 1;
                        if (to.z > 0) {
                            const int up = std::min(static_cast<int>(to.z * kHeightBins), kHeightBins - 1);
                            const int around =
                                std::min(static_cast<int>(azimuthShare * kAzimuthBins), kAzimuthBins - 1);
                            cell = up * kAzimuthBins + around;
                        }
                        ++got[cell];
                    }
                    const double kChanceSumSlack = 0.005;
                    double chiSquared = 0, spareGot = 0, spareWanted = 0;
                    int cells = 0;
                    for (size_t i = 0; i < got.size(); ++i) {
                        const double expected = wanted[i] * kSamples;
                        if (expected < 25) {
                            spareGot += got[i];
                            spareWanted += expected;
                            continue;
                        }
                        const double off = std::max(std::fabs(got[i] - expected) - kChanceSumSlack * expected, 0.0);
                        chiSquared += off * off / expected;
                        ++cells;
                    }
                    const double limit = cells + kAllowedStandardErrors * std::sqrt(2.0 * cells) + 15;
                    const std::string where = std::string(material.name) + ", roughness " + number(roughness) +
                                              ", cosine " + number(cosine) + ": ";
                    CHECK_MSG(chiSquared < limit, where + "chi squared " + number(chiSquared) + " over " +
                                                      number(cells) + " cells, at most " + number(limit));
                    CHECK_MSG(std::fabs(spareGot - spareWanted) < 0.01 * kSamples,
                              where + number(spareGot) + " in the rare cells, wanted " + number(spareWanted));
                    CHECK_MSG(totalProbability < 1.01, where + "the chances add up to " + number(totalProbability));
                }
            }
        }
    });
    test("surfaces: along the surface and straight on, every number is a number", [&] {
        IndependentDice dice(43);
        int bad = 0;
        for (int i = 0; i < 300000; ++i) {
            const auto& material = kMaterials[i % 5];
            const float cosines[] = {1, 0.9999999f, 1e-3f, 1e-5f, 1e-8f, 0, -1e-6f};
            const float3 eye = directionAt(cosines[static_cast<int>(dice.next() * 7)], dice.next() * kTwoPi);
            const float3 light = directionAt(cosines[static_cast<int>(dice.next() * 7)], dice.next() * kTwoPi);
            const Surface surface = surfaceLike(material.matte, material.mirror, dice.between(0, 1), i % 3 != 0);
            const Reflection r = reflectionOf(surface, eye, coatReflectance);
            const ReflectedLight reflected = reflectedTowardEye(r, light, coatReflectance);
            const float3 back = reflected.all;
            Random random = randomFor(static_cast<uint>(i), 0, 0, 1);
            const float3 to = randomReflectedDirection(r, random);
            const bool goodLight = isfinite(back.x) && isfinite(back.y) && isfinite(back.z) && back.x >= 0;
            const bool goodDensity = isfinite(reflected.probabilityDensity) && reflected.probabilityDensity >= 0;
            const bool goodDirection = std::fabs(simd::length(to) - 1) < 1e-3f;
            bad += !(goodLight && goodDensity && goodDirection);
        }
        CHECK_MSG(bad == 0, number(bad) + " of 300000");
    });
}

struct PatternedBox {
    World world;
    Vec3 halfSize;
    Mat4 worldFromPart;

    PatternedBox(Vec3 stretchedSize, LookKind kind, float3 along, const Mat4& worldFromPart, Vec3 stretch)
        : halfSize(stretchedSize * 0.5), worldFromPart(worldFromPart) {
        const Vec3 halfUnstretched{halfSize.x / stretch.x, halfSize.y / stretch.y, halfSize.z / stretch.z};
        const auto corner = [&](int x, int y, int z) {
            return toFloat({x * halfUnstretched.x, y * halfUnstretched.y, z * halfUnstretched.z});
        };
        TriangleSoup box;
        box.addQuad(corner(-1, -1, 1), corner(1, -1, 1), corner(1, 1, 1), corner(-1, 1, 1));
        box.addQuad(corner(-1, 1, -1), corner(1, 1, -1), corner(1, -1, -1), corner(-1, -1, -1));
        box.addQuad(corner(-1, -1, -1), corner(1, -1, -1), corner(1, -1, 1), corner(-1, -1, 1));
        box.addQuad(corner(1, 1, -1), corner(-1, 1, -1), corner(-1, 1, 1), corner(1, 1, 1));
        box.addQuad(corner(1, -1, -1), corner(1, 1, -1), corner(1, 1, 1), corner(1, -1, 1));
        box.addQuad(corner(-1, 1, -1), corner(-1, -1, -1), corner(-1, -1, 1), corner(-1, 1, 1));
        const bool isMetal = kind == kBrushedMetal;
        world.place(world.add(box.shape()), worldFromPart * scaling(stretch),
                    {vec3(0.6f, 0.4f, 0.2f), along, 0.5f, isMetal ? 1.0f : 0.0f, kind});
        world.finish();
    }
    Surface seenFromAbove(Vec3 pointOnSurface, Vec3 outward) const {
        const Vec3 from = transformPoint(worldFromPart, pointOnSurface + outward * 0.05);
        const float3 toEye = toFloat(normalize(from - transformPoint(worldFromPart, pointOnSurface)));
        Found found;
        const Placement* placement = nullptr;
        CHECK(world.nearestPoint({toFloat(from), -toEye}, found, placement));
        return placement ? surfaceOf(found, *placement, world.room, toEye, true) : Surface();
    }
};

void testPatterns() {
    const Vec3 kUp{0, 0, 1}, kRight{1, 0, 0}, kFront{0, -1, 0};
    const Vec3 size{0.09, 0.05, 0.04};
    const Mat4 elsewhere = translation({0.3, -0.2, 0.1}) * rotationFromRpy(0.4, 1.1, -2.3);
    test("patterns: the grain of wood goes through a box, so it lines up at every edge", [&] {
        for (const float3& along : {vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1)}) {
            const PatternedBox box(size, kWood, along, Mat4(), {1, 1, 1});
            const double kAside = 1e-6;
            double farthest = 0, least = 1, most = 0;
            for (int i = 0; i < 2000; ++i) {
                const double t = (i + 0.5) / 1000 - 1;
                const struct {
                    Vec3 one, outOfOne, other, outOfOther;
                } edges[] = {{{t * box.halfSize.x, kAside - box.halfSize.y, box.halfSize.z},
                              kUp,
                              {t * box.halfSize.x, -box.halfSize.y, box.halfSize.z - kAside},
                              kFront},
                             {{box.halfSize.x - kAside, t * box.halfSize.y, box.halfSize.z},
                              kUp,
                              {box.halfSize.x, t * box.halfSize.y, box.halfSize.z - kAside},
                              kRight},
                             {{box.halfSize.x - kAside, -box.halfSize.y, t * box.halfSize.z},
                              kFront,
                              {box.halfSize.x, kAside - box.halfSize.y, t * box.halfSize.z},
                              kRight}};
                for (const auto& edge : edges) {
                    const double here = box.seenFromAbove(edge.one, edge.outOfOne).matte.y;
                    farthest =
                        std::max(farthest, std::fabs(here - box.seenFromAbove(edge.other, edge.outOfOther).matte.y));
                    least = std::min(least, here);
                    most = std::max(most, here);
                }
            }
            CHECK_MSG(farthest < 0.01, "at one edge it jumps by " + number(farthest));
            CHECK_MSG(most > 1.5 * least, "from " + number(least) + " to " + number(most) + " is hardly any grain");
        }
    });
    test("patterns: they move and turn with the part, and are as big in a mesh that is stretched", [&] {
        for (LookKind kind : {kWood, kBrushedMetal}) {
            const PatternedBox still(size, kind, vec3(1, 0, 0), Mat4(), {1, 1, 1});
            const PatternedBox moved(size, kind, vec3(1, 0, 0), elsewhere, {1, 1, 1});
            const PatternedBox stretched(size, kind, vec3(1, 0, 0), elsewhere, size);
            double farthest = 0;
            for (int i = 0; i < 40; ++i) {
                for (int j = 0; j < 40; ++j) {
                    const Vec3 p{((i + 0.5) / 20 - 1) * still.halfSize.x, ((j + 0.5) / 20 - 1) * still.halfSize.y,
                                 still.halfSize.z};
                    const Surface here = still.seenFromAbove(p, kUp);
                    for (const PatternedBox* box : {&moved, &stretched}) {
                        const Surface there = box->seenFromAbove(p, kUp);
                        const Vec3 normal{here.normal.x, here.normal.y, here.normal.z};
                        const float3 turnedNormal =
                            toFloat(transformPoint(elsewhere, normal) - transformPoint(elsewhere, {0, 0, 0}));
                        farthest = std::max<double>(farthest, brightest(abs(here.matte + here.mirror - there.matte -
                                                                            there.mirror)));
                        farthest = std::max<double>(farthest, brightest(abs(turnedNormal - there.normal)));
                    }
                }
            }
            CHECK_MSG(farthest < 0.02, (kind == kWood ? "wood: " : "metal: ") + number(farthest));
        }
    });
    test("patterns: on the whole a part keeps its own color", [&] {
        for (LookKind kind : {kWood, kBrushedMetal}) {
            const PatternedBox box({0.3, 0.3, 0.3}, kind, vec3(1, 0, 0), Mat4(), {1, 1, 1});
            const Look plain{vec3(0.6f, 0.4f, 0.2f), vec3(0), 0.5f, 0, kPlain};
            float3 sum = vec3(0);
            const int kSteps = 200;
            for (int i = 0; i < kSteps; ++i) {
                for (int j = 0; j < kSteps; ++j) {
                    const Vec3 p{((i + 0.5) / kSteps - 0.5) * 0.3, ((j + 0.5) / kSteps - 0.5) * 0.3, 0.15};
                    const Surface surface = box.seenFromAbove(p, kUp);
                    sum += kind == kWood ? surface.matte : surface.mirror;
                }
            }
            const float3 share = sum / static_cast<float>(kSteps * kSteps) / plain.color;
            for (int k = 0; k < 3; ++k) {
                CHECK_NEAR(share[k], 1, 0.1, (kind == kWood ? "wood: " : "metal: ") + number(k) + ": ");
            }
        }
    });
}

struct Shot {
    std::vector<Tally> pixels;
    long long nonFiniteSamples = 0;
};

Shot shoot(const World& world, const View& view, int samples, int mostBounces, uint32_t seed = 5) {
    Shot shot;
    shot.pixels.resize(static_cast<size_t>(view.width) * view.height);
    const float2* coatReflectance = coatReflectanceTable().data();
    std::atomic<long long> nonFiniteSamples{0};
    inParallel(view.height, kThreads, [&](int y) {
        for (int x = 0; x < view.width; ++x) {
            for (int i = 0; i < samples; ++i) {
                Random random = randomFor(static_cast<uint>(x), static_cast<uint>(y), static_cast<uint>(i), seed);
                const Ray ray = cameraRay(view, static_cast<uint>(x), static_cast<uint>(y), random);
                const float light = tracePath(world, world.room, coatReflectance, ray, random, mostBounces).light.y;
                if (isfinite(light)) {
                    shot.pixels[static_cast<size_t>(y) * view.width + x].add(light);
                } else {
                    ++nonFiniteSamples;
                }
            }
        }
    });
    shot.nonFiniteSamples = nonFiniteSamples;
    return shot;
}

Tally tallyOfAllPixels(const Shot& shot) {
    Tally all;
    for (const Tally& pixel : shot.pixels) all.add(pixel);
    return all;
}

void testLight(const std::string& meshes) {
    test("furnace: white things disappear in an even room", [] {
        const struct {
            const char* name;
            Look look;
        } looks[] = {{"white plastic, rough 0.5", {vec3(1), vec3(0), 0.5f, 0, kPlain}},
                     {"white plastic, rough 0.1", {vec3(1), vec3(0), 0.1f, 0, kPlain}},
                     {"white metal, rough 0.1", {vec3(1), vec3(0), 0.1f, 1, kPlain}},
                     {"white metal, rough 0.42", {vec3(1), vec3(0), 0.42f, 1, kPlain}},
                     {"white metal, rough 1", {vec3(1), vec3(0), 1.0f, 1, kPlain}}};
        for (const auto& [name, look] : looks) {
            for (bool smooth : {false, true}) {
                World world;
                lightRoomEvenly(world, 1);
                world.place(world.add(ball(1, 60, 0, !smooth).shape()), Mat4(), look);
                world.finish();
                const Shot shot = shoot(world, viewOf({0, -6, 0}, {0, 0, 0}, 0.36, 40, 40), 400, 24);
                const std::string where = std::string(name) + (smooth ? ", round normals: " : ", flat normals: ");
                CHECK_MEAN(tallyOfAllPixels(shot), 1.0, smooth ? 0.012 : 0.006, where);
                double worst = 0;
                for (const Tally& pixel : shot.pixels) {
                    worst =
                        std::max(worst, std::fabs(pixel.mean() - 1) - kAllowedStandardErrors * pixel.standardError());
                }
                CHECK_MSG(worst < (smooth ? 0.10 : 0.03), where + "one pixel is off by " + number(worst));
                CHECK(shot.nonFiniteSamples == 0);
            }
        }
    });
    test("furnace: a white hollow ball fills up with light through its opening", [] {
        World world;
        lightRoomEvenly(world, 1);
        world.place(world.add(ball(1, 60, 0.1, true, true).shape()), Mat4(), {vec3(1), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        const View inside = viewOf({0, 0, 0}, {0.3, 1, -0.4}, 1.2, 24, 24);
        const Shot endless = shoot(world, inside, 600, 100000);
        CHECK_MEAN(tallyOfAllPixels(endless), 1.0, 0.012, "to the end: ");
        const Shot usual = shoot(world, inside, 600, Settings().mostBounces);
        CHECK_MSG(tallyOfAllPixels(usual).mean() > 0.90, "only " + number(tallyOfAllPixels(usual).mean()) +
                                                             " of the light is left with the usual most of " +
                                                             number(Settings().mostBounces));
    });
    test("light: a rectangular softbox on a matte floor", [] {
        const struct {
            const char* name;
            Vec3 at;
            double lambertPolygonLight;
        } cases[] = {{"under its middle", {0, 0, 0}, 0.4911567},
                     {"off to the side", {0.8, 0.2, 0}, 0.2282874},
                     {"far off", {4, 0, 0}, 0.0021653}};
        for (const auto& c : cases) {
            World world;
            addPaperFloor(world, 0.5f);
            addSoftbox(world, makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3));
            world.finish();
            const Shot shot = shoot(world, viewOfPoint(c.at, c.at + Vec3{0.3, -0.2, 0.5}), 20000, 1);
            CHECK_MEAN(tallyOfAllPixels(shot), 0.5 / 3.14159265 * c.lambertPolygonLight,
                       0.004 * 0.5 / 3.14159265 * c.lambertPolygonLight, std::string(c.name) + ": ");
        }
    });
    test("light: the edge of a softbox's shadow", [] {
        const double at[][2] = {{-0.4, 0},         {-0.2, 0.0623402}, {-0.1, 0.1432000}, {0, 0.2455784},
                                {0.1, 0.3422521}, {0.2, 0.4063836},  {0.4, 0.4075065}};
        World world;
        addPaperFloor(world, 0.5f);
        addSoftbox(world, makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3));
        TriangleSoup sheet;
        sheet.addQuad(vec3(-20, -20, 0.4f), vec3(0, -20, 0.4f), vec3(0, 20, 0.4f), vec3(-20, 20, 0.4f));
        world.place(world.add(sheet.shape()), Mat4(), kGreyPlastic);
        world.finish();
        for (const auto& [x, light] : at) {
            const Shot shot = shoot(world, viewOfPoint({x, 0, 0}, {x + 0.02, -0.1, 0.2}), 20000, 1);
            CHECK_MEAN(tallyOfAllPixels(shot), 0.5 / 3.14159265 * light, 0.0003, "x = " + number(x) + ": ");
        }
    });
    test("light: a shadow from close under the lamp", [] {
        const double at[][2] = {{-1, 0.0392621}, {0, 0.2455783}, {1, 0.1290069}};
        World world;
        addPaperFloor(world, 0.5f);
        addSoftbox(world, makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3));
        TriangleSoup sheet;
        sheet.addQuad(vec3(-20, -20, 0.95f), vec3(0, -20, 0.95f), vec3(0, 20, 0.95f), vec3(-20, 20, 0.95f));
        world.place(world.add(sheet.shape()), Mat4(), kGreyPlastic);
        world.finish();
        for (const auto& [x, light] : at) {
            const Shot shot = shoot(world, viewOfPoint({x, 0, 0}, {x + 0.02, -0.1, 0.2}), 20000, 1);
            CHECK_MEAN(tallyOfAllPixels(shot), 0.5 / 3.14159265 * light, 0.0003, "x = " + number(x) + ": ");
        }
    });
    test("light: a crooked surface does not shade itself", [] {
        const float3 across = simd::normalize(vec3(0.61f, 0.34f, 0.27f));
        const float3 up = simd::normalize(simd::cross(vec3(-0.2f, 0.3f, 0.9f), across));
        const float3 out = simd::cross(across, up);
        const float3 middle = vec3(0.731f, -1.273f, 3.457f);
        auto put = [&](float x, float y, float z) { return middle + across * x + up * y + out * z; };
        auto vec = [](float3 p) { return Vec3{p.x, p.y, p.z}; };
        World world;
        addPaperFloor(world, 0.5f);
        addSoftbox(world, makeSoftbox(vec(put(0, 0, 1)), vec(across * 0.5f), vec(up * 0.3f), {1, 1, 1}, 0, 0.3));
        CHECK_MSG(std::fabs(std::fabs(simd::dot(world.room.softboxes[0].front, out)) - 1) < 1e-5f,
                  "the lamp is not turned as the floor is");
        TriangleSoup soup;
        const int n = 60;
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                const float a = i * 2.0f / n - 1, b = j * 2.0f / n - 1, step = 2.0f / n;
                soup.addQuad(put(a, b, 0), put(a + step, b, 0), put(a + step, b + step, 0), put(a, b + step, 0));
            }
        }
        world.place(world.add(soup.shape()), Mat4(), kGreyPlastic);
        world.finish();
        World level;
        addPaperFloor(level, 0.5f);
        addSoftbox(level, makeSoftbox({0, 0, 2}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3));
        TriangleSoup flat;
        flat.addQuad(vec3(-1, -1, 1), vec3(1, -1, 1), vec3(1, 1, 1), vec3(-1, 1, 1));
        level.place(level.add(flat.shape()), Mat4(), kGreyPlastic);
        level.finish();
        const std::pair<float, float> places[] = {{0.013f, 0.007f}, {0.31f, -0.22f}, {-0.57f, 0.41f}};
        for (const auto& [x, y] : places) {
            const View ofCrooked = viewOf(vec(put(x + 0.3f, y - 0.2f, 0.5f)), vec(put(x, y, 0)), 0.05, 16, 16);
            const View ofStraight = viewOf({x + 0.3, y - 0.2, 1.5}, {x, y, 1}, 0.05, 16, 16);
            const Tally crooked = tallyOfAllPixels(shoot(world, ofCrooked, 1500, 1));
            const Tally straight = tallyOfAllPixels(shoot(level, ofStraight, 1500, 1, 6));
            const double error = std::sqrt(crooked.standardError() * crooked.standardError() +
                                           straight.standardError() * straight.standardError());
            const double sure = 5.5 * error;
            CHECK_MSG(std::fabs(crooked.mean() - straight.mean()) <= 0.004 * straight.mean() + sure,
                      "turned " + number(crooked.mean()) + ", level " + number(straight.mean()));
        }
    });
    test("light: no light gets into a tiny closed ball", [] {
        World world;
        addPaperFloor(world, 0.5f);
        addSoftbox(world, makeSoftbox({0, 0, 2}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3));
        world.place(world.add(ball(0.002f, 24, 0, false, true).shape()), translation({0, 0, 1}), kGreyPlastic);
        world.finish();
        const Shot shot = shoot(world, viewOf({0, 0, 1}, {0.001, 0.0005, 0.9992}, 1.2, 16, 16), 200, 8);
        CHECK_MSG(tallyOfAllPixels(shot).mean() == 0, "light inside: " + number(tallyOfAllPixels(shot).mean()));
    });
    test("light: the room's own light on the open floor", [] {
        World world;
        addPaperFloor(world, 0.5f);
        world.room.paperFlatRadiusMetres = 0.5f;
        world.room.paperCurveRadiusMetres = 0.001f;
        world.room.skyColor = vec3(1);
        world.room.skyBrightnessAtHorizon = 0.17f;
        world.room.skyBrightnessAddedOverhead = 0.17f;
        world.finish();
        const Shot shot = shoot(world, viewOfPoint({0, 0, 0}, {0.05, -0.05, 0.3}), 5000, 1);
        CHECK_MEAN(tallyOfAllPixels(shot), 0.5 * 2 * (0.17 / 2 + 0.17 / 3), 0.0015, "");
    });
    test("light: a softbox gives the power it says, wherever its lamp is", [] {
        const std::pair<double, double> lampsAndSpreads[] = {{0, 0.5}, {0.8, 0.2}, {0.35, 0.5}, {1, 0.3}};
        for (const auto& [lamp, spread] : lampsAndSpreads) {
            const Softbox box = makeSoftbox({0, 0, 0}, {0.3, 0, 0}, {0, 0.24, 0}, {2, 2, 2}, lamp, spread);
            double sum = 0;
            const int n = 400;
            const float side = box.front.z > 0 ? 1.0f : -1.0f;
            auto placeOn = [&](int i, int j) {
                return box.centre + box.halfAcross * ((i + 0.5f) / n * 2 - 1) + box.halfUp * ((j + 0.5f) / n * 2 - 1);
            };
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    const Ray ray{placeOn(i, j) + vec3(0, 0, side), vec3(0, 0, -side)};
                    sum += softboxHitBy(box, ray).radiance.x / (n * n);
                }
            }
            CHECK_NEAR(sum, 2.0, 0.02, "lamp " + number(lamp) + " spread " + number(spread) + ": ");
            const float3 from = vec3(0.2f, 0.3f, 1.0f) * side;
            Tally picked;
            IndependentDice dice(51);
            for (int i = 0; i < 2000000; ++i) {
                Random random = randomFor(static_cast<uint>(i), 1, 2, 3);
                const LampLight light = sampleSoftbox(box, from, random);
                picked.add(light.probabilityDensity > 0
                               ? light.radiance.x / light.probabilityDensity / light.radiance.x
                               : 0);
                if (i % 200 || light.probabilityDensity <= 0) continue;
                const LampLight seen = softboxHitBy(box, {from, light.direction});
                const bool sameDensity = std::fabs(seen.probabilityDensity / light.probabilityDensity - 1) < 0.01f;
                const bool sameRadiance = std::fabs(seen.radiance.x / light.radiance.x - 1) < 0.01f;
                const bool sameDistance = std::fabs(seen.distance - light.distance) < 1e-4f;
                CHECK_MSG(sameDensity && sameRadiance && sameDistance,
                          "picked and seen differ: " + number(light.probabilityDensity) + " and " +
                          number(seen.probabilityDensity));
            }
            double angle = 0;
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    const float3 to = placeOn(i, j) - from;
                    angle += 4.0 * 0.3 * 0.24 / (n * n) * std::fabs(to.z) / std::pow(simd::length(to), 3);
                }
            }
            CHECK_MEAN(picked, angle, 0.02 * angle, "solid angle, lamp " + number(lamp) + ": ");
            CHECK_MSG(softboxHitBy(box, {-from, simd::normalize(from)}).probabilityDensity == 0, "it shines backwards");
            for (uint i = 0; i < 1000; ++i) {
                Random random = randomFor(i, 4, 5, 6);
                CHECK_MSG(sampleSoftbox(box, -from, random).probabilityDensity <= 0,
                          "a point behind it is lit when a place on it is picked");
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
            const Vec3 middle = (mesh.low + mesh.high) * 0.5;
            const double size = length(mesh.high - mesh.low);
            for (int kind : {static_cast<int>(kPlain), static_cast<int>(kPrinted)}) {
                World world;
                lightRoomEvenly(world, 1);
                world.place(world.add(std::make_shared<Shape>(shapeLike(mesh))), Mat4(),
                            {vec3(1), vec3(0, 0, 1), 0.5f, 0, kind});
                world.finish();
                const View view = viewOf(middle + Vec3{1.2, -1.5, 0.9} * size, middle, 0.35, 96, 96);
                const Shot shot = shoot(world, view, 200, 400);
                CHECK_MEAN(tallyOfAllPixels(shot), 1.0, kind == kPlain ? 0.02 : 0.03,
                           std::string(name) + (kind == kPlain ? ", plain: " : ", with print lines: "));
                CHECK(shot.nonFiniteSamples == 0);
            }
        }
    });
    test("light: the same scene ten times bigger or smaller looks the same", [] {
        double usual = 0;
        for (double size : {1.0, 10.0, 0.1}) {
            World world;
            lightRoomEvenly(world, 0.3f);
            const float s = static_cast<float>(size);
            TriangleSoup things = ball(0.2f * s, 24);
            things.addQuad(vec3(-s, -s, -0.2f * s), vec3(s, -s, -0.2f * s), vec3(s, s, -0.2f * s),
                           vec3(-s, s, -0.2f * s));
            world.place(world.add(things.shape()), Mat4(), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain});
            const Vec3 across = {0.1 * size, 0, 0}, up = {0, 0.1 * size, 0};
            addSoftbox(world, makeSoftbox({0.5 * size, 0, 1.0 * size}, across, up, {20, 20, 20}, 0, 0.3));
            world.finish();
            const View view = viewOf(Vec3{1.5, -1.5, 1.0} * size, {0, 0, -0.05 * size}, 0.5, 48, 48);
            const Tally all = tallyOfAllPixels(shoot(world, view, 1000, 24));
            if (size == 1) {
                usual = all.mean();
            } else {
                CHECK_MEAN(all, usual, 0.01 * usual, "size " + number(size) + ": ");
            }
        }
    });
}

double meanLuminance(const Picture& picture) {
    double sum = 0;
    for (const float3& light : picture.light) sum += luminance(light);
    return sum / picture.light.size();
}

double rmsLuminanceDifference(const Picture& a, const Picture& b) {
    double sum = 0;
    for (size_t i = 0; i < a.light.size(); ++i) sum += square(luminance(a.light[i]) - luminance(b.light[i]));
    return std::sqrt(sum / a.light.size());
}

Picture exposePicture(const std::shared_ptr<const World>& world, const View& view, Settings settings, int step = 16) {
    Exposure exposure(world, view, settings);
    while (exposure.expose(step)) {}
    return exposure.picture();
}

void testExposure() {
    const std::shared_ptr<const World> world = smallStudio();
    const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 96, 64);
    test("picture: the seed and nothing else decides the noise", [&] {
        Settings settings = fewThreads();
        settings.samplesPerPixel = 24;
        settings.seed = 3;
        const Picture usual = exposePicture(world, view, settings);
        auto same = [&](const Picture& other) {
            return std::memcmp(usual.light.data(), other.light.data(), usual.light.size() * sizeof(float3)) == 0;
        };
        CHECK(same(exposePicture(world, view, settings)));
        CHECK_MSG(same(exposePicture(world, view, settings, 5)), "in other steps");
        settings.threads = 1;
        CHECK_MSG(same(exposePicture(world, view, settings)), "with one thread");
        settings.seed = 4;
        CHECK(!same(exposePicture(world, view, settings)));
        const std::vector<unsigned char> print = develop(usual), again = develop(usual, 1);
        CHECK(print.size() == static_cast<size_t>(3 * view.width * view.height) && print == again);
    });
    test("picture: four times the samples, half the noise, and never another brightness", [&] {
        Settings settings = fewThreads();
        settings.samplesPerPixel = 8192;
        settings.seed = 900;
        const Picture truth = exposePicture(world, view, settings);
        std::vector<double> errors, counts;
        for (int samples : {4, 16, 64, 256}) {
            double squares = 0;
            Tally brightness;
            for (uint32_t seed = 1; seed <= 24; ++seed) {
                settings.samplesPerPixel = samples;
                settings.seed = seed;
                const Picture one = exposePicture(world, view, settings);
                squares += square(static_cast<float>(rmsLuminanceDifference(one, truth)));
                brightness.add(meanLuminance(one));
            }
            errors.push_back(std::log2(std::sqrt(squares / 24)));
            counts.push_back(std::log2(samples));
            CHECK_NEAR(brightness.mean(), meanLuminance(truth),
                       7 * brightness.standardError() + 0.001 * meanLuminance(truth), number(samples) + " samples: ");
        }
        for (size_t i = 1; i < errors.size(); ++i) {
            const double slope = (errors[i] - errors[i - 1]) / (counts[i] - counts[i - 1]);
            CHECK_MSG(slope < -0.42 && slope > -1.05,
                      "from " + number(std::exp2(counts[i - 1])) + " samples on the noise falls with the power " +
                      number(slope) + ", wanted -0.5 or better");
        }
    });
    test("picture: stopping where it looks clean does not darken it", [&] {
        Settings settings = fewThreads();
        settings.samplesPerPixel = 4096;
        settings.seed = 77;
        const Picture truth = exposePicture(world, view, settings);
        settings.samplesPerPixel = 0;
        Tally off;
        double noise = 0, spent = 0;
        for (uint32_t seed = 1; seed <= 6; ++seed) {
            settings.seed = seed;
            Exposure exposure(world, view, settings);
            while (exposure.expose(16)) {}
            const Picture one = exposure.picture();
            off.add(meanLuminance(one) / meanLuminance(truth) - 1);
            double squares = 0;
            for (size_t i = 0; i < one.light.size(); ++i) {
                const float brightness = filmBrightnessOf(luminance(one.light[i]));
                squares += square(255 * (brightness - filmBrightnessOf(luminance(truth.light[i]))));
            }
            noise += std::sqrt(squares / one.light.size()) / 6;
            spent += exposure.samplesPerPixel() / 6;
            CHECK(exposure.done() && exposure.nonFiniteSamples() == 0);
        }
        CHECK_MSG(std::fabs(off.mean()) < 0.003 + 7 * off.standardError(),
                  "brightness off by " + number(100 * off.mean()) + "%");
        CHECK_MSG(noise < 1.6,
                  "the picture that says it is clean is off by " + number(noise) + " levels, after " + number(spent) +
                  " samples");
    });
    test("picture: bright light is not cut off", [] {
        const auto bright = std::make_shared<World>();
        addPaperFloor(*bright, 0.5f);
        addSoftbox(*bright, makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, {1e4, 1e4, 1e4}, 0, 0.3));
        bright->finish();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 4096;
        settings.mostBounces = 1;
        const View closeUp = viewOf({0.3, -0.2, 0.5}, {0, 0, 0}, 0.0005, 16, 16);
        const double light = meanLuminance(exposePicture(bright, closeUp, settings));
        const double exact = 1e4 * 0.5 / 3.14159265 * 0.4911567;
        CHECK_MSG(std::fabs(light / exact - 1) < 0.005,
                  "the picture has " + number(light) + ", the exact answer is " + number(exact));
    });
    test("picture: light that seldom comes up is waited for", [] {
        const auto dim = std::make_shared<World>();
        lightRoomEvenly(*dim, 0.17f);
        dim->place(dim->add(ball(1, 200, 0.001, true, true).shape()), Mat4(), kGreyPlastic);
        dim->finish();
        const View inside = viewOf({0, 0, 0}, {0.3, 1, -0.4}, 1.2, 32, 32);
        Settings settings = fewThreads();
        settings.samplesPerPixel = 2048;
        settings.seed = 77;
        const double truth = meanLuminance(exposePicture(dim, inside, settings));
        settings.samplesPerPixel = 0;
        Tally light;
        double spent = 0;
        for (uint32_t seed = 1; seed <= 4; ++seed) {
            settings.seed = seed;
            Exposure exposure(dim, inside, settings);
            while (exposure.expose(1)) {}
            light.add(meanLuminance(exposure.picture()));
            spent += exposure.samplesPerPixel() / 4;
        }
        CHECK_MSG(std::fabs(light.mean() / truth - 1) < 0.10,
                  "stopping by itself gives " + number(light.mean()) + ", a fixed number of samples " + number(truth) +
                  ", after " + number(spent) + " samples");
    });
    test("picture: told to stop, it stops at once and keeps what it has", [&] {
        Settings settings = fewThreads();
        settings.samplesPerPixel = 1 << 20;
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
    test("picture: things are where Studio's camera shows them", [&] {
        const Vec3 eye{0.62, -0.62, 0.40}, target{0.10, 0, 0.12};
        const double fov = 38 * kTwoPi / 360;
        const int width = 320, height = 200;
        const Vec3 forward = normalize(target - eye);
        const Vec3 levelRight = normalize(cross(forward, {0, 0, 1}));
        const Vec3 levelUp = cross(levelRight, forward);
        for (const double leans : {0.0, 45 * kTwoPi / 360, -110 * kTwoPi / 360}) {
            const Vec3 right = levelRight * std::cos(leans) + levelUp * std::sin(leans);
            const Vec3 up = levelUp * std::cos(leans) - levelRight * std::sin(leans);
            const auto projectAsViewCamera = [&](Vec3 point) {
                const Vec3 fromEye = point - eye;
                const double depth = dot(fromEye, forward), reach = std::tan(fov / 2);
                const double x = (dot(fromEye, right) / (depth * reach * width / height) + 1) / 2 * width;
                const double y = (1 - dot(fromEye, up) / (depth * reach)) / 2 * height;
                return std::pair<double, double>{x, y};
            };
            const View camera = leans == 0 ? viewOf(eye, target, fov, width, height)
                                           : viewOf(eye, target, fov, width, height, up);
            for (const Vec3 at :
                 {Vec3{0.1, 0, 0.12}, Vec3{0.25, 0.15, 0.2}, Vec3{-0.1, -0.1, 0.0}, Vec3{0.2, -0.25, 0.3}}) {
                World onlyABall;
                const int small = onlyABall.add(ball(0.004f, 12).shape());
                onlyABall.place(small, translation(at), {vec3(1), vec3(0), 0.5f, 0, kPlain});
                onlyABall.finish();
                double hits = 0, sumX = 0, sumY = 0;
                for (uint y = 0; y < static_cast<uint>(height); ++y) {
                    for (uint x = 0; x < static_cast<uint>(width); ++x) {
                        for (uint i = 0; i < 16; ++i) {
                            Random random = randomFor(x, y, i, 1);
                            World::Hit hit;
                            if (!onlyABall.nearest(cameraRay(camera, x, y, random), hit)) continue;
                            hits += 1;
                            sumX += x + 0.5;
                            sumY += y + 0.5;
                        }
                    }
                }
                const auto [wantedX, wantedY] = projectAsViewCamera(at);
                CHECK(hits > 50);
                CHECK_NEAR(sumX / hits, wantedX, 0.25, "across: ");
                CHECK_NEAR(sumY / hits, wantedY, 0.25, "down: ");
            }
        }
    });
    test("picture: looking straight down, and from inside a thing, every number is a number", [&] {
        const struct {
            Vec3 eye, target;
        } looks[] = {{{0, 0, 0.8}, {0, 0, 0}}, {{0, 0, 0.1}, {0.3, 0, 0.1}}, {{0, 0, -0.5}, {0, 0, 0}}};
        for (const auto& [eye, target] : looks) {
            Settings settings = fewThreads();
            settings.samplesPerPixel = 8;
            Exposure exposure(world, viewOf(eye, target, 0.6, 48, 32), settings);
            while (exposure.expose(8)) {}
            CHECK_MSG(exposure.nonFiniteSamples() == 0,
                      number(exposure.nonFiniteSamples()) + " samples lost, eye at " + number(eye.x) + ", " +
                      number(eye.y) + ", " + number(eye.z));
        }
    });
}

}

int main(int argc, char** argv) {
    const bool broken = argc > 1 && std::strcmp(argv[1], "--broken") == 0;
    if (argc > 1 + broken) g_only = argv[1 + broken];
#ifdef TEST_MESHES
    const std::string meshes = TEST_MESHES;
#else
    const std::string meshes;
#endif
    const double started = seconds();
    if (!broken) {
        testTrees(meshes);
        testPinholes(meshes);
        testSurfaces();
        testPatterns();
        testLight(meshes);
        testExposure();
    }
    testEngines(meshes, broken);
    if (!broken) testJob();
    std::printf("\n%d tests, %d checks, %d failed, in %.1f s.\n", g_tests, g_checks, g_failures, seconds() - started);
    if (!g_tests) {
        std::printf("No test has that in its name.\n");
        return 1;
    }
    std::printf(g_failures ? "%d of the tests failed.\n" : "All path tracer tests passed.\n", g_testsFailed);
    return g_failures ? 1 : 0;
}
