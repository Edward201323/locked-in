#include <array>
#include <filesystem>
#include <set>

#include "engine_tests.h"
#include "ending_tests.h"
#include "job_tests.h"
#include "camera_lens_tests.h"
#include "lens_tests.h"
#include "wrist_blur_tests.h"
#include "wrist_sensor_tests.h"
#include "normals.h"
#include "pathtracer/room_photo.h"
#include "pathtracer/screws_and_pinholes.h"
#include "pathtracer_testing.h"
#include "photo_room_tests.h"
#include "styles/studio/light_rig.h"

namespace {

void compareTreeWithBruteForce(const Shape& shape, int rays, uint64_t seed, const std::string& where,
                               int allowedRoundingMistakes = 0) {
    const float size = brightest(simd::max(abs(shape.box().low), abs(shape.box().high)));
    std::atomic<int> wrong{0}, wrongBlocked{0}, hit{0};
    const auto compareRay = [&](const Ray& ray) {
        Shape::Hit byTree, byBruteForce;
        const bool treeHits = shape.nearest(ray, byTree), anythingHit = shape.nearestByBruteForce(ray, byBruteForce);
        const float directionLength = simd::length(ray.direction);
        if (std::min(byTree.distance, byBruteForce.distance) * directionLength < 1e-6f * size) return;
        const float rounding = 2e-6f * (byBruteForce.distance + brightest(abs(ray.origin)) / directionLength);
        const bool otherDistance = std::fabs(byTree.distance - byBruteForce.distance) > rounding;
        if (treeHits != anythingHit || (treeHits && otherDistance)) ++wrong;
        if (!anythingHit) {
            if (shape.blocked(ray, kNoHitDistanceMetres)) ++wrongBlocked;
            return;
        }
        ++hit;
        const float justBefore = byBruteForce.distance - 2 * rounding, justPast = byBruteForce.distance + 2 * rounding;
        if ((justBefore > 0 && shape.blocked(ray, justBefore)) || !shape.blocked(ray, justPast)) ++wrongBlocked;
    };
    const int kParts = 64;
    inParallel(kParts, kThreads, [&](int part) {
        IndependentDice dice(seed * 1000 + part);
        for (int i = 0; i < rays / kParts + 1; ++i) compareRay(trickyRay(shape, dice));
    });
    CHECK_MSG(wrong <= allowedRoundingMistakes, where + number(wrong) + " of " + number(rays) +
                                                    " rays found something else than asking every triangle does");
    CHECK_MSG(wrongBlocked <= allowedRoundingMistakes, where + number(wrongBlocked) + " shadow rays disagree");
    CHECK_MSG(hit > rays / 20, where + "only " + number(hit) + " rays hit anything, so this tested little");
}

void testTreeAgainstEveryTriangle() {
    test("rays: through the tree or asking every triangle, the same is hit", [] {
        compareTreeWithBruteForce(*randomSoup(3000, 1, 1, 0.08f).shape(), 200000, 1, "small triangles: ");
        compareTreeWithBruteForce(*randomSoup(300, 2, 1, 1.0f).shape(), 200000, 2,
                                  "big triangles that cut each other: ");
        compareTreeWithBruteForce(*ball(1, 24).shape(), 200000, 3, "a ball: ");
    });
}

void testShapesHardToSplit() {
    test("rays: shapes that are hard to split", [] {
        TriangleSoup sameTriangle, flatRow, slivers, oneTriangle;
        for (int i = 0; i < 500; ++i) sameTriangle.addTriangle(vec3(-1, -1, 0), vec3(1, -1, 0), vec3(0, 2, 0));
        for (int i = 0; i < 500; ++i) flatRow.addTriangle(vec3(i, 0, 0), vec3(i + 0.5f, 0, 0), vec3(i, 1, 0));
        IndependentDice dice(5);
        for (int i = 0; i < 500; ++i) {
            const float3 from = dice.inBox(1), to = dice.inBox(1);
            slivers.addTriangle(from, to, from + dice.inBox(1e-5f));
        }
        const TriangleSoup backToBack = trianglesBackToBack(dice);
        compareTreeWithBruteForce(*sameTriangle.shape(), 50000, 11, "500 times the same triangle: ");
        compareTreeWithBruteForce(*flatRow.shape(), 50000, 12, "a long flat row: ");
        compareTreeWithBruteForce(*slivers.shape(), 100000, 13, "slivers: ", 3);
        compareTreeWithBruteForce(*backToBack.shape(), 100000, 14, "every triangle twice, back to back: ");
        compareTreeWithBruteForce(*flatGrid().shape(), 100000, 15, "a flat grid in the plane of its box: ");
        oneTriangle.addTriangle(vec3(-1, -1, 0), vec3(1, -1, 0), vec3(0, 2, 0));
        compareTreeWithBruteForce(*oneTriangle.shape(), 20000, 16, "one triangle: ");
    });
}

void testTinyHugeAndFarAway() {
    test("rays: tiny, huge and far away", [] {
        for (float size : {1e-4f, 1e4f}) {
            TriangleSoup soup = randomSoup(1000, 3, size, 0.1f * size);
            compareTreeWithBruteForce(*soup.shape(), 100000, 21, "size " + number(size) + ": ");
        }
        TriangleSoup far = randomSoup(1000, 4, 1, 0.1f);
        for (size_t i = 0; i < far.vertices.size(); i += kFloatsPerVertex) far.vertices[i] += 1000;
        compareTreeWithBruteForce(*far.shape(), 100000, 22, "a kilometre from the origin: ");
    });
}

void testTrianglesWithoutArea() {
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
        world.place(0, Mat4(), kPureWhitePlastic);
        world.finish();
        const Ray down{vec3(0, 0, 1), vec3(0, 0, -1)};
        World::Hit hit;
        CHECK(!world.nearest(down, hit));
        World empty;
        empty.finish();
        CHECK(!empty.nearest(down, hit) && !empty.blocked(down, kNoHitDistanceMetres));
    });
}

void testClosedBall() {
    test("rays: a closed ball is closed, also exactly at its corners and edges", [] {
        const auto shape = ball(1, 40).shape();
        std::atomic<int> escaped{0};
        inParallel(64, kThreads, [&](int part) {
            IndependentDice dice(700 + part);
            for (int i = 0; i < 20000; ++i) {
                Shape::Hit hit;
                escaped += !shape->nearest(rayFromInsideUnitBall(*shape, aimOfRay(i), dice), hit);
            }
        });
        CHECK_MSG(escaped == 0, number(escaped) + " of 1280000 rays got out");
    });
}

void testManyTurnedThings() {
    test("rays: things in many places, turned and scaled", [] {
        IndependentDice dice(9);
        const World world = worldInManyPlaces(dice);
        int wrong = 0, hits = 0;
        for (int i = 0; i < 20000; ++i) {
            const Ray ray = rayAmongManyPlaces(i, dice);
            World::Hit byTree, byBruteForce;
            const bool treeHits = world.nearest(ray, byTree),
                       anythingHit = world.nearestByBruteForce(ray, byBruteForce);
            const bool otherDistance = std::fabs(byTree.distance - byBruteForce.distance) > 1e-5f;
            wrong += treeHits != anythingHit || (treeHits && otherDistance);
            wrong += world.blocked(ray, 0.7f) != world.blockedByBruteForce(ray, 0.7f);
            hits += anythingHit;
        }
        CHECK_MSG(wrong == 0, number(wrong) + " rays differ");
        CHECK_MSG(hits > 5000, number(hits));
    });
}

void testRealParts(const std::string& meshes) {
    test("rays: the real parts of the arm", [&] {
        for (const char* name : {"upper_arm_so101_v1", "sts3215_03a_v1", "moving_jaw_so101_v1"}) {
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(meshes + "/" + name + ".stl", mesh, error), error);
            compareTreeWithBruteForce(shapeLike(mesh), 20000, 31, std::string(name) + ": ");
        }
    });
}

void testTrees(const std::string& meshes) {
    testTreeAgainstEveryTriangle();
    testShapesHardToSplit();
    testTinyHugeAndFarAway();
    testTrianglesWithoutArea();
    testClosedBall();
    testManyTurnedThings();
    if (meshes.empty()) return;
    testRealParts(meshes);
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

const float kMillimetresPerMetre = 1000;
const double kNoPlasticMm = 1e9;

Ray rayInMillimetres(Vec3 from, Vec3 direction) { return {toFloat(from) / kMillimetresPerMetre, toFloat(direction)}; }

double medianFaceDistanceMm(const Shape& part, Vec3 from, Vec3 direction) {
    const double kRingAroundHoleMm = 1.1;
    const Vec3 side = normalize(cross(direction, std::fabs(direction.x) < 0.7 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
    const Vec3 other = cross(direction, side);
    std::vector<double> meansOfOppositeRays;
    for (int i = 0; i < 8; ++i) {
        const double turn = kTwoPi * i / 16;
        const Vec3 offset = side * (kRingAroundHoleMm * std::cos(turn)) + other * (kRingAroundHoleMm * std::sin(turn));
        Shape::Hit one, two;
        const bool both = part.nearest(rayInMillimetres(from + offset, direction), one) &&
                          part.nearest(rayInMillimetres(from - offset, direction), two);
        const float mean = (one.distance + two.distance) / 2 * kMillimetresPerMetre;
        meansOfOppositeRays.push_back(both ? mean : kNoPlasticMm);
    }
    std::sort(meansOfOppositeRays.begin(), meansOfOppositeRays.end());
    return (meansOfOppositeRays[3] + meansOfOppositeRays[4]) / 2;
}

double checkPinholeAndMeasureFillingMm3(const Shape& before, const Shape& after, const std::string& part, Vec3 from,
                                        Vec3 to, bool blind) {
    const double kPinholeRadiusMm = 0.75;
    const Vec3 inward = normalize(to - from);
    const Vec3 ends[2] = {from, to};
    const Vec3 directions[2] = {inward, inward * -1};
    const Vec3 startsOutside[2] = {from - inward, to + inward};
    const double faceDistances[2] = {medianFaceDistanceMm(before, startsOutside[0], directions[0]),
                                     blind ? 1 : medianFaceDistanceMm(before, startsOutside[1], directions[1])};
    const double depth = length(startsOutside[1] - startsOutside[0]) - faceDistances[0] - faceDistances[1];
    const int openEnds = blind ? 1 : 2;
    for (int end = 0; end < openEnds; ++end) {
        const std::string which =
            part + ", " + number(ends[end].x) + " " + number(ends[end].y) + " " + number(ends[end].z) + ": ";
        const auto plasticBehindFaceMm = [&](const Shape& shape) {
            Shape::Hit hit;
            const bool found = shape.nearest(rayInMillimetres(startsOutside[end], directions[end]), hit);
            return found ? hit.distance * kMillimetresPerMetre - faceDistances[end] : kNoPlasticMm;
        };
        const double open = plasticBehindFaceMm(before);
        CHECK_MSG(blind ? std::fabs(open - depth) < 0.5 : open > depth,
                  which + "no such hole in the file: plastic " + number(open) + " mm in, of " + number(depth));
        const double plug = plasticBehindFaceMm(after);
        CHECK_MSG(std::fabs(plug) < 0.5, which + "still open: plastic " + number(plug) + " mm behind the face");
    }
    return kTwoPi / 2 * kPinholeRadiusMm * kPinholeRadiusMm * depth;
}

void testPinholes(const std::string& meshes) {
    test("pinholes: closed in the three parts that have them, and every part is as whole as before", [&] {
        std::set<std::string> withPinholes, seen;
        for (const PinholeRow& row : kPinholeRowsMm) withPinholes.insert(row.part);
        for (const auto& file : std::filesystem::directory_iterator(meshes)) {
            if (file.path().extension() != ".stl") continue;
            const std::string name = file.path().stem().string();
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(file.path().string(), mesh, error), error);
            const Mesh closed = closePinholes(mesh);
            CHECK_MSG(openEdges(closed) == openEdges(mesh), name + ": " + number(openEdges(closed)) +
                                                                " open edges, and " + number(openEdges(mesh)) +
                                                                " in the file");
            const Shape before = shapeLike(mesh), after = shapeLike(closed);
            CHECK_MSG(after.closed() == before.closed(),
                      name + ": the tracer takes it for another kind of thing than before");
            if (!withPinholes.count(name)) {
                CHECK_MSG(closed.vertices == mesh.vertices, name + " has no pinholes, and yet it is changed");
                continue;
            }
            seen.insert(name);
            double filledMm3 = 0;
            for (const PinholeRow& row : kPinholeRowsMm) {
                if (name != row.part) continue;
                for (int i = 0; i < row.count; ++i) {
                    const Vec3 from = row.from + row.step * i, to = row.to + row.step * i;
                    filledMm3 += checkPinholeAndMeasureFillingMm3(before, after, name, from, to, row.blind);
                }
            }
            CHECK_NEAR(cubicMillimetresOf(closed) - cubicMillimetresOf(mesh), filledMm3, 0.2 * filledMm3,
                       name + ", mm3 of plastic more: ");
        }
        CHECK_MSG(seen == withPinholes, "only " + number(seen.size()) + " of the parts with pinholes are there");
    });
}

const int kReflectanceCosineCount = 7;
const double kReflectanceCosines[kReflectanceCosineCount] = {1.0, 0.9, 0.7, 0.5, 0.3, 0.1, 0.03};
const struct {
    double roughness, reflectanceAtCosine[kReflectanceCosineCount];
} kGgxSmithReflectanceFromNumpy[] = {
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

struct TestMaterial {
    const char* name;
    float3 matte, mirror;
};
const TestMaterial kMaterials[] = {{"white plastic", vec3(1), vec3(0.04f)},
                                   {"the arm's plastic", vec3(0.80f, 0.788f, 0.755f), vec3(0.04f)},
                                   {"black plastic", vec3(0), vec3(0.04f)},
                                   {"white metal", vec3(0), vec3(1)},
                                   {"steel", vec3(0), vec3(0.62f, 0.61f, 0.59f)}};

std::string describe(const TestMaterial& material, float roughness, double cosine) {
    return std::string(material.name) + ", roughness " + number(roughness) + ", cosine " + number(cosine) + ": ";
}

void testReflectanceTable() {
    test("surfaces: the table of rough reflection is the exact one", [] {
        for (const auto& [roughness, reflectanceAtCosine] : kGgxSmithReflectanceFromNumpy) {
            for (int i = 0; i < kReflectanceCosineCount; ++i) {
                const double cosine = kReflectanceCosines[i];
                const float2 got = coatReflectanceAt(coatReflectanceTable().data(), static_cast<float>(cosine),
                                                     static_cast<float>(roughness));
                CHECK_NEAR(got.x + got.y, reflectanceAtCosine[i], 0.006,
                           "roughness " + number(roughness) + ", cosine " + number(cosine) + ": ");
            }
        }
    });
}

Tally sampledShareOfReflectedLight(const Reflection& reflection) {
    const float2* const coatReflectance = coatReflectanceTable().data();
    std::vector<Tally> parts(32);
    inParallel(32, kThreads, [&](int part) {
        Tally share;
        for (int i = 0; i < 6000; ++i) {
            Random random = randomFor(static_cast<uint>(i), static_cast<uint>(part), 1, 77);
            const float3 to = randomReflectedDirection(reflection, random);
            const ReflectedLight back = reflectedTowardEye(reflection, to, coatReflectance);
            share.add(back.probabilityDensity > 0 ? back.all.y / back.probabilityDensity : 0.0);
        }
        parts[part] = share;
    });
    Tally all;
    for (const Tally& part : parts) all.add(part);
    return all;
}

void testReflectedEnergy() {
    test("surfaces: no more light comes back than went in, and from white all of it", [] {
        for (const TestMaterial& material : kMaterials) {
            const bool isWhite = material.matte.y == 1 || material.mirror.y == 1;
            for (float roughness : {0.03f, 0.1f, 0.27f, 0.42f, 0.54f, 0.8f, 1.0f}) {
                const Surface surface = surfaceLike(material.matte, material.mirror, roughness);
                for (double cosine : {1.0, 0.7, 0.3, 0.1, 0.02}) {
                    const Tally share = sampledShareOfReflectedLight(
                        reflectionOf(surface, directionAt(cosine), coatReflectanceTable().data()));
                    const std::string where = describe(material, roughness, cosine);
                    if (isWhite) {
                        CHECK_MEAN(share, 1.0, 0.015, where);
                        continue;
                    }
                    CHECK_MSG(share.mean() <= 1 + kAllowedStandardErrors * share.standardError(),
                              where + number(share.mean()));
                    CHECK_MSG(share.mean() > 0.012, where + number(share.mean()));
                }
            }
        }
    });
}

void testReciprocity() {
    test("surfaces: the same both ways", [] {
        const float2* const coatReflectance = coatReflectanceTable().data();
        IndependentDice dice(41);
        for (int i = 0; i < 20000; ++i) {
            const TestMaterial& material = kMaterials[i % 5];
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
}

const int kHeightBins = 16, kAzimuthBins = 24;
const int kBinBelowSurface = kHeightBins * kAzimuthBins;

struct BinnedProbabilities {
    std::vector<double> bins = std::vector<double>(kBinBelowSurface + 1);
    double sumAboveSurface = 0;
};

BinnedProbabilities integrateDensity(const Reflection& reflection) {
    const float2* const coatReflectance = coatReflectanceTable().data();
    const int kStepsPerBin = 60;
    const int heightSteps = kHeightBins * kStepsPerBin, azimuthSteps = kAzimuthBins * kStepsPerBin;
    BinnedProbabilities probabilities;
    for (int up = 0; up < heightSteps; ++up) {
        for (int around = 0; around < azimuthSteps; ++around) {
            const float3 to = directionAt((up + 0.5) / heightSteps, (around + 0.5) / azimuthSteps * kTwoPi);
            const float density = reflectedTowardEye(reflection, to, coatReflectance).probabilityDensity;
            const double probability = density * kTwoPi / heightSteps / azimuthSteps;
            probabilities.bins[up / kStepsPerBin * kAzimuthBins + around / kStepsPerBin] += probability;
            probabilities.sumAboveSurface += probability;
        }
    }
    probabilities.bins[kBinBelowSurface] = std::max(1 - probabilities.sumAboveSurface, 0.0);
    return probabilities;
}

int binOf(float3 direction) {
    if (!(direction.z > 0)) return kBinBelowSurface;
    double azimuthShare = std::atan2(direction.y, direction.x) / kTwoPi;
    azimuthShare -= std::floor(azimuthShare);
    const int up = std::min(static_cast<int>(direction.z * kHeightBins), kHeightBins - 1);
    const int around = std::min(static_cast<int>(azimuthShare * kAzimuthBins), kAzimuthBins - 1);
    return up * kAzimuthBins + around;
}

void compareSamplesWithDensity(const Reflection& reflection, const std::string& where) {
    const int kSamples = 400000;
    const double kLeastExpectedInCell = 25, kChanceSumSlack = 0.005;
    const BinnedProbabilities probabilities = integrateDensity(reflection);
    std::vector<double> got(probabilities.bins.size());
    for (int i = 0; i < kSamples; ++i) {
        Random random = randomFor(static_cast<uint>(i), 5, 0, 3);
        ++got[binOf(randomReflectedDirection(reflection, random))];
    }
    double chiSquared = 0, gotInRareCells = 0, expectedInRareCells = 0;
    int cells = 0;
    for (size_t i = 0; i < got.size(); ++i) {
        const double expected = probabilities.bins[i] * kSamples;
        if (expected < kLeastExpectedInCell) {
            gotInRareCells += got[i];
            expectedInRareCells += expected;
            continue;
        }
        const double off = std::max(std::fabs(got[i] - expected) - kChanceSumSlack * expected, 0.0);
        chiSquared += off * off / expected;
        ++cells;
    }
    const double limit = cells + kAllowedStandardErrors * std::sqrt(2.0 * cells) + 15;
    CHECK_MSG(chiSquared < limit, where + "chi squared " + number(chiSquared) + " over " + number(cells) +
                                      " cells, at most " + number(limit));
    CHECK_MSG(std::fabs(gotInRareCells - expectedInRareCells) < 0.01 * kSamples,
              where + number(gotInRareCells) + " in the rare cells, wanted " + number(expectedInRareCells));
    CHECK_MSG(probabilities.sumAboveSurface < 1.01,
              where + "the chances add up to " + number(probabilities.sumAboveSurface));
}

void testDistributionOfDirections() {
    test("surfaces: directions come as often as they are said to", [] {
        for (const TestMaterial& material : kMaterials) {
            for (float roughness : {0.2f, 0.42f, 0.8f}) {
                const Surface surface = surfaceLike(material.matte, material.mirror, roughness);
                for (double cosine : {0.95, 0.5, 0.15}) {
                    compareSamplesWithDensity(reflectionOf(surface, directionAt(cosine), coatReflectanceTable().data()),
                                              describe(material, roughness, cosine));
                }
            }
        }
    });
}

void testDirectionsOffPrintLines() {
    test("surfaces: directions come as often as they are said to off the tilted sides of print lines too", [] {
        for (bool isTranslucent : {false, true}) {
            for (double lean : {-0.5, -0.25, 0.25, 0.5}) {
                for (const Vec3& along : {Vec3{1, 0, 0}, Vec3{0, 1, 0}}) {
                    Surface surface = surfaceLike(vec3(0.7f), vec3(0.04f), 0.5f);
                    surface.facetNormal = vec3(0, 0, 1);
                    surface.normal = toFloat(normalize(Vec3{0, 0, 1} + along * lean));
                    surface.hasPrintLines = 1.0f;
                    surface.isTranslucent = isTranslucent;
                    for (double cosine : {0.95, 0.7, 0.5}) {
                        Reflection reflection = reflectionOf(surface, directionAt(cosine), coatReflectanceTable().data());
                        if (isTranslucent) reflection.mirrorProbability = 1.0f;
                        compareSamplesWithDensity(
                            reflection, number(lean) + (along.x > 0 ? " toward the eye, " : " to the side, ") + number(cosine) + ": ");
                    }
                }
            }
        }
    });
}

void testExtremeAngles() {
    test("surfaces: along the surface and straight on, every number is a number", [] {
        const float2* const coatReflectance = coatReflectanceTable().data();
        IndependentDice dice(43);
        int bad = 0;
        for (int i = 0; i < 300000; ++i) {
            const TestMaterial& material = kMaterials[i % 5];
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

void testSurfaces() {
    testReflectanceTable();
    testReflectedEnergy();
    testReciprocity();
    testDistributionOfDirections();
    testDirectionsOffPrintLines();
    testExtremeAngles();
}

const float3 kPatternedBoxColor = vec3(0.6f, 0.4f, 0.2f);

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
                    {kPatternedBoxColor, along, 0.5f, isMetal ? 1.0f : 0.0f, kind});
        world.finish();
    }
    Surface seenFromAbove(Vec3 pointOnSurface, Vec3 outward, float pixelMetres = 0.0f) const {
        const Vec3 from = transformPoint(worldFromPart, pointOnSurface + outward * 0.05);
        const float3 toEye = toFloat(normalize(from - transformPoint(worldFromPart, pointOnSurface)));
        Found found;
        const Placement* placement = nullptr;
        CHECK(world.nearestPoint({toFloat(from), -toEye}, found, placement));
        return placement ? surfaceOf(found, *placement, world.room, toEye, true, 0.0f, pixelMetres) : Surface();
    }
};

const Vec3 kUp{0, 0, 1};
const Vec3 kPatternedBoxSize{0.09, 0.05, 0.04};

void testWoodGrainAtEdges() {
    test("patterns: the grain of wood goes through a box, so it lines up at every edge", [] {
        const Vec3 kRight{1, 0, 0}, kFront{0, -1, 0};
        for (const float3& along : {vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1)}) {
            const PatternedBox box(kPatternedBoxSize, kWood, along, Mat4(), {1, 1, 1});
            const Vec3 half = box.halfSize;
            const double kAside = 1e-6;
            double farthest = 0, least = 1, most = 0;
            for (int i = 0; i < 2000; ++i) {
                const double t = (i + 0.5) / 1000 - 1;
                const struct {
                    Vec3 one, outOfOne, other, outOfOther;
                } edges[] = {
                    {{t * half.x, kAside - half.y, half.z}, kUp, {t * half.x, -half.y, half.z - kAside}, kFront},
                    {{half.x - kAside, t * half.y, half.z}, kUp, {half.x, t * half.y, half.z - kAside}, kRight},
                    {{half.x - kAside, -half.y, t * half.z}, kFront, {half.x, kAside - half.y, t * half.z}, kRight}};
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
}

void testPatternsFollowThePart() {
    test("patterns: they move and turn with the part, and are as big in a mesh that is stretched", [] {
        const Vec3 size = kPatternedBoxSize;
        const Mat4 elsewhere = translation({0.3, -0.2, 0.1}) * rotationFromRpy(0.4, 1.1, -2.3);
        for (LookKind kind : {kWood, kBrushedMetal, kPrintedThing}) {
            const PatternedBox still(size, kind, vec3(1, 0, 0), Mat4(), {1, 1, 1});
            const PatternedBox moved(size, kind, vec3(1, 0, 0), elsewhere, {1, 1, 1});
            const PatternedBox stretched(size, kind, vec3(1, 0, 0), elsewhere, size);
            double farthest = 0;
            const auto compareAt = [&](Vec3 point) {
                const Surface here = still.seenFromAbove(point, kUp);
                const Vec3 normal{here.normal.x, here.normal.y, here.normal.z};
                const float3 turnedNormal =
                    toFloat(transformPoint(elsewhere, normal) - transformPoint(elsewhere, {0, 0, 0}));
                for (const PatternedBox* box : {&moved, &stretched}) {
                    const Surface there = box->seenFromAbove(point, kUp);
                    const float3 colorChange = here.matte + here.mirror - there.matte - there.mirror;
                    farthest = std::max<double>(farthest, brightest(abs(colorChange)));
                    farthest = std::max<double>(farthest, brightest(abs(turnedNormal - there.normal)));
                }
            };
            for (int i = 0; i < 40; ++i) {
                for (int j = 0; j < 40; ++j) {
                    compareAt({((i + 0.5) / 20 - 1) * still.halfSize.x, ((j + 0.5) / 20 - 1) * still.halfSize.y,
                               still.halfSize.z});
                }
            }
            CHECK_MSG(farthest < 0.02, (kind == kWood ? "wood: " : kind == kPrintedThing ? "plastic: " : "metal: ") + number(farthest));
        }
    });
}

void testPatternsKeepTheColor() {
    test("patterns: on the whole a part keeps its own color", [] {
        for (LookKind kind : {kWood, kBrushedMetal}) {
            const PatternedBox box({0.3, 0.3, 0.3}, kind, vec3(1, 0, 0), Mat4(), {1, 1, 1});
            float3 sum = vec3(0);
            const int kSteps = 200;
            for (int i = 0; i < kSteps; ++i) {
                for (int j = 0; j < kSteps; ++j) {
                    const Vec3 p{((i + 0.5) / kSteps - 0.5) * 0.3, ((j + 0.5) / kSteps - 0.5) * 0.3, 0.15};
                    const Surface surface = box.seenFromAbove(p, kUp);
                    sum += kind == kWood ? surface.matte : surface.mirror;
                }
            }
            const float3 share = sum / static_cast<float>(kSteps * kSteps) / kPatternedBoxColor;
            for (int k = 0; k < 3; ++k) {
                CHECK_NEAR(share[k], 1, 0.1, (kind == kWood ? "wood: " : "metal: ") + number(k) + ": ");
            }
        }
    });
}

double roughnessRaMetres(const PatternedBox& box, Vec3 from, Vec3 across, Vec3 outward, double lineMetres) {
    const int kLines = 100, kSteps = 100;
    std::vector<double> slopes(kSteps, 0.0);
    for (int i = 0; i < kLines * kSteps; ++i) {
        const Vec3 at = from + across * ((i + 0.5) * lineMetres / kSteps);
        const float3 normal = box.seenFromAbove(at, outward).normal;
        slopes[i % kSteps] -= dot(normal, toFloat(across)) / dot(normal, toFloat(outward)) / kLines;
    }
    double drift = 0, height = 0, mean = 0, ra = 0;
    for (double slope : slopes) drift += slope / kSteps;
    std::vector<double> heights;
    for (double slope : slopes) heights.push_back(height += (slope - drift) * lineMetres / kSteps);
    for (double h : heights) mean += h / kSteps;
    for (double h : heights) ra += std::fabs(h - mean) / kSteps;
    return ra;
}

void testDepthOfPrintLines() {
    test("patterns: print lines are as deep as on real prints, and run the way the part was printed", [] {
        const double kLayerMetres = 0.0002, kStrokeMetres = 0.00042;
        const PatternedBox box(kPatternedBoxSize, kPrinted, vec3(0, 0, 1), Mat4(), {1, 1, 1});
        const Vec3 half = box.halfSize, kFront{0, -1, 0}, kAcrossTop = normalize(Vec3{1, 1, 0});
        const Vec3 onFront{0.001, -half.y, -0.012}, onTop{-0.01, -0.01, half.z};
        const double side = roughnessRaMetres(box, onFront, kUp, kFront, kLayerMetres);
        const double top = roughnessRaMetres(box, onTop, kAcrossTop, kUp, kStrokeMetres);
        const double alongLayer = roughnessRaMetres(box, onFront, {1, 0, 0}, kFront, kLayerMetres);
        CHECK_MSG(side > 9e-6 && side < 11e-6, "its side has a roughness Ra of " + number(1e6 * side) + " um");
        CHECK_MSG(top > 9e-6 && top < 23e-6, "its flat top has a roughness Ra of " + number(1e6 * top) + " um");
        CHECK_MSG(alongLayer < 1e-7, "along a layer Ra is " + number(1e6 * alongLayer) + " um");
    });
}

void testLinesOnThings() {
    test("patterns: lines on printed things are layers of 0.2 mm across their up, however a mesh is stretched", [] {
        const double kLayerMetres = 0.0002, kStrokeMetres = 0.00042;
        const Vec3 half = kPatternedBoxSize * 0.5, kFront{0, -1, 0}, kAcrossTop = normalize(Vec3{1, 1, 0});
        const Vec3 onFront{0.001, -half.y, -0.012}, onTop{-0.01, -0.01, half.z};
        for (const Vec3& stretch : {Vec3{1, 1, 1}, kPatternedBoxSize}) {
            const PatternedBox box(kPatternedBoxSize, kPrintedThing, vec3(0, 0, 1), Mat4(), stretch);
            const double side = roughnessRaMetres(box, onFront, kUp, kFront, kLayerMetres);
            const double top = roughnessRaMetres(box, onTop, kAcrossTop, kUp, kStrokeMetres);
            const double alongLayer = roughnessRaMetres(box, onFront, {1, 0, 0}, kFront, kLayerMetres);
            const std::string name = "stretched by " + number(stretch.x) + ": ";
            CHECK_MSG(side > 4e-6 && side < 6e-6, name + "its side has a roughness Ra of " + number(1e6 * side) + " um");
            CHECK_MSG(top > 8e-6 && top < 13e-6, name + "its top has a roughness Ra of " + number(1e6 * top) + " um");
            CHECK_MSG(alongLayer < 1e-7, name + "along a layer Ra is " + number(1e6 * alongLayer) + " um");
        }
    });
}

double shineOnFront(const Surface& surface, double degreesFromEye) {
    const int kAround = 12;
    const float3 toEye = vec3(0, -1, 0);
    const float2* coatReflectance = coatReflectanceTable().data();
    const Reflection reflection = reflectionOf(surface, toEye, coatReflectance);
    const double lean = degreesFromEye * M_PI / 180;
    double shine = 0;
    for (int i = 0; i < kAround; ++i) {
        const double around = 2 * M_PI * (i + 0.5) / kAround;
        const Vec3 toLight{std::sin(lean) * std::cos(around), -std::cos(lean), std::sin(lean) * std::sin(around)};
        const ReflectedLight light = reflectedTowardEye(reflection, toFloat(toLight), coatReflectance);
        shine += (light.all - light.matte).y / kAround;
    }
    return shine;
}

void checkLinesFinerThanAPixel(LookKind kind) {
    const int kPoints = 1000;
    const float kPixelMetres = 0.001f;
    const PatternedBox box(kPatternedBoxSize, kind, vec3(0, 0, 1), Mat4(), {1, 1, 1});
    const auto pointAt = [&](int i) { return Vec3{0.001, -box.halfSize.y, -0.012 + 0.02 * (i + 0.5) / kPoints}; };
    double brightest = 0;
    for (double degrees : {0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0}) {
        double wanted = 0, shown = 0, least = 1e9, most = 0;
        for (int i = 0; i < kPoints; ++i) {
            wanted += shineOnFront(box.seenFromAbove(pointAt(i), {0, -1, 0}), degrees) / kPoints;
            const double here = shineOnFront(box.seenFromAbove(pointAt(i), {0, -1, 0}, kPixelMetres), degrees);
            shown += here / kPoints;
            least = std::min(least, here);
            most = std::max(most, here);
        }
        brightest = std::max(brightest, wanted);
        const std::string at = (kind == kPrinted ? "arm, " : "thing, ") + number(degrees) + " degrees from the lamp: ";
        CHECK_MSG(std::fabs(shown - wanted) < 0.3 * brightest, at + number(shown) + " instead of " + number(wanted));
        CHECK_MSG(most - least < 0.5 * brightest, at + "from " + number(least) + " to " + number(most));
    }
}

void testPrintLinesFinerThanAPixel() {
    test("patterns: print lines finer than a pixel shine like all lines in that pixel together, without a pattern", [] {
        checkLinesFinerThanAPixel(kPrinted);
        checkLinesFinerThanAPixel(kPrintedThing);
    });
}

double matteLightOut(Surface surface, float3 toEye, LookKind kind, uint point) {
    const float2* coatReflectance = coatReflectanceTable().data();
    if (kind == kPrinted) {
        surface.isTranslucent = true;
        return (surface.matte * reflectionOf(surface, toEye, coatReflectance).coatTransmissionToEye).y;
    }
    const Reflection reflection = reflectionOf(surface, toEye, coatReflectance);
    Random random = randomFor(point, 0u, 0u, 3u);
    const float3 to = randomReflectedDirection(reflection, random);
    const ReflectedLight light = reflectedTowardEye(reflection, to, coatReflectance);
    return dot(to, surface.facetNormal) > 0 && light.probabilityDensity > 0 ? light.matte.y / light.probabilityDensity : 0.0;
}

void checkLightThroughHiddenLines(LookKind kind) {
    const int kPoints = 40000;
    const double kGoldenShare = 0.6180339887;
    const PatternedBox box(kPatternedBoxSize, kind, vec3(0, 0, 1), Mat4(), {1, 1, 1});
    for (double degrees : {0.0, 30.0, 45.0, 60.0, 70.0}) {
        const double lean = degrees * M_PI / 180;
        double wanted = 0, shown = 0;
        for (int i = 0; i < kPoints; ++i) {
            const double around = 2 * M_PI * i * kGoldenShare;
            const Vec3 toEye{std::sin(lean) * std::cos(around), -std::cos(lean), std::sin(lean) * std::sin(around)};
            const Vec3 at{0.001, -box.halfSize.y, -0.004 + 0.008 * (i + 0.5) / kPoints};
            const uint point = static_cast<uint>(i);
            wanted += matteLightOut(box.seenFromAbove(at, toEye), toFloat(toEye), kind, point);
            shown += matteLightOut(box.seenFromAbove(at, toEye, 0.001f), toFloat(toEye), kind, point);
        }
        const std::string at = (kind == kPrinted ? "arm, " : "thing, ") + number(degrees) + " degrees: ";
        CHECK_MSG(std::fabs(shown / wanted - 1) < 0.015, at + number(shown / wanted) + " times");
    }
}

void testLightThroughHiddenPrintLines() {
    test("patterns: as much light comes out of plastic at every angle, whether its print lines are seen or too fine", [] {
        checkLightThroughHiddenLines(kPrinted);
        checkLightThroughHiddenLines(kPrintedThing);
    });
}

void testShineOfHiddenPrintLines() {
    test("patterns: print lines on things reflect as much at every angle when they are too fine to see", [] {
        const int kPoints = 40000;
        const PatternedBox box(kPatternedBoxSize, kPrintedThing, vec3(0, 0, 1), Mat4(), {1, 1, 1});
        const float2* coatReflectance = coatReflectanceTable().data();
        for (const bool fromAbove : {true, false}) {
            for (double degrees : {0.0, 30.0, 45.0, 55.0, 65.0, 72.0}) {
                const double lean = degrees * M_PI / 180;
                const Vec3 toEye = fromAbove ? Vec3{0, -std::cos(lean), std::sin(lean)} : Vec3{std::sin(lean), -std::cos(lean), 0};
                const auto reflected = [&](float pixelMetres) {
                    double sum = 0;
                    for (int i = 0; i < kPoints; ++i) {
                        Random random = randomFor(static_cast<uint>(i), 0u, 0u, 3u);
                        const Vec3 at{0.001, -box.halfSize.y, -0.004 + 0.008 * (i + 0.5) / kPoints};
                        Surface surface = box.seenFromAbove(at, toEye, pixelMetres);
                        surface.isTranslucent = true;
                        Reflection reflection = reflectionOf(surface, toFloat(toEye), coatReflectance);
                        reflection.mirrorProbability = 1.0f;
                        const ReflectedLight light =
                            reflectedTowardEye(reflection, randomReflectedDirection(reflection, random), coatReflectance);
                        if (light.probabilityDensity > 0) sum += (light.all.y - light.matte.y) / light.probabilityDensity;
                    }
                    return sum / kPoints;
                };
                const double wanted = reflected(0.0f), shown = reflected(0.001f);
                CHECK_MSG(std::fabs(shown - wanted) < 0.005, number(degrees) + (fromAbove ? " degrees from above: " : " degrees from the side: ") +
                                                                 number(shown) + " instead of " + number(wanted));
            }
        }
    });
}

void testPatterns() {
    testLinesOnThings();
    testDepthOfPrintLines();
    testLightThroughHiddenPrintLines();
    testShineOfHiddenPrintLines();
    testPrintLinesFinerThanAPixel();
    testWoodGrainAtEdges();
    testPatternsFollowThePart();
    testPatternsKeepTheColor();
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

void testWhiteBallInEvenRoom() {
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
                world.place(world.add(ball(1, 60, 0, smooth ? Normals::Smooth : Normals::Flat).shape()), Mat4(), look);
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
}

void testWhiteThingWithPrintLines() {
    test("furnace: a white thing with print lines disappears in an even room", [] {
        World world;
        lightRoomEvenly(world, 1);
        world.place(world.add(ball(0.05f, 60, 0, Normals::Flat).shape()), Mat4(),
                    {vec3(1), vec3(0, 0, 1), 0.45f, 0, kPrintedThing});
        world.finish();
        const Shot shot = shoot(world, viewOf({0, -0.3, 0.1}, {0, 0, 0}, 0.36, 40, 40), 1000, 24);
        CHECK_MEAN(tallyOfAllPixels(shot), 1.0, 0.003, "");
        double worst = 0;
        for (const Tally& pixel : shot.pixels) {
            worst = std::max(worst, std::fabs(pixel.mean() - 1) - kAllowedStandardErrors * pixel.standardError());
        }
        CHECK_MSG(worst < 0.03, "one pixel is off by " + number(worst));
        CHECK(shot.nonFiniteSamples == 0);
    });
}

void testWhiteHollowBall() {
    test("furnace: a white hollow ball fills up with light through its opening", [] {
        const World world = whiteHollowBallInEvenRoom();
        const View inside = viewFromMiddleOfBall(24);
        const Shot endless = shoot(world, inside, 600, 100000);
        CHECK_MEAN(tallyOfAllPixels(endless), 1.0, 0.012, "to the end: ");
        const Shot usual = shoot(world, inside, 600, Settings().mostBounces);
        CHECK_MSG(tallyOfAllPixels(usual).mean() > 0.90, "only " + number(tallyOfAllPixels(usual).mean()) +
                                                             " of the light is left with the usual most of " +
                                                             number(Settings().mostBounces));
    });
}

void testSoftboxOnMatteFloor() {
    test("light: a rectangular softbox on a matte floor", [] {
        const struct {
            const char* name;
            Vec3 at;
            double lambertPolygonLight;
        } cases[] = {{"under its middle", {0, 0, 0}, kPolygonLightUnderSoftbox},
                     {"off to the side", {0.8, 0.2, 0}, 0.2282874},
                     {"far off", {4, 0, 0}, 0.0021653}};
        for (const auto& c : cases) {
            World world = floorUnderSoftbox(1);
            world.finish();
            const Shot shot = shoot(world, viewOfPoint(c.at, c.at + Vec3{0.3, -0.2, 0.5}), 20000, 1);
            CHECK_MEAN(tallyOfAllPixels(shot), kFloorBrdf * c.lambertPolygonLight,
                       0.004 * kFloorBrdf * c.lambertPolygonLight, std::string(c.name) + ": ");
        }
    });
}

struct LightOnFloor {
    double x, lambertPolygonLight;
};

void checkLightBesideSheet(float sheetHeightMetres, const std::vector<LightOnFloor>& lightOnFloor) {
    World world = floorUnderSoftbox(1);
    coverLeftHalfOfFloor(world, sheetHeightMetres);
    world.finish();
    for (const auto& [x, lambertPolygonLight] : lightOnFloor) {
        const Shot shot = shoot(world, viewOfPoint({x, 0, 0}, {x + 0.02, -0.1, 0.2}), 20000, 1);
        CHECK_MEAN(tallyOfAllPixels(shot), kFloorBrdf * lambertPolygonLight, 0.0003, "x = " + number(x) + ": ");
    }
}

void testEdgeOfShadow() {
    test("light: the edge of a softbox's shadow", [] {
        checkLightBesideSheet(0.4f, {{-0.4, 0},
                                     {-0.2, 0.0623402},
                                     {-0.1, 0.1432000},
                                     {0, 0.2455784},
                                     {0.1, 0.3422521},
                                     {0.2, 0.4063836},
                                     {0.4, 0.4075065}});
    });
}

void testShadowCloseUnderLamp() {
    test("light: a shadow from close under the lamp",
         [] { checkLightBesideSheet(0.95f, {{-1, 0.0392621}, {0, 0.2455783}, {1, 0.1290069}}); });
}

void testCrookedSurface() {
    test("light: a crooked surface does not shade itself", [] {
        const float3 across = simd::normalize(vec3(0.61f, 0.34f, 0.27f));
        const float3 up = simd::normalize(simd::cross(vec3(-0.2f, 0.3f, 0.9f), across));
        const float3 out = simd::cross(across, up);
        const float3 middle = vec3(0.731f, -1.273f, 3.457f);
        const auto crookedPlace = [&](float x, float y, float z) { return middle + across * x + up * y + out * z; };
        const auto toDouble = [](float3 p) { return Vec3{p.x, p.y, p.z}; };
        World crookedWorld;
        addPaperFloor(crookedWorld, kFloorColor);
        addSoftbox(crookedWorld, makeSoftbox(toDouble(crookedPlace(0, 0, 1)), toDouble(across * 0.5f),
                                             toDouble(up * 0.3f), {1, 1, 1}, 0, 0.3));
        CHECK_MSG(std::fabs(std::fabs(simd::dot(crookedWorld.room.softboxes[0].front, out)) - 1) < 1e-5f,
                  "the lamp is not turned as the floor is");
        TriangleSoup manySquares;
        const int kSquares = 60;
        for (int i = 0; i < kSquares; ++i) {
            for (int j = 0; j < kSquares; ++j) {
                const float x = i * 2.0f / kSquares - 1, y = j * 2.0f / kSquares - 1, step = 2.0f / kSquares;
                manySquares.addQuad(crookedPlace(x, y, 0), crookedPlace(x + step, y, 0),
                                    crookedPlace(x + step, y + step, 0), crookedPlace(x, y + step, 0));
            }
        }
        crookedWorld.place(crookedWorld.add(manySquares.shape()), Mat4(), kGreyPlastic);
        crookedWorld.finish();
        World levelWorld = floorUnderSoftbox(2);
        TriangleSoup oneSquare;
        oneSquare.addQuad(vec3(-1, -1, 1), vec3(1, -1, 1), vec3(1, 1, 1), vec3(-1, 1, 1));
        levelWorld.place(levelWorld.add(oneSquare.shape()), Mat4(), kGreyPlastic);
        levelWorld.finish();
        const std::pair<float, float> places[] = {{0.013f, 0.007f}, {0.31f, -0.22f}, {-0.57f, 0.41f}};
        for (const auto& [x, y] : places) {
            const View ofCrooked =
                viewOf(toDouble(crookedPlace(x + 0.3f, y - 0.2f, 0.5f)), toDouble(crookedPlace(x, y, 0)), 0.05, 16, 16);
            const View ofLevel = viewOf({x + 0.3, y - 0.2, 1.5}, {x, y, 1}, 0.05, 16, 16);
            const Tally crooked = tallyOfAllPixels(shoot(crookedWorld, ofCrooked, 1500, 1));
            const Tally level = tallyOfAllPixels(shoot(levelWorld, ofLevel, 1500, 1, 6));
            const double error = std::sqrt(crooked.standardError() * crooked.standardError() +
                                           level.standardError() * level.standardError());
            CHECK_MSG(std::fabs(crooked.mean() - level.mean()) <= 0.004 * level.mean() + kAllowedStandardErrors * error,
                      "turned " + number(crooked.mean()) + ", level " + number(level.mean()));
        }
    });
}

void testTinyClosedBall() {
    test("light: no light gets into a tiny closed ball", [] {
        const Shot shot = shoot(tinyClosedBallUnderSoftbox(), viewFromMiddleOfTinyBall(16), 200, 8);
        CHECK_MSG(tallyOfAllPixels(shot).mean() == 0, "light inside: " + number(tallyOfAllPixels(shot).mean()));
    });
}

void testRoomLightOnFloor() {
    test("light: the room's own light on the open floor", [] {
        World world;
        addPaperFloor(world, kFloorColor);
        world.room.paperFlatRadiusMetres = 0.5f;
        world.room.paperCurveRadiusMetres = 0.001f;
        world.room.skyColor = vec3(1);
        world.room.skyBrightnessAtHorizon = 0.17f;
        world.room.skyBrightnessAddedOverhead = 0.17f;
        world.finish();
        const Shot shot = shoot(world, viewOfPoint({0, 0, 0}, {0.05, -0.05, 0.3}), 5000, 1);
        CHECK_MEAN(tallyOfAllPixels(shot), 0.5 * 2 * (0.17 / 2 + 0.17 / 3), 0.0015, "");
    });
}

const double kPowerBoxHalfWidth = 0.3, kPowerBoxHalfHeight = 0.24;

template <class Visit>
void visitGridOnSoftbox(const Softbox& box, int steps, const Visit& visit) {
    for (int i = 0; i < steps; ++i) {
        for (int j = 0; j < steps; ++j) {
            visit(box.centre + box.halfAcross * ((i + 0.5f) / steps * 2 - 1) +
                  box.halfUp * ((j + 0.5f) / steps * 2 - 1));
        }
    }
}

double meanRadianceSeenStraightOn(const Softbox& box, float frontSide) {
    const int kSteps = 400;
    double mean = 0;
    visitGridOnSoftbox(box, kSteps, [&](float3 place) {
        const Ray ray{place + vec3(0, 0, frontSide), vec3(0, 0, -frontSide)};
        mean += softboxHitBy(box, ray).radiance.x / (kSteps * kSteps);
    });
    return mean;
}

double solidAngleSeenFrom(const Softbox& box, float3 eye) {
    const int kSteps = 400;
    double solidAngle = 0;
    visitGridOnSoftbox(box, kSteps, [&](float3 place) {
        const float3 toPlace = place - eye;
        solidAngle += 4.0 * kPowerBoxHalfWidth * kPowerBoxHalfHeight / (kSteps * kSteps) * std::fabs(toPlace.z) /
                      std::pow(simd::length(toPlace), 3);
    });
    return solidAngle;
}

void checkRayFindsSampledLight(const Softbox& box, float3 eye, const LampLight& sampled) {
    const LampLight seen = softboxHitBy(box, {eye, sampled.direction});
    const bool sameDensity = std::fabs(seen.probabilityDensity / sampled.probabilityDensity - 1) < 0.01f;
    const bool sameRadiance = std::fabs(seen.radiance.x / sampled.radiance.x - 1) < 0.01f;
    const bool sameDistance = std::fabs(seen.distance - sampled.distance) < 1e-4f;
    CHECK_MSG(
        sameDensity && sameRadiance && sameDistance,
        "picked and seen differ: " + number(sampled.probabilityDensity) + " and " + number(seen.probabilityDensity));
}

void testSoftboxPower() {
    test("light: a softbox gives the power it says, wherever its lamp is", [] {
        const std::pair<double, double> lampsAndSpreads[] = {{0, 0.5}, {0.8, 0.2}, {0.35, 0.5}, {1, 0.3}};
        for (const auto& [lamp, spread] : lampsAndSpreads) {
            const Softbox box = makeSoftbox({0, 0, 0}, {kPowerBoxHalfWidth, 0, 0}, {0, kPowerBoxHalfHeight, 0},
                                            {2, 2, 2}, lamp, spread);
            const float frontSide = box.front.z > 0 ? 1.0f : -1.0f;
            CHECK_NEAR(meanRadianceSeenStraightOn(box, frontSide), 2.0, 0.02,
                       "lamp " + number(lamp) + " spread " + number(spread) + ": ");
            const float3 eye = vec3(0.2f, 0.3f, 1.0f) * frontSide;
            Tally sampledSolidAngle;
            for (int i = 0; i < 2000000; ++i) {
                Random random = randomFor(static_cast<uint>(i), 1, 2, 3);
                const LampLight light = sampleSoftbox(box, eye, random);
                sampledSolidAngle.add(
                    light.probabilityDensity > 0 ? light.radiance.x / light.probabilityDensity / light.radiance.x : 0);
                if (i % 200 || light.probabilityDensity <= 0) continue;
                checkRayFindsSampledLight(box, eye, light);
            }
            const double solidAngle = solidAngleSeenFrom(box, eye);
            CHECK_MEAN(sampledSolidAngle, solidAngle, 0.02 * solidAngle, "solid angle, lamp " + number(lamp) + ": ");
            CHECK_MSG(softboxHitBy(box, {-eye, simd::normalize(eye)}).probabilityDensity == 0, "it shines backwards");
            for (uint i = 0; i < 1000; ++i) {
                Random random = randomFor(i, 4, 5, 6);
                CHECK_MSG(sampleSoftbox(box, -eye, random).probabilityDensity <= 0,
                          "a point behind it is lit when a place on it is picked");
            }
        }
    });
}

void testRoundSoftbox() {
    test("light: a round softbox gives the power it says, evenly, and nothing from its corners", [] {
        const Softbox box = makeSoftbox({0, 0, 0}, {0.3, 0, 0}, {0, 0.3, 0}, {2, 2, 2}, 0, 0.3, true);
        const float frontSide = box.front.z > 0 ? 1.0f : -1.0f;
        CHECK_NEAR(meanRadianceSeenStraightOn(box, frontSide), 2.0, 0.02, "round: ");
        const auto densitySeenAt = [&](float x, float y) {
            return softboxHitBy(box, {vec3(x, y, frontSide), vec3(0, 0, -frontSide)}).probabilityDensity;
        };
        CHECK_MSG(densitySeenAt(0.22f, 0.22f) == 0, "a corner of the square around it shines");
        CHECK_MSG(densitySeenAt(0.20f, 0.20f) > 0 && densitySeenAt(0.29f, 0) > 0, "its rim is dark");
        const float3 eye = vec3(0.2f, 0.3f, 1.0f) * frontSide;
        int sampledInInnerHalfOfArea = 0;
        const int kSamples = 100000;
        for (int i = 0; i < kSamples; ++i) {
            Random random = randomFor(static_cast<uint>(i), 1, 2, 3);
            const LampLight light = sampleSoftbox(box, eye, random);
            const float3 place = eye + light.direction * light.distance;
            sampledInInnerHalfOfArea += simd::length(place) < 0.3f * std::sqrt(0.5f);
            if (i % 50 == 0 && light.probabilityDensity > 0) checkRayFindsSampledLight(box, eye, light);
        }
        CHECK_NEAR(sampledInInnerHalfOfArea / static_cast<double>(kSamples), 0.5, 0.01, "share of samples: ");
    });
}

void testDaylightSun() {
    test("light: the sun of Daylight is a round disc as wide as the real one", [] {
        const double kRealSunDegrees = 0.533;
        const int kDaylight = studio::lightRigNamed("Daylight");
        MeshList meshes;
        DrawItem table;
        table.meshIndex = meshes.add(makeSlab({0.52, 0.40, 0.03, kTableCornerRadiusMetres, 0.003}));
        table.role = Role::Platform;
        const auto world = StudioSet().arrange({table}, meshes, kDaylight);
        CHECK(world->room.softboxCount == 1);
        const Softbox& sun = world->room.softboxes[0];
        const float3 eye = vec3(0.08f, 0, 0.12f);
        const float3 across = simd::normalize(sun.halfAcross), up = simd::normalize(sun.halfUp);
        const float distance = simd::length(sun.centre - eye);
        const auto isSeenAt = [&](double degreesFromMiddle, double turn) {
            const float away = distance * static_cast<float>(std::tan(degreesFromMiddle * kTwoPi / 360));
            const float3 place = sun.centre + (across * static_cast<float>(std::cos(turn)) +
                                               up * static_cast<float>(std::sin(turn))) * away;
            return softboxHitBy(sun, {eye, simd::normalize(place - eye)}).probabilityDensity > 0;
        };
        for (int i = 0; i < 16; ++i) {
            const double turn = kTwoPi * i / 16;
            CHECK_MSG(isSeenAt(0.98 * kRealSunDegrees / 2, turn), "smaller than the real sun at " + number(turn));
            CHECK_MSG(!isSeenAt(1.02 * kRealSunDegrees / 2, turn), "larger than the real sun at " + number(turn));
        }
    });
}

void testLampWidthForShadowEdges() {
    test("light: the moving view takes a lamp to be as wide for shadow edges as its light is spread", [] {
        const double kAllSpot = 1, kNoSpot = 0;
        const struct {
            const char* name;
            double spotShareOfPower;
            bool isRound;
        } lamps[] = {{"round", kNoSpot, true}, {"even square", kNoSpot, false}, {"all spot", kAllSpot, false}};
        for (const auto& [name, spotShareOfPower, isRound] : lamps) {
            const Softbox box =
                makeSoftbox({0, 0, 0}, {0.3, 0, 0}, {0, 0.3, 0}, {2, 2, 2}, spotShareOfPower, 0.3, isRound);
            const float3 eye = vec3(0, 0, box.front.z > 0 ? 1.0f : -1.0f);
            Tally squaredPlaceAcross;
            for (uint i = 0; i < 200000; ++i) {
                Random random = randomFor(i, 1, 2, 3);
                const LampLight light = sampleSoftbox(box, eye, random);
                if (light.probabilityDensity <= 0) continue;
                const double across = light.direction.x * light.distance;
                squaredPlaceAcross.add(across * across);
            }
            const double spread = std::sqrt(squaredPlaceAcross.mean());
            CHECK_NEAR(lampWidthForShadowEdgesMetres(box) / spread, 1.0, 0.03, std::string(name) + ": ");
        }
    });
}

void testWhiteArmParts(const std::string& meshes) {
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
}

void testSceneInOtherSizes() {
    test("light: the same scene ten times bigger or smaller looks the same", [] {
        double usual = 0;
        for (double size : {1.0, 10.0, 0.1}) {
            World world;
            lightRoomEvenly(world, 0.3f);
            const float s = static_cast<float>(size);
            TriangleSoup things = ball(0.2f * s, 24);
            things.addQuad(vec3(-s, -s, -0.2f * s), vec3(s, -s, -0.2f * s), vec3(s, s, -0.2f * s),
                           vec3(-s, s, -0.2f * s));
            world.place(world.add(things.shape()), Mat4(), kLightPlastic);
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

void testLight(const std::string& meshes) {
    testWhiteBallInEvenRoom();
    testWhiteThingWithPrintLines();
    testWhiteHollowBall();
    testSoftboxOnMatteFloor();
    testEdgeOfShadow();
    testShadowCloseUnderLamp();
    testCrookedSurface();
    testTinyClosedBall();
    testRoomLightOnFloor();
    testSoftboxPower();
    testRoundSoftbox();
    testDaylightSun();
    testLampWidthForShadowEdges();
    testWhiteArmParts(meshes);
    testSceneInOtherSizes();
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

double rmsFilmLevelDifference(const Picture& a, const Picture& b) {
    double sum = 0;
    for (size_t i = 0; i < a.light.size(); ++i) {
        const float brightness = filmBrightnessOf(luminance(a.light[i]));
        sum += square(255 * (brightness - filmBrightnessOf(luminance(b.light[i]))));
    }
    return std::sqrt(sum / a.light.size());
}

Picture exposePicture(const std::shared_ptr<const World>& world, const View& view, Settings settings, int step = 16) {
    Exposure exposure(world, view, settings);
    while (exposure.expose(step)) {}
    return exposure.picture();
}

void testSeedDecidesNoise() {
    test("picture: the seed and nothing else decides the noise", [] {
        const std::shared_ptr<const World> world = smallStudio();
        const View view = viewOfSmallStudio(96, 64);
        Settings settings = fewThreads();
        settings.samplesPerPixel = 24;
        settings.seed = 3;
        const Picture usual = exposePicture(world, view, settings);
        const auto sameAsUsual = [&](const Picture& other) {
            return std::memcmp(usual.light.data(), other.light.data(), usual.light.size() * sizeof(float3)) == 0;
        };
        CHECK(sameAsUsual(exposePicture(world, view, settings)));
        CHECK_MSG(sameAsUsual(exposePicture(world, view, settings, 5)), "in other steps");
        settings.threads = 1;
        CHECK_MSG(sameAsUsual(exposePicture(world, view, settings)), "with one thread");
        settings.seed = 4;
        CHECK(!sameAsUsual(exposePicture(world, view, settings)));
        const std::vector<unsigned char> print = develop(usual), again = develop(usual, 1);
        CHECK(print.size() == static_cast<size_t>(3 * view.width * view.height) && print == again);
    });
}

void testNoiseFallsWithSamples() {
    test("picture: four times the samples, half the noise, and never another brightness", [] {
        const std::shared_ptr<const World> world = smallStudio();
        const View view = viewOfSmallStudio(96, 64);
        Settings settings = fewThreads();
        settings.samplesPerPixel = 8192;
        settings.seed = 900;
        const Picture truth = exposePicture(world, view, settings);
        std::vector<double> log2Errors, log2Samples;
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
            log2Errors.push_back(std::log2(std::sqrt(squares / 24)));
            log2Samples.push_back(std::log2(samples));
            CHECK_NEAR(brightness.mean(), meanLuminance(truth),
                       7 * brightness.standardError() + 0.001 * meanLuminance(truth), number(samples) + " samples: ");
        }
        for (size_t i = 1; i < log2Errors.size(); ++i) {
            const double slope = (log2Errors[i] - log2Errors[i - 1]) / (log2Samples[i] - log2Samples[i - 1]);
            CHECK_MSG(slope < -0.42 && slope > -1.05, "from " + number(std::exp2(log2Samples[i - 1])) +
                                                          " samples on the noise falls with the power " +
                                                          number(slope) + ", wanted -0.5 or better");
        }
    });
}

void testStoppingWhenClean() {
    test("picture: stopping where it looks clean does not darken it", [] {
        const std::shared_ptr<const World> world = smallStudio();
        const View view = viewOfSmallStudio(96, 64);
        Settings settings = fewThreads();
        settings.samplesPerPixel = 4096;
        settings.seed = 77;
        const Picture truth = exposePicture(world, view, settings);
        settings.samplesPerPixel = 0;
        Tally brightnessError;
        double noise = 0, spent = 0;
        for (uint32_t seed = 1; seed <= 6; ++seed) {
            settings.seed = seed;
            Exposure exposure(world, view, settings);
            while (exposure.expose(16)) {}
            const Picture one = exposure.picture();
            brightnessError.add(meanLuminance(one) / meanLuminance(truth) - 1);
            noise += rmsFilmLevelDifference(one, truth) / 6;
            spent += exposure.samplesPerPixel() / 6;
            CHECK(exposure.done() && exposure.nonFiniteSamples() == 0);
        }
        CHECK_MSG(std::fabs(brightnessError.mean()) < 0.003 + 7 * brightnessError.standardError(),
                  "brightness off by " + number(100 * brightnessError.mean()) + "%");
        CHECK_MSG(noise < 1.6,
                  "the picture that says it is clean is off by " + number(noise) + " levels, after " + number(spent) +
                  " samples");
    });
}

void testBrightLight() {
    test("picture: bright light is not cut off", [] {
        const double kRadiance = 1e4;
        const auto bright = std::make_shared<World>(floorUnderSoftbox(1, kRadiance));
        bright->finish();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 4096;
        settings.mostBounces = 1;
        const View closeUp = viewOf({0.3, -0.2, 0.5}, {0, 0, 0}, 0.0005, 16, 16);
        const double light = meanLuminance(exposePicture(bright, closeUp, settings));
        const double exact = kRadiance * kFloorBrdf * kPolygonLightUnderSoftbox;
        CHECK_MSG(std::fabs(light / exact - 1) < 0.005,
                  "the picture has " + number(light) + ", the exact answer is " + number(exact));
    });
}

void testRareLight() {
    test("picture: light that seldom comes up is waited for", [] {
        const auto dim = std::make_shared<World>();
        lightRoomEvenly(*dim, 0.17f);
        dim->place(dim->add(ball(1, 200, 0.001, Normals::Flat, Facing::Inward).shape()), Mat4(), kGreyPlastic);
        dim->finish();
        const View inside = viewFromMiddleOfBall(32);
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
}

void testToldToStop() {
    test("stopping: told to stop, it stops at once and keeps what it has", [] {
        Settings settings = fewThreads();
        settings.samplesPerPixel = 1 << 20;
        Exposure exposure(smallStudio(), viewOfSmallStudio(1280, 800), settings);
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
}

struct MiddleOfHits {
    double hits = 0, x = 0, y = 0;
};

MiddleOfHits findSmallBallInPicture(const View& camera, Vec3 middleOfBall) {
    World world;
    world.place(world.add(ball(0.004f, 12).shape()), translation(middleOfBall), kPureWhitePlastic);
    world.finish();
    double hits = 0, sumX = 0, sumY = 0;
    for (uint y = 0; y < static_cast<uint>(camera.height); ++y) {
        for (uint x = 0; x < static_cast<uint>(camera.width); ++x) {
            for (uint i = 0; i < 16; ++i) {
                Random random = randomFor(x, y, i, 1);
                World::Hit hit;
                if (!world.nearest(cameraRay(camera, x, y, random), hit)) continue;
                hits += 1;
                sumX += x + 0.5;
                sumY += y + 0.5;
            }
        }
    }
    return {hits, sumX / hits, sumY / hits};
}

void testCameraMatchesStudio() {
    test("picture: things are where Studio's camera shows them", [] {
        const Vec3 eye{0.62, -0.62, 0.40}, target{0.10, 0, 0.12};
        const double fov = 38 * kTwoPi / 360;
        const int width = 320, height = 200;
        const Vec3 forward = normalize(target - eye);
        const Vec3 levelRight = normalize(cross(forward, {0, 0, 1}));
        const Vec3 levelUp = cross(levelRight, forward);
        for (const double lean : {0.0, 45 * kTwoPi / 360, -110 * kTwoPi / 360}) {
            const Vec3 right = levelRight * std::cos(lean) + levelUp * std::sin(lean);
            const Vec3 up = levelUp * std::cos(lean) - levelRight * std::sin(lean);
            const auto projectAsViewCamera = [&](Vec3 point) {
                const Vec3 fromEye = point - eye;
                const double depth = dot(fromEye, forward), reach = std::tan(fov / 2);
                const double x = (dot(fromEye, right) / (depth * reach * width / height) + 1) / 2 * width;
                const double y = (1 - dot(fromEye, up) / (depth * reach)) / 2 * height;
                return std::pair<double, double>{x, y};
            };
            const View camera =
                lean == 0 ? viewOf(eye, target, fov, width, height) : viewOf(eye, target, fov, width, height, up);
            for (const Vec3 at :
                 {Vec3{0.1, 0, 0.12}, Vec3{0.25, 0.15, 0.2}, Vec3{-0.1, -0.1, 0.0}, Vec3{0.2, -0.25, 0.3}}) {
                const MiddleOfHits seen = findSmallBallInPicture(camera, at);
                const auto [wantedX, wantedY] = projectAsViewCamera(at);
                CHECK(seen.hits > 50);
                CHECK_NEAR(seen.x, wantedX, 0.25, "across: ");
                CHECK_NEAR(seen.y, wantedY, 0.25, "down: ");
            }
        }
    });
}

void testOddPlacesOfEye() {
    test("picture: looking straight down, and from inside a thing, every number is a number", [] {
        const std::shared_ptr<const World> world = smallStudio();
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

void testExposure() {
    testSeedDecidesNoise();
    testNoiseFallsWithSamples();
    testStoppingWhenClean();
    testBrightLight();
    testRareLight();
    testToldToStop();
    testCameraMatchesStudio();
    testOddPlacesOfEye();
}
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--enlarge-until-ended") == 0) return enlargePicturesUntilEnded();
    if (argc > 1 && std::strcmp(argv[1], "--say-times-while-chip-never-finishes") == 0) return sayTimesWhileChipNeverFinishes();
    const bool broken = argc > 1 && std::strcmp(argv[1], "--broken") == 0;
    if (argc > 1 + broken) g_only = argv[1 + broken];
#ifdef TEST_MESHES
    const std::string meshes = TEST_MESHES;
#else
    const std::string meshes;
#endif
    useRoomPhoto(TEST_ROOM_PHOTO);
    const double started = seconds();
    if (!broken) {
        testShadersCompile();
        testTrees(meshes);
        testPinholes(meshes);
        testSurfaces();
        testPatterns();
        testLight(meshes);
        testExposure();
        testLens();
        testCameraLens();
        testWristBlur();
        testWristSensor();
        testPhotoRoom();
    }
    testEngines(meshes, broken);
    if (!broken) {
        testJob();
        testEnding();
    }
    std::printf("\n%d tests, %d checks, %d failed, in %.1f s.\n", g_tests, g_checks, g_failures, seconds() - started);
    if (!g_tests) {
        std::printf("No test has that in its name.\n");
        return 1;
    }
    std::printf(g_failures ? "%d of the tests failed.\n" : "All path tracer tests passed.\n", g_testsFailed);
    return g_failures ? 1 : 0;
}
