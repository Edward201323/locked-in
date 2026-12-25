#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "camera.h"
#include "ik.h"
#include "jointmap.h"
#include "kinematics.h"
#include "math3d.h"
#include "normals.h"
#include "normalstore.h"
#include "png.h"
#include "process.h"
#include "selfcollision.h"
#include "shapes.h"
#include "simulated_arm.h"
#include "stl.h"
#include "surface_points.h"
#include "surface_quality.h"
#include "udp.h"
#include "urdf.h"

namespace {


int g_checks = 0, g_failures = 0;
int g_testChecks = 0, g_testFailures = 0;
int g_tests = 0, g_testsFailed = 0;
std::string g_test;

void endTest() {
    if (g_test.empty()) return;
    std::printf("%s  %s (%d checks)\n", g_testFailures ? "FAIL" : "ok  ", g_test.c_str(), g_testChecks);
    std::fflush(stdout);
    ++g_tests;
    if (g_testFailures) ++g_testsFailed;
    g_test.clear();
}

void test(const std::string& name) {
    endTest();
    g_test = name;
    g_testChecks = 0;
    g_testFailures = 0;
}

void check(bool ok, const char* what, int line, const std::string& detail = "") {
    ++g_checks;
    ++g_testChecks;
    if (ok) return;
    ++g_failures;
    ++g_testFailures;
    if (g_testFailures <= 4) {
        std::printf("FAIL    %s: line %d: %s%s%s\n", g_test.c_str(), line, what, detail.empty() ? "" : " | ",
                    detail.c_str());
    }
}

std::string number(double value) {
    char text[40];
    std::snprintf(text, sizeof text, "%.9g", value);
    return text;
}

std::string words(Vec3 v) {
    return "(" + number(v.x) + ", " + number(v.y) + ", " + number(v.z) + ")";
}

void checkNear(double got, double expected, double tolerance, const char* what, int line) {
    check(std::fabs(got - expected) <= tolerance, what, line,
          "got " + number(got) + ", expected " + number(expected) + " within " + number(tolerance));
}

void checkVec(Vec3 got, Vec3 expected, double tolerance, const char* what, int line) {
    check(length(got - expected) <= tolerance, what, line,
          "got " + words(got) + ", expected " + words(expected) + " within " + number(tolerance));
}

#define CHECK(condition) check((condition), #condition, __LINE__)
#define CHECK_MSG(condition, detail) check((condition), #condition, __LINE__, (detail))
#define CHECK_NEAR(got, expected, tolerance) checkNear((got), (expected), (tolerance), #got " ~ " #expected, __LINE__)
#define CHECK_VEC(got, expected, tolerance) checkVec((got), (expected), (tolerance), #got " ~ " #expected, __LINE__)

struct Random {
    unsigned long long state;
    explicit Random(unsigned long long seed) : state(seed) {}
    double next() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(state >> 11) / 9007199254740992.0;
    }
    double between(double low, double high) { return low + next() * (high - low); }
    Vec3 direction() {
        const double z = between(-1, 1), turn = between(0, 2 * M_PI), r = std::sqrt(1 - z * z);
        return {r * std::cos(turn), r * std::sin(turn), z};
    }
};

void writeFile(const std::string& path, const std::string& contents) {
    std::ofstream file(path, std::ios::binary);
    file.write(contents.data(), static_cast<std::streamsize>(contents.size()));
}

std::string readFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}

double secondsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

bool waitUntil(const std::function<bool()>& done, double seconds) {
    const auto start = std::chrono::steady_clock::now();
    while (true) {
        if (done()) return true;
        if (secondsSince(start) > seconds) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
}

Vec3 positionOf(const Mat4& m) {
    return {m.at(0, 3), m.at(1, 3), m.at(2, 3)};
}

Vec3 turned(const Mat4& m, Vec3 v) {
    return transformPoint(m, v) - positionOf(m);
}

double apart(const Mat4& a, const Mat4& b) {
    double most = 0;
    for (int i = 0; i < 16; ++i) most = std::max(most, std::fabs(a.m[i] - b.m[i]));
    return most;
}

bool isRigid(const Mat4& m, double tolerance = 1e-9) {
    const Vec3 x = turned(m, {1, 0, 0}), y = turned(m, {0, 1, 0}), z = turned(m, {0, 0, 1});
    const bool unitAxes = std::fabs(length(x) - 1) < tolerance && std::fabs(length(y) - 1) < tolerance &&
                          std::fabs(length(z) - 1) < tolerance;
    const bool perpendicularAxes = std::fabs(dot(x, y)) < tolerance && std::fabs(dot(y, z)) < tolerance &&
                                   std::fabs(dot(x, z)) < tolerance;
    const bool rightHanded = length(cross(x, y) - z) < tolerance;
    const bool plainBottomRow = m.at(3, 0) == 0 && m.at(3, 1) == 0 && m.at(3, 2) == 0 && m.at(3, 3) == 1;
    return unitAxes && perpendicularAxes && rightHanded && plainBottomRow;
}

using Triangle = std::array<Vec3, 3>;

Vec3 boxCorner(Vec3 low, Vec3 high, int index) {
    return {index & 1 ? high.x : low.x,
            index & 2 ? high.y : low.y,
            index & 4 ? high.z : low.z};
}

std::vector<Triangle> boxTriangles(Vec3 low, Vec3 high) {
    Vec3 c[8];
    for (int i = 0; i < 8; ++i) c[i] = boxCorner(low, high, i);
    const int faces[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
    std::vector<Triangle> triangles;
    for (const auto& f : faces) {
        triangles.push_back({c[f[0]], c[f[1]], c[f[2]]});
        triangles.push_back({c[f[0]], c[f[2]], c[f[3]]});
    }
    return triangles;
}

Vec3 asFloats(Vec3 p) {
    return {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
}

std::vector<Triangle> ballTriangles(double radius, int rings, int slices) {
    auto point = [&](int ring, int slice) {
        if (ring == 0) return Vec3{0, 0, radius};
        if (ring == rings) return Vec3{0, 0, -radius};
        const double polar = M_PI * ring / rings, around = 2 * M_PI * (slice % slices) / slices;
        return asFloats({radius * std::sin(polar) * std::cos(around), radius * std::sin(polar) * std::sin(around),
                         radius * std::cos(polar)});
    };
    std::vector<Triangle> triangles;
    for (int ring = 0; ring < rings; ++ring) {
        for (int slice = 0; slice < slices; ++slice) {
            const Vec3 a = point(ring, slice), b = point(ring + 1, slice);
            const Vec3 c = point(ring + 1, slice + 1), d = point(ring, slice + 1);
            if (ring + 1 < rings) triangles.push_back({a, b, c});
            if (ring > 0) triangles.push_back({a, c, d});
        }
    }
    return triangles;
}

std::vector<Triangle> cylinderTriangles(double radius, double height, int sides) {
    auto rim = [&](int side, double z) {
        const double around = 2 * M_PI * (side % sides) / sides;
        return asFloats({radius * std::cos(around), radius * std::sin(around), z});
    };
    std::vector<Triangle> triangles;
    for (int side = 0; side < sides; ++side) {
        const Vec3 b0 = rim(side, 0), b1 = rim(side + 1, 0), t0 = rim(side, height), t1 = rim(side + 1, height);
        triangles.push_back({b0, b1, t1});
        triangles.push_back({b0, t1, t0});
        triangles.push_back({Vec3{0, 0, height}, t0, t1});
        triangles.push_back({Vec3{0, 0, 0}, b1, b0});
    }
    return triangles;
}

Vec3 normalOf(const Triangle& t) {
    return normalize(cross(t[1] - t[0], t[2] - t[0]));
}

std::string binaryStl(const std::vector<Triangle>& triangles, const std::string& header = "made by unit_tests.cpp") {
    std::string data(80, '\0');
    std::copy(header.begin(), header.begin() + std::min<size_t>(header.size(), 80), data.begin());
    const uint32_t count = static_cast<uint32_t>(triangles.size());
    data.append(reinterpret_cast<const char*>(&count), 4);
    for (const Triangle& t : triangles) {
        const Vec3 n = normalOf(t);
        for (Vec3 v : {n, t[0], t[1], t[2]}) {
            const float numbers[3] = {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
            data.append(reinterpret_cast<const char*>(numbers), 12);
        }
        data.append(2, '\0');
    }
    return data;
}

std::string asciiStl(const std::vector<Triangle>& triangles) {
    std::ostringstream out;
    out.precision(9);
    out << "solid test\n";
    for (const Triangle& t : triangles) {
        const Vec3 n = normalOf(t);
        out << "  facet normal " << n.x << " " << n.y << " " << n.z << "\n    outer loop\n";
        for (const Vec3& v : t) out << "      vertex " << v.x << " " << v.y << " " << v.z << "\n";
        out << "    endloop\n  endfacet\n";
    }
    out << "endsolid test\n";
    return out.str();
}

Vec3 cornerPosition(const Mesh& mesh, size_t corner) {
    const float* const position = &mesh.vertices[corner * kFloatsPerVertex];
    return {position[0], position[1], position[2]};
}

Vec3 cornerNormal(const Mesh& mesh, size_t corner) {
    const float* const normal = &mesh.vertices[corner * kFloatsPerVertex + kFloatsBeforeNormal];
    return {normal[0], normal[1], normal[2]};
}

Triangle triangleAt(const Mesh& mesh, size_t triangle) {
    const size_t first = triangle * 3;
    return {cornerPosition(mesh, first), cornerPosition(mesh, first + 1), cornerPosition(mesh, first + 2)};
}

Mesh meshOf(const std::vector<Triangle>& triangles, const std::string& folder) {
    const std::string path = folder + "/mesh-of.stl";
    writeFile(path, binaryStl(triangles));
    Mesh mesh;
    std::string error;
    loadStl(path, mesh, error);
    return mesh;
}

std::set<std::string> meshFilesOf(const Robot& robot) {
    std::set<std::string> files;
    for (const Link& link : robot.links) {
        for (const Visual& visual : link.visuals) files.insert(visual.meshPath);
    }
    return files;
}

std::map<std::string, Mesh> loadMeshesOf(const Robot& robot) {
    std::map<std::string, Mesh> meshes;
    std::string error;
    for (const std::string& file : meshFilesOf(robot)) CHECK_MSG(loadStl(file, meshes[file], error), error);
    return meshes;
}

double reachOf(const std::vector<Vec3>& points, Vec3 direction) {
    double most = -1e300;
    for (const Vec3& p : points) most = std::max(most, dot(p, direction));
    return most;
}

std::vector<Vec3> allCorners(const Mesh& mesh) {
    std::vector<Vec3> points;
    for (size_t corner = 0; corner < mesh.vertices.size() / kFloatsPerVertex; ++corner) {
        points.push_back(cornerPosition(mesh, corner));
    }
    return points;
}

Vec3 projected(const Mat4& m, Vec3 p, double* wOut = nullptr) {
    double out[4];
    for (int row = 0; row < 4; ++row) {
        out[row] = m.at(row, 0) * p.x + m.at(row, 1) * p.y + m.at(row, 2) * p.z + m.at(row, 3);
    }
    if (wOut) *wOut = out[3];
    return {out[0] / out[3], out[1] / out[3], out[2] / out[3]};
}

void testMath() {
    test("math3d: vectors");
    CHECK_VEC(Vec3({1, 2, 3}) + Vec3({4, 5, 6}), Vec3({5, 7, 9}), 0);
    CHECK_VEC(Vec3({1, 2, 3}) - Vec3({4, 5, 6}), Vec3({-3, -3, -3}), 0);
    CHECK_VEC(Vec3({1, 2, 3}) * 2, Vec3({2, 4, 6}), 0);
    CHECK_NEAR(dot({1, 2, 3}, {4, 5, 6}), 32, 0);
    CHECK_VEC(cross({1, 0, 0}, {0, 1, 0}), Vec3({0, 0, 1}), 0);
    CHECK_VEC(cross({0, 1, 0}, {0, 0, 1}), Vec3({1, 0, 0}), 0);
    CHECK_VEC(cross({2, 3, 4}, {2, 3, 4}), Vec3({0, 0, 0}), 0);
    CHECK_NEAR(length({3, 4, 12}), 13, 1e-12);
    CHECK_NEAR(length(normalize({3, 4, 12})), 1, 1e-12);
    CHECK_VEC(normalize({0, 0, 0}), Vec3({0, 0, 0}), 0);

    test("math3d: a new matrix changes nothing, and (row, column) is where OpenGL expects it");
    const Mat4 identity;
    CHECK_VEC(transformPoint(identity, {1, 2, 3}), Vec3({1, 2, 3}), 0);
    const Mat4 moved = translation({7, 8, 9});
    CHECK(moved.m[12] == 7 && moved.m[13] == 8 && moved.m[14] == 9);
    CHECK(moved.at(0, 3) == 7 && moved.at(1, 3) == 8 && moved.at(2, 3) == 9);
    CHECK_VEC(transformPoint(moved, {1, 2, 3}), Vec3({8, 10, 12}), 0);
    CHECK_VEC(transformPoint(scaling({2, 3, 4}), {1, 2, 3}), Vec3({2, 6, 12}), 0);

    test("math3d: rotationAboutAxis at known angles");
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 0, 1}, M_PI / 2), {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({1, 0, 0}, M_PI / 2), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 1, 0}, M_PI / 2), {0, 0, 1}), Vec3({1, 0, 0}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 0, 1}, M_PI), {1, 2, 3}), Vec3({-1, -2, 3}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 0, 1}, -M_PI / 2), {1, 0, 0}), Vec3({0, -1, 0}), 1e-12);
    CHECK_NEAR(apart(rotationAboutAxis({0.3, -0.5, 0.8}, 0), identity), 0, 1e-15);
    CHECK_NEAR(apart(rotationAboutAxis({0, 0, 1}, 2 * M_PI), identity), 0, 1e-12);
    const Mat4 diagonal = rotationAboutAxis({1, 1, 1}, 2 * M_PI / 3);
    CHECK_VEC(transformPoint(diagonal, {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);
    CHECK_VEC(transformPoint(diagonal, {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);

    test("math3d: rotationAboutAxis for any axis and angle");
    Random random(1);
    for (int trial = 0; trial < 200; ++trial) {
        const Vec3 axis = random.direction();
        const double angle = random.between(-2 * M_PI, 2 * M_PI), other = random.between(-M_PI, M_PI);
        const Mat4 r = rotationAboutAxis(axis, angle);
        CHECK(isRigid(r));
        CHECK_VEC(transformPoint(r, axis), axis, 1e-12);
        CHECK_NEAR(apart(rotationAboutAxis(axis * random.between(0.1, 9), angle), r), 0, 1e-12);
        CHECK_NEAR(apart(r * rotationAboutAxis(axis, other), rotationAboutAxis(axis, angle + other)), 0, 1e-12);
        CHECK_NEAR(apart(r * rotationAboutAxis(axis, -angle), identity), 0, 1e-12);
        const Vec3 side = normalize(cross(axis, std::fabs(axis.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
        CHECK_NEAR(dot(transformPoint(r, side), side), std::cos(angle), 1e-12);
        CHECK_NEAR(dot(transformPoint(r, side), cross(axis, side)), std::sin(angle), 1e-12);
    }

    test("math3d: matrices multiply right to left");
    const Mat4 quarter = rotationAboutAxis({0, 0, 1}, M_PI / 2), along = translation({1, 0, 0});
    CHECK_VEC(transformPoint(along * quarter, {1, 0, 0}), Vec3({1, 1, 0}), 1e-12);
    CHECK_VEC(transformPoint(quarter * along, {1, 0, 0}), Vec3({0, 2, 0}), 1e-12);
    for (int trial = 0; trial < 50; ++trial) {
        const Mat4 a = translation(random.direction()) * rotationAboutAxis(random.direction(), random.between(-3, 3));
        const Mat4 b = translation(random.direction()) * rotationAboutAxis(random.direction(), random.between(-3, 3));
        const Mat4 c = scaling({random.between(0.5, 2), random.between(0.5, 2), random.between(0.5, 2)});
        const Vec3 p = random.direction() * 3;
        CHECK_VEC(transformPoint(a * b, p), transformPoint(a, transformPoint(b, p)), 1e-12);
        CHECK_NEAR(apart((a * b) * c, a * (b * c)), 0, 1e-12);
        CHECK_NEAR(apart(a * identity, a), 0, 0);
        CHECK_NEAR(apart(identity * a, a), 0, 0);
    }

    test("math3d: rotationFromRpy is roll about X, then pitch about Y, then yaw about Z");
    CHECK_VEC(transformPoint(rotationFromRpy(M_PI / 2, 0, 0), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    CHECK_VEC(transformPoint(rotationFromRpy(0, M_PI / 2, 0), {1, 0, 0}), Vec3({0, 0, -1}), 1e-12);
    CHECK_VEC(transformPoint(rotationFromRpy(0, 0, M_PI / 2), {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);
    CHECK_VEC(transformPoint(rotationFromRpy(M_PI / 2, 0, M_PI / 2), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    CHECK_VEC(transformPoint(rotationFromRpy(0, M_PI / 2, M_PI / 2), {1, 0, 0}), Vec3({0, 0, -1}), 1e-12);
    for (int trial = 0; trial < 50; ++trial) {
        const double roll = random.between(-3, 3), pitch = random.between(-1.5, 1.5), yaw = random.between(-3, 3);
        const Mat4 expected = rotationAboutAxis({0, 0, 1}, yaw) * rotationAboutAxis({0, 1, 0}, pitch) *
                              rotationAboutAxis({1, 0, 0}, roll);
        CHECK_NEAR(apart(rotationFromRpy(roll, pitch, yaw), expected), 0, 1e-12);
        CHECK(isRigid(rotationFromRpy(roll, pitch, yaw)));
    }

    test("math3d: perspective puts the near plane at -1, the far plane at +1 and the edges of the view at +-1");
    {
        const double fov = 90 * kRadiansPerDegree, aspect = 2, near = 1, far = 10;
        const Mat4 p = perspective(fov, aspect, near, far);
        double w = 0;
        CHECK_VEC(projected(p, {0, 0, -near}, &w), Vec3({0, 0, -1}), 1e-12);
        CHECK_NEAR(w, near, 1e-12);
        CHECK_VEC(projected(p, {0, 0, -far}, &w), Vec3({0, 0, 1}), 1e-12);
        CHECK_NEAR(w, far, 1e-12);
        CHECK_VEC(projected(p, {2, 1, -1}), Vec3({1, 1, -1}), 1e-12);
        CHECK_VEC(projected(p, {-10, -5, -5}), Vec3({-1, -1, projected(p, {0, 0, -5}).z}), 1e-12);
        CHECK(projected(p, {0, 0, -3}).z > projected(p, {0, 0, -2}).z);
        const Mat4 narrow = perspective(38 * kRadiansPerDegree, 980.0 / 800, 0.03, 400);
        CHECK_NEAR(projected(narrow, {0, std::tan(19 * kRadiansPerDegree) * 2, -2}).y, 1, 1e-12);
        CHECK_NEAR(projected(narrow, {std::tan(19 * kRadiansPerDegree) * 2 * 980.0 / 800, 0, -2}).x, 1, 1e-12);
    }

    test("math3d: lookAt puts the eye at the origin looking down -Z with up as +Y");
    for (int trial = 0; trial < 100; ++trial) {
        const Vec3 eye = random.direction() * random.between(0.2, 5);
        Vec3 target = eye + random.direction() * random.between(0.2, 5);
        if (std::fabs(normalize(target - eye).z) > 0.98) target.x += 1;
        const Mat4 view = lookAt(eye, target, {0, 0, 1});
        const double distance = length(target - eye);
        CHECK(isRigid(view));
        CHECK_VEC(transformPoint(view, eye), Vec3({0, 0, 0}), 1e-12);
        CHECK_VEC(transformPoint(view, target), Vec3({0, 0, -distance}), 1e-11);
        const Vec3 above = transformPoint(view, eye + Vec3{0, 0, 1});
        CHECK(above.y > 0);
        CHECK_NEAR(above.x, 0, 1e-12);
        const Vec3 right = normalize(cross(target - eye, {0, 0, 1}));
        CHECK_VEC(transformPoint(view, eye + right), Vec3({1, 0, 0}), 1e-12);
    }
}

void testStl(const std::string& folder) {
    const Vec3 low{-0.5, 1, 2}, high{1.5, 2, 5};
    const std::vector<Triangle> box = boxTriangles(low, high);
    std::string error;

    test("stl: a binary file loads");
    Mesh binary;
    writeFile(folder + "/box-binary.stl", binaryStl(box));
    CHECK(loadStl(folder + "/box-binary.stl", binary, error));
    CHECK(binary.triangleCount() == 12);
    CHECK(binary.vertices.size() == 12 * kFloatsPerTriangle);
    CHECK_VEC(binary.low, low, 1e-6);
    CHECK_VEC(binary.high, high, 1e-6);
    for (size_t t = 0; t < binary.triangleCount(); ++t) {
        for (int k = 0; k < 3; ++k) {
            CHECK_VEC(cornerPosition(binary, t * 3 + k), box[t][k], 1e-6);
            CHECK_VEC(cornerNormal(binary, t * 3 + k), normalOf(box[t]), 1e-6);
        }
        const Vec3 middle = (box[t][0] + box[t][1] + box[t][2]) * (1.0 / 3);
        CHECK(dot(cornerNormal(binary, t * 3), middle - (low + high) * 0.5) > 0);
        CHECK_NEAR(length(cornerNormal(binary, t * 3)), 1, 1e-6);
    }

    test("stl: the text kind of file gives the same mesh as the binary kind");
    Mesh ascii;
    writeFile(folder + "/box-ascii.stl", asciiStl(box));
    CHECK(loadStl(folder + "/box-ascii.stl", ascii, error));
    CHECK(ascii.triangleCount() == 12);
    CHECK(ascii.vertices == binary.vertices);
    CHECK_VEC(ascii.low, binary.low, 0);
    CHECK_VEC(ascii.high, binary.high, 0);

    test("stl: a binary file whose header starts with \"solid\" is still read as binary");
    Mesh named;
    writeFile(folder + "/box-solid.stl", binaryStl(box, "solid but really binary"));
    CHECK(loadStl(folder + "/box-solid.stl", named, error));
    CHECK(named.vertices == binary.vertices);

    test("stl: normals come from the corners; the file's normal is used only for a triangle with no area");
    {
        std::string data(80, '\0');
        const uint32_t count = 2;
        data.append(reinterpret_cast<const char*>(&count), 4);
        const float good[12] = {0, 0, -1, 0, 0, 0, 1, 0, 0, 0, 1, 0};
        const float flat[12] = {0, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0};
        data.append(reinterpret_cast<const char*>(good), 48).append(2, '\0');
        data.append(reinterpret_cast<const char*>(flat), 48).append(2, '\0');
        writeFile(folder + "/normals.stl", data);
        Mesh mesh;
        CHECK(loadStl(folder + "/normals.stl", mesh, error));
        CHECK(mesh.triangleCount() == 2);
        CHECK_VEC(cornerNormal(mesh, 0), Vec3({0, 0, 1}), 1e-6);
        CHECK_VEC(cornerNormal(mesh, 3), Vec3({0, 1, 0}), 1e-6);
    }

    test("stl: loading replaces what the mesh held before");
    {
        Mesh mesh = binary;
        const std::vector<Triangle> small = boxTriangles({0, 0, 0}, {1, 1, 1});
        writeFile(folder + "/small.stl", binaryStl({small[0]}));
        CHECK(loadStl(folder + "/small.stl", mesh, error));
        CHECK(mesh.triangleCount() == 1);
        CHECK_VEC(mesh.low, Vec3({0, 0, 0}), 0);
    }

    test("stl: files that are not STL are refused, with a reason");
    {
        Mesh mesh;
        auto refused = [&](const std::string& name, const std::string& contents, bool write = true) {
            if (write) writeFile(folder + "/" + name, contents);
            std::string why;
            const bool loaded = loadStl(folder + "/" + name, mesh, why);
            CHECK_MSG(!loaded, name + " was accepted");
            CHECK_MSG(!why.empty(), name + " gave no reason");
            CHECK_MSG(why.find(name) != std::string::npos, "the reason does not name the file: " + why);
        };
        refused("missing.stl", "", false);
        refused("empty.stl", "");
        refused("garbage.stl", "this is not a mesh at all, just some words in a file");
        const std::string whole = binaryStl(box);
        refused("truncated.stl", whole.substr(0, whole.size() - 10));
        refused("too-long.stl", whole + "extra");
        refused("header-only.stl", whole.substr(0, 84).replace(80, 4, std::string(4, '\0')));
        refused("solid-no-triangles.stl", "solid nothing\nendsolid nothing\n");
        refused("solid-two-corners.stl",
                "solid broken\nfacet normal 0 0 1\nouter loop\n"
                "vertex 0 0 0\nvertex 1 0 0\n"
                "endloop\nendfacet\nendsolid\n");
        refused("solid-not-numbers.stl",
                "solid broken\nfacet normal 0 0 1\nouter loop\n"
                "vertex 0 0 0\nvertex one 0 0\nvertex 0 1 0\n"
                "endloop\nendfacet\nendsolid\n");
    }

    test("stl: every mesh of the real arm loads");
    {
        Robot robot;
        CHECK(loadUrdf(TEST_URDF, robot, error));
        const std::set<std::string> files = meshFilesOf(robot);
        CHECK(files.size() == 13);
        for (const std::string& file : files) {
            Mesh mesh;
            CHECK_MSG(loadStl(file, mesh, error), error);
            CHECK(mesh.triangleCount() > 10);
            CHECK(length(mesh.high - mesh.low) > 0.005 && length(mesh.high - mesh.low) < 0.5);
            bool unit = true;
            for (size_t corner = 0; corner < mesh.vertices.size() / kFloatsPerVertex; ++corner) {
                unit = unit && std::fabs(length(cornerNormal(mesh, corner)) - 1) < 1e-3;
            }
            CHECK_MSG(unit, file + " has a normal that is not of length 1");
        }
    }

    test("smoothNormals: a box keeps its hard edges");
    {
        Mesh smoothed = binary;
        smoothNormals(smoothed, 35);
        CHECK(smoothed.vertices.size() == binary.vertices.size());
        double worst = 0;
        for (size_t i = 0; i < binary.vertices.size(); ++i) {
            worst = std::max<double>(worst, std::fabs(smoothed.vertices[i] - binary.vertices[i]));
        }
        CHECK_NEAR(worst, 0, 1e-6);
    }

    test("smoothNormals: a curve is smooth as long as its steps are within the limit, and keeps its facets beyond it");
    {
        const Mesh flat = meshOf(cylinderTriangles(0.02, 0.05, 12), folder);
        Mesh within = flat;
        smoothNormals(within, 35);
        Mesh beyond = flat;
        smoothNormals(beyond, 25);
        for (size_t corner = 0; corner < flat.vertices.size() / kFloatsPerVertex; ++corner) {
            const Vec3 p = cornerPosition(flat, corner), before = cornerNormal(flat, corner);
            CHECK_VEC(cornerNormal(within, corner), std::fabs(before.z) > 0.5 ? before : normalize({p.x, p.y, 0}),
                      1e-4);
            CHECK_VEC(cornerNormal(beyond, corner), before, 1e-6);
        }
    }

    test("smoothNormals: a ball of flat triangles gets one normal per point, pointing outwards");
    {
        const double radius = 0.04;
        Mesh ball = meshOf(ballTriangles(radius, 24, 48), folder);
        CHECK(ball.triangleCount() == 2 * 24 * 48 - 2 * 48);
        const Mesh flat = ball;
        smoothNormals(ball, 35);
        std::vector<size_t> order(ball.vertices.size() / kFloatsPerVertex);
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        auto place = [&](size_t corner) {
            const float* const position = &ball.vertices[corner * kFloatsPerVertex];
            return std::make_tuple(position[0], position[1], position[2]);
        };
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return place(a) < place(b); });
        int places = 0, differedBefore = 0;
        for (size_t i = 0; i < order.size(); ++i) {
            const size_t corner = order[i];
            CHECK_NEAR(length(cornerNormal(ball, corner)), 1, 1e-5);
            const Vec3 outward = normalize(cornerPosition(ball, corner));
            CHECK(dot(cornerNormal(ball, corner), outward) > std::cos(3 * kRadiansPerDegree));
            if (i == 0 || place(order[i - 1]) != place(corner)) {
                ++places;
            } else {
                CHECK_VEC(cornerNormal(ball, corner), cornerNormal(ball, order[i - 1]), 1e-6);
                if (length(cornerNormal(flat, corner) - cornerNormal(flat, order[i - 1])) > 1e-3) ++differedBefore;
            }
        }
        CHECK(places == 23 * 48 + 2);
        CHECK(differedBefore > 1000);
    }

    test("smoothNormals: a cylinder's wall is smoothed and its caps stay flat");
    {
        const double radius = 0.02, height = 0.05;
        Mesh cylinder = meshOf(cylinderTriangles(radius, height, 32), folder);
        CHECK(cylinder.triangleCount() == 4 * 32);
        const Mesh flat = cylinder;
        smoothNormals(cylinder, 35);
        for (size_t corner = 0; corner < cylinder.vertices.size() / kFloatsPerVertex; ++corner) {
            const Vec3 p = cornerPosition(cylinder, corner);
            const Vec3 before = cornerNormal(flat, corner), after = cornerNormal(cylinder, corner);
            if (std::fabs(before.z) > 0.5) {
                CHECK_VEC(after, before, 1e-6);
            } else {
                CHECK_VEC(after, normalize({p.x, p.y, 0}), 1e-4);
            }
        }
    }

    test("smoothNormals: an empty mesh is left empty");
    {
        Mesh nothing;
        smoothNormals(nothing, 35);
        CHECK(nothing.vertices.empty());
    }

    test("outermostPoints: a box gives exactly its eight corners");
    {
        std::vector<Vec3> points = outermostPoints(binary, 160);
        CHECK(points.size() == 8);
        std::set<std::tuple<double, double, double>> found, expected;
        for (const Vec3& p : points) found.insert({p.x, p.y, p.z});
        for (int i = 0; i < 8; ++i) {
            const Vec3 corner = asFloats(boxCorner(low, high, i));
            expected.insert({corner.x, corner.y, corner.z});
        }
        CHECK(found == expected);
        Random random(2);
        for (int trial = 0; trial < 200; ++trial) {
            const Vec3 way = random.direction();
            CHECK_NEAR(reachOf(points, way), reachOf(allCorners(binary), way), 0);
        }
    }

    test("outermostPoints: every point is a corner of the mesh, and none is given twice");
    {
        const Mesh ball = meshOf(ballTriangles(0.04, 24, 48), folder);
        const std::vector<Vec3> every = allCorners(ball);
        std::set<std::tuple<double, double, double>> corners, seen;
        for (const Vec3& p : every) corners.insert({p.x, p.y, p.z});
        for (int directions : {1, 7, 160, 1000}) {
            const std::vector<Vec3> points = outermostPoints(ball, directions);
            CHECK(!points.empty() && static_cast<int>(points.size()) <= directions);
            seen.clear();
            for (const Vec3& p : points) {
                CHECK(corners.count({p.x, p.y, p.z}) == 1);
                CHECK(seen.insert({p.x, p.y, p.z}).second);
            }
        }
        CHECK(outermostPoints(ball, 0).empty());
        CHECK(outermostPoints(Mesh(), 160).empty());
        const std::vector<Vec3> once = outermostPoints(ball, 160), again = outermostPoints(ball, 160);
        CHECK(once.size() == again.size());
        for (size_t i = 0; i < once.size() && i < again.size(); ++i) CHECK_VEC(once[i], again[i], 0);
    }

    test("outermostPoints: on a ball the points reach nearly as far as the ball in every direction");
    {
        const double radius = 0.04;
        const Mesh ball = meshOf(ballTriangles(radius, 24, 48), folder);
        Random random(3);
        const std::vector<Vec3> few = outermostPoints(ball, 160), many = outermostPoints(ball, 2000);
        double shortestFew = 1e300, shortestMany = 1e300;
        for (int trial = 0; trial < 2000; ++trial) {
            const Vec3 way = random.direction();
            CHECK(reachOf(few, way) <= radius * (1 + 1e-6));
            shortestFew = std::min(shortestFew, reachOf(few, way));
            shortestMany = std::min(shortestMany, reachOf(many, way));
        }
        CHECK_MSG(shortestFew >= 0.95 * radius,
                  "160 directions: least reach " + number(shortestFew / radius) + " of the radius");
        CHECK_MSG(shortestMany >= 0.98 * radius,
                  "2000 directions: least reach " + number(shortestMany / radius) + " of the radius");
        CHECK(shortestMany >= shortestFew);
    }

    test("outermostPoints: on the real arm's parts, 160 directions miss the true outline "
         "by under a millimetre and a half");
    {
        Robot robot;
        CHECK(loadUrdf(TEST_URDF, robot, error));
        const std::set<std::string> files = meshFilesOf(robot);
        Random random(4);
        double worst = 0;
        std::string worstFile;
        for (const std::string& file : files) {
            Mesh mesh;
            if (!loadStl(file, mesh, error)) continue;
            const std::vector<Vec3> points = outermostPoints(mesh, 160), every = allCorners(mesh);
            CHECK(points.size() <= 160 && points.size() >= 8);
            for (int trial = 0; trial < 60; ++trial) {
                const Vec3 way = random.direction();
                const double shortfall = reachOf(every, way) - reachOf(points, way);
                CHECK(shortfall >= 0);
                if (shortfall > worst) {
                    worst = shortfall;
                    worstFile = file;
                }
            }
        }
        CHECK_MSG(worst < 0.0015, "worst shortfall " + number(worst * 1000) + " mm, in " + worstFile);
    }
}

const char* const kStreamJoints[6] = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                                      "wrist_flex", "wrist_roll", "gripper"};

int linkNamed(const Robot& robot, const std::string& name) {
    for (size_t i = 0; i < robot.links.size(); ++i) {
        if (robot.links[i].name == name) return static_cast<int>(i);
    }
    return -1;
}

bool parentsComeFirst(const Robot& robot) {
    std::vector<int> placed(robot.links.size(), 0);
    if (robot.root < 0) return false;
    placed[robot.root] = 1;
    for (const Joint& joint : robot.joints) {
        if (!placed[joint.parent] || placed[joint.child]) return false;
        placed[joint.child] = 1;
    }
    return std::count(placed.begin(), placed.end(), 1) == static_cast<long>(robot.links.size());
}

const char* const kTestUrdf = R"(<?xml version="1.0"?>
<robot name="testbot">
  <material name="blue"><color rgba="0.1 0.2 0.9 1"/></material>
  <link name="base">
    <visual>
      <origin xyz="0 0 0.5" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/part.stl" scale="2 3 4"/></geometry>
      <material name="blue"/>
    </visual>
    <visual><geometry><box size="1 1 1"/></geometry></visual>
    <visual>
      <geometry><mesh filename="/somewhere/else/other.stl"/></geometry>
      <material name="red"><color rgba="1 0 0 1"/></material>
    </visual>
  </link>
  <link name="arm"/>
  <link name="slider"/>
  <link name="tool"/>
  <link name="wheel"/>
  <!-- Listed from the tip inwards, to check that the loader puts them in order. -->
  <joint name="tool_mount" type="fixed">
    <parent link="slider"/><child link="tool"/><origin xyz="0 0 0.1"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="arm"/><child link="slider"/><origin xyz="1 0 0"/><axis xyz="0 0 2"/><limit lower="-0.05" upper="0.25"/>
  </joint>
  <joint name="spin" type="continuous">
    <parent link="base"/><child link="wheel"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="swing" type="revolute">
    <parent link="base"/><child link="arm"/><origin xyz="0 0 1" rpy="0 0 1.5707963267948966"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="2"/>
  </joint>
</robot>
)";

std::vector<Triangle> barTriangles(const std::vector<Vec3>& anticlockwiseOutlineXZ, double length) {
    std::vector<Triangle> triangles;
    const size_t n = anticlockwiseOutlineXZ.size();
    for (size_t i = 0; i < n; ++i) {
        const Vec3 a = asFloats(anticlockwiseOutlineXZ[i]), b = asFloats(anticlockwiseOutlineXZ[(i + 1) % n]);
        const Vec3 along = asFloats({0, length, 0});
        if (i % 2) {
            triangles.push_back({a, b + along, b});
            triangles.push_back({a, a + along, b + along});
        } else {
            triangles.push_back({a, a + along, b});
            triangles.push_back({b, a + along, b + along});
        }
        if (i == 0 || i + 1 == n) continue;
        const Vec3 first = asFloats(anticlockwiseOutlineXZ[0]);
        triangles.push_back({first, a, b});
        triangles.push_back({first + along, b + along, a + along});
    }
    return triangles;
}

std::vector<Triangle> extruded(const std::vector<Vec3>& outline, Vec3 along, Vec3 middle) {
    std::vector<Triangle> triangles;
    for (size_t i = 0; i < outline.size(); ++i) {
        const Vec3 a = outline[i], b = outline[(i + 1) % outline.size()];
        triangles.push_back({a, b, b + along});
        triangles.push_back({a, b + along, a + along});
        triangles.push_back({middle, b, a});
        triangles.push_back({middle + along, a + along, b + along});
    }
    return triangles;
}

std::vector<Vec3> roundedOutline(double halfX, double halfZ, double radius, int steps) {
    std::vector<Vec3> outline;
    const double signs[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    for (int corner = 0; corner < 4; ++corner) {
        for (int i = 0; i <= steps; ++i) {
            const double angle = (corner + static_cast<double>(i) / steps) * M_PI / 2;
            outline.push_back({signs[corner][0] * (halfX - radius) + radius * std::cos(angle), 0,
                               signs[corner][1] * (halfZ - radius) + radius * std::sin(angle)});
        }
    }
    return outline;
}

double degreesBetween(Vec3 a, Vec3 b) {
    return std::atan2(length(cross(a, b)), dot(a, b)) / kRadiansPerDegree;
}

double furthestFromFacets(const Mesh& mesh) {
    double most = 0;
    for (size_t corner = 0; corner < mesh.vertices.size() / kFloatsPerVertex; corner += 3) {
        const Vec3 a = cornerPosition(mesh, corner);
        const Vec3 facing = cross(cornerPosition(mesh, corner + 1) - a, cornerPosition(mesh, corner + 2) - a);
        for (int k = 0; k < 3; ++k) most = std::max(most, degreesBetween(cornerNormal(mesh, corner + k), facing));
    }
    return most;
}

struct Turned {
    std::vector<Triangle> triangles;
    std::vector<Vec3> facing;
};
struct ProfileStep {
    double r0, z0, r1, z1, out0, up0, out1, up1;
};

Turned turnedPart(const std::vector<ProfileStep>& profileTopToBottom, int slices) {
    Turned part;
    for (const ProfileStep& s : profileTopToBottom) {
        for (int slice = 0; slice < slices; ++slice) {
            Vec3 at[4], n[4];
            for (int k = 0; k < 4; ++k) {
                const double angle = 2 * M_PI * ((slice + (k == 1 || k == 2)) % slices) / slices;
                const bool lower = k >= 2;
                double r = lower ? s.r1 : s.r0;
                if (std::fabs(r) < 1e-9) r = 0;
                const double out = lower ? s.out1 : s.out0;
                at[k] = asFloats({r * std::cos(angle), r * std::sin(angle), lower ? s.z1 : s.z0});
                n[k] = {out * std::cos(angle), out * std::sin(angle), lower ? s.up1 : s.up0};
            }
            const int cuts[2][2][3] = {{{0, 3, 2}, {0, 2, 1}}, {{0, 3, 1}, {1, 3, 2}}};
            for (const auto& t : cuts[slice % 2]) {
                if (length(cross(at[t[1]] - at[t[0]], at[t[2]] - at[t[0]])) < 1e-12) continue;
                part.triangles.push_back({at[t[0]], at[t[1]], at[t[2]]});
                for (int k : t) part.facing.push_back(n[k]);
            }
        }
    }
    return part;
}

void addArc(std::vector<ProfileStep>& profileTopToBottom, double r, double z, double radius, double from, double to,
            int steps, bool hollow) {
    const double sign = hollow ? -1 : 1;
    for (int i = 0; i < steps; ++i) {
        const double a = from + (to - from) * i / steps, b = from + (to - from) * (i + 1) / steps;
        profileTopToBottom.push_back({r + radius * std::cos(a), z + radius * std::sin(a),
                                      r + radius * std::cos(b), z + radius * std::sin(b),
                                      sign * std::cos(a), sign * std::sin(a), sign * std::cos(b), sign * std::sin(b)});
    }
}

double furthestFromTruth(const Turned& part, double limit, const std::string& folder) {
    Mesh mesh = meshOf(part.triangles, folder);
    CHECK(mesh.triangleCount() == part.triangles.size());
    smoothNormals(mesh, limit);
    double most = 0;
    for (size_t corner = 0; corner < part.facing.size(); ++corner) {
        most = std::max(most, degreesBetween(cornerNormal(mesh, corner), part.facing[corner]));
    }
    return most;
}

void testNormals(const std::string& folder) {
    test("smoothNormals: a block with rounded edges has flat sides and round edges, exactly");
    {
        const double halfX = 0.03, halfZ = 0.008, radius = 0.002, bar = 0.09;
        for (int steps : {3, 5, 9, 18}) {
            Mesh block = meshOf(barTriangles(roundedOutline(halfX, halfZ, radius, steps), bar), folder);
            smoothNormals(block, 35);
            double flatWorst = 0, roundWorst = 0, endWorst = 0;
            for (size_t t = 0; t < block.triangleCount(); ++t) {
                const Vec3 facing = normalOf(triangleAt(block, t));
                for (int k = 0; k < 3; ++k) {
                    const Vec3 p = cornerPosition(block, t * 3 + k), n = cornerNormal(block, t * 3 + k);
                    const Vec3 inside{std::max(-(halfX - radius), std::min(halfX - radius, p.x)), p.y,
                                      std::max(-(halfZ - radius), std::min(halfZ - radius, p.z))};
                    if (std::fabs(facing.y) > 0.5) {
                        endWorst = std::max(endWorst, degreesBetween(n, facing));
                    } else if (std::max(std::fabs(facing.x), std::fabs(facing.z)) > 0.99999) {
                        flatWorst = std::max(flatWorst, degreesBetween(n, facing));
                    } else {
                        roundWorst = std::max(roundWorst, degreesBetween(n, p - inside));
                    }
                }
            }
            const std::string detail = std::to_string(steps) + " steps: flat " + number(flatWorst) + ", round " +
                                       number(roundWorst) + ", ends " + number(endWorst) + " degrees";
            CHECK_MSG(flatWorst < 1e-3, detail);
            CHECK_MSG(roundWorst < 0.1, detail);
            CHECK_MSG(endWorst < 1e-3, detail);
        }
    }

    test("smoothNormals: a bevel does not tilt the faces beside it, and stays inside its own turn");
    {
        for (double bevel : {12.0, 20.0, 30.0}) {
            const double x = 0.02, z = 0.01, wide = 0.0004;
            const double c = std::cos(bevel * kRadiansPerDegree), s = std::sin(bevel * kRadiansPerDegree);
            const std::vector<Vec3> outline{{-x, 0, -z}, {x, 0, -z}, {x, 0, z - wide * s},
                                            {x - wide * c, 0, z}, {-x + wide * c, 0, z}, {-x, 0, z - wide * s}};
            Mesh slab = meshOf(barTriangles(outline, 0.08), folder);
            const Mesh flat = slab;
            smoothNormals(slab, 35);
            for (size_t corner = 0; corner < slab.vertices.size() / kFloatsPerVertex; ++corner) {
                const Vec3 facing = cornerNormal(flat, corner), n = cornerNormal(slab, corner);
                const bool onBevel = std::fabs(facing.z) > 0.01 && std::fabs(facing.z) < 0.9999;
                if (onBevel) {
                    CHECK_MSG(degreesBetween(n, facing) < bevel + 0.01, number(degreesBetween(n, facing)));
                } else {
                    CHECK_MSG(degreesBetween(n, facing) < 1e-3,
                              "a face beside a bevel of " + number(bevel) + " degrees leans by " +
                                  number(degreesBetween(n, facing)));
                }
            }
        }
    }

    test("smoothNormals: two wide flat faces that meet at a shallow angle keep their edge");
    {
        for (double pitch : {4.0, 7.0, 16.0}) {
            const double x = 0.03, rise = x * std::tan(pitch * kRadiansPerDegree);
            const std::vector<Vec3> outline{{-x, 0, 0}, {x, 0, 0}, {x, 0, 0.02}, {0, 0, 0.02 + rise}, {-x, 0, 0.02}};
            Mesh house = meshOf(barTriangles(outline, 0.07), folder);
            smoothNormals(house, 35);
            CHECK_MSG(furthestFromFacets(house) < 1e-3,
                      "a roof of " + number(pitch) + " degrees leans by " + number(furthestFromFacets(house)));
        }
    }

    test("smoothNormals: rings, domes and cones face the way they were turned");
    {
        const int slices = 48;
        const double R = 0.008, h = 0.012, f = 0.002, plate = 0.025, thick = 0.003;
        std::vector<ProfileStep> boss{{0, h, R - f, h, 0, 1, 0, 1}};
        addArc(boss, R - f, h - f, f, M_PI / 2, 0, 6, false);
        boss.push_back({R, h - f, R, f, 1, 0, 1, 0});
        addArc(boss, R + f, f, f, M_PI, 1.5 * M_PI, 6, true);
        boss.push_back({R + f, 0, plate, 0, 0, 1, 0, 1});
        boss.push_back({plate, 0, plate, -thick, 1, 0, 1, 0});
        boss.push_back({plate, -thick, 0, -thick, 0, -1, 0, -1});
        CHECK_NEAR(furthestFromTruth(turnedPart(boss, slices), 35, folder), 0, 0.05);
        std::vector<ProfileStep> dome;
        addArc(dome, 0, 0.01, 0.01, M_PI / 2, 0, 18, false);
        dome.push_back({0.01, 0.01, 0.01, 0, 1, 0, 1, 0});
        dome.push_back({0.01, 0, 0, 0, 0, -1, 0, -1});
        CHECK_NEAR(furthestFromTruth(turnedPart(dome, slices), 35, folder), 0, 0.05);
        const double out = std::cos(std::atan2(0.008, 0.02)), up = std::sin(std::atan2(0.008, 0.02));
        const std::vector<ProfileStep> cone{{0, 0.02, 0.004, 0.02, 0, 1, 0, 1},
                                            {0.004, 0.02, 0.012, 0, out, up, out, up},
                                            {0.012, 0, 0, 0, 0, -1, 0, -1}};
        CHECK_NEAR(furthestFromTruth(turnedPart(cone, slices), 35, folder), 0, 0.05);
    }

    test("smoothNormals: coarse and fine rings are smooth, and a box is a box under any limit");
    {
        auto bossOf = [&](int steps) {
            const double R = 0.008, h = 0.012, f = 0.002, plate = 0.025, thick = 0.003;
            std::vector<ProfileStep> boss{{0, h, R - f, h, 0, 1, 0, 1}};
            addArc(boss, R - f, h - f, f, M_PI / 2, 0, steps, false);
            boss.push_back({R, h - f, R, f, 1, 0, 1, 0});
            addArc(boss, R + f, f, f, M_PI, 1.5 * M_PI, steps, true);
            boss.push_back({R + f, 0, plate, 0, 0, 1, 0, 1});
            boss.push_back({plate, 0, plate, -thick, 1, 0, 1, 0});
            boss.push_back({plate, -thick, 0, -thick, 0, -1, 0, -1});
            return boss;
        };
        std::vector<ProfileStep> dome;
        addArc(dome, 0, 0.01, 0.01, M_PI / 2, 0, 18, false);
        dome.push_back({0.01, 0.01, 0.01, 0, 1, 0, 1, 0});
        dome.push_back({0.01, 0, 0, 0, 0, -1, 0, -1});
        CHECK_NEAR(furthestFromTruth(turnedPart(bossOf(3), 48), 35, folder), 0, 1);
        CHECK_NEAR(furthestFromTruth(turnedPart(bossOf(6), 24), 35, folder), 0, 0.05);
        CHECK_NEAR(furthestFromTruth(turnedPart(bossOf(6), 96), 35, folder), 0, 0.05);
        CHECK_NEAR(furthestFromTruth(turnedPart(dome, 24), 35, folder), 0, 0.05);
        for (double limit : {100.0, 180.0}) {
            Mesh box = meshOf(boxTriangles({0, 0, 0}, {0.01, 0.01, 0.01}), folder);
            smoothNormals(box, limit);
            CHECK_NEAR(furthestFromFacets(box), 0, 1e-3);
        }
    }

    test("smoothNormals: a long chamfer between two wide faces is flat");
    {
        const double half = 0.0124, radius = 0.004, in = 0.0004, up = 0.0015;
        const double high = 0.03, back = -0.0207, front = 0.0072;
        std::vector<Vec3> wide, narrow;
        auto add = [&](double x, double y, double nx, double ny) {
            wide.push_back({x, y, 0});
            narrow.push_back({x - in * nx, y - in * ny, 0});
        };
        add(front, -half, 0, -1);
        add(front, half, 0, 1);
        for (int side : {1, -1}) {
            for (int step = 0; step <= 36; ++step) {
                const double turn = (side > 0 ? 90 + step * 2.5 : 180 + step * 2.5) * M_PI / 180;
                add(back + radius * std::cos(turn), side * (half - radius) + radius * std::sin(turn),
                    std::cos(turn), std::sin(turn));
            }
        }
        std::vector<Triangle> block;
        const size_t n = wide.size();
        const Vec3 z1{0, 0, up}, z2{0, 0, high};
        for (size_t i = 0; i < n; ++i) {
            const size_t j = (i + 1) % n;
            block.push_back({narrow[i], narrow[j], wide[j] + z1});
            block.push_back({narrow[i], wide[j] + z1, wide[i] + z1});
            block.push_back({wide[i] + z1, wide[j] + z1, wide[j] + z2});
            block.push_back({wide[i] + z1, wide[j] + z2, wide[i] + z2});
            if (i == 0 || j == 0) continue;
            block.push_back({narrow[0], narrow[j], narrow[i]});
            block.push_back({wide[0] + z2, wide[i] + z2, wide[j] + z2});
        }
        Mesh mesh = meshOf(block, folder);
        smoothNormals(mesh, 35);
        for (size_t corner = 0; corner < mesh.vertices.size() / kFloatsPerVertex; ++corner) {
            const Vec3 facing = normalOf(triangleAt(mesh, corner / 3));
            if (std::fabs(facing.x) > 1e-3 || facing.z > -0.1 || facing.z < -0.5) continue;
            const double leans = degreesBetween(cornerNormal(mesh, corner), facing);
            CHECK_MSG(leans < 0.1, "the chamfer leans by " + number(leans));
        }
    }

    test("smoothNormals: a flat face whose corners lie on the circle of the curve beside it stays flat");
    {
        const double radius = 0.012, degree = M_PI / 180;
        std::vector<Vec3> outline{{-0.02, -0.02, 0}, {0.02, -0.02, 0}};
        for (double turn = 0; turn <= 180; turn += (turn == 78 ? 24 : 3)) {
            outline.push_back({radius * std::cos(turn * degree), radius * std::sin(turn * degree), 0});
        }
        Mesh mesh = meshOf(extruded(outline, {0, 0, 0.0096}, {0, -0.01, 0}), folder);
        smoothNormals(mesh, 35);
        for (size_t corner = 0; corner < mesh.vertices.size() / kFloatsPerVertex; ++corner) {
            const Vec3 facing = normalOf(triangleAt(mesh, corner / 3));
            if (facing.y < 0.99999) continue;
            const double leans = degreesBetween(cornerNormal(mesh, corner), facing);
            CHECK_MSG(leans < 0.1, "the flat leans by " + number(leans));
        }
    }

    test("smoothNormals: a corner that is not a number, as in a damaged file, harms nothing but its own triangle");
    {
        const Mesh box = meshOf(boxTriangles({0, 0, 0}, {0.01, 0.01, 0.01}), folder);
        const float infinity = std::numeric_limits<float>::infinity();
        for (float odd : {std::nanf(""), -std::nanf(""), infinity, -infinity}) {
            Mesh mesh = box;
            const float damaged[kFloatsPerTriangle] = {odd, 0.02f, 0.03f, 0, 0, 1,
                                                       0.02f, 0.02f, 0.03f, 0, 0, 1,
                                                       0.02f, 0.03f, 0.03f, 0, 0, 1};
            mesh.vertices.insert(mesh.vertices.end(), damaged, damaged + kFloatsPerTriangle);
            smoothNormals(mesh, 35);
            for (size_t corner = 0; corner < box.vertices.size() / kFloatsPerVertex; ++corner) {
                CHECK_VEC(cornerNormal(mesh, corner), cornerNormal(box, corner), 1e-6);
            }
        }
    }

    test("smoothNormals: a triangle with no area still gets normals of length 1");
    {
        Mesh mesh;
        mesh.vertices = {0.2143f, 0.2143f, 0, 0, 0, 1,
                         0.2143f, 0.2143f, 0, 0, 0, 1,
                         0.4286f, 0.2143f, 0, 0, 0, 1};
        smoothNormals(mesh, 35);
        for (size_t corner = 0; corner < 3; ++corner) CHECK_NEAR(length(cornerNormal(mesh, corner)), 1, 1e-3);
    }

    test("smoothNormals: an edge rounded unevenly, on no circle, has no strip that is lit as if it were flat");
    {
        const std::vector<std::vector<double>> unevenSteps{{0, 10, 16, 35, 45, 70, 90},
                                                           {0, 15, 30, 45, 60, 75, 90},
                                                           {0, 6, 20, 27, 41, 48, 62, 69, 83, 90}};
        for (const std::vector<double>& steps : unevenSteps) {
            const double a = 0.003, b = 0.002, width = 0.02, height = 0.015;
            std::vector<Vec3> outline{{-width, -height, 0}, {a, -height, 0}};
            for (double step : steps) {
                const double turn = step * M_PI / 180;
                outline.push_back({a * std::cos(turn), b * std::sin(turn), 0});
            }
            outline.push_back({-width, b, 0});
            Mesh mesh = meshOf(extruded(outline, {0, 0, 0.03}, {-0.005, -0.005, 0}), folder);
            smoothNormals(mesh, 35);
            double worst = 0, least = 90;
            for (size_t t = 0; t < mesh.triangleCount(); ++t) {
                const Vec3 own = normalOf(triangleAt(mesh, t));
                if (std::fabs(own.z) > 0.5 || own.x < 1e-3 || own.y < 1e-3) continue;
                double bent = 0;
                for (size_t corner = t * 3; corner < t * 3 + 3; ++corner) {
                    const Vec3 at = cornerPosition(mesh, corner), n = cornerNormal(mesh, corner);
                    worst = std::max(worst, degreesBetween(n, normalize({at.x / (a * a), at.y / (b * b), 0})));
                    bent = std::max(bent, degreesBetween(n, own));
                }
                least = std::min(least, bent);
            }
            CHECK_MSG(least > 1, "a strip bends by only " + number(least));
            CHECK_MSG(worst < 1.2, "off the ellipse by " + number(worst));
        }
    }

    test("smoothNormals: a gentle curve that meets a flat face at an angle keeps its own light up to the edge");
    {
        for (double meet : {10.0, 15.0, 19.0}) {
            std::vector<Vec3> outline{{0, -0.02, 0}, {0, 0, 0}};
            double wide = 0.0004;
            for (int i = 0; i < 8; ++i) {
                const double turn = (meet + 2 * i) * M_PI / 180;
                outline.push_back(outline.back() + Vec3{-std::sin(turn), std::cos(turn), 0} * wide);
                wide *= 1.3;
            }
            outline.push_back({-0.03, outline.back().y, 0});
            outline.push_back({-0.03, -0.02, 0});
            Mesh mesh = meshOf(extruded(outline, {0, 0, 0.012}, {-0.015, -0.01, 0}), folder);
            smoothNormals(mesh, 35);
            double lean = 0;
            for (size_t t = 4; t < 6; ++t) {
                const Vec3 own = normalOf(triangleAt(mesh, t));
                for (size_t corner = t * 3; corner < t * 3 + 3; ++corner) {
                    lean = std::max(lean, degreesBetween(cornerNormal(mesh, corner), own));
                }
            }
            CHECK_MSG(lean < 3, "met at " + number(meet) + ", the first strip leans by " + number(lean));
        }
    }

    test("smoothNormals: solids that only touch keep their own normals");
    {
        const double s = 0.01;
        for (const Vec3& other : {Vec3{s, s, s}, Vec3{s, s, 0}, Vec3{s, 0, 0}}) {
            std::vector<Triangle> both = boxTriangles({0, 0, 0}, {s, s, s});
            for (const Triangle& t : boxTriangles(other, other + Vec3{s, s, s})) both.push_back(t);
            Mesh touching = meshOf(both, folder);
            smoothNormals(touching, 35);
            CHECK(furthestFromFacets(touching) < 1e-3);
        }
        const Vec3 a{0, 0, 0}, b{s, 0, 0}, c{0, s, 0};
        Mesh sheet = meshOf({{a, b, c}, {a, c, b}}, folder);
        smoothNormals(sheet, 35);
        CHECK(furthestFromFacets(sheet) < 1e-3);
    }

    const double radius = 0.02, height = 0.05;
    const std::vector<Triangle> cylinder = cylinderTriangles(radius, height, 32);
    auto furthestOnCylinder = [&](const Mesh& mesh, size_t triangles) {
        double most = 0;
        for (size_t corner = 0; corner < triangles * 3; ++corner) {
            const Vec3 p = cornerPosition(mesh, corner), n = cornerNormal(mesh, corner);
            const Vec3 facing = normalOf(triangleAt(mesh, corner / 3));
            const double off = degreesBetween(n, std::fabs(facing.z) > 0.5 ? facing : Vec3{p.x, p.y, 0});
            most = std::isfinite(off) ? std::max(most, off) : 1e9;
        }
        return most;
    };

    test("smoothNormals: a place whose zero is written -0 is the same place");
    {
        std::string data = binaryStl(cylinder);
        for (size_t t = 0; t < cylinder.size(); t += 2) {
            for (int k = 0; k < 9; ++k) {
                float value;
                std::memcpy(&value, &data[84 + t * 50 + 12 + k * 4], 4);
                if (value == 0) value = -0.0f;
                std::memcpy(&data[84 + t * 50 + 12 + k * 4], &value, 4);
            }
        }
        writeFile(folder + "/minus-zero.stl", data);
        Mesh mesh;
        std::string error;
        CHECK_MSG(loadStl(folder + "/minus-zero.stl", mesh, error), error);
        smoothNormals(mesh, 35);
        CHECK_NEAR(furthestOnCylinder(mesh, mesh.triangleCount()), 0, 0.01);
    }

    test("smoothNormals: triangles with no area, or next to none, do not tilt their neighbours");
    {
        std::vector<Triangle> triangles = cylinder;
        for (size_t t = 0; t < cylinder.size(); ++t) {
            const Vec3 a = cylinder[t][0], b = cylinder[t][1], middle = asFloats((a + b) * 0.5);
            triangles.push_back({a, a, b});
            triangles.push_back({a, a, a});
            triangles.push_back({a, middle, b});
            triangles.push_back({b, asFloats(a + normalOf(cylinder[t]) * 1e-8), a});
        }
        Mesh mesh = meshOf(triangles, folder);
        CHECK(mesh.triangleCount() == 5 * cylinder.size());
        smoothNormals(mesh, 35);
        CHECK_NEAR(furthestOnCylinder(mesh, cylinder.size()), 0, 0.01);
        bool finite = true;
        for (float value : mesh.vertices) finite = finite && std::isfinite(value);
        CHECK(finite);
    }

    test("smoothNormals: the order of the triangles and of their corners does not matter");
    {
        std::vector<Triangle> triangles = barTriangles(roundedOutline(0.03, 0.008, 0.002, 5), 0.09);
        triangles.insert(triangles.end(), cylinder.begin(), cylinder.end());
        std::vector<Triangle> mixed = triangles;
        Random random(11);
        for (size_t i = mixed.size() - 1; i > 0; --i) {
            std::swap(mixed[i], mixed[static_cast<size_t>(random.next() * (i + 1))]);
        }
        for (Triangle& t : mixed) std::rotate(t.begin(), t.begin() + static_cast<int>(random.next() * 3), t.end());
        std::map<std::array<float, 12>, Vec3> normals[2];
        const std::vector<Triangle>* const orders[2] = {&triangles, &mixed};
        for (int which = 0; which < 2; ++which) {
            Mesh mesh = meshOf(*orders[which], folder);
            smoothNormals(mesh, 35);
            for (size_t corner = 0; corner < mesh.vertices.size() / kFloatsPerVertex; ++corner) {
                const size_t first = corner - corner % 3;
                std::vector<std::array<float, 3>> of;
                for (size_t k = first; k < first + 3; ++k) {
                    const float* const position = &mesh.vertices[k * kFloatsPerVertex];
                    of.push_back({position[0], position[1], position[2]});
                }
                std::array<float, 12> key;
                std::copy_n(of[corner % 3].begin(), 3, key.begin());
                std::sort(of.begin(), of.end());
                for (int k = 0; k < 3; ++k) std::copy_n(of[k].begin(), 3, key.begin() + 3 + k * 3);
                normals[which][key] = cornerNormal(mesh, corner);
            }
        }
        CHECK(normals[0].size() == triangles.size() * 3 && normals[1].size() == normals[0].size());
        double most = 0;
        for (const auto& [key, n] : normals[0]) {
            most = std::max(most, normals[1].count(key) ? degreesBetween(n, normals[1][key]) : 180);
        }
        CHECK_NEAR(most, 0, 0.001);
    }

    test("smoothNormals: a part in millimetres gets the same normals as one in metres");
    {
        Mesh metres = meshOf(barTriangles(roundedOutline(0.030, 0.008, 0.002, 5), 0.090), folder);
        Mesh millimetres = meshOf(barTriangles(roundedOutline(30, 8, 2, 5), 90), folder);
        smoothNormals(metres, 35);
        smoothNormals(millimetres, 35);
        double most = 0;
        for (size_t corner = 0; corner < metres.vertices.size() / kFloatsPerVertex; ++corner) {
            most = std::max(most, degreesBetween(cornerNormal(metres, corner), cornerNormal(millimetres, corner)));
        }
        CHECK_NEAR(most, 0, 0.01);
    }

    test("smoothNormals: thousands of triangles may meet at one point");
    {
        Mesh wheel = meshOf(cylinderTriangles(radius, height, 6000), folder);
        smoothNormals(wheel, 35);
        CHECK_NEAR(furthestOnCylinder(wheel, wheel.triangleCount()), 0, 0.1);
    }

    test("smoothNormals: on the real arm's parts flat faces are flat, round ones round, and edges survive");
    {
        Robot robot;
        std::string error;
        CHECK(loadUrdf(TEST_URDF, robot, error));
        const std::set<std::string> files = meshFilesOf(robot);
        quality::Score all;
        for (const std::string& file : files) {
            Mesh mesh;
            CHECK_MSG(loadStl(file, mesh, error), error);
            const quality::Truth truth = quality::findTruth(mesh);
            smoothNormals(mesh, 35);
            const quality::Score score = quality::score(truth, mesh);
            CHECK_MSG(score.flatness() < 0.005, file + ": " + number(score.flatness()) + " degrees");
            all.add(score);
        }
        CHECK(all.flatArea > 0.6 * (all.flatArea + all.roundArea + all.otherArea));
        CHECK_MSG(all.roundness() < 0.015, number(all.roundness()));
        CHECK_MSG(all.hardKept > 0.9999 * all.hardLength, number(all.hardKept / all.hardLength));
        CHECK_MSG(all.softKept > 0.985 * all.softLength, number(all.softKept / all.softLength));
        CHECK_MSG(all.shallowKept > 0.97 * all.shallowLength, number(all.shallowKept / all.shallowLength));
        CHECK_MSG(all.meanJump() < 0.05, number(all.meanJump()));
        CHECK_MSG(all.roundChord < 0.006 * all.roundArea, number(all.roundChord / all.roundArea));
        CHECK_MSG(all.freeChord < 0.12 * all.otherArea, number(all.freeChord / all.otherArea));
        CHECK_MSG(all.freeStray < 0.2 * all.otherArea, number(all.freeStray / all.otherArea));
        CHECK_MSG(all.tornLength < 0.2, number(all.tornLength * 1000) + " mm");
        CHECK_MSG(all.marks == 0, number(static_cast<double>(all.marks)));
        CHECK_MSG(all.faceted < 12e-6, number(all.faceted * 1e6) + " mm2");
        CHECK(all.notUnit == 0 && all.backwards == 0);
    }
}

void testNormalStore(const std::string& folder) {
    std::string error;
    const int kFailedOrDifferent = -1;
    auto partsComputedWith = [&](const std::string& store, const std::map<std::string, Mesh>& right) {
        std::map<std::string, Mesh> parts;
        for (const auto& part : right) parts[part.first];
        int computed = 0;
        if (!loadParts(parts, NormalStore(store), computed, error)) return kFailedOrDifferent;
        for (const auto& [path, mesh] : right) {
            const std::vector<float>& got = parts[path].vertices;
            if (got.size() != mesh.vertices.size()) return kFailedOrDifferent;
            if (std::memcmp(got.data(), mesh.vertices.data(), got.size() * sizeof(float)) != 0) {
                return kFailedOrDifferent;
            }
        }
        return computed;
    };
    auto withoutStore = [&](const std::vector<std::string>& paths) {
        std::map<std::string, Mesh> parts;
        for (const std::string& path : paths) {
            CHECK_MSG(loadStl(path, parts[path], error), error);
            smoothNormals(parts[path], kCreaseDegrees);
        }
        return parts;
    };

    test("the stored normals of the real arm's parts are the computed ones, bit for bit");
    {
        Robot robot;
        CHECK(loadUrdf(TEST_URDF, robot, error));
        const std::set<std::string> files = meshFilesOf(robot);
        CHECK(partsComputedWith(TEST_NORMALS, withoutStore({files.begin(), files.end()})) == 0);
    }

    const std::string boxFile = folder + "/stored-box.stl";
    const std::string rodFile = folder + "/stored-rod.stl";
    const std::string ballFile = folder + "/stored-ball.stl";
    writeFile(boxFile, binaryStl(boxTriangles({0, 0, 0}, {0.01, 0.02, 0.03})));
    writeFile(rodFile, binaryStl(cylinderTriangles(0.01, 0.05, 12)));
    writeFile(ballFile, binaryStl(ballTriangles(0.01, 5, 7)));
    const std::map<std::string, Mesh> parts = withoutStore({boxFile, rodFile, ballFile});
    const std::string store = folder + "/normals.bin", damaged = folder + "/damaged.bin";
    CHECK_MSG(NormalStore::write(store, parts, error), error);
    const std::string good = readFile(store);

    test("a store that is missing, empty, a folder or cut short is not used");
    CHECK(partsComputedWith(store, parts) == 0);
    CHECK(partsComputedWith(folder + "/no-such-file", parts) == 3);
    CHECK(partsComputedWith(folder, parts) == 3);
    for (size_t size = 0; size < good.size(); size += (size < 200 ? 1 : 37)) {
        writeFile(damaged, good.substr(0, size));
        const int computed = partsComputedWith(damaged, parts);
        CHECK_MSG(computed > 0, "cut to " + number(static_cast<double>(size)) + " bytes: " + number(computed));
    }

    test("a store with any one of its bits changed gives the same normals");
    {
        int untouched = 0;
        for (size_t at = 0; at < good.size(); ++at) {
            std::string bytes = good;
            bytes[at] = static_cast<char>(bytes[at] ^ (1 << (at % 8)));
            writeFile(damaged, bytes);
            const int computed = partsComputedWith(damaged, parts);
            CHECK_MSG(computed != kFailedOrDifferent, "byte " + number(static_cast<double>(at)));
            if (computed == 0) ++untouched;
        }
        CHECK_MSG(untouched < 3 * 8, number(untouched));
    }

    test("a store made with another limit or by another version of the code is not used, "
         "though nothing in it is damaged");
    {
        const size_t kChecksumAt = 8, kVersionAt = 16, kLimitAt = 24;
        const size_t kChecksummedFrom = kVersionAt, listEnd = 40 + 3 * 48;
        for (size_t at : {kVersionAt, kLimitAt}) {
            std::string bytes = good;
            if (at == kLimitAt) {
                const double limit = 30;
                std::memcpy(&bytes[at], &limit, sizeof limit);
            } else {
                ++bytes[at];
            }
            const uint64_t sum = fingerprint(bytes.data() + kChecksummedFrom, listEnd - kChecksummedFrom);
            std::memcpy(&bytes[kChecksumAt], &sum, sizeof sum);
            writeFile(damaged, bytes);
            CHECK(partsComputedWith(damaged, parts) == 3);
        }
        std::string bytes = good;
        const uint64_t sum = fingerprint(bytes.data() + kChecksummedFrom, listEnd - kChecksummedFrom);
        std::memcpy(&bytes[kChecksumAt], &sum, sizeof sum);
        CHECK(bytes == good);
    }

    test("a part that changed after the store was made gets the normals of its new shape");
    {
        const std::string before = readFile(rodFile);
        std::string bytes = before;
        bytes[84 + 50 * 7 + 12] = static_cast<char>(bytes[84 + 50 * 7 + 12] ^ 1);
        writeFile(rodFile, bytes);
        CHECK(partsComputedWith(store, withoutStore({boxFile, rodFile, ballFile})) == 1);
        writeFile(rodFile, readFile(boxFile));
        CHECK(partsComputedWith(store, withoutStore({boxFile, rodFile, ballFile})) == 0);
        writeFile(rodFile, before);
        CHECK(partsComputedWith(store, parts) == 0);
    }

    test("a part with more different normals than two bytes can count is stored as well");
    {
        const std::string file = folder + "/stored-large.stl";
        writeFile(file, binaryStl(ballTriangles(0.05, 260, 260)));
        const std::map<std::string, Mesh> large = withoutStore({file});
        CHECK_MSG(NormalStore::write(damaged, large, error), error);
        CHECK(partsComputedWith(damaged, large) == 0);
        CHECK(readFile(damaged).size() > 65536 * 12 + large.at(file).vertices.size() / kFloatsPerVertex * 4);
    }

    test("a store can be replaced while others read it, and one that cannot be written leaves the old one alone");
    {
        const std::map<std::string, Mesh> one = withoutStore({boxFile});
        std::atomic<bool> stop{false};
        std::atomic<int> failed{0};
        std::thread writer([&] {
            std::string wrong;
            while (!stop) {
                if (!NormalStore::write(store, one, wrong)) ++failed;
                if (!NormalStore::write(store, parts, wrong)) ++failed;
            }
        });
        int least = 3, most = 0;
        for (int i = 0; i < 300; ++i) {
            const int computed = partsComputedWith(store, parts);
            least = std::min(least, computed);
            most = std::max(most, computed);
        }
        stop = true;
        writer.join();
        CHECK_MSG(least == 0 && most <= 2, number(least) + " to " + number(most));
        CHECK(failed == 0);

        const std::string closed = folder + "/closed";
        std::filesystem::create_directory(closed);
        writeFile(closed + "/normals.bin", good);
        std::filesystem::permissions(closed, std::filesystem::perms::owner_read | std::filesystem::perms::owner_exec);
        CHECK(!NormalStore::write(closed + "/normals.bin", one, error));
        CHECK(partsComputedWith(closed + "/normals.bin", parts) == 0);
        std::filesystem::permissions(closed, std::filesystem::perms::owner_all);
    }

    test("a part that cannot be loaded is reported, with a store and without");
    {
        std::map<std::string, Mesh> some{{boxFile, Mesh()}, {folder + "/no-such-part.stl", Mesh()}};
        int computed = 0;
        CHECK(!loadParts(some, NormalStore(store), computed, error) &&
              error.find("no-such-part.stl") != std::string::npos);
    }
}

void testUrdf(const std::string& folder) {
    std::string error;

    test("urdf: the real arm's description loads");
    Robot robot;
    CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
    CHECK(robot.name == "so101_new_calib");
    CHECK(robot.links.size() == 8);
    CHECK(robot.joints.size() == 7);
    for (const char* name : {"base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link",
                             "gripper_link", "gripper_frame_link", "moving_jaw_so101_v1_link"}) {
        CHECK_MSG(linkNamed(robot, name) >= 0, std::string("no link named ") + name);
    }
    CHECK(robot.root == linkNamed(robot, "base_link"));
    CHECK(parentsComeFirst(robot));

    test("urdf: the six joints the streamer sends are there, with the file's limits");
    {
        const double limits[6][2] = {{-1.91986, 1.91986}, {-1.74533, 1.74533}, {-1.69, 1.69},
                                     {-1.65806, 1.65806}, {-2.74385, 2.84121}, {-0.174533, 1.74533}};
        const char* const parents[6] = {"base_link", "shoulder_link", "upper_arm_link",
                                        "lower_arm_link", "wrist_link", "gripper_link"};
        const char* const children[6] = {"shoulder_link", "upper_arm_link", "lower_arm_link",
                                         "wrist_link", "gripper_link", "moving_jaw_so101_v1_link"};
        for (int k = 0; k < 6; ++k) {
            const int index = robot.findJoint(kStreamJoints[k]);
            CHECK_MSG(index >= 0, std::string("no joint named ") + kStreamJoints[k]);
            if (index < 0) continue;
            const Joint& joint = robot.joints[index];
            CHECK(joint.type == JointType::Revolute);
            CHECK_NEAR(joint.lower, limits[k][0], 1e-9);
            CHECK_NEAR(joint.upper, limits[k][1], 1e-9);
            CHECK_VEC(joint.axis, Vec3({0, 0, 1}), 0);
            CHECK(robot.links[joint.parent].name == parents[k]);
            CHECK(robot.links[joint.child].name == children[k]);
            CHECK(isRigid(joint.origin));
        }
        const int frame = robot.findJoint("gripper_frame_joint");
        CHECK(frame >= 0 && robot.joints[frame].type == JointType::Fixed);
        CHECK(frame >= 0 && robot.links[robot.joints[frame].child].name == "gripper_frame_link");
        CHECK(robot.findJoint("no_such_joint") == -1);
        CHECK(robot.findJoint("") == -1);
        CHECK(robot.findJoint("Shoulder_Pan") == -1);
    }

    test("urdf: the real arm's meshes and materials");
    {
        size_t visuals = 0;
        std::set<std::string> files, materials;
        for (const Link& link : robot.links) {
            for (const Visual& visual : link.visuals) {
                ++visuals;
                files.insert(visual.meshPath);
                materials.insert(visual.material);
                CHECK_MSG(std::filesystem::exists(visual.meshPath), visual.meshPath + " is not on disk");
                CHECK(visual.meshPath[0] == '/');
            }
        }
        CHECK(visuals == 17);
        CHECK(files.size() == 13);
        CHECK(materials == std::set<std::string>({"3d_printed", "3d_printed_white", "sts3215"}));
        CHECK(robot.links[linkNamed(robot, "gripper_frame_link")].visuals.empty());
        CHECK(!robot.links[robot.root].visuals.empty());
    }

    test("urdf: a small description written here, with every kind of joint");
    {
        const std::string path = folder + "/testbot.urdf";
        writeFile(path, kTestUrdf);
        Robot bot;
        CHECK_MSG(loadUrdf(path, bot, error), error);
        CHECK(bot.name == "testbot");
        CHECK(bot.links.size() == 5 && bot.joints.size() == 4);
        CHECK(bot.root == linkNamed(bot, "base"));
        CHECK(parentsComeFirst(bot));
        const char* const order[4] = {"spin", "swing", "slide", "tool_mount"};
        for (int i = 0; i < 4 && i < static_cast<int>(bot.joints.size()); ++i) {
            CHECK_MSG(bot.joints[i].name == order[i], bot.joints[i].name);
        }

        const Joint& swing = bot.joints[bot.findJoint("swing")];
        CHECK(swing.type == JointType::Revolute);
        CHECK_NEAR(swing.lower, -1, 0);
        CHECK_NEAR(swing.upper, 2, 0);
        CHECK(bot.links[swing.parent].name == "base" && bot.links[swing.child].name == "arm");
        CHECK_VEC(transformPoint(swing.origin, {1, 0, 0}), Vec3({0, 1, 1}), 1e-12);

        const Joint& spin = bot.joints[bot.findJoint("spin")];
        CHECK(spin.type == JointType::Revolute);
        CHECK(spin.lower == 0 && spin.upper == 0);
        CHECK_VEC(spin.axis, Vec3({0, 1, 0}), 0);
        CHECK_NEAR(apart(spin.origin, Mat4()), 0, 0);

        const Joint& slide = bot.joints[bot.findJoint("slide")];
        CHECK(slide.type == JointType::Prismatic);
        CHECK_VEC(slide.axis, Vec3({0, 0, 2}), 0);
        CHECK_NEAR(slide.lower, -0.05, 0);
        CHECK_NEAR(slide.upper, 0.25, 0);

        const Joint& mount = bot.joints[bot.findJoint("tool_mount")];
        CHECK(mount.type == JointType::Fixed);
        CHECK_VEC(mount.axis, Vec3({1, 0, 0}), 0);
        CHECK_VEC(positionOf(mount.origin), Vec3({0, 0, 0.1}), 0);

        const Link& base = bot.links[bot.root];
        CHECK(base.visuals.size() == 2);
        if (base.visuals.size() == 2) {
            CHECK(base.visuals[0].meshPath == folder + "/meshes/part.stl");
            CHECK(base.visuals[0].material == "blue");
            CHECK_VEC(transformPoint(base.visuals[0].linkFromMesh, {1, 1, 1}), Vec3({2, 3, 4.5}), 1e-12);
            CHECK(base.visuals[1].meshPath == "/somewhere/else/other.stl");
            CHECK(base.visuals[1].material == "red");
            CHECK_NEAR(apart(base.visuals[1].linkFromMesh, Mat4()), 0, 0);
        }
        CHECK(bot.links[linkNamed(bot, "arm")].visuals.empty());
    }

    test("urdf: loading replaces what the robot held before");
    {
        Robot bot = robot;
        CHECK(loadUrdf(folder + "/testbot.urdf", bot, error));
        CHECK(bot.links.size() == 5 && bot.joints.size() == 4 && bot.name == "testbot");
    }

    test("urdf: descriptions that cannot be used are refused, with a reason");
    {
        auto refused = [&](const std::string& name, const std::string& contents, const std::string& mentions,
                           bool write = true) {
            const std::string path = folder + "/" + name;
            if (write) writeFile(path, contents);
            Robot bot;
            std::string why;
            const bool loaded = loadUrdf(path, bot, why);
            CHECK_MSG(!loaded, name + " was accepted");
            CHECK_MSG(why.find(mentions) != std::string::npos,
                      name + ": the reason \"" + why + "\" does not mention \"" + mentions + "\"");
        };
        const std::string links = "<link name=\"a\"/><link name=\"b\"/><link name=\"c\"/>";
        auto joint = [](const std::string& name, const std::string& type, const std::string& parent,
                        const std::string& child) {
            return "<joint name=\"" + name + "\" type=\"" + type + "\"><parent link=\"" + parent +
                   "\"/><child link=\"" + child + "\"/></joint>";
        };
        refused("missing.urdf", "", "missing.urdf", false);
        refused("not-xml.urdf", "<robot name=\"broken\"><link name=\"a\">", "not-xml.urdf");
        refused("empty.urdf", "", "empty.urdf");
        refused("no-robot.urdf", "<machine><link name=\"a\"/></machine>", "<robot>");
        refused("no-links.urdf", "<robot name=\"r\"></robot>", "no links");
        refused("unnamed-link.urdf", "<robot><link/></robot>", "no name");
        refused("twin-links.urdf", "<robot><link name=\"a\"/><link name=\"a\"/></robot>", "'a'");
        refused("odd-joint.urdf", "<robot>" + links + joint("j", "floating", "a", "b") + "</robot>", "floating");
        refused("no-type.urdf",
                "<robot>" + links + "<joint name=\"j\"><parent link=\"a\"/><child link=\"b\"/></joint></robot>",
                "unsupported type");
        refused("unknown-link.urdf", "<robot>" + links + joint("j", "fixed", "a", "nowhere") + "</robot>", "'j'");
        refused("no-child.urdf",
                "<robot>" + links + "<joint name=\"j\" type=\"fixed\"><parent link=\"a\"/></joint></robot>",
                "'j'");
        refused("two-parents.urdf",
                "<robot>" + links + joint("j1", "fixed", "a", "c") + joint("j2", "fixed", "b", "c") + "</robot>",
                "child of two joints");
        refused("two-roots.urdf", "<robot>" + links + joint("j1", "fixed", "a", "b") + "</robot>", "both roots");
        refused("loop.urdf",
                "<robot>" + links + joint("j1", "fixed", "a", "b") + joint("j2", "fixed", "b", "c") +
                    joint("j3", "fixed", "c", "a") + "</robot>",
                "loop");
        refused("island.urdf",
                "<robot>" + links + "<link name=\"d\"/>" + joint("j1", "fixed", "a", "b") +
                    joint("j2", "fixed", "c", "d") + joint("j3", "fixed", "d", "c") + "</robot>",
                "not connected");
    }

    test("urdf: one link and no joints is a robot");
    {
        writeFile(folder + "/lump.urdf", "<robot name=\"lump\"><link name=\"only\"/></robot>");
        Robot bot;
        CHECK_MSG(loadUrdf(folder + "/lump.urdf", bot, error), error);
        CHECK(bot.links.size() == 1 && bot.joints.empty() && bot.root == 0);
        const std::vector<Mat4> world = forwardKinematics(bot, {});
        CHECK(world.size() == 1 && apart(world[0], Mat4()) == 0);
    }
}

void testKinematics(const std::string& folder) {
    std::string error;

    test("kinematics: a two-link arm in a plane matches the textbook formula");
    {
        const double first = 0.3, second = 0.2;
        writeFile(folder + "/planar.urdf",
                  "<robot name=\"planar\">"
                  "<link name=\"base\"/><link name=\"upper\"/><link name=\"fore\"/><link name=\"tip\"/>"
                  "<joint name=\"shoulder\" type=\"revolute\">"
                  "<parent link=\"base\"/><child link=\"upper\"/><axis xyz=\"0 0 1\"/></joint>"
                  "<joint name=\"elbow\" type=\"revolute\">"
                  "<parent link=\"upper\"/><child link=\"fore\"/><origin xyz=\"0.3 0 0\"/><axis xyz=\"0 0 1\"/></joint>"
                  "<joint name=\"end\" type=\"fixed\">"
                  "<parent link=\"fore\"/><child link=\"tip\"/><origin xyz=\"0.2 0 0\"/></joint></robot>");
        Robot planar;
        CHECK_MSG(loadUrdf(folder + "/planar.urdf", planar, error), error);
        const int shoulder = planar.findJoint("shoulder"), elbow = planar.findJoint("elbow");
        const int tip = linkNamed(planar, "tip"), fore = linkNamed(planar, "fore");
        Random random(5);
        for (int trial = 0; trial < 200; ++trial) {
            const double known[5][2] = {{0, 0}, {M_PI / 2, 0}, {0, M_PI / 2}, {M_PI / 2, -M_PI / 2}, {M_PI, M_PI}};
            const double a = trial < 5 ? known[trial][0] : random.between(-4, 4);
            const double b = trial < 5 ? known[trial][1] : random.between(-4, 4);
            std::vector<double> values(planar.joints.size(), 0.0);
            values[shoulder] = a;
            values[elbow] = b;
            const std::vector<Mat4> world = forwardKinematics(planar, values);
            CHECK(world.size() == planar.links.size());
            CHECK_VEC(positionOf(world[tip]),
                      Vec3({first * std::cos(a) + second * std::cos(a + b),
                            first * std::sin(a) + second * std::sin(a + b), 0}),
                      1e-12);
            CHECK_VEC(positionOf(world[fore]), Vec3({first * std::cos(a), first * std::sin(a), 0}), 1e-12);
            CHECK_VEC(turned(world[tip], {1, 0, 0}), Vec3({std::cos(a + b), std::sin(a + b), 0}), 1e-12);
            CHECK_NEAR(apart(world[planar.root], Mat4()), 0, 0);
            for (const Mat4& placed : world) CHECK(isRigid(placed));
        }
        std::vector<double> values(planar.joints.size(), 0.0);
        CHECK_VEC(positionOf(forwardKinematics(planar, values)[tip]), Vec3({0.5, 0, 0}), 1e-15);
        values[elbow] = M_PI;
        CHECK_VEC(positionOf(forwardKinematics(planar, values)[tip]), Vec3({0.1, 0, 0}), 1e-12);
    }

    test("kinematics: a sliding joint moves along its axis, and a fixed one ignores its number");
    {
        writeFile(folder + "/testbot.urdf", kTestUrdf);
        Robot bot;
        CHECK_MSG(loadUrdf(folder + "/testbot.urdf", bot, error), error);
        const int swing = bot.findJoint("swing"), slide = bot.findJoint("slide");
        const int mount = bot.findJoint("tool_mount"), spin = bot.findJoint("spin");
        const int tool = linkNamed(bot, "tool"), wheel = linkNamed(bot, "wheel");
        std::vector<double> values(bot.joints.size(), 0.0);
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), Vec3({0, 1, 1.1}), 1e-12);
        values[slide] = 0.2;
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), Vec3({0, 1, 1.3}), 1e-12);
        values[swing] = 0.5;
        const Vec3 expected{std::cos(M_PI / 2 + 0.5), std::sin(M_PI / 2 + 0.5), 1.3};
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), expected, 1e-12);
        values[mount] = 5;
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), expected, 1e-12);
        values[spin] = 1.1;
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), expected, 1e-12);
        CHECK_VEC(turned(forwardKinematics(bot, values)[wheel], {1, 0, 0}),
                  Vec3({std::cos(1.1), 0, -std::sin(1.1)}), 1e-12);
        values[slide] = -0.05;
        CHECK_NEAR(positionOf(forwardKinematics(bot, values)[tool]).z, 1.05, 1e-12);
    }

    test("kinematics: the real arm, joint by joint");
    {
        Robot robot;
        CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
        const int tip = linkNamed(robot, "gripper_frame_link");
        std::vector<double> rest(robot.joints.size(), 0.0);
        const std::vector<Mat4> atZero = forwardKinematics(robot, rest);
        CHECK(atZero.size() == robot.links.size());
        CHECK_NEAR(apart(atZero[robot.root], Mat4()), 0, 0);
        CHECK(length(positionOf(atZero[tip])) > 0.10 && length(positionOf(atZero[tip])) < 0.50);

        Random random(6);
        for (int trial = 0; trial < 100; ++trial) {
            std::vector<double> values(robot.joints.size(), 0.0);
            for (size_t i = 0; i < values.size(); ++i) {
                values[i] = random.between(robot.joints[i].lower, robot.joints[i].upper);
            }
            const std::vector<Mat4> world = forwardKinematics(robot, values);
            for (const Mat4& placed : world) CHECK(isRigid(placed));
            CHECK_NEAR(apart(world[robot.root], Mat4()), 0, 0);

            for (int k = 0; k < 6; ++k) {
                const int index = robot.findJoint(kStreamJoints[k]);
                const Joint& joint = robot.joints[index];
                const double turn = random.between(-1, 1);
                std::vector<double> turnedValues = values;
                turnedValues[index] += turn;
                const std::vector<Mat4> after = forwardKinematics(robot, turnedValues);
                const Vec3 axis = normalize(turned(world[joint.child], joint.axis));
                const Vec3 through = positionOf(world[joint.child]);
                const Mat4 swing = translation(through) * rotationAboutAxis(axis, turn) * translation(through * -1);
                CHECK_NEAR(apart(after[joint.child], swing * world[joint.child]), 0, 1e-12);
                CHECK_NEAR(apart(after[joint.parent], world[joint.parent]), 0, 0);
                if (k < 5) {
                    CHECK_VEC(positionOf(after[tip]), transformPoint(swing, positionOf(world[tip])), 1e-12);
                } else {
                    CHECK_VEC(positionOf(after[tip]), positionOf(world[tip]), 0);
                }
            }
        }
    }

    test("kinematics: a quarter turn of the shoulder pan carries the gripper a quarter of the way round, "
         "at the same height and distance");
    {
        Robot robot;
        CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
        const int tip = linkNamed(robot, "gripper_frame_link"), pan = robot.findJoint("shoulder_pan");
        Random random(7);
        for (int trial = 0; trial < 50; ++trial) {
            std::vector<double> values(robot.joints.size(), 0.0);
            for (int k = 1; k < 5; ++k) {
                const Joint& joint = robot.joints[robot.findJoint(kStreamJoints[k])];
                values[robot.findJoint(kStreamJoints[k])] = random.between(joint.lower, joint.upper);
            }
            const std::vector<Mat4> before = forwardKinematics(robot, values);
            values[pan] = M_PI / 2;
            const std::vector<Mat4> after = forwardKinematics(robot, values);
            const Joint& joint = robot.joints[pan];
            const Vec3 axis = normalize(turned(before[joint.child], joint.axis));
            const Vec3 through = positionOf(before[joint.child]);
            const Vec3 was = positionOf(before[tip]) - through, is = positionOf(after[tip]) - through;
            CHECK_NEAR(dot(is, axis), dot(was, axis), 1e-12);
            const Vec3 wasOut = was - axis * dot(was, axis), isOut = is - axis * dot(is, axis);
            CHECK_NEAR(length(isOut), length(wasOut), 1e-12);
            CHECK_NEAR(dot(isOut, wasOut), 0, 1e-12);
            CHECK_VEC(isOut, cross(axis, wasOut), 1e-12);
        }
    }
}

struct Arm {
    Robot robot;
    std::vector<IkJoint> chain;
    int tip = -1;

    Vec3 tipOf(const std::vector<double>& values) const { return positionOf(forwardKinematics(robot, values)[tip]); }
    bool insideLimits(const std::vector<double>& values) const {
        for (const IkJoint& j : chain) {
            if (values[j.jointIndex] < j.lower - 1e-12 || values[j.jointIndex] > j.upper + 1e-12) return false;
        }
        return true;
    }
    std::vector<double> pose(Random& random, double from = 0, double to = 1) const {
        std::vector<double> values(robot.joints.size(), 0.0);
        for (const IkJoint& j : chain) values[j.jointIndex] = j.lower + random.between(from, to) * (j.upper - j.lower);
        return values;
    }
};

void testIk() {
    Arm arm;
    std::string error;
    test("ik: setting up on the real arm");
    CHECK_MSG(loadUrdf(TEST_URDF, arm.robot, error), error);
    arm.tip = linkNamed(arm.robot, "gripper_frame_link");
    CHECK(arm.tip >= 0);
    for (int k = 0; k < 4; ++k) {
        const int index = arm.robot.findJoint(kStreamJoints[k]);
        arm.chain.push_back({index, arm.robot.joints[index].lower, arm.robot.joints[index].upper});
    }
    const Robot& robot = arm.robot;
    const std::vector<IkJoint>& chain = arm.chain;
    const int roll = robot.findJoint("wrist_roll"), jaw = robot.findJoint("gripper");

    test("ik: a target the gripper is already on is left alone");
    {
        Random random(10);
        for (int trial = 0; trial < 50; ++trial) {
            const std::vector<double> start = arm.pose(random);
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, chain, arm.tip, arm.tipOf(start));
            CHECK_NEAR(miss, 0, 1e-12);
            CHECK(values == start);
        }
    }

    test("ik: no steps allowed means nothing changes, and the distance still comes back");
    {
        Random random(11);
        for (int trial = 0; trial < 50; ++trial) {
            const std::vector<double> start = arm.pose(random);
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, chain, arm.tip, target, 0);
            CHECK(values == start);
            CHECK_NEAR(miss, length(target - arm.tipOf(start)), 1e-12);
        }
    }

    test("ik: reaches a nearby target to within a millimetre");
    {
        Random random(12);
        int reached = 0;
        const int trials = 400;
        double worst = 0;
        for (int trial = 0; trial < trials; ++trial) {
            std::vector<double> start = arm.pose(random, 0.15, 0.85);
            start[roll] = 0.4;
            start[jaw] = 0.7;
            std::vector<double> there = start;
            for (const IkJoint& j : chain) {
                there[j.jointIndex] =
                    std::min(std::max(there[j.jointIndex] + random.between(-0.15, 0.15), j.lower), j.upper);
            }
            const Vec3 target = arm.tipOf(there);
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, chain, arm.tip, target, 100);
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
            CHECK(arm.insideLimits(values));
            CHECK(values[roll] == 0.4 && values[jaw] == 0.7);
            if (miss < 1e-3) ++reached;
            worst = std::max(worst, miss);
        }
        CHECK_MSG(reached == trials,
                  std::to_string(reached) + " of " + std::to_string(trials) + " reached; worst miss " +
                      number(worst * 1000) + " mm");
    }

    test("ik: follows a moving target a few steps at a time, as a drag does");
    {
        Random random(13);
        int followed = 0;
        const int trials = 100;
        for (int trial = 0; trial < trials; ++trial) {
            const std::vector<double> from = arm.pose(random, 0.2, 0.8), to = arm.pose(random, 0.2, 0.8);
            std::vector<double> values = from, along = from;
            double worst = 0;
            for (int step = 1; step <= 300; ++step) {
                for (const IkJoint& j : chain) {
                    along[j.jointIndex] = from[j.jointIndex] + (to[j.jointIndex] - from[j.jointIndex]) * step / 300;
                }
                worst = std::max(worst, solveIk(robot, values, chain, arm.tip, arm.tipOf(along), 12));
                CHECK(arm.insideLimits(values));
            }
            if (worst < 1e-3) ++followed;
        }
        CHECK_MSG(followed >= 95,
                  std::to_string(followed) + " of " + std::to_string(trials) + " stayed within 1 mm all the way");
    }

    test("ik: a target far out of reach makes the arm stretch towards it, inside its limits");
    {
        Random random(14);
        for (int trial = 0; trial < 60; ++trial) {
            const std::vector<double> start = arm.pose(random);
            const Vec3 target = random.direction() * random.between(1.5, 4);
            std::vector<double> values = start;
            const double before = length(target - arm.tipOf(start));
            const double miss = solveIk(robot, values, chain, arm.tip, target, 300);
            CHECK(std::isfinite(miss) && miss > 1.0);
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
            CHECK(miss <= before + 1e-9);
            CHECK(arm.insideLimits(values));
            for (double value : values) CHECK(std::isfinite(value));
        }
        std::vector<double> values(robot.joints.size(), 0.0);
        const Vec3 target{3, 0, 0.1};
        const double miss = solveIk(robot, values, chain, arm.tip, target, 400);
        const Vec3 tip = arm.tipOf(values);
        CHECK_MSG(tip.x > 0.30, "the gripper only got to x = " + number(tip.x));
        CHECK_NEAR(miss, length(target - tip), 1e-12);
    }

    test("ik: joint limits are kept even when the answer lies beyond them");
    {
        Random random(15);
        for (int trial = 0; trial < 100; ++trial) {
            const std::vector<double> start = arm.pose(random, 0.2, 0.8);
            std::vector<IkJoint> narrow = chain;
            for (IkJoint& j : narrow) {
                j.lower = start[j.jointIndex] - 0.05;
                j.upper = start[j.jointIndex] + 0.05;
            }
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, narrow, arm.tip, target, 200);
            for (const IkJoint& j : narrow) {
                CHECK(values[j.jointIndex] >= j.lower - 1e-12 && values[j.jointIndex] <= j.upper + 1e-12);
            }
            const double before = length(target - arm.tipOf(start));
            std::string detail = "trial " + std::to_string(trial) + ": began " + number(before * 1000) +
                                 " mm from the target, ended " + number(miss * 1000) + " mm from it; start";
            for (const IkJoint& j : narrow) detail += " " + number(start[j.jointIndex]);
            detail += "; limits each +-0.05 of that; target " + words(target);
            CHECK_MSG(miss <= before + 1e-9, detail);
        }
    }

    test("ik: with no joints to turn it changes nothing");
    {
        Random random(16);
        const std::vector<double> start = arm.pose(random);
        std::vector<double> values = start;
        const Vec3 target{0.2, 0.1, 0.1};
        const double miss = solveIk(robot, values, {}, arm.tip, target, 50);
        CHECK(values == start);
        CHECK_NEAR(miss, length(target - arm.tipOf(start)), 1e-12);
    }

    test("ik: the same question always gets the same answer");
    {
        Random random(17);
        for (int trial = 0; trial < 30; ++trial) {
            const std::vector<double> start = arm.pose(random);
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> once = start, again = start, checked = start;
            const double first = solveIk(robot, once, chain, arm.tip, target, 60);
            const double second = solveIk(robot, again, chain, arm.tip, target, 60);
            CHECK(once == again && first == second);
            const double third = solveIk(robot, checked, chain, arm.tip, target, 60,
                                         [](const std::vector<double>&) { return -1.0; });
            CHECK(checked == once && third == first);
        }
    }

    auto floorAt = [&](double height) {
        return [&arm, height](const std::vector<double>& values) { return height - arm.tipOf(values).z; };
    };

    test("ik: with a depth to respect, no step takes an arm that is clear into the solid");
    {
        Random random(18);
        int tried = 0, gotLower = 0;
        while (tried < 40) {
            const std::vector<double> start = arm.pose(random, 0.2, 0.8);
            const Vec3 tip = arm.tipOf(start);
            const double height = tip.z - 0.04;
            const JointsPenetrationMetres depth = floorAt(height);
            const Vec3 target = tip + Vec3{random.between(-0.05, 0.05), random.between(-0.05, 0.05), -0.14};
            ++tried;
            std::vector<double> values = start;
            for (int step = 0; step < 150; ++step) {
                solveIk(robot, values, chain, arm.tip, target, 1, depth);
                CHECK_MSG(depth(values) <= 1e-12,
                          "step " + std::to_string(step) + " left the tip " + number(depth(values) * 1000) +
                              " mm under the floor");
                CHECK(arm.insideLimits(values));
            }
            if (arm.tipOf(values).z < tip.z - 0.02) ++gotLower;
            std::vector<double> free = start;
            solveIk(robot, free, chain, arm.tip, target, 150);
            CHECK(height - arm.tipOf(free).z > 0.02);
        }
        CHECK_MSG(gotLower >= 30,
                  "the gripper went down towards the floor in only " + std::to_string(gotLower) + " of 40");
    }

    test("ik: an arm that starts inside the solid may come out, and never goes deeper");
    {
        Random random(19);
        int cameOut = 0;
        for (int trial = 0; trial < 40; ++trial) {
            const std::vector<double> start = arm.pose(random, 0.2, 0.8);
            const Vec3 tip = arm.tipOf(start);
            const JointsPenetrationMetres depth = floorAt(tip.z + 0.03);
            std::vector<double> values = start;
            double deepest = depth(values);
            for (int step = 0; step < 150; ++step) {
                solveIk(robot, values, chain, arm.tip, tip + Vec3{0, 0, 0.08}, 1, depth);
                CHECK(depth(values) <= deepest + 1e-12);
                deepest = std::min(deepest, std::max(depth(values), 0.0));
            }
            if (depth(values) <= 0) ++cameOut;
            values = start;
            for (int step = 0; step < 30; ++step) {
                solveIk(robot, values, chain, arm.tip, tip + Vec3{0, 0, -0.1}, 1, depth);
                CHECK(depth(values) <= depth(start) + 1e-12);
            }
        }
        CHECK_MSG(cameOut >= 30, "came out in only " + std::to_string(cameOut) + " of 40");
    }

    test("ik: solveIkAnywhere reaches targets the plain solver cannot get to from where it starts");
    {
        Random random(20);
        int hard = 0, rescued = 0;
        for (int trial = 0; trial < 3000 && hard < 60; ++trial) {
            std::vector<double> there = arm.pose(random), start = arm.pose(random);
            there[roll] = -0.3;
            start[roll] = -0.3;
            there[jaw] = 0.2;
            start[jaw] = 0.2;
            const Vec3 target = arm.tipOf(there);
            std::vector<double> plain = start;
            const double plainMiss = solveIk(robot, plain, chain, arm.tip, target, 300);
            std::vector<double> values = start;
            const double miss = solveIkAnywhere(robot, values, chain, arm.tip, target);
            CHECK(miss <= plainMiss + 1e-12);
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
            CHECK(arm.insideLimits(values));
            CHECK(values[roll] == -0.3 && values[jaw] == 0.2);
            if (plainMiss < 5e-3) continue;
            ++hard;
            if (miss < 1e-3) ++rescued;
        }
        CHECK_MSG(hard == 60, "found only " + std::to_string(hard) + " cases the plain solver misses");
        CHECK_MSG(rescued >= 57,
                  std::to_string(rescued) + " of " + std::to_string(hard) + " reached with other starting shapes");
    }

    test("ik: solveIkAnywhere is left alone by a target it is already on, and repeats itself");
    {
        Random random(21);
        for (int trial = 0; trial < 20; ++trial) {
            const std::vector<double> start = arm.pose(random);
            std::vector<double> values = start;
            CHECK_NEAR(solveIkAnywhere(robot, values, chain, arm.tip, arm.tipOf(start)), 0, 1e-12);
            CHECK(values == start);
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> once = start, again = start;
            const double first = solveIkAnywhere(robot, once, chain, arm.tip, target);
            const double second = solveIkAnywhere(robot, again, chain, arm.tip, target);
            CHECK(once == again && first == second);
        }
    }

    test("ik: solveIkAnywhere, given a depth and an arm that starts clear, "
         "never answers with a shape inside the solid");
    {
        Random random(22);
        int tried = 0;
        while (tried < 40) {
            const std::vector<double> start = arm.pose(random);
            const double height = arm.tipOf(start).z - random.between(0.01, 0.1);
            const JointsPenetrationMetres depth = floorAt(height);
            const Vec3 target = arm.tipOf(arm.pose(random));
            ++tried;
            std::vector<double> values = start;
            const double miss = solveIkAnywhere(robot, values, chain, arm.tip, target, 16, depth);
            CHECK_MSG(depth(values) <= 1e-12,
                      "answered with the tip " + number(depth(values) * 1000) + " mm under the floor");
            CHECK(arm.insideLimits(values));
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
            if (target.z < height) CHECK(miss >= height - target.z - 1e-9);
        }
    }
}

std::vector<Vec3> cornersOf(const std::vector<Triangle>& triangles) {
    std::vector<Vec3> corners;
    for (const Triangle& t : triangles) corners.insert(corners.end(), t.begin(), t.end());
    return corners;
}

double boxDistance(Vec3 p, Vec3 low, Vec3 high) {
    const Vec3 middle = (low + high) * 0.5, half = (high - low) * 0.5;
    const Vec3 q{std::fabs(p.x - middle.x) - half.x,
                 std::fabs(p.y - middle.y) - half.y,
                 std::fabs(p.z - middle.z) - half.z};
    const Vec3 outside{std::max(q.x, 0.0), std::max(q.y, 0.0), std::max(q.z, 0.0)};
    return length(outside) + std::min(std::max({q.x, q.y, q.z}), 0.0);
}

std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacingMetres) {
    std::vector<Vec3> points;
    forEachSurfacePoint(triangles, spacingMetres, [&](Vec3 p) { points.push_back(p); });
    return points;
}

void testSelfCollision(const std::string& folder) {
    std::string error;
    const double cell = 0.001;

    test("surfacePoints: a small triangle gives its corners, a large one points all over it");
    {
        const Triangle small{{Vec3{0, 0, 0}, Vec3{0.001, 0, 0}, Vec3{0, 0.001, 0}}};
        std::vector<Vec3> points = surfacePoints(cornersOf({small}), 0.002);
        CHECK(points.size() == 3);
        for (const Vec3& corner : small) {
            CHECK(std::count_if(points.begin(), points.end(),
                                [&](const Vec3& p) { return length(p - corner) == 0; }) == 1);
        }

        const Triangle large{{Vec3{0.01, 0.02, 0.03}, Vec3{0.09, 0.03, 0.01}, Vec3{0.02, 0.08, 0.06}}};
        const double spacing = 0.004;
        points = surfacePoints(cornersOf({large}), spacing);
        const Vec3 a = large[0], ab = large[1] - large[0], ac = large[2] - large[0], normal = normalize(cross(ab, ac));
        for (const Vec3& p : points) {
            CHECK(std::fabs(dot(p - a, normal)) < 1e-12);
            const double u = dot(cross(p - a, ac), normal) / dot(cross(ab, ac), normal);
            const double v = dot(cross(ab, p - a), normal) / dot(cross(ab, ac), normal);
            CHECK(u > -1e-9 && v > -1e-9 && u + v < 1 + 1e-9);
        }
        Random random(30);
        double furthest = 0;
        for (int trial = 0; trial < 2000; ++trial) {
            double u = random.next(), v = random.next();
            if (u + v > 1) {
                u = 1 - u;
                v = 1 - v;
            }
            const Vec3 somewhere = a + ab * u + ac * v;
            double nearest = 1e300;
            for (const Vec3& p : points) nearest = std::min(nearest, length(p - somewhere));
            furthest = std::max(furthest, nearest);
        }
        CHECK_MSG(furthest <= spacing, "a place " + number(furthest * 1000) + " mm from any point");
        CHECK(surfacePoints(cornersOf({small, large}), spacing).size() == 3 + points.size());
        CHECK(surfacePoints({}, spacing).empty());
        CHECK(surfacePoints(cornersOf({large}), 0).empty());
    }

    test("distance field: a box, against the distance worked out exactly");
    {
        const Vec3 low{-0.0213, 0.0041, 0.0102}, high{0.0187, 0.0338, 0.0299};
        const DistanceField field = makeDistanceField(cornersOf(boxTriangles(low, high)), cell);
        const size_t cellCount = static_cast<size_t>(field.grid.nx) * field.grid.ny * field.grid.nz;
        CHECK(field.cellMetres == cell && field.distancesMetres.size() == cellCount);
        Random random(31);
        double worst = 0;
        for (int trial = 0; trial < 20000; ++trial) {
            const Vec3 p{random.between(low.x - 0.003, high.x + 0.003),
                         random.between(low.y - 0.003, high.y + 0.003),
                         random.between(low.z - 0.003, high.z + 0.003)};
            worst = std::max(worst, std::fabs(field.distanceAt(p) - boxDistance(p, low, high)));
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst / cell) + " cells out");
        CHECK_NEAR(field.distanceAt((low + high) * 0.5), -(high.z - low.z) / 2, 1.5 * cell);
    }

    test("distance field: a ball, which is only a surface, is solid inside");
    {
        const double radius = 0.02;
        const DistanceField field = makeDistanceField(cornersOf(ballTriangles(radius, 24, 48)), cell);
        Random random(32);
        double worst = 0;
        for (int trial = 0; trial < 20000; ++trial) {
            const Vec3 p = random.direction() * random.between(0, radius + 0.003);
            worst = std::max(worst, std::fabs(field.distanceAt(p) - (length(p) - radius)));
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst / cell) + " cells out");
        CHECK_NEAR(field.distanceAt({0, 0, 0}), -radius, 1.5 * cell);
    }

    test("distance field: beyond its grid, never more than the true distance, and still growing");
    {
        const double radius = 0.02;
        const DistanceField field = makeDistanceField(cornersOf(ballTriangles(radius, 24, 48)), cell);
        Random random(33);
        for (int trial = 0; trial < 2000; ++trial) {
            const Vec3 way = random.direction();
            const double far = random.between(radius + 0.01, 0.5);
            const double here = field.distanceAt(way * far), further = field.distanceAt(way * (far + 0.01));
            CHECK_MSG(here <= far - radius + 1.5 * cell,
                      number(here) + " at " + number(far - radius) + " from the ball");
            CHECK(here > 0.004 && further > here);
        }
        CHECK_NEAR(field.distanceAt({0.5, 0, 0}), 0.5 - radius, 0.004);
    }

    test("distance field: a gap in the surface narrower than a cell does not let the outside in");
    {
        const Vec3 low{-0.01, -0.01, -0.01}, high{0.01, 0.01, 0.01};
        std::vector<Triangle> triangles = boxTriangles(low, high);
        const auto onLid = [&](const Triangle& t) { return t[0].z == high.z && t[1].z == high.z && t[2].z == high.z; };
        for (Triangle& t : triangles) {
            if (!onLid(t)) continue;
            for (Vec3& corner : t) {
                corner.x *= 0.97;
                corner.y *= 0.97;
            }
        }
        CHECK_NEAR(makeDistanceField(cornersOf(triangles), cell).distanceAt({0, 0, 0}), -0.01, 1.5 * cell);
        triangles.erase(std::remove_if(triangles.begin(), triangles.end(), onLid), triangles.end());
        CHECK(triangles.size() == 10);
        CHECK(makeDistanceField(cornersOf(triangles), cell).distanceAt({0, 0, 0}) > 0.005);
    }

    test("distance field: nothing to make one from");
    {
        CHECK(makeDistanceField({}, cell).distancesMetres.empty());
        CHECK(makeDistanceField(cornersOf(boxTriangles({0, 0, 0}, {1, 1, 1})), 0).distancesMetres.empty());
        CHECK(makeDistanceField({}, cell).distanceAt({0, 0, 0}) > 1e6);
    }

    Robot blocks;
    std::map<std::string, Mesh> blockMeshes;
    blockMeshes["cube"] = meshOf(boxTriangles({-0.02, -0.02, -0.02}, {0.02, 0.02, 0.02}), folder);
    blockMeshes["small"] = meshOf(boxTriangles({-0.005, -0.005, 0.195}, {0.005, 0.005, 0.205}), folder);
    for (const char* name : {"block", "carrier", "slider"}) {
        Link link;
        link.name = name;
        link.visuals.push_back(Visual{Mat4(), std::string(name) == "carrier" ? "small" : "cube", ""});
        blocks.links.push_back(link);
    }
    blocks.root = 0;
    {
        Joint turn;
        turn.name = "turn";
        turn.type = JointType::Revolute;
        turn.parent = 0;
        turn.child = 1;
        turn.axis = {0, 0, 1};
        Joint slide;
        slide.name = "slide";
        slide.type = JointType::Prismatic;
        slide.parent = 1;
        slide.child = 2;
        slide.axis = {1, 0, 0};
        blocks.joints = {turn, slide};
    }
    auto blocksAt = [&](double turn, double slide) { return forwardKinematics(blocks, {turn, slide}); };

    test("self collision: which links are compared");
    {
        SelfCollision self(blocks, blockMeshes);
        CHECK(self.links() == std::vector<int>({0, 1, 2}));
        CHECK(self.isCompared(0, 2) && self.isCompared(2, 0));
        CHECK(!self.isCompared(0, 1) && !self.isCompared(1, 2));
        CHECK(!self.isCompared(0, 0) && !self.isCompared(0, 7));
        Robot close = blocks;
        close.links[1].visuals[0].meshPath = "cube";
        const SelfCollision::Nearest nearest =
            SelfCollision(close, blockMeshes).nearest(forwardKinematics(close, {0, 0.1}));
        CHECK_NEAR(nearest.distanceMetres, SelfCollision::kSearchLimitMetres, 0);
        CHECK_NEAR(SelfCollision(close, blockMeshes).nearest(forwardKinematics(close, {0, 0.1}), 1.0).distanceMetres,
                   0.06, 1.5 * cell);
        Robot bare = blocks;
        bare.links[1].visuals.clear();
        CHECK(SelfCollision(bare, blockMeshes).links() == std::vector<int>({0, 2}));
        CHECK(SelfCollision(blocks, {}).links().empty());
        CHECK(SelfCollision(blocks, {}).nearest(blocksAt(0, 0)).linkA == -1);
    }

    test("self collision: two blocks face to face, apart and overlapping");
    {
        const SelfCollision self(blocks, blockMeshes);
        double worst = 0;
        for (double gap = -0.015; gap <= 0.0251; gap += 0.0005) {
            const SelfCollision::Nearest nearest = self.nearest(blocksAt(0, 0.04 + gap));
            worst = std::max(worst, std::fabs(nearest.distanceMetres - gap));
            CHECK(std::min(nearest.linkA, nearest.linkB) == 0 && std::max(nearest.linkA, nearest.linkB) == 2);
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst * 1000) + " mm out");
        SelfCollision::Nearest nearest = self.nearest(blocksAt(0, 0.04 + 0.05));
        CHECK(nearest.distanceMetres == SelfCollision::kSearchLimitMetres && nearest.linkA == -1 &&
              nearest.linkB == -1);
        nearest = self.nearest(blocksAt(0, 0.04 + 0.01), 0.002);
        CHECK(nearest.distanceMetres == 0.002 && nearest.linkA == -1);
        for (double within : {0.002, 0.01, 1.0}) {
            const std::vector<Mat4> blocks = blocksAt(0, 0.041);
            CHECK(self.nearest(blocks, within).distanceMetres == self.nearest(blocks).distanceMetres);
        }
    }

    test("self collision: an edge against a face, with the links turned");
    {
        const SelfCollision self(blocks, blockMeshes);
        double worst = 0;
        for (double gap = -0.008; gap <= 0.0201; gap += 0.0005) {
            const double out = 0.02 * std::sqrt(2.0) + 0.02 + gap;
            worst = std::max(worst, std::fabs(self.nearest(blocksAt(M_PI / 4, out)).distanceMetres - gap));
            worst = std::max(worst, std::fabs(self.nearest(blocksAt(M_PI / 4 + M_PI, out)).distanceMetres - gap));
            worst = std::max(worst, std::fabs(self.nearest(blocksAt(M_PI / 2, 0.04 + gap)).distanceMetres - gap));
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst * 1000) + " mm out");
    }

    test("self collision: links told not to be compared are not");
    {
        SelfCollision self(blocks, blockMeshes);
        self.setCompared(0, 2, false);
        CHECK(!self.isCompared(0, 2) && !self.isCompared(2, 0));
        CHECK(self.nearest(blocksAt(0, 0.03)).linkA == -1);
        self.setCompared(2, 0, true);
        CHECK(self.isCompared(0, 2));
        CHECK(self.nearest(blocksAt(0, 0.03)).distanceMetres < -0.008);
        self.setCompared(0, 0, true);
        self.setCompared(0, 9, true);
        CHECK(!self.isCompared(0, 0) && !self.isCompared(0, 9));
    }

    test("self collision: a pose taken as one the arm can be in counts as clear, "
         "and its two links are let off that much everywhere");
    {
        SelfCollision self(blocks, blockMeshes);
        const double clearance = 0.0015;
        const double before = self.nearest(blocksAt(0, 0.037)).distanceMetres;
        CHECK_NEAR(before, -0.003, 1.5 * cell);
        self.ignoreContactsAlreadyIn(blocksAt(0, 0.037), clearance);
        CHECK_NEAR(self.nearest(blocksAt(0, 0.037)).distanceMetres, clearance + 0.0005, 1e-12);
        const double let = clearance + 0.0005 - before;
        for (double out : {0.030, 0.035, 0.040, 0.045}) {
            SelfCollision fresh(blocks, blockMeshes);
            const std::vector<Mat4> blocks = blocksAt(0, out);
            CHECK_NEAR(self.nearest(blocks).distanceMetres, fresh.nearest(blocks).distanceMetres + let, 1e-12);
        }
        CHECK(self.nearest(blocksAt(0, 0.034)).distanceMetres < 0);
        self.ignoreContactsAlreadyIn(blocksAt(0, 0.06), clearance);
        CHECK(self.nearest(blocksAt(0, 0.037)).distanceMetres == before);
    }

    Robot robot;
    ArmToModelJoint maps[6];
    test("self collision: setting up on the real arm");
    CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
    for (int k = 0; k < 6; ++k) maps[k].modelJoint = robot.findJoint(kStreamJoints[k]);
    CHECK_MSG(loadJointMap(TEST_JOINT_MAP, kStreamJoints, maps, error), error);
    const std::map<std::string, Mesh> meshes = loadMeshesOf(robot);
    SelfCollision self(robot, meshes);
    auto modelOf = [&](const std::array<double, 6>& pose) {
        std::vector<double> values(robot.joints.size(), 0.0);
        for (int k = 0; k < 6; ++k) {
            const double streamed = k < 5 ? pose[k] * kRadiansPerDegree : pose[k];
            values[maps[k].modelJoint] = maps[k].offsetRadians + maps[k].scale * streamed;
        }
        return values;
    };
    auto placed = [&](const std::array<double, 6>& pose) { return forwardKinematics(robot, modelOf(pose)); };
    const std::array<double, 6> rest{1.6, -93.3, 95.6, 78.7, 86.4, 0.13};
    const std::array<double, 6> lifted{1.6, -9.5, -48.7, 78.7, 86.4, 0.13};
    const std::array<double, 6> folded{1.6, -9.5, 97.4, 78.7, 86.4, 0.13};
    const double clearance = 0.0015;
    {
        CHECK(self.links().size() == 7);
        int comparedPairs = 0;
        for (int a : self.links()) {
            for (int b : self.links()) {
                if (a < b && self.isCompared(a, b)) ++comparedPairs;
            }
        }
        CHECK(comparedPairs == 21 - 6);
        for (const Joint& joint : robot.joints) CHECK(!self.isCompared(joint.parent, joint.child));
    }

    test("self collision: the real arm at rest is clear once that pose is taken as one it can be in");
    {
        const double shown = self.nearest(placed(rest)).distanceMetres;
        CHECK_MSG(shown > -0.006 && shown < clearance, number(shown * 1000) + " mm at rest");
        self.ignoreContactsAlreadyIn(placed(rest), clearance);
        const double then = self.nearest(placed(rest)).distanceMetres;
        CHECK_MSG(then >= clearance && then <= clearance + 0.0005 + 1e-12,
                  number(then * 1000) + " mm at rest once let off");
    }

    test("self collision: the real arm's gripper folded into its base is found, and a pose in the open is clear");
    {
        const SelfCollision::Nearest open = self.nearest(placed(lifted)), shut = self.nearest(placed(folded));
        CHECK_MSG(open.distanceMetres > 0.005, number(open.distanceMetres * 1000) + " mm");
        CHECK_MSG(shut.distanceMetres < -0.005, number(shut.distanceMetres * 1000) + " mm");
        const std::set<std::string> names{robot.links[shut.linkA].name, robot.links[shut.linkB].name};
        CHECK(names == std::set<std::string>({"base_link", "gripper_link"}));
    }

    test("self collision: on the real arm, what is nearer than is looked for comes out the same however far is looked");
    {
        Random random(34);
        int touching = 0;
        const int poses = 400;
        for (int trial = 0; trial < poses; ++trial) {
            const std::array<double, 6> pose{random.between(-110, 110), random.between(-95, 95),
                                             random.between(-97, 97), random.between(-103, 103),
                                             random.between(-180, 180), random.next()};
            const std::vector<Mat4> world = placed(pose);
            const SelfCollision::Nearest whole = self.nearest(world, 1.0);
            if (whole.distanceMetres < 0) ++touching;
            if (whole.linkA >= 0) CHECK(self.isCompared(whole.linkA, whole.linkB));
            for (double within : {0.0, clearance, 0.01, SelfCollision::kSearchLimitMetres}) {
                const SelfCollision::Nearest nearest = self.nearest(world, within);
                CHECK_MSG(std::fabs(nearest.distanceMetres - std::min(within, whole.distanceMetres)) <= 1e-12,
                          "within " + number(within) + ": " + number(nearest.distanceMetres) + ", but " +
                              number(whole.distanceMetres) + " looking further");
            }
        }
        CHECK_MSG(touching > poses / 50 && touching < poses / 2,
                  std::to_string(touching) + " of " + std::to_string(poses));
    }

    test("self collision: the solver, given the arm itself to respect, stops at the base instead of going through it");
    {
        const int tip = linkNamed(robot, "gripper_frame_link");
        std::vector<IkJoint> chain;
        for (int k = 0; k < 4; ++k) {
            const int joint = maps[k].modelJoint;
            chain.push_back({joint, robot.joints[joint].lower, robot.joints[joint].upper});
        }
        const JointsPenetrationMetres depth = [&](const std::vector<double>& values) {
            return clearance - self.nearest(forwardKinematics(robot, values), clearance).distanceMetres;
        };
        const std::vector<double> start = modelOf(lifted);
        const Vec3 from = positionOf(forwardKinematics(robot, start)[tip]), into{0.0, 0.0, 0.03};
        CHECK(depth(start) <= 0);
        std::vector<double> values = start, free = start;
        double deepest = -1e300, miss = 0;
        for (int frame = 0; frame < 400; ++frame) {
            const Vec3 target = from + (into - from) * std::min(1.0, frame / 300.0);
            miss = solveIk(robot, values, chain, tip, target, 20, depth);
            deepest = std::max(deepest, depth(values));
            solveIk(robot, free, chain, tip, target, 20);
        }
        CHECK_MSG(deepest <= 0, "the arm got " + number(deepest * 1000) + " mm nearer itself than it is allowed");
        CHECK(self.nearest(forwardKinematics(robot, values)).distanceMetres >= clearance - 1e-12);
        CHECK(miss > 0.02);
        CHECK(length(positionOf(forwardKinematics(robot, values)[tip]) - into) < length(from - into) / 2);
        const double freeDistance = self.nearest(forwardKinematics(robot, free)).distanceMetres;
        CHECK_MSG(freeDistance < -0.005, number(freeDistance * 1000) + " mm");
    }
}

void testSimulatedArm() {
    const PosePenetrationMetres nothing = [](const Pose&) { return -1.0; };
    const Pose degree{kRadiansPerDegree, kRadiansPerDegree, kRadiansPerDegree,
                      kRadiansPerDegree, kRadiansPerDegree, 1 / 122.0};
    Random random(51);
    auto frame = [&]() { return random.next() < 0.01 ? 1 / 30.0 : random.between(1 / 120.0, 1 / 60.0); };

    test("pretend arm: every joint gets to its goal, no faster and no more suddenly than it may");
    {
        SimulatedArm arm;
        const Pose goal{1.0, -1.2, 0.4, 0.002, 0, 0.9};
        double fastest = 0, hardest = 0, took = 0;
        ArmStep step;
        while (!step.arrived && took < 30) {
            const SimulatedArm before = arm;
            const double seconds = frame();
            step = stepToward(arm, goal, seconds, nothing);
            took += seconds;
            CHECK(!step.blocked);
            for (int k = 0; k < 6; ++k) {
                fastest = std::max(fastest, std::fabs(arm.pose[k] - before.pose[k]) / seconds / degree[k]);
                if (arm.pose[k] == goal[k]) continue;
                hardest = std::max(hardest, std::fabs(arm.speed[k] - before.speed[k]) / seconds / degree[k]);
            }
        }
        CHECK(step.arrived && arm.pose == goal && arm.speed == Pose{});
        CHECK_MSG(fastest > 39 && fastest <= 40 + 1e-9, number(fastest) + " degrees a second");
        CHECK_MSG(hardest <= 60 + 1e-6, number(hardest) + " degrees a second, each second");
        const double soonest = 0.9 * 122 / 40 + 40 / 60.0;
        CHECK_MSG(took > soonest - 0.05 && took < soonest + 0.6,
                  number(took) + " s, " + number(soonest) + " at the soonest");
    }

    test("pretend arm: still for a moment as it turns round is not the same as arrived");
    {
        SimulatedArm arm;
        const double each = 1 / 60.0;
        arm.pose[4] = 0.33 * kRadiansPerDegree;
        arm.speed[4] = 60 * kRadiansPerDegree * each;
        const ArmStep first = stepToward(arm, Pose{}, each, nothing);
        CHECK(!first.moved && !first.arrived);
        bool arrived = false;
        for (int n = 0; n < 120 && !arrived; ++n) arrived = stepToward(arm, Pose{}, each, nothing).arrived;
        CHECK(arrived && arm.pose == Pose{});
    }

    test("pretend arm: a joint that would go into something waits, and the others go on");
    {
        const PosePenetrationMetres wall = [](const Pose& pose) { return pose[1] - 0.5; };
        SimulatedArm arm;
        ArmStep step;
        bool blocked = false;
        for (int n = 0; n < 600; ++n) {
            step = stepToward(arm, {0.8, 1.0, 0, 0, 0, 0}, 1 / 60.0, wall);
            CHECK(arm.pose[1] <= 0.5);
            if (step.blocked) CHECK(step.blockedPose[1] > 0.5);
            blocked = blocked || step.blocked;
        }
        CHECK(blocked && !step.arrived && !step.moved);
        CHECK(arm.pose[0] == 0.8 && arm.pose[1] > 0.48);
        CHECK(findPathToRest(SimulatedArm{}, {0.8, 1.0, 0, 0, 0, 0}, wall).empty());
        arm = {{0, 0.7, 0, 0, 0, 0}, {}};
        for (int n = 0; n < 600; ++n) step = stepToward(arm, Pose{}, 1 / 60.0, wall);
        CHECK(step.arrived);
    }

    test("pretend arm: with nothing in the way it goes straight home");
    {
        const Pose rest{0.1, -1.6, 1.6, 1.3, 1.5, 0.1};
        const std::vector<Pose> way = findPathToRest({}, rest, nothing);
        CHECK(way.size() == 1 && way[0] == rest);
    }

    test("pretend arm: from anywhere it is clear of itself, "
         "the real arm's model gets home and stays clear all the way");
    {
        Robot robot;
        std::string error;
        CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
        ArmToModelJoint maps[6];
        for (int k = 0; k < 6; ++k) maps[k].modelJoint = robot.findJoint(kStreamJoints[k]);
        CHECK_MSG(loadJointMap(TEST_JOINT_MAP, kStreamJoints, maps, error), error);
        const std::map<std::string, Mesh> meshes = loadMeshesOf(robot);
        SelfCollision self(robot, meshes);
        auto placed = [&](const Pose& pose) {
            std::vector<double> values(robot.joints.size(), 0.0);
            for (int k = 0; k < 6; ++k) values[maps[k].modelJoint] = maps[k].offsetRadians + maps[k].scale * pose[k];
            return forwardKinematics(robot, values);
        };
        const double clearance = 0.0015;
        const Pose rest{0.02762, -1.62795, 1.66861, 1.37402, 1.5075, 0.13022};
        self.ignoreContactsAlreadyIn(placed(rest), clearance);
        const PosePenetrationMetres depth = [&](const Pose& pose) {
            return clearance - self.nearest(placed(pose), clearance).distanceMetres;
        };

        auto follow = [&](SimulatedArm& arm, const std::vector<Pose>& way) {
            for (const Pose& next : way) {
                double still = 0;
                ArmStep step;
                while (!step.arrived) {
                    const double seconds = frame();
                    step = stepToward(arm, next, seconds, depth);
                    CHECK(depth(arm.pose) <= 0);
                    still = step.moved ? 0 : still + seconds;
                    if (still > 0.4) return false;
                }
            }
            return true;
        };
        const int poses = 120;
        int jams = 0, again = 0, home = 0;
        for (int trial = 0; trial < poses; ++trial) {
            SimulatedArm arm;
            do {
                arm.pose = {random.between(-1.92, 1.92), random.between(-1.62, 1.62), random.between(-1.66, 1.66),
                            random.between(-1.76, 1.76), random.between(-3.11, 3.11), random.between(0.02, 0.98)};
            } while (depth(arm.pose) > 0);
            std::vector<Pose> way = findPathToRest(arm, rest, depth);
            if (way.size() != 1) ++jams;
            while (!way.empty() && !follow(arm, way)) {
                ++again;
                if (again >= poses) break;
                way = findPathToRest(arm, rest, depth);
            }
            if (arm.pose == rest) ++home;
        }
        CHECK_MSG(home == poses, std::to_string(home) + " of " + std::to_string(poses) + " got home");
        CHECK_MSG(jams > poses / 20, "only " + std::to_string(jams) + " could not go straight, so this shows little");
        CHECK_MSG(again < poses / 10, std::to_string(again) + " had to be planned again");
    }
}

void testJointMap(const std::string& folder) {
    std::string error;

    test("jointmap: the real joint_map.txt");
    {
        ArmToModelJoint maps[6];
        CHECK_MSG(loadJointMap(TEST_JOINT_MAP, kStreamJoints, maps, error), error);
        const double scales[6] = {1, 1, 1, 1, 1, 122.2 * kRadiansPerDegree};
        const double offsetsDegrees[6] = {0, -8.5, -6.4, 2, 15, -10};
        for (int k = 0; k < 6; ++k) {
            CHECK_NEAR(maps[k].scale, scales[k], 1e-12);
            CHECK_NEAR(maps[k].offsetRadians, offsetsDegrees[k] * kRadiansPerDegree, 1e-12);
        }
        CHECK_NEAR((maps[5].offsetRadians + maps[5].scale * 0) / kRadiansPerDegree, -10, 1e-9);
        CHECK_NEAR((maps[5].offsetRadians + maps[5].scale * 1) / kRadiansPerDegree, 112.2, 1e-9);
        const double shoulderLift = maps[1].offsetRadians + maps[1].scale * (-94.2 * kRadiansPerDegree);
        CHECK_NEAR(shoulderLift / kRadiansPerDegree, -102.7, 1e-9);
    }

    test("jointmap: comments, blank lines, any order and any spacing");
    {
        writeFile(folder + "/map.txt",
                  "# a comment on a line of its own\n"
                  "\n"
                  "   \t  \n"
                  "gripper\t100   -5   # the jaw\n"
                  "wrist_roll -1 15\n"
                  "  wrist_flex 1 2\n"
                  "elbow_flex 1 -6.4 extra words are ignored\n"
                  "shoulder_lift 0.5 90\n"
                  "shoulder_pan 1 0");
        ArmToModelJoint maps[6];
        CHECK_MSG(loadJointMap(folder + "/map.txt", kStreamJoints, maps, error), error);
        CHECK_NEAR(maps[0].scale, 1, 0);
        CHECK_NEAR(maps[0].offsetRadians, 0, 0);
        CHECK_NEAR(maps[1].scale, 0.5, 0);
        CHECK_NEAR(maps[1].offsetRadians, M_PI / 2, 1e-15);
        CHECK_NEAR(maps[2].offsetRadians, -6.4 * kRadiansPerDegree, 1e-15);
        CHECK_NEAR(maps[4].scale, -1, 0);
        CHECK_NEAR(maps[5].scale, 100 * kRadiansPerDegree, 1e-15);
        CHECK_NEAR(maps[5].offsetRadians, -5 * kRadiansPerDegree, 1e-15);
    }

    test("jointmap: a joint given twice takes the later line");
    {
        writeFile(folder + "/twice.txt",
                  "shoulder_pan 1 0\nshoulder_lift 1 0\nelbow_flex 1 0\nwrist_flex 1 0\nwrist_roll 1 0\ngripper 100 0\n"
                  "shoulder_pan -1 30\n");
        ArmToModelJoint maps[6];
        CHECK_MSG(loadJointMap(folder + "/twice.txt", kStreamJoints, maps, error), error);
        CHECK_NEAR(maps[0].scale, -1, 0);
        CHECK_NEAR(maps[0].offsetRadians, 30 * kRadiansPerDegree, 1e-15);
    }

    test("jointmap: maps that cannot be used are refused, with a reason");
    {
        const std::string good =
            "shoulder_pan 1 0\nshoulder_lift 1 0\nelbow_flex 1 0\nwrist_flex 1 0\nwrist_roll 1 0\ngripper 100 0\n";
        auto refused = [&](const std::string& name, const std::string& contents, const std::string& mentions,
                           bool write = true) {
            if (write) writeFile(folder + "/" + name, contents);
            ArmToModelJoint maps[6];
            std::string why;
            const bool loaded = loadJointMap(folder + "/" + name, kStreamJoints, maps, why);
            CHECK_MSG(!loaded, name + " was accepted");
            CHECK_MSG(why.find(mentions) != std::string::npos,
                      name + ": the reason \"" + why + "\" does not mention \"" + mentions + "\"");
        };
        refused("no-such-map.txt", "", "no-such-map.txt", false);
        refused("empty-map.txt", "", "shoulder_pan");
        refused("comments-only.txt", "# nothing here\n# at all\n", "shoulder_pan");
        refused("no-gripper.txt", good.substr(0, good.find("gripper")), "gripper");
        refused("no-elbow.txt",
                "shoulder_pan 1 0\nshoulder_lift 1 0\nwrist_flex 1 0\nwrist_roll 1 0\ngripper 100 0\n",
                "elbow_flex");
        refused("unknown-joint.txt", good + "thumb 1 0\n", "unknown-joint.txt:7:");
        refused("name-only.txt", "shoulder_pan\n" + good, "name-only.txt:1:");
        refused("one-number.txt", good + "\n\nwrist_flex 1\n", "one-number.txt:9:");
        refused("not-numbers.txt", "shoulder_pan one zero\n" + good, "not-numbers.txt:1:");
    }
}

double shorterTurn(double from, double to) {
    return std::remainder(to - from, 2 * M_PI);
}

const GlideLimits kAppLimits{{0.07, 0, 0.12}, 0.6, 0.01};

CameraPose lookingFrom(double azimuth, double elevation, double away = 1) {
    const double a = azimuth * kRadiansPerDegree, e = elevation * kRadiansPerDegree;
    const Vec3 out{std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
    return {kAppLimits.armCentre + out * away, std::atan2(-out.y, -out.x), -e};
}

std::string words(const CameraPose& pose) {
    return words(pose.eye) + " heading " + number(pose.headingRadians / kRadiansPerDegree) + " pitch " +
           number(pose.pitchRadians / kRadiansPerDegree);
}

double azimuthOf(const CameraPose& pose) {
    return std::atan2(pose.eye.y - kAppLimits.armCentre.y, pose.eye.x - kAppLimits.armCentre.x);
}

double elevationOf(const CameraPose& pose) {
    const Vec3 out = pose.eye - kAppLimits.armCentre;
    return std::atan2(out.z, std::hypot(out.x, out.y));
}

std::vector<Vec3> pointsAllOver(const Mesh& mesh, double apart) {
    std::vector<Vec3> points;
    std::set<std::array<int, 3>> taken;
    for (size_t i = 0; i < mesh.vertices.size(); i += kFloatsPerTriangle) {
        const Vec3 a = cornerPosition(mesh, i / kFloatsPerVertex);
        const Vec3 b = cornerPosition(mesh, i / kFloatsPerVertex + 1);
        const Vec3 c = cornerPosition(mesh, i / kFloatsPerVertex + 2);
        const double longestSide = std::max({length(a - b), length(b - c), length(c - a)});
        const int n = std::max(1, static_cast<int>(std::ceil(longestSide / apart)));
        for (int j = 0; j <= n; ++j) {
            for (int k = 0; j + k <= n; ++k) {
                const Vec3 point = a + (b - a) * (static_cast<double>(j) / n) + (c - a) * (static_cast<double>(k) / n);
                const std::array<int, 3> cell{static_cast<int>(std::floor(point.x / apart)),
                                              static_cast<int>(std::floor(point.y / apart)),
                                              static_cast<int>(std::floor(point.z / apart))};
                if (taken.insert(cell).second) points.push_back(point);
            }
        }
    }
    return points;
}

class Cloud {
public:
    void add(const Vec3& point) { cells_[cellOf(point)].push_back(point); }
    double nearestUpToCell(const Vec3& to) const {
        double best = kCell;
        const Cell middle = cellOf(to);
        for (int i = 0; i < 27; ++i) {
            const auto found = cells_.find({middle[0] + i / 9 - 1, middle[1] + i / 3 % 3 - 1, middle[2] + i % 3 - 1});
            if (found == cells_.end()) continue;
            for (const Vec3& point : found->second) best = std::min(best, length(point - to));
        }
        return best;
    }

private:
    using Cell = std::array<int, 3>;
    static constexpr double kCell = 0.04;
    static Cell cellOf(const Vec3& p) {
        return {static_cast<int>(std::floor(p.x / kCell)),
                static_cast<int>(std::floor(p.y / kCell)),
                static_cast<int>(std::floor(p.z / kCell))};
    }
    std::map<Cell, std::vector<Vec3>> cells_;
};

std::vector<Vec3> eyesAlongCheckedGlide(const CameraPose& from, const CameraPose& to,
                                        const std::vector<Vec3>& arm = {}) {
    const std::string which = "from " + words(from) + " to " + words(to) + ": ";
    const CameraGlide glide(from, to, kAppLimits, arm);
    std::vector<Vec3> eyes{from.eye};
    CHECK_MSG(glide.at(-0.1) == from && glide.at(0) == from, which + "it does not begin there");
    CHECK_MSG(glide.at(CameraGlide::kDurationSeconds) == to && glide.at(9) == to && glide.destination() == to,
              which + "it does not end there");

    const int steps = 250;
    const double each = CameraGlide::kDurationSeconds / steps, step = 0.05;
    const double clear = kAppLimits.clearRadiusMetres - 1e-9;
    const bool onlyAStep = length(to.eye - from.eye) < step;
    CameraPose was = from;
    double turned = 0, turnedBack = 0, around = 0, fastest = 0, lowest = 9, down = 0, nearArm = 0, first = 0, last = 0;
    for (int i = 1; i <= steps; ++i) {
        const CameraPose now = glide.at(i * each);
        eyes.push_back(now.eye);
        const double turn = shorterTurn(was.headingRadians, now.headingRadians), moved = length(now.eye - was.eye);
        turned += turn;
        around += shorterTurn(azimuthOf(was), azimuthOf(now));
        if (turn * shorterTurn(from.headingRadians, to.headingRadians) < 0) {
            turnedBack = std::max(turnedBack, std::fabs(turn));
        }
        fastest = std::max(fastest, moved);
        if (i == 1) first = moved;
        if (i == steps) last = moved;
        lowest = std::min(lowest, now.eye.z);
        if (was.eye.z < kAppLimits.lowestEyeMetres) down = std::max(down, was.eye.z - now.eye.z);
        if (length(now.eye - kAppLimits.armCentre) < clear && length(was.eye - kAppLimits.armCentre) < clear) {
            nearArm = std::max(nearArm, std::fabs(turn));
            const Vec3 before = was.eye - kAppLimits.armCentre, after = now.eye - kAppLimits.armCentre;
            const bool onTable = std::min(was.eye.z, now.eye.z) <= kAppLimits.lowestEyeMetres + 1e-9;
            const bool inMiddle = std::min(length(before), length(after)) < 1e-9;
            if (!onTable && !inMiddle && arm.empty()) {
                nearArm = std::max(nearArm, length(normalize(after) - normalize(before)));
            }
        }
        was = now;
    }
    CHECK_MSG(std::fabs(turned - shorterTurn(from.headingRadians, to.headingRadians)) < 1e-6 && turnedBack < 1e-9,
              which + "it turns by " + number(turned / kRadiansPerDegree) + " degrees, and back by " +
              number(turnedBack / kRadiansPerDegree));
    CHECK_MSG(lowest >= std::min({from.eye.z, to.eye.z, kAppLimits.lowestEyeMetres}) - 1e-9,
              which + "it goes down to " + number(lowest));
    if (to.eye.z >= kAppLimits.lowestEyeMetres) {
        CHECK_MSG(down < 1e-9, which + "from below the table's top it goes down first, by " + number(down));
    }
    CHECK_MSG(fastest < 40 * each, which + "it jumps by " + number(fastest) + " m");
    CHECK_MSG(std::max(first, last) < 0.1 * fastest + 1e-9,
              which + "it starts or stops at once: " + number(first) + " m and " + number(last) + " m, " +
              number(fastest) + " m on the way");
    if (onlyAStep) return eyes;
    CHECK_MSG(nearArm < 1e-6, which + "it circles or turns where the arm can be");
    const double steepest = std::max(std::fabs(elevationOf(from)), std::fabs(elevationOf(to)));
    if (!arm.empty() || steepest > 79 * kRadiansPerDegree) return eyes;
    const double wanted = shorterTurn(azimuthOf(from), azimuthOf(to));
    CHECK_MSG(std::fabs(around - wanted) < 1e-6 || std::fabs(wanted) > M_PI - 1e-6,
              which + "it goes round by " + number(around / kRadiansPerDegree) + " degrees, not " +
              number(wanted / kRadiansPerDegree));
    return eyes;
}

void testCamera() {
    const CameraPose home = lookingFrom(-55, 17), front = lookingFrom(0, 12);
    const CameraPose side = lookingFrom(-90, 12), top = lookingFrom(-90, 89);
    const CameraPose views[] = {home, front, side, top};
    const double half = CameraGlide::kDurationSeconds / 2;

    test("camera: a glide takes half a second, starts and stops gently and is half way in the middle");
    {
        CHECK(CameraGlide::kDurationSeconds == 0.5);
        const CameraGlide glide(front, side, kAppLimits);
        CHECK_NEAR(azimuthOf(glide.at(half)) / kRadiansPerDegree, -45, 1e-9);
        CHECK_NEAR(shorterTurn(135 * kRadiansPerDegree, glide.at(half).headingRadians), 0, 1e-9);
        CHECK_NEAR(glide.at(half).pitchRadians / kRadiansPerDegree, -12, 1e-9);
        CHECK(std::fabs(azimuthOf(glide.at(0.05))) < 4 * kRadiansPerDegree &&
              std::fabs(azimuthOf(glide.at(0.45))) > 86 * kRadiansPerDegree);
    }

    test("camera: from each view to each other one, a metre away from the arm "
         "and with it in the middle of the picture");
    for (const CameraPose& from : views) {
        for (const CameraPose& to : views) {
            if (from == to) continue;
            eyesAlongCheckedGlide(from, to);
            const CameraGlide glide(from, to, kAppLimits);
            for (double t = 0; t < CameraGlide::kDurationSeconds; t += 0.01) {
                const CameraPose now = glide.at(t);
                const Vec3 forward{std::cos(now.pitchRadians) * std::cos(now.headingRadians),
                                   std::cos(now.pitchRadians) * std::sin(now.headingRadians),
                                   std::sin(now.pitchRadians)};
                const Vec3 toArm = kAppLimits.armCentre - now.eye;
                CHECK_NEAR(length(toArm), 1, 1e-9);
                CHECK_MSG(dot(normalize(toArm), forward) > std::cos(0.5 * kRadiansPerDegree),
                          "the arm is " + number(std::acos(dot(normalize(toArm), forward)) / kRadiansPerDegree) +
                          " degrees off the middle");
            }
        }
    }

    test("camera: the shorter way is the one across the back as well");
    {
        const CameraGlide glide(lookingFrom(170, 20), lookingFrom(-150, 20), kAppLimits);
        CHECK_NEAR(shorterTurn(azimuthOf(glide.at(half)), -170 * kRadiansPerDegree), 0, 1e-9);
        eyesAlongCheckedGlide(lookingFrom(170, 20), lookingFrom(-150, 20));
        CameraPose dizzy = home;
        dizzy.headingRadians += 6 * M_PI;
        eyesAlongCheckedGlide(dizzy, front);
        CHECK_NEAR(CameraGlide(dizzy, front, kAppLimits).at(half).headingRadians - dizzy.headingRadians,
                   shorterTurn(home.headingRadians, front.headingRadians) / 2, 1e-9);
    }

    test("camera: to Top and back the picture turns as far as it has to, and does not spin");
    for (double azimuth = -180; azimuth < 180; azimuth += 15) {
        const CameraPose level = lookingFrom(azimuth, 12);
        for (const auto& [from, to] : {std::pair{level, top}, std::pair{top, level}}) {
            eyesAlongCheckedGlide(from, to);
            const CameraGlide glide(from, to, kAppLimits);
            for (int i = 1; i <= 100; ++i) {
                const double fastest = 1.5 * std::fabs(shorterTurn(from.headingRadians, to.headingRadians)) / 100;
                CHECK(std::fabs(shorterTurn(glide.at((i - 1) * 0.005).headingRadians,
                                            glide.at(i * 0.005).headingRadians)) < 1.001 * fastest + 1e-9);
            }
        }
    }

    Random random(11);
    auto anywhere = [&]() {
        while (true) {
            CameraPose pose{kAppLimits.armCentre + random.direction() * random.between(0.02, 2.5),
                            random.between(-7, 7), random.between(-89, 89) * kRadiansPerDegree};
            pose.eye.z = std::max(pose.eye.z, -0.02);
            const bool overTable = std::fabs(pose.eye.x - 0.09) < 0.27 && std::fabs(pose.eye.y) < 0.21;
            const bool inFoot = pose.eye.x > -0.05 && pose.eye.x < 0.12 && std::fabs(pose.eye.y) < 0.08 &&
                                pose.eye.z < 0.13;
            if (!inFoot && (!overTable || pose.eye.z > kAppLimits.lowestEyeMetres)) return pose;
        }
    };
    test("camera: from anywhere to a view: never under the table, clear of the arm, "
         "the shorter way and without a jump");
    for (int i = 0; i < 4000; ++i) eyesAlongCheckedGlide(anywhere(), views[i % 4]);

    test("camera: and to anywhere, as Home can be when it is a --camera");
    for (int i = 0; i < 2000; ++i) eyesAlongCheckedGlide(i % 2 ? anywhere() : views[i / 2 % 4], anywhere());

    test("camera: another view chosen on the way goes there from the spot the camera is at");
    for (int i = 0; i < 2000; ++i) {
        const CameraGlide path(i % 2 ? anywhere() : views[i / 2 % 4], views[(i / 8 + 1) % 4], kAppLimits);
        const CameraPose spot = path.at(random.between(0, CameraGlide::kDurationSeconds));
        eyesAlongCheckedGlide(spot, views[i % 4]);
    }

    test("camera: from exactly over, under and at the point it circles round, and from close beside it");
    for (const Vec3 off : {Vec3{0, 0, 1}, Vec3{0, 0, 0.3}, Vec3{0, 0, -0.09}, Vec3{0, 0, 0},
                           Vec3{1e-9, 0, 0.5}, Vec3{0, 1e-4, 0.7}, Vec3{0.03, 0, 0.02}}) {
        for (const CameraPose& to : views) {
            eyesAlongCheckedGlide({kAppLimits.armCentre + off, 1.0, -0.4}, to);
            eyesAlongCheckedGlide(to, {kAppLimits.armCentre + off, 1.0, -0.4});
        }
    }

    test("camera: a step of a few centimetres is taken straight, also beside the arm");
    {
        const CameraPose from{{0.25, 0.1, 0.2}, 0.3, -0.2}, to{{0.27, 0.12, 0.21}, 0.5, -0.1};
        eyesAlongCheckedGlide(from, to);
        CHECK_VEC(CameraGlide(from, to, kAppLimits).at(half).eye, (Vec3{0.26, 0.11, 0.205}), 1e-9);
    }

    test("camera: the arm reaches nowhere so far that a circling camera could meet it");
    {
        std::string error;
        Robot robot;
        CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
        const std::map<std::string, Mesh> meshes = loadMeshesOf(robot);
        double reach = 0;
        std::vector<double> joints(robot.joints.size());
        for (int i = 0; i < 20000; ++i) {
            for (size_t j = 0; j < joints.size(); ++j) {
                const double low = robot.joints[j].lower, high = robot.joints[j].upper;
                if (i % 3 != 0) {
                    joints[j] = random.between(low, high);
                } else {
                    joints[j] = random.next() < 0.5 ? low : high;
                }
            }
            const std::vector<Mat4> placed = forwardKinematics(robot, joints);
            for (size_t l = 0; l < robot.links.size(); ++l) {
                for (const Visual& visual : robot.links[l].visuals) {
                    const Mesh& mesh = meshes.at(visual.meshPath);
                    const Mat4 at = placed[l] * visual.linkFromMesh;
                    for (int c = 0; c < 8; ++c) {
                        const Vec3 corner = transformPoint(at, boxCorner(mesh.low, mesh.high, c));
                        if (corner.z > -0.03) reach = std::max(reach, length(corner - kAppLimits.armCentre));
                    }
                }
            }
        }
        CHECK_MSG(reach > 0.3 && reach < kAppLimits.clearRadiusMetres - 0.05,
                  "it reaches " + number(reach) + " m");

        test("camera: from beside the arm and back it goes clear of the arm as it stands");
        std::map<std::string, std::vector<Vec3>> outlines, surfaces;
        for (const auto& [path, mesh] : meshes) {
            outlines[path] = outermostPoints(mesh, 160);
            surfaces[path] = pointsAllOver(mesh, 0.004);
        }
        const char* names[] = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
        const double folded[] = {0, -108, 88, 72, 15, -4}, stretched[] = {0, 0, 0, 0, 0, 20};
        int inTheWay = 0;
        for (int pose = 0; pose < 6;) {
            for (int j = 0; j < 6; ++j) {
                const int joint = robot.findJoint(names[j]);
                const double low = robot.joints[joint].lower, high = robot.joints[joint].upper;
                if (pose > 1) {
                    joints[joint] = random.between(low, high);
                } else {
                    const double degrees = pose == 0 ? folded[j] : stretched[j];
                    joints[joint] = std::clamp(degrees * kRadiansPerDegree, low, high);
                }
            }
            const std::vector<Mat4> placed = forwardKinematics(robot, joints);
            std::vector<Vec3> arm;
            Cloud points, surface;
            double lowest = 9;
            for (size_t l = 0; l < robot.links.size(); ++l) {
                for (const Visual& visual : robot.links[l].visuals) {
                    const Mat4 at = placed[l] * visual.linkFromMesh;
                    for (const Vec3& point : outlines[visual.meshPath]) {
                        arm.push_back(transformPoint(at, point));
                        points.add(arm.back());
                        if (static_cast<int>(l) != robot.root) lowest = std::min(lowest, arm.back().z);
                    }
                    for (const Vec3& point : surfaces[visual.meshPath]) surface.add(transformPoint(at, point));
                }
            }
            if (lowest < 0) continue;
            ++pose;
            for (int spots = 0, tries = 0; spots < 80 && tries < 200000; ++tries) {
                CameraPose spot{kAppLimits.armCentre + random.direction() * random.between(0.05, 0.58),
                                random.between(-7, 7), random.between(-89, 89) * kRadiansPerDegree};
                const bool behind = spots % 4 != 0;
                if (behind) {
                    spot.eye = arm[static_cast<size_t>(random.next() * arm.size())] +
                               random.direction() * random.between(0.02, 0.1);
                }
                const double toPoints = points.nearestUpToCell(spot.eye), toSurface = surface.nearestUpToCell(spot.eye);
                if (spot.eye.z < kAppLimits.lowestEyeMetres || toSurface < 0.02) continue;
                if (behind) {
                    const Vec3 out = spot.eye - kAppLimits.armCentre;
                    double onTheWay = 9;
                    for (double away = length(out); away < kAppLimits.clearRadiusMetres; away += 0.01) {
                        const Vec3 eye = kAppLimits.armCentre + normalize(out) * away;
                        onTheWay = std::min(onTheWay, surface.nearestUpToCell(eye));
                    }
                    if (onTheWay > 0.005) continue;
                }
                const CameraPose& view = views[spots / 4 % 4];
                ++spots;
                for (const auto& [from, to] : {std::pair(spot, view), std::pair(view, spot)}) {
                    double nearPoints = 9, nearSurface = 9, straight = 9;
                    for (const Vec3& eye : eyesAlongCheckedGlide(from, to, arm)) {
                        nearPoints = std::min(nearPoints, points.nearestUpToCell(eye));
                        nearSurface = std::min(nearSurface, surface.nearestUpToCell(eye));
                    }
                    const std::string which = "from " + words(from) + " to " + words(to) + ": ";
                    CHECK_MSG(nearPoints > std::min(0.02, 0.989 * toPoints),
                              which + "it passes the points it was given at " + number(nearPoints) + " m, and " +
                                  number(toPoints) + " where it starts or ends");
                    if (toSurface >= 0.03) {
                        CHECK_MSG(nearSurface >= 0.02,
                                  which + "it passes the arm at " + number(nearSurface) + " m, and is " +
                                      number(toSurface) + " away where it starts or ends");
                    }
                    const CameraGlide unknowing(from, to, kAppLimits);
                    for (int i = 0; i <= 100; ++i) {
                        const Vec3 eye = unknowing.at(i * CameraGlide::kDurationSeconds / 100).eye;
                        straight = std::min(straight, surface.nearestUpToCell(eye));
                    }
                    if (straight < 0.01) ++inTheWay;
                }
            }
        }
        CHECK_MSG(inTheWay > 500, "the arm is in the way only " + number(inTheWay) + " times, so this tested little");
    }
}

void testUdp() {
    std::string error;
    UdpReceiver receiver;
    int port = 0;

    test("udp: a receiver that was never opened has nothing to give");
    {
        UdpReceiver unopened;
        Sample sample;
        sample.seq = 77;
        CHECK(unopened.drain(sample) == 0);
        CHECK(sample.seq == 77 && unopened.received == 0 && unopened.lost == 0 && unopened.malformed == 0);
    }

    test("udp: listens on a free port, and a second listener on it is refused");
    for (int candidate = 47000 + getpid() % 1000; candidate < 47000 + getpid() % 1000 + 50 && !port; ++candidate) {
        if (receiver.open(candidate, error)) port = candidate;
    }
    CHECK_MSG(port != 0, "no free port found: " + error);
    if (!port) return;
    {
        UdpReceiver second;
        std::string why;
        CHECK(!second.open(port, why));
        CHECK_MSG(why.find(std::to_string(port)) != std::string::npos, "the reason does not name the port: " + why);
        Sample sample;
        CHECK(second.drain(sample) == 0);
    }

    const int sender = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(static_cast<uint16_t>(port));
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    auto send = [&](const std::string& text) {
        sendto(sender, text.data(), text.size(), 0, reinterpret_cast<const sockaddr*>(&to), sizeof to);
    };
    Sample latest;
    auto drainFor = [&](int samples, int bad) {
        const long long wantedMalformed = receiver.malformed + bad;
        int count = 0;
        waitUntil([&]() {
            count += receiver.drain(latest);
            return count >= samples && receiver.malformed >= wantedMalformed;
        }, 0.25);
        return count;
    };

    test("udp: nothing waiting comes back at once");
    {
        const auto start = std::chrono::steady_clock::now();
        Sample untouched;
        untouched.seq = 5;
        for (int i = 0; i < 1000; ++i) CHECK(receiver.drain(untouched) == 0);
        CHECK(secondsSince(start) < 0.5);
        CHECK(untouched.seq == 5);
    }

    test("udp: a sample is read field by field");
    send("0 1765000000.250000 0.10000 -0.20000 0.30000 -0.40000 0.50000 0.75000");
    CHECK(drainFor(1, 0) == 1);
    CHECK(latest.seq == 0);
    CHECK_NEAR(latest.sentAtUnixSeconds, 1765000000.25, 1e-6);
    {
        const double expected[6] = {0.1, -0.2, 0.3, -0.4, 0.5, 0.75};
        for (int k = 0; k < 6; ++k) CHECK_NEAR(latest.measured[k], expected[k], 1e-12);
    }
    CHECK(receiver.received == 1 && receiver.lost == 0 && receiver.malformed == 0);

    test("udp: several at once are counted, and the newest is the one kept");
    send("1 1.5 1 1 1 1 1 1");
    send("2 2.5 2 2 2 2 2 2");
    send("3 3.5 3 3 3 3 3 0.3");
    CHECK(drainFor(3, 0) == 3);
    CHECK(latest.seq == 3 && latest.sentAtUnixSeconds == 3.5 && latest.measured[0] == 3 && latest.measured[5] == 0.3);
    CHECK(receiver.received == 4 && receiver.lost == 0);

    test("udp: a jump in the numbering is counted as that many lost");
    send("6 6.5 0 0 0 0 0 0");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 2);
    send("7 7.5 0 0 0 0 0 0");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 2 && receiver.received == 6);
    send("107 8.5 0 0 0 0 0 0");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 2 + 99);

    test("udp: numbering that starts again lower is a new sender, not a loss");
    send("0 9.5 0 0 0 0 0 0.9");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 101);
    CHECK(latest.seq == 0 && latest.measured[5] == 0.9);
    send("1 9.6 0 0 0 0 0 0");
    send("3 9.7 0 0 0 0 0 0");
    CHECK(drainFor(2, 0) == 2);
    CHECK(receiver.lost == 102);
    send("3 9.8 0 0 0 0 0 0");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 102);

    test("udp: datagrams that cannot be read are counted and change nothing else");
    {
        const long long received = receiver.received, lost = receiver.lost;
        send("4 10.5 0.1 0.2 0.3 0.4 0.5 0.6");
        CHECK(drainFor(1, 0) == 1);
        const Sample good = latest;
        send("hello, simulator");
        send("");
        send("5 10.6 0.1 0.2 0.3 0.4 0.5");
        send("five 10.6 0.1 0.2 0.3 0.4 0.5 0.6");
        send("5 10.6 0.1 0.2 0.3 zero 0.5 0.6");
        CHECK(drainFor(0, 5) == 0);
        CHECK(receiver.malformed == 5);
        CHECK(receiver.received == received + 1 && receiver.lost == lost);
        CHECK(latest.seq == good.seq && latest.sentAtUnixSeconds == good.sentAtUnixSeconds &&
              latest.measured[3] == good.measured[3]);
        send("5 10.7 0 0 0 0 0 0");
        CHECK(drainFor(1, 0) == 1);
        CHECK(receiver.lost == lost);
    }

    test("udp: a recording's line, with its ninth field, is a sample too; so are other ways of writing numbers");
    {
        const long long malformed = receiver.malformed;
        send("6 10.8 0.1 0.2 0.3 0.4 0.5 0.6 1.234");
        CHECK(drainFor(1, 0) == 1);
        CHECK(latest.seq == 6 && latest.measured[5] == 0.6);
        send("7\t1.0e1   -1e-3 +2.5 .5 -0 3 1\n");
        CHECK(drainFor(1, 0) == 1);
        CHECK(latest.seq == 7 && latest.sentAtUnixSeconds == 10 && latest.measured[0] == -0.001 &&
              latest.measured[1] == 2.5 && latest.measured[2] == 0.5);
        CHECK(receiver.malformed == malformed);
    }

    test("udp: a burst of five hundred arrives whole and in order");
    {
        const long long received = receiver.received, lost = receiver.lost;
        for (int i = 0; i < 500; ++i) {
            char text[128];
            std::snprintf(text, sizeof text, "%d %.6f %.5f 0 0 0 0 0", 8 + i, 20.0 + i, i * 0.001);
            send(text);
        }
        CHECK(drainFor(500, 0) == 500);
        CHECK(receiver.received == received + 500 && receiver.lost == lost);
        CHECK(latest.seq == 507);
        CHECK_NEAR(latest.measured[0], 0.499, 1e-12);
    }
    close(sender);
}

uint32_t bigEndian(const std::string& bytes, size_t at) {
    uint32_t value = 0;
    for (size_t i = at; i < at + 4; ++i) value = (value << 8) | static_cast<unsigned char>(bytes[i]);
    return value;
}

uint32_t checksumOf(const std::string& bytes, size_t from, size_t size) {
    static uint32_t table[256];
    static bool made = false;
    if (!made) {
        for (uint32_t n = 0; n < 256; ++n) {
            uint32_t c = n;
            for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            table[n] = c;
        }
        made = true;
    }
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = from; i < from + size; ++i) {
        crc = table[(crc ^ static_cast<unsigned char>(bytes[i])) & 0xFF] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}

struct PngChunk {
    std::string type, data;
};

std::vector<PngChunk> pngChunks(const std::string& png) {
    std::vector<PngChunk> chunks;
    size_t at = 8;
    bool sound = png.size() > 8;
    while (sound && at + 12 <= png.size()) {
        const uint32_t size = bigEndian(png, at);
        if (at + 12 + size > png.size()) {
            sound = false;
            break;
        }
        chunks.push_back({png.substr(at + 4, 4), png.substr(at + 8, size)});
        CHECK_MSG(bigEndian(png, at + 8 + size) == checksumOf(png, at + 4, 4 + size),
                  "the " + chunks.back().type + " chunk's checksum is wrong");
        at += 12 + size;
    }
    CHECK(sound && at == png.size());
    return chunks;
}

std::string rowsInStoredBlocks(const std::string& zlib, size_t expected) {
    CHECK(zlib.size() >= 6);
    if (zlib.size() < 6) return "";
    const unsigned first = static_cast<unsigned char>(zlib[0]), second = static_cast<unsigned char>(zlib[1]);
    CHECK((first & 0x0F) == 8);
    CHECK((first * 256 + second) % 31 == 0);
    CHECK((second & 0x20) == 0);
    std::string rows;
    size_t z = 2;
    bool last = false;
    int blocks = 0;
    while (!last && z + 5 <= zlib.size()) {
        const unsigned flags = static_cast<unsigned char>(zlib[z]);
        const unsigned size = static_cast<unsigned char>(zlib[z + 1]) | (static_cast<unsigned char>(zlib[z + 2]) << 8);
        const unsigned inverse = static_cast<unsigned char>(zlib[z + 3]) |
                                 (static_cast<unsigned char>(zlib[z + 4]) << 8);
        CHECK((flags & 0x06) == 0);
        CHECK((flags & 0xF8) == 0);
        CHECK(inverse == (~size & 0xFFFF));
        last = flags & 1;
        if (z + 5 + size > zlib.size()) break;
        rows.append(zlib, z + 5, size);
        z += 5 + size;
        ++blocks;
    }
    CHECK(last);
    CHECK_MSG(rows.size() == expected,
              "the blocks hold " + std::to_string(rows.size()) + " bytes, not " + std::to_string(expected));
    CHECK(blocks == static_cast<int>((expected + 65534) / 65535));
    CHECK(z + 4 == zlib.size());
    if (z + 4 != zlib.size() || rows.size() != expected) return "";
    uint32_t a = 1;
    uint32_t b = 0;
    for (unsigned char byte : rows) {
        a = (a + byte) % 65521;
        b = (b + a) % 65521;
    }
    CHECK(bigEndian(zlib, z) == ((b << 16) | a));
    return rows;
}

std::vector<unsigned char> readBackPng(const std::string& path, int width, int height) {
    const std::string png = readFile(path);
    std::vector<unsigned char> pixels;
    CHECK(png.size() > 8 && png.compare(0, 8, "\x89PNG\r\n\x1a\n") == 0);
    const std::vector<PngChunk> chunks = pngChunks(png);
    CHECK(chunks.size() == 3);
    if (chunks.size() != 3) return pixels;
    CHECK(chunks[0].type == "IHDR" && chunks[1].type == "IDAT" && chunks[2].type == "IEND");
    CHECK(chunks[2].data.empty());

    const std::string& header = chunks[0].data;
    CHECK(header.size() == 13);
    if (header.size() != 13) return pixels;
    CHECK(bigEndian(header, 0) == static_cast<uint32_t>(width));
    CHECK(bigEndian(header, 4) == static_cast<uint32_t>(height));
    CHECK(header[8] == 8);
    CHECK(header[9] == 2);
    CHECK(header[10] == 0 && header[11] == 0 && header[12] == 0);

    const size_t expected = static_cast<size_t>(height) * (static_cast<size_t>(width) * 3 + 1);
    const std::string rows = rowsInStoredBlocks(chunks[1].data, expected);
    if (rows.size() != expected) return pixels;

    bool unfiltered = true;
    for (int y = 0; y < height; ++y) {
        const size_t start = static_cast<size_t>(y) * (width * 3 + 1);
        unfiltered = unfiltered && rows[start] == 0;
        pixels.insert(pixels.end(), rows.begin() + start + 1, rows.begin() + start + 1 + width * 3);
    }
    CHECK(unfiltered);
    return pixels;
}

void testPng(const std::string& folder) {
    auto picture = [](int width, int height) {
        std::vector<unsigned char> rgb(static_cast<size_t>(width) * height * 3);
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                for (int c = 0; c < 3; ++c) {
                    const size_t at = (static_cast<size_t>(y) * width + x) * 3 + c;
                    rgb[at] = static_cast<unsigned char>(x * 7 + y * 13 + c * 101 + x * y);
                }
            }
        }
        return rgb;
    };
    struct Size {
        int width, height;
        const char* why;
    };
    const Size sizes[] = {{1, 1, "one pixel"},
                          {3, 2, "an odd little size"},
                          {200, 150, "more than one block's worth of bytes"},
                          {1456, 15, "exactly one full block (65535 bytes)"},
                          {1456, 30, "exactly two full blocks"},
                          {1457, 15, "one full block and fifteen bytes over"},
                          {980, 400, "about a third of the simulator's own view"}};
    for (const Size& size : sizes) {
        test(std::string("png: ") + std::to_string(size.width) + " x " + std::to_string(size.height) + ", " +
             size.why + ", reads back as it was written");
        const std::string path = folder + "/picture.png";
        const std::vector<unsigned char> rgb = picture(size.width, size.height);
        CHECK(writePng(path, size.width, size.height, rgb));
        const std::vector<unsigned char> back = readBackPng(path, size.width, size.height);
        CHECK(back == rgb);
        CHECK(std::filesystem::file_size(path) > rgb.size());
    }

    test("png: the top row of the picture is the first row in the file");
    {
        const std::vector<unsigned char> rgb = {255, 0, 0, 255, 0, 0, 0, 0, 255, 0, 0, 255};
        CHECK(writePng(folder + "/two-rows.png", 2, 2, rgb));
        const std::vector<unsigned char> back = readBackPng(folder + "/two-rows.png", 2, 2);
        CHECK(back.size() == 12 && back[0] == 255 && back[2] == 0 && back[6] == 0 && back[8] == 255);
    }

    test("png: the same picture always makes the same file, and a new one replaces the old");
    {
        const std::vector<unsigned char> rgb = picture(40, 30);
        CHECK(writePng(folder + "/a.png", 40, 30, rgb));
        CHECK(writePng(folder + "/b.png", 40, 30, rgb));
        CHECK(readFile(folder + "/a.png") == readFile(folder + "/b.png"));
        CHECK(writePng(folder + "/a.png", 3, 2, picture(3, 2)));
        CHECK(readBackPng(folder + "/a.png", 3, 2) == picture(3, 2));
    }

    test("png: a file that cannot be written is reported");
    CHECK(!writePng(folder + "/no/such/folder/picture.png", 3, 2, picture(3, 2)));
    CHECK(!writePng(folder, 3, 2, picture(3, 2)));
}

double volumeOf(const Mesh& mesh) {
    double six = 0;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        const Triangle corners = triangleAt(mesh, t);
        six += dot(corners[0], cross(corners[1], corners[2]));
    }
    return six / 6;
}

void testShapes() {
    test("shapes: the platform is a slab with its top at z = 0");
    {
        const double width = 0.52, depth = 0.40, height = 0.03, corner = 0.03, bevel = 0.003;
        const Mesh slab = makeSlab({width, depth, height, corner, bevel});
        CHECK(slab.triangleCount() == 4 * 17 * 6);
        CHECK_VEC(slab.low, Vec3({-width / 2, -depth / 2, -height}), 0);
        CHECK_VEC(slab.high, Vec3({width / 2, depth / 2, 0}), 0);
        Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
        bool unit = true, facing = true;
        for (size_t c = 0; c < slab.vertices.size() / kFloatsPerVertex; ++c) {
            const Vec3 p = cornerPosition(slab, c), n = cornerNormal(slab, c);
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
            unit = unit && std::fabs(length(n) - 1) < 1e-6;
            if (p.z == 0 && c % 3 == 0 && cornerPosition(slab, c + 1).z == 0 && cornerPosition(slab, c + 2).z == 0) {
                facing = facing && n.z > 0.99;
            }
        }
        CHECK_VEC(low, slab.low, 1e-7);
        CHECK_VEC(high, slab.high, 1e-7);
        CHECK(unit);
        CHECK(facing);
        int inwards = 0;
        for (size_t t = 0; t < slab.triangleCount(); ++t) {
            const Triangle corners = triangleAt(slab, t);
            const Vec3 wound = cross(corners[1] - corners[0], corners[2] - corners[0]);
            const Vec3 normals = cornerNormal(slab, t * 3) + cornerNormal(slab, t * 3 + 1) +
                                 cornerNormal(slab, t * 3 + 2);
            if (length(wound) > 1e-12 && dot(wound, normals) <= 0) ++inwards;
        }
        CHECK_MSG(inwards == 0, std::to_string(inwards) + " triangles face inwards");
        const double rounded = (width * depth - (4 - M_PI) * corner * corner) * height;
        CHECK(volumeOf(slab) > 0.99 * rounded && volumeOf(slab) < rounded);
    }

    test("shapes: the ball that marks the gripper's target");
    for (double radius : {0.011, 1.0, 2.5}) {
        const Mesh ball = makeSphere(radius);
        CHECK(ball.triangleCount() == 16 * 32 * 2);
        CHECK_VEC(ball.low, Vec3({-radius, -radius, -radius}), 0);
        CHECK_VEC(ball.high, Vec3({radius, radius, radius}), 0);
        bool onSurface = true, outward = true;
        for (size_t c = 0; c < ball.vertices.size() / kFloatsPerVertex; ++c) {
            const Vec3 p = cornerPosition(ball, c), n = cornerNormal(ball, c);
            onSurface = onSurface && std::fabs(length(p) - radius) < 1e-6 * radius;
            outward = outward && std::fabs(length(n) - 1) < 1e-6 && length(n - p * (1 / radius)) < 1e-6;
        }
        CHECK(onSurface);
        CHECK(outward);
        int inwards = 0;
        for (size_t t = 0; t < ball.triangleCount(); ++t) {
            const auto [a, b, c] = triangleAt(ball, t);
            const Vec3 wound = cross(b - a, c - a);
            if (length(wound) > 1e-9 * radius * radius && dot(wound, a + b + c) <= 0) ++inwards;
        }
        CHECK_MSG(inwards == 0, std::to_string(inwards) + " triangles face inwards");
        const double whole = 4.0 / 3 * M_PI * radius * radius * radius;
        CHECK(volumeOf(ball) > 0.97 * whole && volumeOf(ball) < whole);
    }
}

std::vector<std::string> shell(const std::string& script, const std::string& argument = "") {
    std::vector<std::string> command = {"/bin/sh", "-c", script};
    if (!argument.empty()) command.push_back(argument);
    return command;
}

bool waitForExit(ChildProcess& child, double seconds = 4) {
    return waitUntil([&]() { return !child.pollRunning(); }, seconds);
}

void testProcess(const std::string& folder) {
    std::string error;

    test("process: a program that is not there cannot be started");
    {
        ChildProcess child;
        CHECK(!child.start({"/no/such/program", "argument"}, error));
        CHECK_MSG(error.find("/no/such/program") != std::string::npos, error);
        CHECK(!child.pollRunning());
        CHECK(child.takeLines().empty());
        child.send("nobody is listening\n");
        child.interrupt();
        child.closeInput();
        child.stop();
        writeFile(folder + "/not-a-program.txt", "just text\n");
        error.clear();
        CHECK(!child.start({folder + "/not-a-program.txt"}, error));
        CHECK(!error.empty());
    }

    test("process: what a program prints arrives line by line, in order");
    {
        ChildProcess child;
        CHECK_MSG(child.start(shell("echo one; echo two 2; echo; echo 'to stderr' >&2; printf 'no newline at the end'"),
                              error),
                  error);
        CHECK(waitForExit(child));
        const std::vector<std::string> lines = child.takeLines();
        CHECK(lines == std::vector<std::string>({"one", "two 2", "to stderr", "no newline at the end"}));
        CHECK(child.lastLine() == "no newline at the end");
        CHECK(child.exitCode() == 0);
        CHECK(child.takeLines().empty());
        CHECK(child.lastLine() == "no newline at the end");
        CHECK(!child.pollRunning());
    }

    test("process: a carriage return ends a line too, as a redrawn status line does");
    {
        ChildProcess child;
        CHECK(child.start(shell("printf '10 Hz\\r20 Hz\\r30 Hz\\n'"), error));
        CHECK(waitForExit(child));
        CHECK(child.takeLines() == std::vector<std::string>({"10 Hz", "20 Hz", "30 Hz"}));
    }

    test("process: two thousand lines arrive whole");
    {
        ChildProcess child;
        CHECK(child.start(shell("i=0; while [ $i -lt 2000 ]; do echo \"line $i of two thousand\"; i=$((i+1)); done"),
                          error));
        std::vector<std::string> lines;
        const bool ended = waitUntil([&]() {
            const bool running = child.pollRunning();
            for (const std::string& line : child.takeLines()) lines.push_back(line);
            return !running;
        }, 6);
        CHECK(ended);
        CHECK(lines.size() == 2000);
        bool inOrder = lines.size() == 2000;
        for (size_t i = 0; i < lines.size() && inOrder; ++i) {
            inOrder = lines[i] == "line " + std::to_string(i) + " of two thousand";
        }
        CHECK(inOrder);
    }

    test("process: the exit code is the program's own, and a signal shows as 128 plus its number");
    {
        ChildProcess child;
        CHECK(child.start(shell("exit 3"), error));
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 3);
        CHECK(child.start(shell("echo failing; exit 117"), error));
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 117 && child.lastLine() == "failing");
        CHECK(child.start(shell("kill -TERM $$"), error));
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 128 + SIGTERM);
        CHECK(child.start(shell("true"), error));
        CHECK(child.lastLine().empty());
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 0);
    }

    test("process: programs are started with Python's output unbuffered and the simulator's own environment");
    {
        setenv("UNIT_TEST_MARK", "passed on", 1);
        ChildProcess child;
        CHECK(child.start(shell("echo \"$PYTHONUNBUFFERED\"; echo \"$UNIT_TEST_MARK\"; echo \"$0\"", "the argument"),
                          error));
        CHECK(waitForExit(child));
        CHECK(child.takeLines() == std::vector<std::string>({"1", "passed on", "the argument"}));
    }

    test("process: send reaches the program's input, and closing the input tells it nothing more is coming");
    {
        ChildProcess child;
        CHECK(child.start({"/bin/cat"}, error));
        std::vector<std::string> lines;
        auto collect = [&](size_t wanted) {
            return waitUntil([&]() {
                child.pollRunning();
                for (const std::string& line : child.takeLines()) lines.push_back(line);
                return lines.size() >= wanted;
            }, 3);
        };
        child.send("0.1 0.2 0.3 0.4 0.5 0.6\n");
        CHECK(collect(1));
        child.send("pause\nresume\n");
        CHECK(collect(3));
        CHECK(lines == std::vector<std::string>({"0.1 0.2 0.3 0.4 0.5 0.6", "pause", "resume"}));
        CHECK(child.pollRunning());
        child.closeInput();
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 0);
        child.send("too late\n");
        CHECK(child.takeLines().empty());
    }

    test("process: writing to a program that has stopped listening does no harm");
    {
        ChildProcess child;
        CHECK(child.start(shell("exec 0<&-; sleep 0.4; echo still here"), error));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        for (int i = 0; i < 20; ++i) child.send("anyone?\n");
        CHECK(child.pollRunning());
        CHECK(waitForExit(child));
        CHECK(child.lastLine() == "still here" && child.exitCode() == 0);
    }

    test("process: interrupt is one Ctrl-C, which the program can catch and act on");
    {
        ChildProcess child;
        CHECK(child.start(shell("trap 'echo going back to rest; exit 7' INT; echo ready; while :; do sleep 0.02; done"),
                          error));
        CHECK(waitUntil([&]() { return child.pollRunning() && child.lastLine() == "ready"; }, 3));
        const auto start = std::chrono::steady_clock::now();
        child.interrupt();
        CHECK(secondsSince(start) < 0.1);
        CHECK(waitForExit(child));
        CHECK(child.lastLine() == "going back to rest");
        CHECK(child.exitCode() == 7);
    }

    test("process: stop ends a program at once if Ctrl-C is enough");
    {
        ChildProcess child;
        CHECK(child.start({"/bin/sleep", "30"}, error));
        CHECK(child.pollRunning());
        const auto start = std::chrono::steady_clock::now();
        child.stop();
        CHECK_MSG(secondsSince(start) < 1.0, "took " + number(secondsSince(start)) + " s");
        CHECK(!child.pollRunning());
        CHECK(child.exitCode() == 128 + SIGINT);
        child.stop();
        CHECK(child.start(shell("trap 'echo port closed; exit 0' INT; echo ready; while :; do sleep 0.02; done"),
                          error));
        CHECK(waitUntil([&]() { return child.pollRunning() && child.lastLine() == "ready"; }, 3));
        child.stop();
        CHECK(child.lastLine() == "port closed" && child.exitCode() == 0);
    }

    test("process: stop waits two seconds for a program that ignores Ctrl-C, then ends it by force");
    {
        ChildProcess child;
        CHECK(child.start(shell("trap '' INT; exec sleep 30"), error));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        const auto start = std::chrono::steady_clock::now();
        child.stop();
        const double took = secondsSince(start);
        CHECK_MSG(took > 1.8 && took < 3.0, "took " + number(took) + " s");
        CHECK(!child.pollRunning());
        CHECK(child.exitCode() == 128 + SIGKILL);
    }

    test("process: starting another program stops the one before it");
    {
        const std::string marker = folder + "/stopped-first";
        ChildProcess child;
        CHECK(child.start(shell("trap 'echo yes > \"$0\"; exit 0' INT; echo ready; while :; do sleep 0.02; done",
                                marker),
                          error));
        CHECK(waitUntil([&]() { return child.pollRunning() && child.lastLine() == "ready"; }, 3));
        CHECK(child.start(shell("echo second"), error));
        CHECK(std::filesystem::exists(marker));
        CHECK(waitForExit(child));
        CHECK(child.takeLines() == std::vector<std::string>({"second"}));
    }

    test("process: an ordinary program is stopped when its ChildProcess goes away");
    {
        const std::string marker = folder + "/stopped-at-the-end";
        {
            ChildProcess child;
            CHECK(child.start(shell("trap 'echo yes > \"$0\"; exit 0' INT; echo ready; while :; do sleep 0.02; done",
                                    marker),
                              error));
            CHECK(waitUntil([&]() { return child.pollRunning() && child.lastLine() == "ready"; }, 3));
        }
        CHECK(std::filesystem::exists(marker));
    }

    const std::string foldsAway = "cat > /dev/null; sleep 0.4; echo finished > \"$0\"";

    test("process: a program that finishes itself is not stopped when its ChildProcess goes away, only told to finish");
    {
        const std::string marker = folder + "/finished-by-itself";
        const auto start = std::chrono::steady_clock::now();
        {
            ChildProcess child;
            CHECK(child.start(shell(foldsAway, marker), error, OnStop::LetFinish));
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            CHECK(child.pollRunning());
        }
        CHECK(secondsSince(start) < 0.4);
        CHECK(!std::filesystem::exists(marker));
        CHECK_MSG(waitUntil([&]() { return std::filesystem::exists(marker); }, 4),
                  "it never finished: it was cut short");
    }

    test("process: closing the input of a program that finishes itself lets it finish in its own time");
    {
        const std::string marker = folder + "/finished-when-told";
        ChildProcess child;
        CHECK(child.start(shell(foldsAway + "; echo back at rest", marker), error, OnStop::LetFinish));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        child.closeInput();
        CHECK(child.pollRunning());
        CHECK(waitForExit(child));
        CHECK(std::filesystem::exists(marker));
        CHECK(child.lastLine() == "back at rest" && child.exitCode() == 0);
    }

    test("process: stop() does not cut short a program that finishes itself");
    {
        const std::string marker = folder + "/finished-despite-stop";
        ChildProcess child;
        CHECK(child.start(shell("trap '' INT; cat > /dev/null; sleep 2.5; echo finished > \"$0\"", marker), error,
                          OnStop::LetFinish));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        child.stop();
        CHECK_MSG(waitUntil([&]() { return std::filesystem::exists(marker); }, 4),
                  "stop() ended it by force after two seconds; it never got to finish");
    }
}

}

int main() {
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, SIG_DFL);

    const auto start = std::chrono::steady_clock::now();
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / ("so101-unit-tests-" + std::to_string(getpid()));
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);
    const std::string scratch = folder.string();

    testMath();
    testStl(scratch);
    testNormals(scratch);
    testNormalStore(scratch);
    testUrdf(scratch);
    testKinematics(scratch);
    testIk();
    testSelfCollision(scratch);
    testSimulatedArm();
    testJointMap(scratch);
    testCamera();
    testUdp();
    testPng(scratch);
    testShapes();
    testProcess(scratch);
    endTest();

    std::filesystem::remove_all(folder, ignored);
    std::printf("\n%d tests, %d checks, %d failed, in %.1f s.\n", g_tests, g_checks, g_failures, secondsSince(start));
    if (g_failures) {
        std::printf("%d of the tests failed.\n", g_testsFailed);
    } else {
        std::printf("All unit tests passed.\n");
    }
    return g_failures ? 1 : 0;
}
