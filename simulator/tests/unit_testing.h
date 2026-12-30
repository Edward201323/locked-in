#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "math3d.h"
#include "stl.h"
#include "surface_points.h"
#include "urdf.h"

inline int g_checks = 0, g_failures = 0;
inline int g_testChecks = 0, g_testFailures = 0;
inline int g_tests = 0, g_testsFailed = 0;
inline std::string g_test;

inline void endTest() {
    if (g_test.empty()) return;
    std::printf("%s  %s (%d checks)\n", g_testFailures ? "FAIL" : "ok  ", g_test.c_str(), g_testChecks);
    std::fflush(stdout);
    ++g_tests;
    if (g_testFailures) ++g_testsFailed;
    g_test.clear();
}

inline void test(const std::string& name) {
    endTest();
    g_test = name;
    g_testChecks = 0;
    g_testFailures = 0;
}

inline void check(bool ok, const char* what, int line, const std::string& detail = "") {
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

inline std::string number(double value) {
    char text[40];
    std::snprintf(text, sizeof text, "%.9g", value);
    return text;
}

inline bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

inline std::string words(Vec3 v) {
    return "(" + number(v.x) + ", " + number(v.y) + ", " + number(v.z) + ")";
}

inline void checkNear(double got, double expected, double tolerance, const char* what, int line) {
    check(std::fabs(got - expected) <= tolerance, what, line,
          "got " + number(got) + ", expected " + number(expected) + " within " + number(tolerance));
}

inline void checkVec(Vec3 got, Vec3 expected, double tolerance, const char* what, int line) {
    check(length(got - expected) <= tolerance, what, line,
          "got " + words(got) + ", expected " + words(expected) + " within " + number(tolerance));
}

inline double finiteOrFailed(double value, const char* what, int line) {
    if (!std::isfinite(value)) check(false, what, line, "got " + number(value));
    return value;
}

#define CHECK(condition) check((condition), #condition, __LINE__)
#define CHECK_MSG(condition, detail) check((condition), #condition, __LINE__, (detail))
#define CHECK_NEAR(got, expected, tolerance) checkNear((got), (expected), (tolerance), #got " ~ " #expected, __LINE__)
#define CHECK_VEC(got, expected, tolerance) checkVec((got), (expected), (tolerance), #got " ~ " #expected, __LINE__)
#define FINITE(value) finiteOrFailed((value), #value " is finite", __LINE__)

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

inline void writeFile(const std::string& path, const std::string& contents) {
    std::ofstream file(path, std::ios::binary);
    file.write(contents.data(), static_cast<std::streamsize>(contents.size()));
}

inline std::string readFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}

inline double secondsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

inline bool waitUntil(const std::function<bool()>& done, double seconds) {
    const auto start = std::chrono::steady_clock::now();
    while (true) {
        if (done()) return true;
        if (secondsSince(start) > seconds) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
}

inline Vec3 positionOf(const Mat4& m) {
    return {m.at(0, 3), m.at(1, 3), m.at(2, 3)};
}

inline Vec3 turned(const Mat4& m, Vec3 v) {
    return transformPoint(m, v) - positionOf(m);
}

inline double apart(const Mat4& a, const Mat4& b) {
    double most = 0;
    for (int i = 0; i < 16; ++i) most = std::max(most, std::fabs(a.m[i] - b.m[i]));
    return most;
}

inline bool isRigid(const Mat4& m, double tolerance = 1e-9) {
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

inline Vec3 boxCorner(Vec3 low, Vec3 high, int index) {
    return {index & 1 ? high.x : low.x,
            index & 2 ? high.y : low.y,
            index & 4 ? high.z : low.z};
}

inline std::vector<Triangle> boxTriangles(Vec3 low, Vec3 high) {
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

inline Vec3 asFloats(Vec3 p) {
    return {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
}

inline std::vector<Triangle> ballTriangles(double radius, int rings, int slices) {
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

inline std::vector<Triangle> cylinderTriangles(double radius, double height, int sides) {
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

inline std::vector<Triangle> turnedRound(const std::vector<std::pair<double, double>>& anticlockwiseOutlineRadiusZ,
                                         int sides) {
    std::vector<Triangle> triangles;
    for (size_t i = 0; i < anticlockwiseOutlineRadiusZ.size(); ++i) {
        const auto [fromAxis, low] = anticlockwiseOutlineRadiusZ[i];
        const auto [toAxis, high] = anticlockwiseOutlineRadiusZ[(i + 1) % anticlockwiseOutlineRadiusZ.size()];
        for (int side = 0; side < sides; ++side) {
            const auto at = [&](double far, double z, int corner) {
                const double angle = 2 * M_PI * (corner % sides) / sides;
                return Vec3{far * std::cos(angle), far * std::sin(angle), z};
            };
            const Vec3 a = at(fromAxis, low, side), b = at(fromAxis, low, side + 1);
            const Vec3 c = at(toAxis, high, side + 1), d = at(toAxis, high, side);
            if (fromAxis > 0) triangles.push_back({a, b, c});
            if (toAxis > 0) triangles.push_back({a, c, d});
        }
    }
    return triangles;
}

inline Vec3 normalOf(const Triangle& t) {
    return normalize(cross(t[1] - t[0], t[2] - t[0]));
}

inline std::string binaryStl(const std::vector<Triangle>& triangles,
                             const std::string& header = "made by unit_tests.cpp") {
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

inline std::string asciiStl(const std::vector<Triangle>& triangles) {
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

inline Vec3 cornerPosition(const Mesh& mesh, size_t corner) {
    const float* const position = &mesh.vertices[corner * kFloatsPerVertex];
    return {position[0], position[1], position[2]};
}

inline Vec3 cornerNormal(const Mesh& mesh, size_t corner) {
    const float* const normal = &mesh.vertices[corner * kFloatsPerVertex + kFloatsBeforeNormal];
    return {normal[0], normal[1], normal[2]};
}

inline Triangle triangleAt(const Mesh& mesh, size_t triangle) {
    const size_t first = triangle * 3;
    return {cornerPosition(mesh, first), cornerPosition(mesh, first + 1), cornerPosition(mesh, first + 2)};
}

inline Mesh meshOf(const std::vector<Triangle>& triangles, const std::string& folder) {
    const std::string path = folder + "/mesh-of.stl";
    writeFile(path, binaryStl(triangles));
    Mesh mesh;
    std::string error;
    loadStl(path, mesh, error);
    return mesh;
}

inline std::set<std::string> meshFilesOf(const Robot& robot) {
    std::set<std::string> files;
    for (const Link& link : robot.links) {
        for (const Visual& visual : link.visuals) files.insert(visual.meshPath);
    }
    return files;
}

inline std::map<std::string, Mesh> loadMeshesOf(const Robot& robot) {
    std::map<std::string, Mesh> meshes;
    std::string error;
    for (const std::string& file : meshFilesOf(robot)) CHECK_MSG(loadStl(file, meshes[file], error), error);
    return meshes;
}

inline double reachOf(const std::vector<Vec3>& points, Vec3 direction) {
    double most = -1e300;
    for (const Vec3& p : points) most = std::max(most, dot(p, direction));
    return most;
}

inline std::vector<Vec3> allCorners(const Mesh& mesh) {
    std::vector<Vec3> points;
    for (size_t corner = 0; corner < mesh.vertices.size() / kFloatsPerVertex; ++corner) {
        points.push_back(cornerPosition(mesh, corner));
    }
    return points;
}

inline Vec3 projected(const Mat4& m, Vec3 p, double* wOut = nullptr) {
    double out[4];
    for (int row = 0; row < 4; ++row) {
        out[row] = m.at(row, 0) * p.x + m.at(row, 1) * p.y + m.at(row, 2) * p.z + m.at(row, 3);
    }
    if (wOut) *wOut = out[3];
    return {out[0] / out[3], out[1] / out[3], out[2] / out[3]};
}

inline std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacingMetres) {
    std::vector<Vec3> points;
    forEachSurfacePoint(triangles, spacingMetres, [&](Vec3 p) { points.push_back(p); });
    return points;
}
