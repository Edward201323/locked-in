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

#include "arm_model_tests.h"
#include "camera.h"
#include "default_world_tests.h"
#include "drawing_tests.h"
#include "pad_tests.h"
#include "grab_tests.h"
#include "ik.h"
#include "jointmap.h"
#include "kinematics.h"
#include "arm_jobs_tests.h"
#include "real_arm_trial_tests.h"
#include "cable_tests.h"
#include "loose_scene_tests.h"
#include "control_part_tests.h"
#include "openable_part_tests.h"
#include "part_touches_tests.h"
#include "math3d.h"
#include "normals.h"
#include "normalstore.h"
#include "png.h"
#include "penetration.h"
#include "process.h"
#include "placement_tests.h"
#include "recorded_tests.h"
#include "scene_physics_tests.h"
#include "scene_tests.h"
#include "session_tests.h"
#include "touching_tests.h"
#include "tries_tests.h"
#include "view_camera_tests.h"
#include "selfcollision.h"
#include "shapes.h"
#include "simulated_arm.h"
#include "stl.h"
#include "table_tests.h"
#include "styles/studio/light_rig.h"
#include "surface_quality.h"
#include "udp.h"
#include "unit_testing.h"
#include "urdf.h"
#include "world_tests.h"

namespace {

const double kUsualLimitDegrees = 35;

size_t cornerCount(const Mesh& mesh) { return mesh.vertices.size() / kFloatsPerVertex; }

void testVectors() {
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
}

void testMatrixLayout() {
    test("math3d: a new matrix changes nothing, and (row, column) is where OpenGL expects it");
    const Mat4 identity;
    CHECK_VEC(transformPoint(identity, {1, 2, 3}), Vec3({1, 2, 3}), 0);
    const Mat4 moved = translation({7, 8, 9});
    CHECK(moved.m[12] == 7 && moved.m[13] == 8 && moved.m[14] == 9);
    CHECK(moved.at(0, 3) == 7 && moved.at(1, 3) == 8 && moved.at(2, 3) == 9);
    CHECK_VEC(transformPoint(moved, {1, 2, 3}), Vec3({8, 10, 12}), 0);
    CHECK_VEC(transformPoint(scaling({2, 3, 4}), {1, 2, 3}), Vec3({2, 6, 12}), 0);
}

void testRotationsAtKnownAngles() {
    test("math3d: rotationAboutAxis at known angles");
    const Mat4 identity;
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
}

void testRotationsAboutAnyAxis(Random& random) {
    test("math3d: rotationAboutAxis for any axis and angle");
    const Mat4 identity;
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
}

void testMatrixProducts(Random& random) {
    test("math3d: matrices multiply right to left");
    const Mat4 identity;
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
}

void testRotationFromRpy(Random& random) {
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
}

void testPerspective() {
    test("math3d: perspective puts the near plane at -1, the far plane at +1 and the edges of the view at +-1");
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

void testLookAt(Random& random) {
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

void testMath() {
    testVectors();
    testMatrixLayout();
    testRotationsAtKnownAngles();
    Random random(1);
    testRotationsAboutAnyAxis(random);
    testMatrixProducts(random);
    testRotationFromRpy(random);
    testPerspective();
    testLookAt(random);
}

const Vec3 kBoxLow{-0.5, 1, 2}, kBoxHigh{1.5, 2, 5};

Mesh testBinaryStl(const std::vector<Triangle>& box, const std::string& folder) {
    test("stl: a binary file loads");
    std::string error;
    Mesh binary;
    writeFile(folder + "/box-binary.stl", binaryStl(box));
    CHECK(loadStl(folder + "/box-binary.stl", binary, error));
    CHECK(binary.triangleCount() == 12);
    CHECK(binary.vertices.size() == 12 * kFloatsPerTriangle);
    CHECK_VEC(binary.low, kBoxLow, 1e-6);
    CHECK_VEC(binary.high, kBoxHigh, 1e-6);
    for (size_t t = 0; t < binary.triangleCount(); ++t) {
        for (int k = 0; k < 3; ++k) {
            CHECK_VEC(cornerPosition(binary, t * 3 + k), box[t][k], 1e-6);
            CHECK_VEC(cornerNormal(binary, t * 3 + k), normalOf(box[t]), 1e-6);
        }
        const Vec3 middle = (box[t][0] + box[t][1] + box[t][2]) * (1.0 / 3);
        CHECK(dot(cornerNormal(binary, t * 3), middle - (kBoxLow + kBoxHigh) * 0.5) > 0);
        CHECK_NEAR(length(cornerNormal(binary, t * 3)), 1, 1e-6);
    }
    return binary;
}

void testTextStl(const std::vector<Triangle>& box, const Mesh& binary, const std::string& folder) {
    test("stl: the text kind of file gives the same mesh as the binary kind");
    std::string error;
    Mesh ascii;
    writeFile(folder + "/box-ascii.stl", asciiStl(box));
    CHECK(loadStl(folder + "/box-ascii.stl", ascii, error));
    CHECK(ascii.triangleCount() == 12);
    CHECK(ascii.vertices == binary.vertices);
    CHECK_VEC(ascii.low, binary.low, 0);
    CHECK_VEC(ascii.high, binary.high, 0);
}

void testBinaryStlThatStartsWithSolid(const std::vector<Triangle>& box, const Mesh& binary, const std::string& folder) {
    test("stl: a binary file whose header starts with \"solid\" is still read as binary");
    std::string error;
    Mesh named;
    writeFile(folder + "/box-solid.stl", binaryStl(box, "solid but really binary"));
    CHECK(loadStl(folder + "/box-solid.stl", named, error));
    CHECK(named.vertices == binary.vertices);
}

void testNormalsFromStl(const std::string& folder) {
    test("stl: normals come from the corners; the file's normal is used only for a triangle with no area");
    std::string error;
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

void testLoadingStlReplacesMesh(const Mesh& binary, const std::string& folder) {
    test("stl: loading replaces what the mesh held before");
    std::string error;
    Mesh mesh = binary;
    const std::vector<Triangle> small = boxTriangles({0, 0, 0}, {1, 1, 1});
    writeFile(folder + "/small.stl", binaryStl({small[0]}));
    CHECK(loadStl(folder + "/small.stl", mesh, error));
    CHECK(mesh.triangleCount() == 1);
    CHECK_VEC(mesh.low, Vec3({0, 0, 0}), 0);
}

void testRefusedStls(const std::vector<Triangle>& box, const std::string& folder) {
    test("stl: files that are not STL are refused, with a reason");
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

void testMeshesOfRealArm() {
    test("stl: every mesh of the real arm loads");
    std::string error;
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
        for (size_t corner = 0; corner < cornerCount(mesh); ++corner) {
            unit = unit && std::fabs(length(cornerNormal(mesh, corner)) - 1) < 1e-3;
        }
        CHECK_MSG(unit, file + " has a normal that is not of length 1");
    }
}

void testSmoothedBoxKeepsEdges(const Mesh& binary) {
    test("smoothNormals: a box keeps its hard edges");
    Mesh smoothed = binary;
    smoothNormals(smoothed, kUsualLimitDegrees);
    CHECK(smoothed.vertices.size() == binary.vertices.size());
    double worst = 0;
    for (size_t i = 0; i < binary.vertices.size(); ++i) {
        worst = std::max<double>(worst, std::fabs(smoothed.vertices[i] - binary.vertices[i]));
    }
    CHECK_NEAR(worst, 0, 1e-6);
}

void testSmoothingLimit(const std::string& folder) {
    test("smoothNormals: a curve is smooth as long as its steps are within the limit, and keeps its facets beyond it");
    const Mesh flat = meshOf(cylinderTriangles(0.02, 0.05, 12), folder);
    Mesh within = flat;
    smoothNormals(within, kUsualLimitDegrees);
    Mesh beyond = flat;
    smoothNormals(beyond, 25);
    for (size_t corner = 0; corner < cornerCount(flat); ++corner) {
        const Vec3 p = cornerPosition(flat, corner), before = cornerNormal(flat, corner);
        CHECK_VEC(cornerNormal(within, corner), std::fabs(before.z) > 0.5 ? before : normalize({p.x, p.y, 0}),
                  1e-4);
        CHECK_VEC(cornerNormal(beyond, corner), before, 1e-6);
    }
}

void testSmoothedBall(const std::string& folder) {
    test("smoothNormals: a ball of flat triangles gets one normal per point, pointing outwards");
    const double radius = 0.04;
    Mesh ball = meshOf(ballTriangles(radius, 24, 48), folder);
    CHECK(ball.triangleCount() == 2 * 24 * 48 - 2 * 48);
    const Mesh flat = ball;
    smoothNormals(ball, kUsualLimitDegrees);
    std::vector<size_t> order(cornerCount(ball));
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

void testSmoothedCylinder(const std::string& folder) {
    test("smoothNormals: a cylinder's wall is smoothed and its caps stay flat");
    const double radius = 0.02, height = 0.05;
    Mesh cylinder = meshOf(cylinderTriangles(radius, height, 32), folder);
    CHECK(cylinder.triangleCount() == 4 * 32);
    const Mesh flat = cylinder;
    smoothNormals(cylinder, kUsualLimitDegrees);
    for (size_t corner = 0; corner < cornerCount(cylinder); ++corner) {
        const Vec3 p = cornerPosition(cylinder, corner);
        const Vec3 before = cornerNormal(flat, corner), after = cornerNormal(cylinder, corner);
        if (std::fabs(before.z) > 0.5) {
            CHECK_VEC(after, before, 1e-6);
        } else {
            CHECK_VEC(after, normalize({p.x, p.y, 0}), 1e-4);
        }
    }
}

void testSmoothedEmptyMesh() {
    test("smoothNormals: an empty mesh is left empty");
    Mesh nothing;
    smoothNormals(nothing, kUsualLimitDegrees);
    CHECK(nothing.vertices.empty());
}

void testOutermostPointsOfBox(const Mesh& binary) {
    test("outermostPoints: a box gives exactly its eight corners");
    std::vector<Vec3> points = outermostPoints(binary, 160);
    CHECK(points.size() == 8);
    std::set<std::tuple<double, double, double>> found, expected;
    for (const Vec3& p : points) found.insert({p.x, p.y, p.z});
    for (int i = 0; i < 8; ++i) {
        const Vec3 corner = asFloats(boxCorner(kBoxLow, kBoxHigh, i));
        expected.insert({corner.x, corner.y, corner.z});
    }
    CHECK(found == expected);
    Random random(2);
    for (int trial = 0; trial < 200; ++trial) {
        const Vec3 way = random.direction();
        CHECK_NEAR(reachOf(points, way), reachOf(allCorners(binary), way), 0);
    }
}

void testOutermostPointsAreCorners(const std::string& folder) {
    test("outermostPoints: every point is a corner of the mesh, and none is given twice");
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

void testOutermostPointsReachOfBall(const std::string& folder) {
    test("outermostPoints: on a ball the points reach nearly as far as the ball in every direction");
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

void testOutermostPointsOfRealArm() {
    test("outermostPoints: on the real arm's parts, 160 directions miss the true outline "
         "by under a millimetre and a half");
    std::string error;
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

void testStl(const std::string& folder) {
    const std::vector<Triangle> box = boxTriangles(kBoxLow, kBoxHigh);
    const Mesh binary = testBinaryStl(box, folder);
    testTextStl(box, binary, folder);
    testBinaryStlThatStartsWithSolid(box, binary, folder);
    testNormalsFromStl(folder);
    testLoadingStlReplacesMesh(binary, folder);
    testRefusedStls(box, folder);
    testMeshesOfRealArm();
    testSmoothedBoxKeepsEdges(binary);
    testSmoothingLimit(folder);
    testSmoothedBall(folder);
    testSmoothedCylinder(folder);
    testSmoothedEmptyMesh();
    testOutermostPointsOfBox(binary);
    testOutermostPointsAreCorners(folder);
    testOutermostPointsReachOfBall(folder);
    testOutermostPointsOfRealArm();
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

double mostDegreesFromFacets(const Mesh& mesh) {
    double most = 0;
    for (size_t corner = 0; corner < cornerCount(mesh); corner += 3) {
        const Vec3 a = cornerPosition(mesh, corner);
        const Vec3 facing = cross(cornerPosition(mesh, corner + 1) - a, cornerPosition(mesh, corner + 2) - a);
        for (int k = 0; k < 3; ++k) most = std::max(most, degreesBetween(cornerNormal(mesh, corner + k), facing));
    }
    return most;
}

struct TurnedPart {
    std::vector<Triangle> triangles;
    std::vector<Vec3> facing;
};
struct ProfileStep {
    double upperRadius, upperZ, lowerRadius, lowerZ, upperOut, upperUp, lowerOut, lowerUp;
};

TurnedPart turnedPart(const std::vector<ProfileStep>& profileTopToBottom, int slices) {
    TurnedPart part;
    for (const ProfileStep& step : profileTopToBottom) {
        for (int slice = 0; slice < slices; ++slice) {
            Vec3 at[4], n[4];
            for (int k = 0; k < 4; ++k) {
                const double angle = 2 * M_PI * ((slice + (k == 1 || k == 2)) % slices) / slices;
                const bool lower = k >= 2;
                double r = lower ? step.lowerRadius : step.upperRadius;
                if (std::fabs(r) < 1e-9) r = 0;
                const double out = lower ? step.lowerOut : step.upperOut;
                at[k] = asFloats({r * std::cos(angle), r * std::sin(angle), lower ? step.lowerZ : step.upperZ});
                n[k] = {out * std::cos(angle), out * std::sin(angle), lower ? step.lowerUp : step.upperUp};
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

double mostDegreesFromTruth(const TurnedPart& part, double limit, const std::string& folder) {
    Mesh mesh = meshOf(part.triangles, folder);
    CHECK(mesh.triangleCount() == part.triangles.size());
    smoothNormals(mesh, limit);
    double most = 0;
    for (size_t corner = 0; corner < part.facing.size(); ++corner) {
        most = std::max(most, degreesBetween(cornerNormal(mesh, corner), part.facing[corner]));
    }
    return most;
}

const double kCylinderRadius = 0.02, kCylinderHeight = 0.05;

double mostDegreesFromCylinder(const Mesh& mesh, size_t triangles) {
    double most = 0;
    for (size_t corner = 0; corner < triangles * 3; ++corner) {
        const Vec3 p = cornerPosition(mesh, corner), n = cornerNormal(mesh, corner);
        const Vec3 facing = normalOf(triangleAt(mesh, corner / 3));
        const double off = degreesBetween(n, std::fabs(facing.z) > 0.5 ? facing : Vec3{p.x, p.y, 0});
        most = std::isfinite(off) ? std::max(most, off) : 1e9;
    }
    return most;
}

void testBlockWithRoundedEdges(const std::string& folder) {
    test("smoothNormals: a block with rounded edges has flat sides and round edges, exactly");
    const double halfX = 0.03, halfZ = 0.008, radius = 0.002, bar = 0.09;
    for (int steps : {3, 5, 9, 18}) {
        Mesh block = meshOf(barTriangles(roundedOutline(halfX, halfZ, radius, steps), bar), folder);
        smoothNormals(block, kUsualLimitDegrees);
        double flatWorst = 0, roundWorst = 0, endWorst = 0;
        for (size_t t = 0; t < block.triangleCount(); ++t) {
            const Vec3 facing = normalOf(triangleAt(block, t));
            for (int k = 0; k < 3; ++k) {
                const Vec3 p = cornerPosition(block, t * 3 + k), n = cornerNormal(block, t * 3 + k);
                const Vec3 arcCentre{std::clamp(p.x, -(halfX - radius), halfX - radius), p.y,
                                     std::clamp(p.z, -(halfZ - radius), halfZ - radius)};
                if (std::fabs(facing.y) > 0.5) {
                    endWorst = std::max(endWorst, degreesBetween(n, facing));
                } else if (std::max(std::fabs(facing.x), std::fabs(facing.z)) > 0.99999) {
                    flatWorst = std::max(flatWorst, degreesBetween(n, facing));
                } else {
                    roundWorst = std::max(roundWorst, degreesBetween(n, p - arcCentre));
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

void testBevels(const std::string& folder) {
    test("smoothNormals: a bevel does not tilt the faces beside it, and stays inside its own turn");
    for (double bevel : {12.0, 20.0, 30.0}) {
        const double x = 0.02, z = 0.01, wide = 0.0004;
        const double c = std::cos(bevel * kRadiansPerDegree), s = std::sin(bevel * kRadiansPerDegree);
        const std::vector<Vec3> outline{{-x, 0, -z}, {x, 0, -z}, {x, 0, z - wide * s},
                                        {x - wide * c, 0, z}, {-x + wide * c, 0, z}, {-x, 0, z - wide * s}};
        Mesh slab = meshOf(barTriangles(outline, 0.08), folder);
        const Mesh flat = slab;
        smoothNormals(slab, kUsualLimitDegrees);
        for (size_t corner = 0; corner < cornerCount(slab); ++corner) {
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

void testShallowRoofs(const std::string& folder) {
    test("smoothNormals: two wide flat faces that meet at a shallow angle keep their edge");
    for (double pitch : {4.0, 7.0, 16.0}) {
        const double x = 0.03, rise = x * std::tan(pitch * kRadiansPerDegree);
        const std::vector<Vec3> outline{{-x, 0, 0}, {x, 0, 0}, {x, 0, 0.02}, {0, 0, 0.02 + rise}, {-x, 0, 0.02}};
        Mesh house = meshOf(barTriangles(outline, 0.07), folder);
        smoothNormals(house, kUsualLimitDegrees);
        CHECK_MSG(mostDegreesFromFacets(house) < 1e-3,
                  "a roof of " + number(pitch) + " degrees leans by " + number(mostDegreesFromFacets(house)));
    }
}

std::vector<ProfileStep> bossOnPlate(int stepsPerFillet) {
    const double radius = 0.008, height = 0.012, fillet = 0.002, plateRadius = 0.025, plateThickness = 0.003;
    std::vector<ProfileStep> boss{{0, height, radius - fillet, height, 0, 1, 0, 1}};
    addArc(boss, radius - fillet, height - fillet, fillet, M_PI / 2, 0, stepsPerFillet, false);
    boss.push_back({radius, height - fillet, radius, fillet, 1, 0, 1, 0});
    addArc(boss, radius + fillet, fillet, fillet, M_PI, 1.5 * M_PI, stepsPerFillet, true);
    boss.push_back({radius + fillet, 0, plateRadius, 0, 0, 1, 0, 1});
    boss.push_back({plateRadius, 0, plateRadius, -plateThickness, 1, 0, 1, 0});
    boss.push_back({plateRadius, -plateThickness, 0, -plateThickness, 0, -1, 0, -1});
    return boss;
}

std::vector<ProfileStep> domeOnCylinder() {
    std::vector<ProfileStep> dome;
    addArc(dome, 0, 0.01, 0.01, M_PI / 2, 0, 18, false);
    dome.push_back({0.01, 0.01, 0.01, 0, 1, 0, 1, 0});
    dome.push_back({0.01, 0, 0, 0, 0, -1, 0, -1});
    return dome;
}

void testTurnedParts(const std::string& folder) {
    test("smoothNormals: rings, domes and cones face the way they were turned");
    const int slices = 48;
    CHECK_NEAR(mostDegreesFromTruth(turnedPart(bossOnPlate(6), slices), kUsualLimitDegrees, folder), 0, 0.05);
    CHECK_NEAR(mostDegreesFromTruth(turnedPart(domeOnCylinder(), slices), kUsualLimitDegrees, folder), 0, 0.05);
    const double slope = std::atan2(0.008, 0.02), out = std::cos(slope), up = std::sin(slope);
    const std::vector<ProfileStep> cone{{0, 0.02, 0.004, 0.02, 0, 1, 0, 1},
                                        {0.004, 0.02, 0.012, 0, out, up, out, up},
                                        {0.012, 0, 0, 0, 0, -1, 0, -1}};
    CHECK_NEAR(mostDegreesFromTruth(turnedPart(cone, slices), kUsualLimitDegrees, folder), 0, 0.05);
}

void testCoarseAndFineRings(const std::string& folder) {
    test("smoothNormals: coarse and fine rings are smooth, and a box is a box under any limit");
    CHECK_NEAR(mostDegreesFromTruth(turnedPart(bossOnPlate(3), 48), kUsualLimitDegrees, folder), 0, 1);
    CHECK_NEAR(mostDegreesFromTruth(turnedPart(bossOnPlate(6), 24), kUsualLimitDegrees, folder), 0, 0.05);
    CHECK_NEAR(mostDegreesFromTruth(turnedPart(bossOnPlate(6), 96), kUsualLimitDegrees, folder), 0, 0.05);
    CHECK_NEAR(mostDegreesFromTruth(turnedPart(domeOnCylinder(), 24), kUsualLimitDegrees, folder), 0, 0.05);
    for (double limit : {100.0, 180.0}) {
        Mesh box = meshOf(boxTriangles({0, 0, 0}, {0.01, 0.01, 0.01}), folder);
        smoothNormals(box, limit);
        CHECK_NEAR(mostDegreesFromFacets(box), 0, 1e-3);
    }
}

std::vector<Triangle> chamferedBlock() {
    const double halfWidth = 0.0124, cornerRadius = 0.004, chamferIn = 0.0004, chamferUp = 0.0015, height = 0.03;
    const double cornerCentreX = -0.0207, frontX = 0.0072;
    std::vector<Vec3> bottom, wall;
    const auto addPoint = [&](double x, double y, double outwardX, double outwardY) {
        wall.push_back({x, y, 0});
        bottom.push_back({x - chamferIn * outwardX, y - chamferIn * outwardY, 0});
    };
    addPoint(frontX, -halfWidth, 0, -1);
    addPoint(frontX, halfWidth, 0, 1);
    for (int side : {1, -1}) {
        for (int step = 0; step <= 36; ++step) {
            const double turn = (side > 0 ? 90 + step * 2.5 : 180 + step * 2.5) * M_PI / 180;
            addPoint(cornerCentreX + cornerRadius * std::cos(turn),
                     side * (halfWidth - cornerRadius) + cornerRadius * std::sin(turn), std::cos(turn), std::sin(turn));
        }
    }
    std::vector<Triangle> block;
    const Vec3 aboveChamfer{0, 0, chamferUp}, top{0, 0, height};
    for (size_t i = 0; i < wall.size(); ++i) {
        const size_t j = (i + 1) % wall.size();
        block.push_back({bottom[i], bottom[j], wall[j] + aboveChamfer});
        block.push_back({bottom[i], wall[j] + aboveChamfer, wall[i] + aboveChamfer});
        block.push_back({wall[i] + aboveChamfer, wall[j] + aboveChamfer, wall[j] + top});
        block.push_back({wall[i] + aboveChamfer, wall[j] + top, wall[i] + top});
        if (i == 0 || j == 0) continue;
        block.push_back({bottom[0], bottom[j], bottom[i]});
        block.push_back({wall[0] + top, wall[i] + top, wall[j] + top});
    }
    return block;
}

void testLongChamfer(const std::string& folder) {
    test("smoothNormals: a long chamfer between two wide faces is flat");
    Mesh mesh = meshOf(chamferedBlock(), folder);
    smoothNormals(mesh, kUsualLimitDegrees);
    for (size_t corner = 0; corner < cornerCount(mesh); ++corner) {
        const Vec3 facing = normalOf(triangleAt(mesh, corner / 3));
        const bool isElsewhere = std::fabs(facing.x) > 1e-3 || facing.z > -0.1 || facing.z < -0.5;
        if (isElsewhere) continue;
        const double leans = degreesBetween(cornerNormal(mesh, corner), facing);
        CHECK_MSG(leans < 0.1, "the chamfer leans by " + number(leans));
    }
}

void testFlatFaceOnCircleOfCurve(const std::string& folder) {
    test("smoothNormals: a flat face whose corners lie on the circle of the curve beside it stays flat");
    const double radius = 0.012, degree = M_PI / 180;
    std::vector<Vec3> outline{{-0.02, -0.02, 0}, {0.02, -0.02, 0}};
    for (double turn = 0; turn <= 180; turn += (turn == 78 ? 24 : 3)) {
        outline.push_back({radius * std::cos(turn * degree), radius * std::sin(turn * degree), 0});
    }
    Mesh mesh = meshOf(extruded(outline, {0, 0, 0.0096}, {0, -0.01, 0}), folder);
    smoothNormals(mesh, kUsualLimitDegrees);
    for (size_t corner = 0; corner < cornerCount(mesh); ++corner) {
        const Vec3 facing = normalOf(triangleAt(mesh, corner / 3));
        if (facing.y < 0.99999) continue;
        const double leans = degreesBetween(cornerNormal(mesh, corner), facing);
        CHECK_MSG(leans < 0.1, "the flat leans by " + number(leans));
    }
}

void testCornersThatAreNoNumbers(const std::string& folder) {
    test("smoothNormals: a corner that is not a number, as in a damaged file, harms nothing but its own triangle");
    const Mesh box = meshOf(boxTriangles({0, 0, 0}, {0.01, 0.01, 0.01}), folder);
    const float infinity = std::numeric_limits<float>::infinity();
    for (float odd : {std::nanf(""), -std::nanf(""), infinity, -infinity}) {
        Mesh mesh = box;
        const float damaged[kFloatsPerTriangle] = {odd, 0.02f, 0.03f, 0, 0, 1,
                                                   0.02f, 0.02f, 0.03f, 0, 0, 1,
                                                   0.02f, 0.03f, 0.03f, 0, 0, 1};
        mesh.vertices.insert(mesh.vertices.end(), damaged, damaged + kFloatsPerTriangle);
        smoothNormals(mesh, kUsualLimitDegrees);
        for (size_t corner = 0; corner < cornerCount(box); ++corner) {
            CHECK_VEC(cornerNormal(mesh, corner), cornerNormal(box, corner), 1e-6);
        }
    }
}

void testTriangleWithoutAreaHasUnitNormals() {
    test("smoothNormals: a triangle with no area still gets normals of length 1");
    Mesh mesh;
    mesh.vertices = {0.2143f, 0.2143f, 0, 0, 0, 1,
                     0.2143f, 0.2143f, 0, 0, 0, 1,
                     0.4286f, 0.2143f, 0, 0, 0, 1};
    smoothNormals(mesh, kUsualLimitDegrees);
    for (size_t corner = 0; corner < 3; ++corner) CHECK_NEAR(length(cornerNormal(mesh, corner)), 1, 1e-3);
}

void testUnevenlyRoundedEdges(const std::string& folder) {
    test("smoothNormals: an edge rounded unevenly, on no circle, has no strip that is lit as if it were flat");
    const std::vector<std::vector<double>> unevenSteps{{0, 10, 16, 35, 45, 70, 90},
                                                       {0, 15, 30, 45, 60, 75, 90},
                                                       {0, 6, 20, 27, 41, 48, 62, 69, 83, 90}};
    for (const std::vector<double>& steps : unevenSteps) {
        const double semiAxisX = 0.003, semiAxisY = 0.002, width = 0.02, height = 0.015;
        std::vector<Vec3> outline{{-width, -height, 0}, {semiAxisX, -height, 0}};
        for (double step : steps) {
            const double turn = step * M_PI / 180;
            outline.push_back({semiAxisX * std::cos(turn), semiAxisY * std::sin(turn), 0});
        }
        outline.push_back({-width, semiAxisY, 0});
        Mesh mesh = meshOf(extruded(outline, {0, 0, 0.03}, {-0.005, -0.005, 0}), folder);
        smoothNormals(mesh, kUsualLimitDegrees);
        double mostOffEllipse = 0, leastBent = 90;
        for (size_t t = 0; t < mesh.triangleCount(); ++t) {
            const Vec3 own = normalOf(triangleAt(mesh, t));
            if (std::fabs(own.z) > 0.5 || own.x < 1e-3 || own.y < 1e-3) continue;
            double bent = 0;
            for (size_t corner = t * 3; corner < t * 3 + 3; ++corner) {
                const Vec3 at = cornerPosition(mesh, corner), n = cornerNormal(mesh, corner);
                const Vec3 ofEllipse =
                    normalize({at.x / (semiAxisX * semiAxisX), at.y / (semiAxisY * semiAxisY), 0});
                mostOffEllipse = std::max(mostOffEllipse, degreesBetween(n, ofEllipse));
                bent = std::max(bent, degreesBetween(n, own));
            }
            leastBent = std::min(leastBent, bent);
        }
        CHECK_MSG(leastBent > 1, "a strip bends by only " + number(leastBent));
        CHECK_MSG(mostOffEllipse < 1.2, "off the ellipse by " + number(mostOffEllipse));
    }
}

void testCurveThatMeetsFlatFace(const std::string& folder) {
    test("smoothNormals: a gentle curve that meets a flat face at an angle keeps its own light up to the edge");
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
        smoothNormals(mesh, kUsualLimitDegrees);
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

void testSolidsThatTouch(const std::string& folder) {
    test("smoothNormals: solids that only touch keep their own normals");
    const double s = 0.01;
    for (const Vec3& other : {Vec3{s, s, s}, Vec3{s, s, 0}, Vec3{s, 0, 0}}) {
        std::vector<Triangle> both = boxTriangles({0, 0, 0}, {s, s, s});
        for (const Triangle& t : boxTriangles(other, other + Vec3{s, s, s})) both.push_back(t);
        Mesh touching = meshOf(both, folder);
        smoothNormals(touching, kUsualLimitDegrees);
        CHECK(mostDegreesFromFacets(touching) < 1e-3);
    }
    const Vec3 a{0, 0, 0}, b{s, 0, 0}, c{0, s, 0};
    Mesh sheet = meshOf({{a, b, c}, {a, c, b}}, folder);
    smoothNormals(sheet, kUsualLimitDegrees);
    CHECK(mostDegreesFromFacets(sheet) < 1e-3);
}

size_t byteOfCornerNumber(size_t triangle, size_t number) {
    const size_t kBytesPerTriangle = 50, kBytesOfNormal = 12, kBytesPerNumber = 4;
    return kBytesBeforeBinaryTriangles + triangle * kBytesPerTriangle + kBytesOfNormal + number * kBytesPerNumber;
}

void testMinusZero(const std::vector<Triangle>& cylinder, const std::string& folder) {
    test("smoothNormals: a place whose zero is written -0 is the same place");
    std::string data = binaryStl(cylinder);
    for (size_t t = 0; t < cylinder.size(); t += 2) {
        for (int k = 0; k < 9; ++k) {
            char* const bytes = &data[byteOfCornerNumber(t, k)];
            float value;
            std::memcpy(&value, bytes, 4);
            if (value == 0) value = -0.0f;
            std::memcpy(bytes, &value, 4);
        }
    }
    writeFile(folder + "/minus-zero.stl", data);
    Mesh mesh;
    std::string error;
    CHECK_MSG(loadStl(folder + "/minus-zero.stl", mesh, error), error);
    smoothNormals(mesh, kUsualLimitDegrees);
    CHECK_NEAR(mostDegreesFromCylinder(mesh, mesh.triangleCount()), 0, 0.01);
}

void testTrianglesWithoutArea(const std::vector<Triangle>& cylinder, const std::string& folder) {
    test("smoothNormals: triangles with no area, or next to none, do not tilt their neighbours");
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
    smoothNormals(mesh, kUsualLimitDegrees);
    CHECK_NEAR(mostDegreesFromCylinder(mesh, cylinder.size()), 0, 0.01);
    bool finite = true;
    for (float value : mesh.vertices) finite = finite && std::isfinite(value);
    CHECK(finite);
}

using FloatPoint = std::array<float, 3>;
using CornerOfSortedTriangle = std::array<FloatPoint, 4>;
using NormalsByCorner = std::map<CornerOfSortedTriangle, Vec3>;

NormalsByCorner smoothedNormalsByCorner(const std::vector<Triangle>& triangles, const std::string& folder) {
    Mesh mesh = meshOf(triangles, folder);
    smoothNormals(mesh, kUsualLimitDegrees);
    NormalsByCorner normals;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        std::array<FloatPoint, 3> points;
        for (size_t k = 0; k < 3; ++k) {
            const float* const position = &mesh.vertices[(t * 3 + k) * kFloatsPerVertex];
            points[k] = {position[0], position[1], position[2]};
        }
        std::array<FloatPoint, 3> sorted = points;
        std::sort(sorted.begin(), sorted.end());
        for (size_t k = 0; k < 3; ++k) {
            normals[{points[k], sorted[0], sorted[1], sorted[2]}] = cornerNormal(mesh, t * 3 + k);
        }
    }
    return normals;
}

void testOrderOfTriangles(const std::vector<Triangle>& cylinder, const std::string& folder) {
    test("smoothNormals: the order of the triangles and of their corners does not matter");
    std::vector<Triangle> triangles = barTriangles(roundedOutline(0.03, 0.008, 0.002, 5), 0.09);
    triangles.insert(triangles.end(), cylinder.begin(), cylinder.end());
    std::vector<Triangle> mixed = triangles;
    Random random(11);
    for (size_t i = mixed.size() - 1; i > 0; --i) {
        std::swap(mixed[i], mixed[static_cast<size_t>(random.next() * (i + 1))]);
    }
    for (Triangle& t : mixed) std::rotate(t.begin(), t.begin() + static_cast<int>(random.next() * 3), t.end());
    const NormalsByCorner normals = smoothedNormalsByCorner(triangles, folder);
    const NormalsByCorner normalsOfMixed = smoothedNormalsByCorner(mixed, folder);
    CHECK(normals.size() == triangles.size() * 3 && normalsOfMixed.size() == normals.size());
    double most = 0;
    for (const auto& [corner, normal] : normals) {
        const auto same = normalsOfMixed.find(corner);
        most = std::max(most, same == normalsOfMixed.end() ? 180 : degreesBetween(normal, same->second));
    }
    CHECK_NEAR(most, 0, 0.001);
}

void testMillimetresAndMetres(const std::string& folder) {
    test("smoothNormals: a part in millimetres gets the same normals as one in metres");
    Mesh metres = meshOf(barTriangles(roundedOutline(0.030, 0.008, 0.002, 5), 0.090), folder);
    Mesh millimetres = meshOf(barTriangles(roundedOutline(30, 8, 2, 5), 90), folder);
    smoothNormals(metres, kUsualLimitDegrees);
    smoothNormals(millimetres, kUsualLimitDegrees);
    double most = 0;
    for (size_t corner = 0; corner < cornerCount(metres); ++corner) {
        most = std::max(most, degreesBetween(cornerNormal(metres, corner), cornerNormal(millimetres, corner)));
    }
    CHECK_NEAR(most, 0, 0.01);
}

void testManyTrianglesAtOnePoint(const std::string& folder) {
    test("smoothNormals: thousands of triangles may meet at one point");
    Mesh wheel = meshOf(cylinderTriangles(kCylinderRadius, kCylinderHeight, 6000), folder);
    smoothNormals(wheel, kUsualLimitDegrees);
    CHECK_NEAR(mostDegreesFromCylinder(wheel, wheel.triangleCount()), 0, 0.1);
}

void testNormalsOfRealArm() {
    test("smoothNormals: on the real arm's parts flat faces are flat, round ones round, and edges survive");
    Robot robot;
    std::string error;
    CHECK(loadUrdf(TEST_URDF, robot, error));
    const std::set<std::string> files = meshFilesOf(robot);
    quality::Score all;
    for (const std::string& file : files) {
        Mesh mesh;
        CHECK_MSG(loadStl(file, mesh, error), error);
        const quality::Truth truth = quality::findTruth(mesh);
        smoothNormals(mesh, kUsualLimitDegrees);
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

void testNormals(const std::string& folder) {
    testBlockWithRoundedEdges(folder);
    testBevels(folder);
    testShallowRoofs(folder);
    testTurnedParts(folder);
    testCoarseAndFineRings(folder);
    testLongChamfer(folder);
    testFlatFaceOnCircleOfCurve(folder);
    testCornersThatAreNoNumbers(folder);
    testTriangleWithoutAreaHasUnitNormals();
    testUnevenlyRoundedEdges(folder);
    testCurveThatMeetsFlatFace(folder);
    testSolidsThatTouch(folder);
    const std::vector<Triangle> cylinder = cylinderTriangles(kCylinderRadius, kCylinderHeight, 32);
    testMinusZero(cylinder, folder);
    testTrianglesWithoutArea(cylinder, folder);
    testOrderOfTriangles(cylinder, folder);
    testMillimetresAndMetres(folder);
    testManyTrianglesAtOnePoint(folder);
    testNormalsOfRealArm();
}

const int kFailedOrDifferent = -1;

int partsComputedWith(const std::string& store, const std::map<std::string, Mesh>& right) {
    std::map<std::string, Mesh> parts;
    for (const auto& part : right) parts[part.first];
    std::string error;
    int computed = 0;
    if (!loadParts(parts, NormalStore(store), computed, error)) return kFailedOrDifferent;
    for (const auto& [path, mesh] : right) {
        const std::vector<float>& got = parts[path].vertices;
        if (got.size() != mesh.vertices.size()) return kFailedOrDifferent;
        if (std::memcmp(got.data(), mesh.vertices.data(), got.size() * sizeof(float)) != 0) return kFailedOrDifferent;
    }
    return computed;
}

std::map<std::string, Mesh> withoutStore(const std::vector<std::string>& paths) {
    std::map<std::string, Mesh> parts;
    std::string error;
    for (const std::string& path : paths) {
        CHECK_MSG(loadStl(path, parts[path], error), error);
        smoothNormals(parts[path], kCreaseDegrees);
    }
    return parts;
}

struct StoredShapes {
    explicit StoredShapes(const std::string& folder)
        : boxFile(folder + "/stored-box.stl"), rodFile(folder + "/stored-rod.stl"),
          ballFile(folder + "/stored-ball.stl"), store(folder + "/normals.bin"), damaged(folder + "/damaged.bin") {
        writeFile(boxFile, binaryStl(boxTriangles({0, 0, 0}, {0.01, 0.02, 0.03})));
        writeFile(rodFile, binaryStl(cylinderTriangles(0.01, 0.05, 12)));
        writeFile(ballFile, binaryStl(ballTriangles(0.01, 5, 7)));
        parts = withoutStore({boxFile, rodFile, ballFile});
        std::string error;
        CHECK_MSG(NormalStore::write(store, parts, error), error);
        good = readFile(store);
    }

    std::string boxFile, rodFile, ballFile, store, damaged;
    std::map<std::string, Mesh> parts;
    std::string good;
};

void testStoredNormalsOfRealArm() {
    test("the stored normals of the real arm's parts are the computed ones, bit for bit");
    Robot robot;
    std::string error;
    CHECK(loadUrdf(TEST_URDF, robot, error));
    const std::set<std::string> files = meshFilesOf(robot);
    CHECK(partsComputedWith(TEST_NORMALS, withoutStore({files.begin(), files.end()})) == 0);
}

void testUnusableStores(const StoredShapes& shapes, const std::string& folder) {
    test("a store that is missing, empty, a folder or cut short is not used");
    CHECK(partsComputedWith(shapes.store, shapes.parts) == 0);
    CHECK(partsComputedWith(folder + "/no-such-file", shapes.parts) == 3);
    CHECK(partsComputedWith(folder, shapes.parts) == 3);
    for (size_t size = 0; size < shapes.good.size(); size += (size < 200 ? 1 : 37)) {
        writeFile(shapes.damaged, shapes.good.substr(0, size));
        const int computed = partsComputedWith(shapes.damaged, shapes.parts);
        CHECK_MSG(computed > 0, "cut to " + number(static_cast<double>(size)) + " bytes: " + number(computed));
    }
}

void testStoreWithChangedBit(const StoredShapes& shapes) {
    test("a store with any one of its bits changed gives the same normals");
    int untouched = 0;
    for (size_t at = 0; at < shapes.good.size(); ++at) {
        std::string bytes = shapes.good;
        bytes[at] = static_cast<char>(bytes[at] ^ (1 << (at % 8)));
        writeFile(shapes.damaged, bytes);
        const int computed = partsComputedWith(shapes.damaged, shapes.parts);
        CHECK_MSG(computed != kFailedOrDifferent, "byte " + number(static_cast<double>(at)));
        if (computed == 0) ++untouched;
    }
    CHECK_MSG(untouched < 3 * 8, number(untouched));
}

void testStoreOfAnotherVersion(const StoredShapes& shapes) {
    test("a store made with another limit or by another version of the code is not used, "
         "though nothing in it is damaged");
    const size_t kChecksumAt = 8, kVersionAt = 16, kLimitAt = 24, kHeaderBytes = 40, kBytesPerListedPart = 48;
    const auto correctChecksum = [&](std::string& bytes) {
        const size_t kChecksummedFrom = kVersionAt, listEnd = kHeaderBytes + 3 * kBytesPerListedPart;
        const uint64_t sum = fingerprint(bytes.data() + kChecksummedFrom, listEnd - kChecksummedFrom);
        std::memcpy(&bytes[kChecksumAt], &sum, sizeof sum);
    };
    for (size_t at : {kVersionAt, kLimitAt}) {
        std::string bytes = shapes.good;
        if (at == kLimitAt) {
            const double limit = 30;
            std::memcpy(&bytes[at], &limit, sizeof limit);
        } else {
            ++bytes[at];
        }
        correctChecksum(bytes);
        writeFile(shapes.damaged, bytes);
        CHECK(partsComputedWith(shapes.damaged, shapes.parts) == 3);
    }
    std::string bytes = shapes.good;
    correctChecksum(bytes);
    CHECK(bytes == shapes.good);
}

void testPartThatChanged(const StoredShapes& shapes) {
    test("a part that changed after the store was made gets the normals of its new shape");
    const std::vector<std::string> files = {shapes.boxFile, shapes.rodFile, shapes.ballFile};
    const std::string before = readFile(shapes.rodFile);
    std::string bytes = before;
    const size_t at = byteOfCornerNumber(7, 0);
    bytes[at] = static_cast<char>(bytes[at] ^ 1);
    writeFile(shapes.rodFile, bytes);
    CHECK(partsComputedWith(shapes.store, withoutStore(files)) == 1);
    writeFile(shapes.rodFile, readFile(shapes.boxFile));
    CHECK(partsComputedWith(shapes.store, withoutStore(files)) == 0);
    writeFile(shapes.rodFile, before);
    CHECK(partsComputedWith(shapes.store, shapes.parts) == 0);
}

void testPartWithManyNormals(const StoredShapes& shapes, const std::string& folder) {
    test("a part with more different normals than two bytes can count is stored as well");
    const std::string file = folder + "/stored-large.stl";
    writeFile(file, binaryStl(ballTriangles(0.05, 260, 260)));
    const std::map<std::string, Mesh> large = withoutStore({file});
    std::string error;
    CHECK_MSG(NormalStore::write(shapes.damaged, large, error), error);
    CHECK(partsComputedWith(shapes.damaged, large) == 0);
    const size_t bytesOfNormals = 65536 * 12, bytesOfIndices = cornerCount(large.at(file)) * 4;
    CHECK(readFile(shapes.damaged).size() > bytesOfNormals + bytesOfIndices);
}

void testReplacingStoreWhileRead(const StoredShapes& shapes, const std::string& folder) {
    test("a store can be replaced while others read it, and one that cannot be written leaves the old one alone");
    const std::map<std::string, Mesh> one = withoutStore({shapes.boxFile});
    std::atomic<bool> stop{false};
    std::atomic<int> failed{0};
    std::thread writer([&] {
        std::string wrong;
        while (!stop) {
            if (!NormalStore::write(shapes.store, one, wrong)) ++failed;
            if (!NormalStore::write(shapes.store, shapes.parts, wrong)) ++failed;
        }
    });
    int least = 3, most = 0;
    for (int i = 0; i < 300; ++i) {
        const int computed = partsComputedWith(shapes.store, shapes.parts);
        least = std::min(least, computed);
        most = std::max(most, computed);
    }
    stop = true;
    writer.join();
    CHECK_MSG(least == 0 && most <= 2, number(least) + " to " + number(most));
    CHECK(failed == 0);

    const std::string closed = folder + "/closed";
    std::filesystem::create_directory(closed);
    writeFile(closed + "/normals.bin", shapes.good);
    std::filesystem::permissions(closed, std::filesystem::perms::owner_read | std::filesystem::perms::owner_exec);
    std::string error;
    CHECK(!NormalStore::write(closed + "/normals.bin", one, error));
    CHECK(partsComputedWith(closed + "/normals.bin", shapes.parts) == 0);
    std::filesystem::permissions(closed, std::filesystem::perms::owner_all);
}

void testPartThatCannotBeLoaded(const StoredShapes& shapes, const std::string& folder) {
    test("a part that cannot be loaded is reported, with a store and without");
    std::map<std::string, Mesh> some{{shapes.boxFile, Mesh()}, {folder + "/no-such-part.stl", Mesh()}};
    std::string error;
    int computed = 0;
    CHECK(!loadParts(some, NormalStore(shapes.store), computed, error) &&
          error.find("no-such-part.stl") != std::string::npos);
}

void testNormalStore(const std::string& folder) {
    testStoredNormalsOfRealArm();
    const StoredShapes shapes(folder);
    testUnusableStores(shapes, folder);
    testStoreWithChangedBit(shapes);
    testStoreOfAnotherVersion(shapes);
    testPartThatChanged(shapes);
    testPartWithManyNormals(shapes, folder);
    testReplacingStoreWhileRead(shapes, folder);
    testPartThatCannotBeLoaded(shapes, folder);
}

Robot realArm() {
    Robot robot;
    std::string error;
    CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
    return robot;
}

Robot testUrdfOfRealArm() {
    test("urdf: the real arm's description loads");
    const Robot robot = realArm();
    CHECK(robot.name == "so101_new_calib");
    CHECK(robot.links.size() == 8);
    CHECK(robot.joints.size() == 7);
    for (const char* name : {"base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link",
                             "gripper_link", "gripper_frame_link", "moving_jaw_so101_v1_link"}) {
        CHECK_MSG(linkNamed(robot, name) >= 0, std::string("no link named ") + name);
    }
    CHECK(robot.root == linkNamed(robot, "base_link"));
    CHECK(parentsComeFirst(robot));
    return robot;
}

void testStreamedJoints(const Robot& robot) {
    test("urdf: the six joints the streamer sends are there, with the file's limits");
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

void testVisualsOfRealArm(const Robot& robot) {
    test("urdf: the real arm's meshes and materials");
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

void testEveryKindOfJoint(const std::string& folder) {
    test("urdf: a small description written here, with every kind of joint");
    std::string error;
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

void testLoadingUrdfReplacesRobot(const Robot& robot, const std::string& folder) {
    test("urdf: loading replaces what the robot held before");
    std::string error;
    Robot bot = robot;
    CHECK(loadUrdf(folder + "/testbot.urdf", bot, error));
    CHECK(bot.links.size() == 5 && bot.joints.size() == 4 && bot.name == "testbot");
}

void testRefusedUrdfs(const std::string& folder) {
    test("urdf: descriptions that cannot be used are refused, with a reason");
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

void testRobotOfOneLink(const std::string& folder) {
    test("urdf: one link and no joints is a robot");
    std::string error;
    writeFile(folder + "/lump.urdf", "<robot name=\"lump\"><link name=\"only\"/></robot>");
    Robot bot;
    CHECK_MSG(loadUrdf(folder + "/lump.urdf", bot, error), error);
    CHECK(bot.links.size() == 1 && bot.joints.empty() && bot.root == 0);
    const std::vector<Mat4> world = forwardKinematics(bot, {});
    CHECK(world.size() == 1 && apart(world[0], Mat4()) == 0);
}

void testUrdf(const std::string& folder) {
    const Robot robot = testUrdfOfRealArm();
    testStreamedJoints(robot);
    testVisualsOfRealArm(robot);
    testEveryKindOfJoint(folder);
    testLoadingUrdfReplacesRobot(robot, folder);
    testRefusedUrdfs(folder);
    testRobotOfOneLink(folder);
}

void testPlanarArm(const std::string& folder) {
    test("kinematics: a two-link arm in a plane matches the textbook formula");
    std::string error;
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

void testSlidingAndFixedJoints(const std::string& folder) {
    test("kinematics: a sliding joint moves along its axis, and a fixed one ignores its number");
    std::string error;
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

void testJointsOfRealArm() {
    test("kinematics: the real arm, joint by joint");
    const Robot robot = realArm();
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

void testShoulderPan() {
    test("kinematics: a quarter turn of the shoulder pan carries the gripper a quarter of the way round, "
         "at the same height and distance");
    const Robot robot = realArm();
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

void testKinematics(const std::string& folder) {
    testPlanarArm(folder);
    testSlidingAndFixedJoints(folder);
    testJointsOfRealArm();
    testShoulderPan();
}

struct Arm {
    Robot robot;
    std::vector<IkJoint> chain;
    int tip = -1, roll = -1, jaw = -1;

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

JointsPenetrationMetres depthUnderFloor(const Arm& arm, double floorHeight) {
    return [&arm, floorHeight](const std::vector<double>& values) { return floorHeight - arm.tipOf(values).z; };
}

Arm testSettingUpIk() {
    test("ik: setting up on the real arm");
    Arm arm;
    arm.robot = realArm();
    arm.tip = linkNamed(arm.robot, "gripper_frame_link");
    CHECK(arm.tip >= 0);
    for (int k = 0; k < 4; ++k) {
        const int index = arm.robot.findJoint(kStreamJoints[k]);
        arm.chain.push_back({index, arm.robot.joints[index].lower, arm.robot.joints[index].upper});
    }
    arm.roll = arm.robot.findJoint("wrist_roll");
    arm.jaw = arm.robot.findJoint("gripper");
    return arm;
}

void testIkAlreadyOnTarget(const Arm& arm) {
    test("ik: a target the gripper is already on is left alone");
    Random random(10);
    for (int trial = 0; trial < 50; ++trial) {
        const std::vector<double> start = arm.pose(random);
        std::vector<double> values = start;
        const double miss = solveIk(arm.robot, values, arm.chain, arm.tip, arm.tipOf(start));
        CHECK_NEAR(miss, 0, 1e-12);
        CHECK(values == start);
    }
}

void testIkWithoutSteps(const Arm& arm) {
    test("ik: no steps allowed means nothing changes, and the distance still comes back");
    Random random(11);
    for (int trial = 0; trial < 50; ++trial) {
        const std::vector<double> start = arm.pose(random);
        const Vec3 target = arm.tipOf(arm.pose(random));
        std::vector<double> values = start;
        const double miss = solveIk(arm.robot, values, arm.chain, arm.tip, target, 0);
        CHECK(values == start);
        CHECK_NEAR(miss, length(target - arm.tipOf(start)), 1e-12);
    }
}

void testIkNearbyTargets(const Arm& arm) {
    test("ik: reaches a nearby target to within a millimetre");
    Random random(12);
    int reached = 0;
    const int trials = 400;
    double worst = 0;
    for (int trial = 0; trial < trials; ++trial) {
        std::vector<double> start = arm.pose(random, 0.15, 0.85);
        start[arm.roll] = 0.4;
        start[arm.jaw] = 0.7;
        std::vector<double> there = start;
        for (const IkJoint& j : arm.chain) {
            there[j.jointIndex] =
                std::min(std::max(there[j.jointIndex] + random.between(-0.15, 0.15), j.lower), j.upper);
        }
        const Vec3 target = arm.tipOf(there);
        std::vector<double> values = start;
        const double miss = solveIk(arm.robot, values, arm.chain, arm.tip, target, 100);
        CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
        CHECK(arm.insideLimits(values));
        CHECK(values[arm.roll] == 0.4 && values[arm.jaw] == 0.7);
        if (miss < 1e-3) ++reached;
        worst = std::max(worst, miss);
    }
    CHECK_MSG(reached == trials,
              std::to_string(reached) + " of " + std::to_string(trials) + " reached; worst miss " +
                  number(worst * 1000) + " mm");
}

void testIkMovingTarget(const Arm& arm) {
    test("ik: follows a moving target a few steps at a time, as a drag does");
    Random random(13);
    int followed = 0;
    const int trials = 100;
    for (int trial = 0; trial < trials; ++trial) {
        const std::vector<double> from = arm.pose(random, 0.2, 0.8), to = arm.pose(random, 0.2, 0.8);
        std::vector<double> values = from, along = from;
        double worst = 0;
        for (int step = 1; step <= 300; ++step) {
            for (const IkJoint& j : arm.chain) {
                along[j.jointIndex] = from[j.jointIndex] + (to[j.jointIndex] - from[j.jointIndex]) * step / 300;
            }
            worst = std::max(worst, solveIk(arm.robot, values, arm.chain, arm.tip, arm.tipOf(along), 12));
            CHECK(arm.insideLimits(values));
        }
        if (worst < 1e-3) ++followed;
    }
    CHECK_MSG(followed >= 95,
              std::to_string(followed) + " of " + std::to_string(trials) + " stayed within 1 mm all the way");
}

void testIkOutOfReach(const Arm& arm) {
    test("ik: a target far out of reach makes the arm stretch towards it, inside its limits");
    Random random(14);
    for (int trial = 0; trial < 60; ++trial) {
        const std::vector<double> start = arm.pose(random);
        const Vec3 target = random.direction() * random.between(1.5, 4);
        std::vector<double> values = start;
        const double before = length(target - arm.tipOf(start));
        const double miss = solveIk(arm.robot, values, arm.chain, arm.tip, target, 300);
        CHECK(std::isfinite(miss) && miss > 1.0);
        CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
        CHECK(miss <= before + 1e-9);
        CHECK(arm.insideLimits(values));
        for (double value : values) CHECK(std::isfinite(value));
    }
    std::vector<double> values(arm.robot.joints.size(), 0.0);
    const Vec3 target{3, 0, 0.1};
    const double miss = solveIk(arm.robot, values, arm.chain, arm.tip, target, 400);
    const Vec3 tip = arm.tipOf(values);
    CHECK_MSG(tip.x > 0.30, "the gripper only got to x = " + number(tip.x));
    CHECK_NEAR(miss, length(target - tip), 1e-12);
}

void testIkJointLimits(const Arm& arm) {
    test("ik: joint limits are kept even when the answer lies beyond them");
    Random random(15);
    for (int trial = 0; trial < 100; ++trial) {
        const std::vector<double> start = arm.pose(random, 0.2, 0.8);
        std::vector<IkJoint> narrow = arm.chain;
        for (IkJoint& j : narrow) {
            j.lower = start[j.jointIndex] - 0.05;
            j.upper = start[j.jointIndex] + 0.05;
        }
        const Vec3 target = arm.tipOf(arm.pose(random));
        std::vector<double> values = start;
        const double miss = solveIk(arm.robot, values, narrow, arm.tip, target, 200);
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

void testIkWithoutJoints(const Arm& arm) {
    test("ik: with no joints to turn it changes nothing");
    Random random(16);
    const std::vector<double> start = arm.pose(random);
    std::vector<double> values = start;
    const Vec3 target{0.2, 0.1, 0.1};
    const double miss = solveIk(arm.robot, values, {}, arm.tip, target, 50);
    CHECK(values == start);
    CHECK_NEAR(miss, length(target - arm.tipOf(start)), 1e-12);
}

void testIkRepeatsItself(const Arm& arm) {
    test("ik: the same question always gets the same answer");
    Random random(17);
    for (int trial = 0; trial < 30; ++trial) {
        const std::vector<double> start = arm.pose(random);
        const Vec3 target = arm.tipOf(arm.pose(random));
        std::vector<double> once = start, again = start, checked = start;
        const double first = solveIk(arm.robot, once, arm.chain, arm.tip, target, 60);
        const double second = solveIk(arm.robot, again, arm.chain, arm.tip, target, 60);
        CHECK(once == again && first == second);
        const double third = solveIk(arm.robot, checked, arm.chain, arm.tip, target, 60,
                                     [](const std::vector<double>&) { return -1.0; });
        CHECK(checked == once && third == first);
    }
}

void testIkStaysClearOfSolid(const Arm& arm) {
    test("ik: with a depth to respect, no step takes an arm that is clear into the solid");
    Random random(18);
    int tried = 0, gotLower = 0;
    while (tried < 40) {
        const std::vector<double> start = arm.pose(random, 0.2, 0.8);
        const Vec3 tip = arm.tipOf(start);
        const double height = tip.z - 0.04;
        const JointsPenetrationMetres depth = depthUnderFloor(arm, height);
        const Vec3 target = tip + Vec3{random.between(-0.05, 0.05), random.between(-0.05, 0.05), -0.14};
        ++tried;
        std::vector<double> values = start;
        for (int step = 0; step < 150; ++step) {
            solveIk(arm.robot, values, arm.chain, arm.tip, target, 1, depth);
            CHECK_MSG(depth(values) <= 1e-12,
                      "step " + std::to_string(step) + " left the tip " + number(depth(values) * 1000) +
                          " mm under the floor");
            CHECK(arm.insideLimits(values));
        }
        if (arm.tipOf(values).z < tip.z - 0.02) ++gotLower;
        std::vector<double> free = start;
        solveIk(arm.robot, free, arm.chain, arm.tip, target, 150);
        CHECK(height - arm.tipOf(free).z > 0.02);
    }
    CHECK_MSG(gotLower >= 30,
              "the gripper went down towards the floor in only " + std::to_string(gotLower) + " of 40");
}

void testIkComesOutOfSolid(const Arm& arm) {
    test("ik: an arm that starts inside the solid may come out, and never goes deeper");
    Random random(19);
    int cameOut = 0;
    for (int trial = 0; trial < 40; ++trial) {
        const std::vector<double> start = arm.pose(random, 0.2, 0.8);
        const Vec3 tip = arm.tipOf(start);
        const JointsPenetrationMetres depth = depthUnderFloor(arm, tip.z + 0.03);
        std::vector<double> values = start;
        double deepest = depth(values);
        for (int step = 0; step < 150; ++step) {
            solveIk(arm.robot, values, arm.chain, arm.tip, tip + Vec3{0, 0, 0.08}, 1, depth);
            CHECK(depth(values) <= deepest + 1e-12);
            deepest = std::min(deepest, std::max(depth(values), 0.0));
        }
        if (depth(values) <= 0) ++cameOut;
        values = start;
        for (int step = 0; step < 30; ++step) {
            solveIk(arm.robot, values, arm.chain, arm.tip, tip + Vec3{0, 0, -0.1}, 1, depth);
            CHECK(depth(values) <= depth(start) + 1e-12);
        }
    }
    CHECK_MSG(cameOut >= 30, "came out in only " + std::to_string(cameOut) + " of 40");
}

void testIkFromOtherShapes(const Arm& arm) {
    test("ik: solveIkAnywhere reaches targets the plain solver cannot get to from where it starts");
    Random random(20);
    int hard = 0, rescued = 0;
    for (int trial = 0; trial < 3000 && hard < 60; ++trial) {
        std::vector<double> there = arm.pose(random), start = arm.pose(random);
        there[arm.roll] = -0.3;
        start[arm.roll] = -0.3;
        there[arm.jaw] = 0.2;
        start[arm.jaw] = 0.2;
        const Vec3 target = arm.tipOf(there);
        std::vector<double> plain = start;
        const double plainMiss = solveIk(arm.robot, plain, arm.chain, arm.tip, target, 300);
        std::vector<double> values = start;
        const double miss = solveIkAnywhere(arm.robot, values, arm.chain, arm.tip, target);
        CHECK(miss <= plainMiss + 1e-12);
        CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
        CHECK(arm.insideLimits(values));
        CHECK(values[arm.roll] == -0.3 && values[arm.jaw] == 0.2);
        if (plainMiss < 5e-3) continue;
        ++hard;
        if (miss < 1e-3) ++rescued;
    }
    CHECK_MSG(hard == 60, "found only " + std::to_string(hard) + " cases the plain solver misses");
    CHECK_MSG(rescued >= 57,
              std::to_string(rescued) + " of " + std::to_string(hard) + " reached with other starting shapes");
}

void testIkAnywhereOnTargetAndRepeated(const Arm& arm) {
    test("ik: solveIkAnywhere is left alone by a target it is already on, and repeats itself");
    Random random(21);
    for (int trial = 0; trial < 20; ++trial) {
        const std::vector<double> start = arm.pose(random);
        std::vector<double> values = start;
        CHECK_NEAR(solveIkAnywhere(arm.robot, values, arm.chain, arm.tip, arm.tipOf(start)), 0, 1e-12);
        CHECK(values == start);
        const Vec3 target = arm.tipOf(arm.pose(random));
        std::vector<double> once = start, again = start;
        const double first = solveIkAnywhere(arm.robot, once, arm.chain, arm.tip, target);
        const double second = solveIkAnywhere(arm.robot, again, arm.chain, arm.tip, target);
        CHECK(once == again && first == second);
    }
}

void testIkAnywhereStaysClearOfSolid(const Arm& arm) {
    test("ik: solveIkAnywhere, given a depth and an arm that starts clear, "
         "never answers with a shape inside the solid");
    Random random(22);
    int tried = 0;
    while (tried < 40) {
        const std::vector<double> start = arm.pose(random);
        const double height = arm.tipOf(start).z - random.between(0.01, 0.1);
        const JointsPenetrationMetres depth = depthUnderFloor(arm, height);
        const Vec3 target = arm.tipOf(arm.pose(random));
        ++tried;
        std::vector<double> values = start;
        const double miss = solveIkAnywhere(arm.robot, values, arm.chain, arm.tip, target, 16, depth);
        CHECK_MSG(depth(values) <= 1e-12,
                  "answered with the tip " + number(depth(values) * 1000) + " mm under the floor");
        CHECK(arm.insideLimits(values));
        CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
        if (target.z < height) CHECK(miss >= height - target.z - 1e-9);
    }
}

void testIk() {
    const Arm arm = testSettingUpIk();
    testIkAlreadyOnTarget(arm);
    testIkWithoutSteps(arm);
    testIkNearbyTargets(arm);
    testIkMovingTarget(arm);
    testIkOutOfReach(arm);
    testIkJointLimits(arm);
    testIkWithoutJoints(arm);
    testIkRepeatsItself(arm);
    testIkStaysClearOfSolid(arm);
    testIkComesOutOfSolid(arm);
    testIkFromOtherShapes(arm);
    testIkAnywhereOnTargetAndRepeated(arm);
    testIkAnywhereStaysClearOfSolid(arm);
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

const double kFieldCellMetres = 0.001;
const double kClearanceMetres = 0.0015;

void testSurfacePoints() {
    test("surfacePoints: a small triangle gives its corners, a large one points all over it");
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

void testDistanceFieldOfBox() {
    test("distance field: a box, against the distance worked out exactly");
    const Vec3 low{-0.0213, 0.0041, 0.0102}, high{0.0187, 0.0338, 0.0299};
    const DistanceField field = makeDistanceField(cornersOf(boxTriangles(low, high)), kFieldCellMetres);
    const size_t cellCount = static_cast<size_t>(field.grid.nx) * field.grid.ny * field.grid.nz;
    CHECK(field.cellMetres == kFieldCellMetres && field.distancesMetres.size() == cellCount);
    Random random(31);
    double worst = 0;
    for (int trial = 0; trial < 20000; ++trial) {
        const Vec3 p{random.between(low.x - 0.003, high.x + 0.003),
                     random.between(low.y - 0.003, high.y + 0.003),
                     random.between(low.z - 0.003, high.z + 0.003)};
        worst = std::max(worst, std::fabs(field.distanceAt(p) - boxDistance(p, low, high)));
    }
    CHECK_MSG(worst <= 1.5 * kFieldCellMetres, "worst " + number(worst / kFieldCellMetres) + " cells out");
    CHECK_NEAR(field.distanceAt((low + high) * 0.5), -(high.z - low.z) / 2, 1.5 * kFieldCellMetres);
}

void testDistanceFieldOfBall() {
    test("distance field: a ball, which is only a surface, is solid inside");
    const double radius = 0.02;
    const DistanceField field = makeDistanceField(cornersOf(ballTriangles(radius, 24, 48)), kFieldCellMetres);
    Random random(32);
    double worst = 0;
    for (int trial = 0; trial < 20000; ++trial) {
        const Vec3 p = random.direction() * random.between(0, radius + 0.003);
        worst = std::max(worst, std::fabs(field.distanceAt(p) - (length(p) - radius)));
    }
    CHECK_MSG(worst <= 1.5 * kFieldCellMetres, "worst " + number(worst / kFieldCellMetres) + " cells out");
    CHECK_NEAR(field.distanceAt({0, 0, 0}), -radius, 1.5 * kFieldCellMetres);
}

void testDistanceFieldBeyondGrid() {
    test("distance field: beyond its grid, never more than the true distance, and still growing");
    const double radius = 0.02;
    const DistanceField field = makeDistanceField(cornersOf(ballTriangles(radius, 24, 48)), kFieldCellMetres);
    Random random(33);
    for (int trial = 0; trial < 2000; ++trial) {
        const Vec3 way = random.direction();
        const double far = random.between(radius + 0.01, 0.5);
        const double here = field.distanceAt(way * far), further = field.distanceAt(way * (far + 0.01));
        CHECK_MSG(here <= far - radius + 1.5 * kFieldCellMetres,
                  number(here) + " at " + number(far - radius) + " from the ball");
        CHECK(here > 0.004 && further > here);
    }
    CHECK_NEAR(field.distanceAt({0.5, 0, 0}), 0.5 - radius, 0.004);
}

void testDistanceFieldWithGap() {
    test("distance field: a gap in the surface narrower than a cell does not let the outside in");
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
    CHECK_NEAR(makeDistanceField(cornersOf(triangles), kFieldCellMetres).distanceAt({0, 0, 0}), -0.01,
               1.5 * kFieldCellMetres);
    triangles.erase(std::remove_if(triangles.begin(), triangles.end(), onLid), triangles.end());
    CHECK(triangles.size() == 10);
    CHECK(makeDistanceField(cornersOf(triangles), kFieldCellMetres).distanceAt({0, 0, 0}) > 0.005);
}

void testDistanceFieldOfNothing() {
    test("distance field: nothing to make one from");
    CHECK(makeDistanceField({}, kFieldCellMetres).distancesMetres.empty());
    CHECK(makeDistanceField(cornersOf(boxTriangles({0, 0, 0}, {1, 1, 1})), 0).distancesMetres.empty());
    CHECK(makeDistanceField({}, kFieldCellMetres).distanceAt({0, 0, 0}) > 1e6);
}

struct BlockRobot {
    explicit BlockRobot(const std::string& folder) {
        meshes["cube"] = meshOf(boxTriangles({-0.02, -0.02, -0.02}, {0.02, 0.02, 0.02}), folder);
        meshes["small"] = meshOf(boxTriangles({-0.005, -0.005, 0.195}, {0.005, 0.005, 0.205}), folder);
        for (const char* name : {"block", "carrier", "slider"}) {
            Link link;
            link.name = name;
            link.visuals.push_back(Visual{Mat4(), std::string(name) == "carrier" ? "small" : "cube", ""});
            robot.links.push_back(link);
        }
        robot.root = 0;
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
        robot.joints = {turn, slide};
    }

    std::vector<Mat4> at(double turn, double slide) const { return forwardKinematics(robot, {turn, slide}); }

    Robot robot;
    std::map<std::string, Mesh> meshes;
};

void testComparedLinks(const BlockRobot& blocks) {
    test("self collision: which links are compared");
    SelfCollision self(blocks.robot, blocks.meshes);
    CHECK(self.links() == std::vector<int>({0, 1, 2}));
    CHECK(self.isCompared(0, 2) && self.isCompared(2, 0));
    CHECK(!self.isCompared(0, 1) && !self.isCompared(1, 2));
    CHECK(!self.isCompared(0, 0) && !self.isCompared(0, 7));
    Robot close = blocks.robot;
    close.links[1].visuals[0].meshPath = "cube";
    const SelfCollision ofClose(close, blocks.meshes);
    const std::vector<Mat4> apart = forwardKinematics(close, {0, 0.1});
    CHECK_NEAR(ofClose.nearest(apart).distanceMetres, SelfCollision::kSearchLimitMetres, 0);
    CHECK_NEAR(ofClose.nearest(apart, 1.0).distanceMetres, 0.06, 1.5 * kFieldCellMetres);
    Robot bare = blocks.robot;
    bare.links[1].visuals.clear();
    CHECK(SelfCollision(bare, blocks.meshes).links() == std::vector<int>({0, 2}));
    CHECK(SelfCollision(blocks.robot, {}).links().empty());
    CHECK(SelfCollision(blocks.robot, {}).nearest(blocks.at(0, 0)).linkA == -1);
}

void testBlocksFaceToFace(const BlockRobot& blocks) {
    test("self collision: two blocks face to face, apart and overlapping");
    const SelfCollision self(blocks.robot, blocks.meshes);
    double worst = 0;
    for (double gap = -0.015; gap <= 0.0251; gap += 0.0005) {
        const SelfCollision::Nearest nearest = self.nearest(blocks.at(0, 0.04 + gap));
        worst = std::max(worst, std::fabs(nearest.distanceMetres - gap));
        CHECK(std::min(nearest.linkA, nearest.linkB) == 0 && std::max(nearest.linkA, nearest.linkB) == 2);
    }
    CHECK_MSG(worst <= 1.5 * kFieldCellMetres, "worst " + number(worst * 1000) + " mm out");
    SelfCollision::Nearest nearest = self.nearest(blocks.at(0, 0.04 + 0.05));
    CHECK(nearest.distanceMetres == SelfCollision::kSearchLimitMetres && nearest.linkA == -1 && nearest.linkB == -1);
    nearest = self.nearest(blocks.at(0, 0.04 + 0.01), 0.002);
    CHECK(nearest.distanceMetres == 0.002 && nearest.linkA == -1);
    for (double within : {0.002, 0.01, 1.0}) {
        const std::vector<Mat4> linkPoses = blocks.at(0, 0.041);
        CHECK(self.nearest(linkPoses, within).distanceMetres == self.nearest(linkPoses).distanceMetres);
    }
}

void testEdgeAgainstFace(const BlockRobot& blocks) {
    test("self collision: an edge against a face, with the links turned");
    const SelfCollision self(blocks.robot, blocks.meshes);
    double worst = 0;
    for (double gap = -0.008; gap <= 0.0201; gap += 0.0005) {
        const double out = 0.02 * std::sqrt(2.0) + 0.02 + gap;
        worst = std::max(worst, std::fabs(self.nearest(blocks.at(M_PI / 4, out)).distanceMetres - gap));
        worst = std::max(worst, std::fabs(self.nearest(blocks.at(M_PI / 4 + M_PI, out)).distanceMetres - gap));
        worst = std::max(worst, std::fabs(self.nearest(blocks.at(M_PI / 2, 0.04 + gap)).distanceMetres - gap));
    }
    CHECK_MSG(worst <= 1.5 * kFieldCellMetres, "worst " + number(worst * 1000) + " mm out");
}

void testLinksNotToCompare(const BlockRobot& blocks) {
    test("self collision: links told not to be compared are not");
    SelfCollision self(blocks.robot, blocks.meshes);
    self.setCompared(0, 2, false);
    CHECK(!self.isCompared(0, 2) && !self.isCompared(2, 0));
    CHECK(self.nearest(blocks.at(0, 0.03)).linkA == -1);
    self.setCompared(2, 0, true);
    CHECK(self.isCompared(0, 2));
    CHECK(self.nearest(blocks.at(0, 0.03)).distanceMetres < -0.008);
    self.setCompared(0, 0, true);
    self.setCompared(0, 9, true);
    CHECK(!self.isCompared(0, 0) && !self.isCompared(0, 9));
}

void testIgnoredContacts(const BlockRobot& blocks) {
    test("self collision: a pose taken as one the arm can be in counts as clear, "
         "and its two links are let off that much everywhere");
    SelfCollision self(blocks.robot, blocks.meshes);
    const double before = self.nearest(blocks.at(0, 0.037)).distanceMetres;
    CHECK_NEAR(before, -0.003, 1.5 * kFieldCellMetres);
    self.ignoreContactsAlreadyIn(blocks.at(0, 0.037), kClearanceMetres);
    CHECK_NEAR(self.nearest(blocks.at(0, 0.037)).distanceMetres, kClearanceMetres + 0.0005, 1e-12);
    const double letOffMetres = kClearanceMetres + 0.0005 - before;
    for (double out : {0.030, 0.035, 0.040, 0.045}) {
        SelfCollision fresh(blocks.robot, blocks.meshes);
        const std::vector<Mat4> linkPoses = blocks.at(0, out);
        CHECK_NEAR(self.nearest(linkPoses).distanceMetres, fresh.nearest(linkPoses).distanceMetres + letOffMetres,
                   1e-12);
    }
    CHECK(self.nearest(blocks.at(0, 0.034)).distanceMetres < 0);
    self.ignoreContactsAlreadyIn(blocks.at(0, 0.06), kClearanceMetres);
    CHECK(self.nearest(blocks.at(0, 0.037)).distanceMetres == before);
}

std::array<ArmToModelJoint, 6> realJointMaps(const Robot& robot) {
    std::array<ArmToModelJoint, 6> maps;
    for (int k = 0; k < 6; ++k) maps[k].modelJoint = robot.findJoint(kStreamJoints[k]);
    std::string error;
    CHECK_MSG(loadJointMap(TEST_JOINT_MAP, kStreamJoints, maps.data(), error), error);
    return maps;
}

Pose streamedPose(const std::array<double, 6>& degreesAndGripperShare) {
    Pose pose = degreesAndGripperShare;
    for (int k = 0; k < 5; ++k) pose[k] = degreesAndGripperShare[k] * kRadiansPerDegree;
    return pose;
}

struct SelfAvoidingArm {
    const Robot robot = realArm();
    const std::array<ArmToModelJoint, 6> maps = realJointMaps(robot);
    SelfCollision self{robot, loadMeshesOf(robot)};

    std::vector<double> modelJoints(const Pose& streamed) const {
        std::vector<double> values(robot.joints.size(), 0.0);
        for (int k = 0; k < 6; ++k) values[maps[k].modelJoint] = maps[k].offsetRadians + maps[k].scale * streamed[k];
        return values;
    }
    std::vector<Mat4> linkPoses(const Pose& streamed) const { return forwardKinematics(robot, modelJoints(streamed)); }
};

const Pose kArmLifted = streamedPose({1.6, -9.5, -48.7, 78.7, 86.4, 0.13});
const Pose kGripperFoldedIntoBase = streamedPose({1.6, -9.5, 97.4, 78.7, 86.4, 0.13});

void checkComparedLinksOfRealArm(const SelfAvoidingArm& arm) {
    CHECK(arm.self.links().size() == 7);
    int comparedPairs = 0;
    for (int a : arm.self.links()) {
        for (int b : arm.self.links()) {
            if (a < b && arm.self.isCompared(a, b)) ++comparedPairs;
        }
    }
    CHECK(comparedPairs == 21 - 6);
    for (const Joint& joint : arm.robot.joints) CHECK(!arm.self.isCompared(joint.parent, joint.child));
}

void testRealArmAtRest(SelfAvoidingArm& arm) {
    test("self collision: the real arm at rest is clear once that pose is taken as one it can be in");
    const std::vector<Mat4> atRest = arm.linkPoses(streamedPose({1.6, -93.3, 95.6, 78.7, 86.4, 0.13}));
    const double shown = arm.self.nearest(atRest).distanceMetres;
    CHECK_MSG(shown > -0.006 && shown < kClearanceMetres, number(shown * 1000) + " mm at rest");
    arm.self.ignoreContactsAlreadyIn(atRest, kClearanceMetres);
    const double then = arm.self.nearest(atRest).distanceMetres;
    CHECK_MSG(then >= kClearanceMetres && then <= kClearanceMetres + 0.0005 + 1e-12,
              number(then * 1000) + " mm at rest once let off");
}

void testGripperFoldedIntoBase(const SelfAvoidingArm& arm) {
    test("self collision: the real arm's gripper folded into its base is found, and a pose in the open is clear");
    const SelfCollision::Nearest open = arm.self.nearest(arm.linkPoses(kArmLifted));
    const SelfCollision::Nearest shut = arm.self.nearest(arm.linkPoses(kGripperFoldedIntoBase));
    CHECK_MSG(open.distanceMetres > 0.005, number(open.distanceMetres * 1000) + " mm");
    CHECK_MSG(shut.distanceMetres < -0.005, number(shut.distanceMetres * 1000) + " mm");
    const std::set<std::string> names{arm.robot.links[shut.linkA].name, arm.robot.links[shut.linkB].name};
    CHECK(names == std::set<std::string>({"base_link", "gripper_link"}));
}

void testSearchLimits(const SelfAvoidingArm& arm) {
    test("self collision: on the real arm, what is nearer than is looked for comes out the same however far is looked");
    Random random(34);
    int touching = 0;
    const int poses = 400;
    for (int trial = 0; trial < poses; ++trial) {
        const std::array<double, 6> pose{random.between(-110, 110), random.between(-95, 95),
                                         random.between(-97, 97), random.between(-103, 103),
                                         random.between(-180, 180), random.next()};
        const std::vector<Mat4> linkPoses = arm.linkPoses(streamedPose(pose));
        const SelfCollision::Nearest whole = arm.self.nearest(linkPoses, 1.0);
        if (whole.distanceMetres < 0) ++touching;
        if (whole.linkA >= 0) CHECK(arm.self.isCompared(whole.linkA, whole.linkB));
        for (double within : {0.0, kClearanceMetres, 0.01, SelfCollision::kSearchLimitMetres}) {
            const SelfCollision::Nearest nearest = arm.self.nearest(linkPoses, within);
            CHECK_MSG(std::fabs(nearest.distanceMetres - std::min(within, whole.distanceMetres)) <= 1e-12,
                      "within " + number(within) + ": " + number(nearest.distanceMetres) + ", but " +
                          number(whole.distanceMetres) + " looking further");
        }
    }
    CHECK_MSG(touching > poses / 50 && touching < poses / 2, std::to_string(touching) + " of " + std::to_string(poses));
}

void testIkStopsAtBase(const SelfAvoidingArm& arm) {
    test("self collision: the solver, given the arm itself to respect, stops at the base instead of going through it");
    const Robot& robot = arm.robot;
    const int tip = linkNamed(robot, "gripper_frame_link");
    std::vector<IkJoint> chain;
    for (int k = 0; k < 4; ++k) {
        const int joint = arm.maps[k].modelJoint;
        chain.push_back({joint, robot.joints[joint].lower, robot.joints[joint].upper});
    }
    const JointsPenetrationMetres depth = [&](const std::vector<double>& values) {
        return kClearanceMetres - arm.self.nearest(forwardKinematics(robot, values), kClearanceMetres).distanceMetres;
    };
    const std::vector<double> start = arm.modelJoints(kArmLifted);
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
    CHECK(arm.self.nearest(forwardKinematics(robot, values)).distanceMetres >= kClearanceMetres - 1e-12);
    CHECK(miss > 0.02);
    CHECK(length(positionOf(forwardKinematics(robot, values)[tip]) - into) < length(from - into) / 2);
    const double freeDistance = arm.self.nearest(forwardKinematics(robot, free)).distanceMetres;
    CHECK_MSG(freeDistance < -0.005, number(freeDistance * 1000) + " mm");
}

void testSelfCollision(const std::string& folder) {
    testSurfacePoints();
    testDistanceFieldOfBox();
    testDistanceFieldOfBall();
    testDistanceFieldBeyondGrid();
    testDistanceFieldWithGap();
    testDistanceFieldOfNothing();

    const BlockRobot blocks(folder);
    testComparedLinks(blocks);
    testBlocksFaceToFace(blocks);
    testEdgeAgainstFace(blocks);
    testLinksNotToCompare(blocks);
    testIgnoredContacts(blocks);

    test("self collision: setting up on the real arm");
    SelfAvoidingArm arm;
    checkComparedLinksOfRealArm(arm);
    testRealArmAtRest(arm);
    testGripperFoldedIntoBase(arm);
    testSearchLimits(arm);
    testIkStopsAtBase(arm);
}

const PosePenetrationMetres kNothingInTheWay = [](const Pose&) { return -1.0; };

double secondsOfFrame(Random& random) {
    return random.next() < 0.01 ? 1 / 30.0 : random.between(1 / 120.0, 1 / 60.0);
}

void testSpeedOfPretendArm(Random& random) {
    test("pretend arm: every joint gets to its goal, no faster and no more suddenly than it may");
    const double kDegreesOfGripper = 122;
    const Pose degree{kRadiansPerDegree, kRadiansPerDegree, kRadiansPerDegree,
                      kRadiansPerDegree, kRadiansPerDegree, 1 / kDegreesOfGripper};
    SimulatedArm arm;
    const Pose goal{1.0, -1.2, 0.4, 0.002, 0, 0.9};
    double fastest = 0, hardest = 0, took = 0;
    ArmStep step;
    while (!step.arrived && took < 30) {
        const SimulatedArm before = arm;
        const double seconds = secondsOfFrame(random);
        step = stepToward(arm, goal, seconds, kNothingInTheWay);
        took += seconds;
        CHECK(!step.blocked);
        for (int k = 0; k < 6; ++k) {
            fastest = std::max(fastest, std::fabs(arm.pose[k] - before.pose[k]) / seconds / degree[k]);
            if (arm.pose[k] == goal[k]) continue;
            hardest = std::max(hardest, std::fabs(arm.speed[k] - before.speed[k]) / seconds / degree[k]);
        }
    }
    CHECK(step.arrived && arm.pose == goal && arm.speed == Pose{});
    const double kTopSpeed = 40, kAcceleration = 60;
    CHECK_MSG(fastest > 39 && fastest <= kTopSpeed + 1e-9, number(fastest) + " degrees a second");
    CHECK_MSG(hardest <= kAcceleration + 1e-6, number(hardest) + " degrees a second, each second");
    const double soonest = 0.9 * kDegreesOfGripper / kTopSpeed + kTopSpeed / kAcceleration;
    CHECK_MSG(took > soonest - 0.05 && took < soonest + 0.6,
              number(took) + " s, " + number(soonest) + " at the soonest");
}

void testTurningRoundIsNotArriving() {
    test("pretend arm: still for a moment as it turns round is not the same as arrived");
    SimulatedArm arm;
    const double each = 1 / 60.0;
    arm.pose[4] = 0.33 * kRadiansPerDegree;
    arm.speed[4] = 60 * kRadiansPerDegree * each;
    const ArmStep first = stepToward(arm, Pose{}, each, kNothingInTheWay);
    CHECK(!first.moved && !first.arrived);
    bool arrived = false;
    for (int n = 0; n < 120 && !arrived; ++n) arrived = stepToward(arm, Pose{}, each, kNothingInTheWay).arrived;
    CHECK(arrived && arm.pose == Pose{});
}

void testBlockedJointWaits() {
    test("pretend arm: a joint that would go into something waits, and the others go on");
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

void testStraightWayHome() {
    test("pretend arm: with nothing in the way it goes straight home");
    const Pose rest{0.1, -1.6, 1.6, 1.3, 1.5, 0.1};
    const std::vector<Pose> way = findPathToRest({}, rest, kNothingInTheWay);
    CHECK(way.size() == 1 && way[0] == rest);
}

Pose anyPose(Random& random) {
    return {random.between(-1.92, 1.92), random.between(-1.62, 1.62), random.between(-1.66, 1.66),
            random.between(-1.76, 1.76), random.between(-3.11, 3.11), random.between(0.02, 0.98)};
}

bool followsWithoutJam(SimulatedArm& arm, const std::vector<Pose>& way, const PosePenetrationMetres& depth,
                       Random& random) {
    const double kJammedAfterSeconds = 0.4;
    for (const Pose& next : way) {
        double still = 0;
        ArmStep step;
        while (!step.arrived) {
            const double seconds = secondsOfFrame(random);
            step = stepToward(arm, next, seconds, depth);
            CHECK(depth(arm.pose) <= 0);
            still = step.moved ? 0 : still + seconds;
            if (still > kJammedAfterSeconds) return false;
        }
    }
    return true;
}

void testWayHomeFromAnywhere(Random& random) {
    test("pretend arm: from anywhere it is clear of itself, "
         "the real arm's model gets home and stays clear all the way");
    SelfAvoidingArm model;
    const Pose rest{0.02762, -1.62795, 1.66861, 1.37402, 1.5075, 0.13022};
    model.self.ignoreContactsAlreadyIn(model.linkPoses(rest), kClearanceMetres);
    const PosePenetrationMetres depth = [&](const Pose& pose) {
        return kClearanceMetres - model.self.nearest(model.linkPoses(pose), kClearanceMetres).distanceMetres;
    };

    const int poses = 120;
    int jams = 0, again = 0, home = 0;
    for (int trial = 0; trial < poses; ++trial) {
        SimulatedArm arm;
        do {
            arm.pose = anyPose(random);
        } while (depth(arm.pose) > 0);
        std::vector<Pose> way = findPathToRest(arm, rest, depth);
        if (way.size() != 1) ++jams;
        while (!way.empty() && !followsWithoutJam(arm, way, depth, random)) {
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

ArmStep goUntilStill(SimulatedArm& arm, const Pose& goal, const PosePenetrationMetres& depth) {
    ArmStep step;
    for (int n = 0; n < 900 && !step.arrived; ++n) {
        step = stepToward(arm, goal, 1 / 60.0, depth);
        CHECK(depth(arm.pose) <= 0);
    }
    return step;
}

void testComingOffACorner() {
    test("pretend arm: pushed against something it can still leave it past a small corner, and never goes into it");
    const PosePenetrationMetres wallWithCorner = [](const Pose& pose) {
        const double opened = std::max(0.0, -pose[2]) / kRadiansPerDegree;
        return 0.01 * (pose[1] - 0.5) + 0.00003 * std::min(1.0, opened / 0.1) - 0.001 * std::max(0.0, opened - 0.1);
    };
    SimulatedArm arm;
    CHECK(!goUntilStill(arm, {0, 1.0, 0, 0, 0, 0}, wallWithCorner).arrived);
    Pose opened = arm.pose;
    opened[2] = -0.5;
    CHECK(goUntilStill(arm, opened, wallWithCorner).arrived);

    test("pretend arm: it leaves past the corner also where something else waits beyond the place it is sent to");
    const PosePenetrationMetres withSecondWall = [&](const Pose& pose) {
        return std::max(wallWithCorner(pose), 0.05 * (-pose[2] - 0.7 * kRadiansPerDegree));
    };
    SimulatedArm between;
    CHECK(!goUntilStill(between, {0, 1.0, 0, 0, 0, 0}, withSecondWall).arrived);
    Pose openedLess = between.pose;
    openedLess[2] = -0.5 * kRadiansPerDegree;
    CHECK(goUntilStill(between, openedLess, withSecondWall).arrived);

    test("pretend arm: it also goes to a place on the corner, where there is less room than where it stands");
    SimulatedArm beside{{0, 0.495, 0, 0, 0, 0}, {}};
    Pose openedLeast = beside.pose;
    openedLeast[2] = -0.12 * kRadiansPerDegree;
    CHECK(goUntilStill(beside, openedLeast, wallWithCorner).arrived);

    test("pretend arm: folded, whichever joint is pushed until it stops, the elbow still opens");
    SelfAvoidingArm model;
    const Pose rest{0.02762, -1.62795, 1.66861, 1.37402, 1.5075, 0.13022};
    model.self.ignoreContactsAlreadyIn(model.linkPoses(rest), kClearanceMetres);
    const PosePenetrationMetres depth = [&](const Pose& pose) {
        return kClearanceMetres - model.self.nearest(model.linkPoses(pose), kClearanceMetres + kKeptFreeForTheWayOutMetres).distanceMetres;
    };
    int stopped = 0;
    for (int joint = 0; joint < 6; ++joint) {
        for (const double way : {-1.0, 1.0}) {
            SimulatedArm folded{rest, {}};
            Pose goal = rest;
            goal[joint] = joint == 5 ? (way > 0 ? 1 : 0) : std::clamp(rest[joint] + way, -1.63, 2.4);
            if (joint == 2 && way < 0) continue;
            stopped += !goUntilStill(folded, goal, depth).arrived;
            goal = folded.pose;
            goal[2] = rest[2] - 0.9;
            CHECK_MSG(goUntilStill(folded, goal, depth).arrived, "joint " + std::to_string(joint) + (way > 0 ? " up" : " down") +
                      ": the elbow stays at " + std::to_string(folded.pose[2] / kRadiansPerDegree));
        }
    }
    CHECK_MSG(stopped > 2, std::to_string(stopped) + " were stopped");
}

struct SliderMove {
    int joint;
    double goal;
    double afterSeconds;
};

ArmStep followSliders(SimulatedArm& arm, Pose& goal, const std::vector<SliderMove>& moves, const std::function<double()>& secondsOfPicture,
                      const PosePenetrationMetres& depth, const JointEnds& ends, const std::string& name) {
    const double kLongestStepSeconds = 1 / 30.0, kGivesUpAfterSeconds = 0.4, kMostSeconds = 60;
    goal = arm.pose;
    ArmStep step;
    size_t given = 0;
    double seconds = 0, still = 0;
    bool wasStill = false;
    const Pose start = arm.pose;
    while (given < moves.size() || (!step.arrived && still <= kGivesUpAfterSeconds)) {
        for (; given < moves.size() && moves[given].afterSeconds <= seconds; ++given) goal[moves[given].joint] = moves[given].goal;
        const double picture = secondsOfPicture();
        step = stepToward(arm, goal, std::min(picture, kLongestStepSeconds), depth, ends);
        CHECK_MSG(depth(arm.pose) <= 0, name);
        for (int k = 0; k < 6; ++k) CHECK_MSG(arm.pose[k] >= std::min(ends.low[k], start[k]) && arm.pose[k] <= std::max(ends.high[k], start[k]), name);
        seconds += picture;
        const bool isStill = step.blocked && !step.moved;
        still = isStill && wasStill ? still + picture : 0;
        wasStill = isStill;
        if (still > kGivesUpAfterSeconds && given < moves.size()) goal = arm.pose;
        CHECK_MSG(seconds < kMostSeconds, name + " never comes to rest");
        if (seconds >= kMostSeconds) return step;
    }
    return step;
}

void testLeavingTheFold(Random& random) {
    SelfAvoidingArm model;
    const Pose rest{0.02762, -1.62795, 1.66861, 1.37402, 1.5075, 0.13022};
    model.self.ignoreContactsAlreadyIn(model.linkPoses(rest), kClearanceMetres);
    const PosePenetrationMetres depth = [&](const Pose& pose) {
        return kClearanceMetres - model.self.nearest(model.linkPoses(pose), kClearanceMetres + kKeptFreeForTheWayOutMetres).distanceMetres;
    };

    const JointEnds ends{streamedPose({-110.06, -93.27, -95.6, -101.23, -180, 0}), streamedPose({110.06, 93.27, 95.6, 101.23, 180, 1})};

    test("pretend arm: folded, it opens with the shoulder and the elbow at once, whenever the elbow's slider follows and however late the pictures are");
    for (int trial = 0; trial < 60; ++trial) {
        const bool isEven = trial < 6;
        const double picturesPerSecond = isEven ? 12 : random.between(8, 120), after = isEven ? trial % 6 / 12.0 : random.between(0, 0.5);
        const double uneven = isEven ? 0 : random.between(0, 0.9);
        SimulatedArm arm{rest, {}};
        const Pose opened{rest[0], 0.35, 0.55, rest[3], rest[4], rest[5]};
        Pose goal;
        const std::string name = number(picturesPerSecond) + " pictures a second, the elbow " + number(after) + " s later";
        followSliders(arm, goal, {{1, opened[1], 0}, {2, opened[2], after}}, [&] { return random.between(1 - uneven, 1 + uneven) / picturesPerSecond; }, depth, ends, name);
        CHECK_MSG(arm.pose == opened, name + ": it stays at " + number(arm.pose[1] / kRadiansPerDegree) + " and " + number(arm.pose[2] / kRadiansPerDegree));
    }

    test("pretend arm: whatever the sliders ask of the folded arm, it only comes to rest where no joint can go on by itself");
    int stopped = 0;
    const int moves = 150;
    for (int trial = 0; trial < moves; ++trial) {
        const Pose anywhere = anyPose(random);
        std::vector<SliderMove> sliders;
        double after = 0;
        for (int n = 0; n < 3; ++n) {
            const int joint = std::min(5, static_cast<int>(random.between(0, 6)));
            sliders.push_back({joint, anywhere[joint], after});
            after += random.between(0, 0.6);
        }
        SimulatedArm arm{rest, {}};
        const double picturesPerSecond = random.between(8, 120);
        const std::string name = "move " + std::to_string(trial);
        Pose goal;
        const ArmStep step = followSliders(arm, goal, sliders, [&] { return random.between(0.2, 1.8) / picturesPerSecond; }, depth, ends, name);
        stopped += !step.arrived;
        for (int k = 0; k < 6; ++k) {
            const double unit = k == 5 ? 1.0 / 122 : kRadiansPerDegree, left = (goal[k] - arm.pose[k]) / unit;
            if (left == 0) continue;
            const double farther = std::min(std::fabs(left), 3.0);
            bool isFree = true;
            for (double degrees = 0.02; isFree && degrees < farther + 0.02; degrees += 0.02) {
                Pose there = arm.pose;
                there[k] += std::copysign(std::min(degrees, farther) * unit, left);
                isFree = depth(there) <= 0;
            }
            CHECK_MSG(!isFree, name + ": joint " + std::to_string(k) + " could go on");
        }
    }
    CHECK_MSG(stopped > 0, "none was stopped, so this shows nothing");
}

void testAroundSmallThings() {
    test("pretend arm: two joints that are both stopped at a small bump get past it");
    const double degree = kRadiansPerDegree;
    const auto wallWithBump = [=](double bumpMetres) -> PosePenetrationMetres {
        return [=](const Pose& pose) {
            const double lift = pose[1] / degree, elbow = pose[2] / degree;
            return 0.001 * (lift - 2) + 0.00005 * std::min(elbow, 2.0) + bumpMetres * std::max(0.0, 1 - std::fabs(elbow + 2) / 0.4);
        };
    };
    SimulatedArm arm;
    const Pose opened{0, 10 * degree, -12 * degree, 0, 0, 0};
    goUntilStill(arm, {0, opened[1], 0, 0, 0, 0}, wallWithBump(0.0003));
    goUntilStill(arm, opened, wallWithBump(0.0003));
    CHECK_MSG(arm.pose[2] == opened[2], number(arm.pose[2] / degree));

    test("pretend arm: it gets past the bump also while the slider is still being dragged");
    arm = {};
    goUntilStill(arm, {0, opened[1], 0, 0, 0, 0}, wallWithBump(0.0003));
    Pose dragged = opened;
    for (int n = 0; n < 600; ++n) {
        dragged[2] -= 0.01 * degree;
        stepToward(arm, dragged, 1 / 60.0, wallWithBump(0.0003));
    }
    CHECK_MSG(arm.pose[2] < opened[2], number(arm.pose[2] / degree));

    test("pretend arm: to get past the bump no joint backs up beyond its end");
    arm = {};
    const auto closedAtWall = [&](const Pose& pose) { return wallWithBump(0.0003)({0, pose[1] + 1.9 * degree, pose[2], 0, 0, 0}); };
    JointEnds ends;
    ends.low[1] = 0;
    for (int n = 0; n < 600; ++n) {
        stepToward(arm, opened, 1 / 60.0, closedAtWall, ends);
        CHECK_MSG(arm.pose[1] >= ends.low[1], number(arm.pose[1] / degree));
    }

    for (double roomDegrees = 0; roomDegrees < 1; roomDegrees += 0.005) {
        for (const auto& [picturesPerSecond, panAsksAfter] : {std::pair{12.0, 0}, {30.0, 0}, {60.0, 0}, {90.0, 0}, {30.0, 2}, {60.0, 3}, {60.0, 5}, {90.0, 7}}) {
            arm = {};
            goUntilStill(arm, {0, opened[1], 0, 0, 0, 0}, wallWithBump(0.0003));
            ends.low[1] = arm.pose[1] - roomDegrees * degree;
            Pose asked = opened;
            int backingUp = 0;
            for (int n = 0; n < 600; ++n) {
                stepToward(arm, asked, std::min(1 / picturesPerSecond, 1 / 30.0), wallWithBump(0.0003), ends);
                if (arm.speed[1] < 0 && ++backingUp == panAsksAfter) asked[0] = degree;
                CHECK_MSG(arm.pose[1] >= ends.low[1], number(roomDegrees) + " degrees of room: " + number((ends.low[1] - arm.pose[1]) / degree) + " beyond");
            }
        }
    }

    test("pretend arm: whenever a slider is turned back on the way past the bump, the arm goes where it is told");
    for (int after = 0; after < 240; after += 4) {
        arm = {};
        goUntilStill(arm, {0, opened[1], 0, 0, 0, 0}, wallWithBump(0.0003));
        for (int n = 0; n < after; ++n) stepToward(arm, opened, 1 / 60.0, wallWithBump(0.0003));
        const Pose back{0, 0.5 * degree, -12 * degree, 0, 0, 0};
        const double turnedAt = arm.pose[1];
        const bool isGoingUp = arm.speed[1] > 0;
        for (int n = 0; n < 600; ++n) {
            stepToward(arm, back, 1 / 60.0, wallWithBump(0.0003));
            CHECK_MSG(isGoingUp || arm.pose[1] <= turnedAt, std::to_string(after) + " pictures later it goes " + number((arm.pose[1] - turnedAt) / degree) + " the wrong way");
        }
        CHECK_MSG(arm.pose == back, std::to_string(after) + " pictures later");
    }

    test("pretend arm: stopped for good, it still makes a shorter move for which there is room");
    const PosePenetrationMetres step = [=](const Pose& pose) {
        return pose[1] < 2 * degree ? -0.001 : pose[1] < 2.3 * degree ? -0.00001 : 0.001;
    };
    arm = {};
    CHECK(!goUntilStill(arm, {0, 9 * degree, 0, 0, 0, 0}, step).arrived);
    CHECK(goUntilStill(arm, {0, 2.2 * degree, 0, 0, 0, 0}, step).arrived);

    test("pretend arm: a thin edge on top of the bump does not stop it either");
    for (double bumpMetres = 0.0001; bumpMetres < 0.0004; bumpMetres += 0.000005) {
        for (double edgeAt = 1.9; edgeAt < 2.1; edgeAt += 0.03) {
            const PosePenetrationMetres bump = wallWithBump(bumpMetres);
            const PosePenetrationMetres withEdge = [=](const Pose& pose) { return bump(pose) + 0.0003 * std::max(0.0, 0.05 - std::fabs(pose[2] / degree + edgeAt)); };
            arm = {};
            goUntilStill(arm, {0, opened[1], 0, 0, 0, 0}, withEdge);
            goUntilStill(arm, opened, withEdge);
            CHECK_MSG(arm.pose[2] == opened[2], number(bumpMetres * 1000) + " mm, edge at " + number(edgeAt) + ": " + number(arm.pose[2] / degree));
        }
    }

    test("pretend arm: at a bump that is too big it stops and stays still");
    arm = {};
    goUntilStill(arm, {0, opened[1], 0, 0, 0, 0}, wallWithBump(0.01));
    CHECK(!goUntilStill(arm, opened, wallWithBump(0.01)).moved);
    CHECK_MSG(arm.pose[1] > 1.5 * degree && arm.pose[2] > -2 * degree && arm.pose[2] < -1 * degree, number(arm.pose[1] / degree) + ", " + number(arm.pose[2] / degree));

    test("pretend arm: a joint goes on through a long narrow way");
    const PosePenetrationMetres narrow = [=](const Pose& pose) { return pose[2] < -degree ? -0.00004 - 0.0000015 * pose[2] / degree : -0.001; };
    arm = {};
    CHECK(goUntilStill(arm, {0, 0, -20 * degree, 0, 0, 0}, narrow).arrived);
}

void testSimulatedArm() {
    Random random(51);
    testSpeedOfPretendArm(random);
    testTurningRoundIsNotArriving();
    testBlockedJointWaits();
    testComingOffACorner();
    testLeavingTheFold(random);
    testAroundSmallThings();
    testStraightWayHome();
    testWayHomeFromAnywhere(random);
}

void testRealJointMap() {
    test("jointmap: the real joint_map.txt");
    std::string error;
    ArmToModelJoint maps[6];
    CHECK_MSG(loadJointMap(TEST_JOINT_MAP, kStreamJoints, maps, error), error);
    const double scales[6] = {1, 1, 1, 1, 1, 122.2 * kRadiansPerDegree};
    const double offsetsDegrees[6] = {0, -12, -6.4, -1.2, 15, -10};
    for (int k = 0; k < 6; ++k) {
        CHECK_NEAR(maps[k].scale, scales[k], 1e-12);
        CHECK_NEAR(maps[k].offsetRadians, offsetsDegrees[k] * kRadiansPerDegree, 1e-12);
    }
    CHECK_NEAR((maps[5].offsetRadians + maps[5].scale * 0) / kRadiansPerDegree, -10, 1e-9);
    CHECK_NEAR((maps[5].offsetRadians + maps[5].scale * 1) / kRadiansPerDegree, 112.2, 1e-9);
    const double shoulderLift = maps[1].offsetRadians + maps[1].scale * (-94.2 * kRadiansPerDegree);
    CHECK_NEAR(shoulderLift / kRadiansPerDegree, -106.2, 1e-9);
}

void testUntidyJointMap(const std::string& folder) {
    test("jointmap: comments, blank lines, any order and any spacing");
    std::string error;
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

void testJointGivenTwice(const std::string& folder) {
    test("jointmap: a joint given twice takes the later line");
    std::string error;
    writeFile(folder + "/twice.txt",
              "shoulder_pan 1 0\nshoulder_lift 1 0\nelbow_flex 1 0\nwrist_flex 1 0\nwrist_roll 1 0\ngripper 100 0\n"
              "shoulder_pan -1 30\n");
    ArmToModelJoint maps[6];
    CHECK_MSG(loadJointMap(folder + "/twice.txt", kStreamJoints, maps, error), error);
    CHECK_NEAR(maps[0].scale, -1, 0);
    CHECK_NEAR(maps[0].offsetRadians, 30 * kRadiansPerDegree, 1e-15);
}

void testRefusedJointMaps(const std::string& folder) {
    test("jointmap: maps that cannot be used are refused, with a reason");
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

void testJointMap(const std::string& folder) {
    testRealJointMap();
    testUntidyJointMap(folder);
    testJointGivenTwice(folder);
    testRefusedJointMaps(folder);
}

double shorterTurn(double from, double to) {
    return std::remainder(to - from, 2 * M_PI);
}

const GlideLimits kAppLimits{{0.07, 0, 0.12}, 0.6, 0.01};

CameraPose lookingFrom(double azimuthDegrees, double elevationDegrees, double distance = 1) {
    const double a = azimuthDegrees * kRadiansPerDegree, e = elevationDegrees * kRadiansPerDegree;
    const Vec3 out{std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
    return {kAppLimits.armCentre + out * distance, std::atan2(-out.y, -out.x), -e};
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

std::vector<Vec3> thinnedSurfacePoints(const Mesh& mesh, double spacing) {
    std::vector<Vec3> points;
    std::set<std::array<int, 3>> taken;
    for (size_t i = 0; i < mesh.vertices.size(); i += kFloatsPerTriangle) {
        const Vec3 a = cornerPosition(mesh, i / kFloatsPerVertex);
        const Vec3 b = cornerPosition(mesh, i / kFloatsPerVertex + 1);
        const Vec3 c = cornerPosition(mesh, i / kFloatsPerVertex + 2);
        const double longestSide = std::max({length(a - b), length(b - c), length(c - a)});
        const int n = std::max(1, static_cast<int>(std::ceil(longestSide / spacing)));
        for (int j = 0; j <= n; ++j) {
            for (int k = 0; j + k <= n; ++k) {
                const Vec3 point = a + (b - a) * (static_cast<double>(j) / n) + (c - a) * (static_cast<double>(k) / n);
                const std::array<int, 3> cell{static_cast<int>(std::floor(point.x / spacing)),
                                              static_cast<int>(std::floor(point.y / spacing)),
                                              static_cast<int>(std::floor(point.z / spacing))};
                if (taken.insert(cell).second) points.push_back(point);
            }
        }
    }
    return points;
}

class Cloud {
public:
    void add(const Vec3& point) { cells_[cellOf(point)].push_back(point); }
    double distanceUpToOneCell(const Vec3& to) const {
        double best = kCellMetres;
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
    static constexpr double kCellMetres = 0.04;
    static Cell cellOf(const Vec3& p) {
        return {static_cast<int>(std::floor(p.x / kCellMetres)),
                static_cast<int>(std::floor(p.y / kCellMetres)),
                static_cast<int>(std::floor(p.z / kCellMetres))};
    }
    std::map<Cell, std::vector<Vec3>> cells_;
};

struct GlideRecord {
    std::vector<Vec3> eyes;
    double turned = 0, turnedBack = 0, circled = 0, turnedOrCircledNearArm = 0;
    double longestStep = 0, firstStep = 0, lastStep = 0;
    double lowestEye = 9, sankBelowTableTop = 0;
};

double circledAroundArm(Vec3 eyeBefore, Vec3 eyeAfter) {
    const Vec3 before = eyeBefore - kAppLimits.armCentre, after = eyeAfter - kAppLimits.armCentre;
    const bool onTable = std::min(eyeBefore.z, eyeAfter.z) <= kAppLimits.lowestEyeMetres + 1e-9;
    const bool inMiddle = std::min(length(before), length(after)) < 1e-9;
    return onTable || inMiddle ? 0 : length(normalize(after) - normalize(before));
}

const int kGlideSteps = 250;
const double kSecondsPerGlideStep = CameraGlide::kDurationSeconds / kGlideSteps;

GlideRecord recordOf(const CameraGlide& glide, const CameraPose& from, const CameraPose& to, bool goesRoundArm) {
    const auto isNearArm = [](const CameraPose& pose) {
        return length(pose.eye - kAppLimits.armCentre) < kAppLimits.clearRadiusMetres - 1e-9;
    };
    GlideRecord record;
    record.eyes.push_back(from.eye);
    CameraPose was = from;
    for (int i = 1; i <= kGlideSteps; ++i) {
        const CameraPose now = glide.at(i * kSecondsPerGlideStep);
        record.eyes.push_back(now.eye);
        const double turn = shorterTurn(was.headingRadians, now.headingRadians), moved = length(now.eye - was.eye);
        record.turned += turn;
        record.circled += shorterTurn(azimuthOf(was), azimuthOf(now));
        const bool isTurnBack = turn * shorterTurn(from.headingRadians, to.headingRadians) < 0;
        if (isTurnBack) record.turnedBack = std::max(record.turnedBack, std::fabs(turn));
        record.longestStep = std::max(record.longestStep, moved);
        if (i == 1) record.firstStep = moved;
        if (i == kGlideSteps) record.lastStep = moved;
        record.lowestEye = std::min(record.lowestEye, now.eye.z);
        if (was.eye.z < kAppLimits.lowestEyeMetres) {
            record.sankBelowTableTop = std::max(record.sankBelowTableTop, was.eye.z - now.eye.z);
        }
        if (isNearArm(now) && isNearArm(was)) {
            const double circled = goesRoundArm ? 0 : circledAroundArm(was.eye, now.eye);
            record.turnedOrCircledNearArm = std::max({record.turnedOrCircledNearArm, std::fabs(turn), circled});
        }
        was = now;
    }
    return record;
}

std::vector<Vec3> eyesAlongCheckedGlide(const CameraPose& from, const CameraPose& to,
                                        const std::vector<Vec3>& arm = {}) {
    const std::string which = "from " + words(from) + " to " + words(to) + ": ";
    const CameraGlide glide(from, to, kAppLimits, arm);
    CHECK_MSG(glide.at(-0.1) == from && glide.at(0) == from, which + "it does not begin there");
    CHECK_MSG(glide.at(CameraGlide::kDurationSeconds) == to && glide.at(9) == to && glide.destination() == to,
              which + "it does not end there");

    const GlideRecord record = recordOf(glide, from, to, !arm.empty());
    const double wantedTurn = shorterTurn(from.headingRadians, to.headingRadians);
    CHECK_MSG(std::fabs(record.turned - wantedTurn) < 1e-6 && record.turnedBack < 1e-9,
              which + "it turns by " + number(record.turned / kRadiansPerDegree) + " degrees, and back by " +
              number(record.turnedBack / kRadiansPerDegree));
    CHECK_MSG(record.lowestEye >= std::min({from.eye.z, to.eye.z, kAppLimits.lowestEyeMetres}) - 1e-9,
              which + "it goes down to " + number(record.lowestEye));
    if (to.eye.z >= kAppLimits.lowestEyeMetres) {
        CHECK_MSG(record.sankBelowTableTop < 1e-9,
                  which + "from below the table's top it goes down first, by " + number(record.sankBelowTableTop));
    }
    const double kMostMetresPerSecond = 40;
    CHECK_MSG(record.longestStep < kMostMetresPerSecond * kSecondsPerGlideStep,
              which + "it jumps by " + number(record.longestStep) + " m");
    CHECK_MSG(std::max(record.firstStep, record.lastStep) < 0.1 * record.longestStep + 1e-9,
              which + "it starts or stops at once: " + number(record.firstStep) + " m and " + number(record.lastStep) +
              " m, " + number(record.longestStep) + " m on the way");
    const bool isShortMove = length(to.eye - from.eye) < 0.05;
    if (isShortMove) return record.eyes;
    CHECK_MSG(record.turnedOrCircledNearArm < 1e-6, which + "it circles or turns where the arm can be");
    const double steepest = std::max(std::fabs(elevationOf(from)), std::fabs(elevationOf(to)));
    if (!arm.empty() || steepest > 79 * kRadiansPerDegree) return record.eyes;
    const double wantedCircle = shorterTurn(azimuthOf(from), azimuthOf(to));
    CHECK_MSG(std::fabs(record.circled - wantedCircle) < 1e-6 || std::fabs(wantedCircle) > M_PI - 1e-6,
              which + "it goes round by " + number(record.circled / kRadiansPerDegree) + " degrees, not " +
              number(wantedCircle / kRadiansPerDegree));
    return record.eyes;
}

const CameraPose kHome = lookingFrom(-55, 17), kFront = lookingFrom(0, 12);
const CameraPose kSide = lookingFrom(-90, 12), kTop = lookingFrom(-90, 89);
const CameraPose kViews[] = {kHome, kFront, kSide, kTop};
const double kHalfGlideSeconds = CameraGlide::kDurationSeconds / 2;

void testGlideTiming() {
    test("camera: a glide takes half a second, starts and stops gently and is half way in the middle");
    CHECK(CameraGlide::kDurationSeconds == 0.5);
    const CameraGlide glide(kFront, kSide, kAppLimits);
    const CameraPose halfWay = glide.at(kHalfGlideSeconds);
    CHECK_NEAR(azimuthOf(halfWay) / kRadiansPerDegree, -45, 1e-9);
    CHECK_NEAR(shorterTurn(135 * kRadiansPerDegree, halfWay.headingRadians), 0, 1e-9);
    CHECK_NEAR(halfWay.pitchRadians / kRadiansPerDegree, -12, 1e-9);
    CHECK(std::fabs(azimuthOf(glide.at(0.05))) < 4 * kRadiansPerDegree &&
          std::fabs(azimuthOf(glide.at(0.45))) > 86 * kRadiansPerDegree);
}

void testGlidesBetweenViews() {
    test("camera: from each view to each other one, a metre away from the arm "
         "and with it in the middle of the picture");
    for (const CameraPose& from : kViews) {
        for (const CameraPose& to : kViews) {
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
}

void testShorterWayAcrossBack() {
    test("camera: the shorter way is the one across the back as well");
    const CameraPose from = lookingFrom(170, 20), to = lookingFrom(-150, 20);
    const CameraGlide glide(from, to, kAppLimits);
    CHECK_NEAR(shorterTurn(azimuthOf(glide.at(kHalfGlideSeconds)), -170 * kRadiansPerDegree), 0, 1e-9);
    eyesAlongCheckedGlide(from, to);
    CameraPose dizzy = kHome;
    dizzy.headingRadians += 6 * M_PI;
    eyesAlongCheckedGlide(dizzy, kFront);
    const CameraPose halfWay = CameraGlide(dizzy, kFront, kAppLimits).at(kHalfGlideSeconds);
    CHECK_NEAR(halfWay.headingRadians - dizzy.headingRadians,
               shorterTurn(kHome.headingRadians, kFront.headingRadians) / 2, 1e-9);
}

void testGlidesToTopDoNotSpin() {
    test("camera: to Top and back the picture turns as far as it has to, and does not spin");
    for (double azimuth = -180; azimuth < 180; azimuth += 15) {
        const CameraPose level = lookingFrom(azimuth, 12);
        for (const auto& [from, to] : {std::pair{level, kTop}, std::pair{kTop, level}}) {
            eyesAlongCheckedGlide(from, to);
            const CameraGlide glide(from, to, kAppLimits);
            for (int i = 1; i <= 100; ++i) {
                const double fastest = 1.5 * std::fabs(shorterTurn(from.headingRadians, to.headingRadians)) / 100;
                CHECK(std::fabs(shorterTurn(glide.at((i - 1) * 0.005).headingRadians,
                                            glide.at(i * 0.005).headingRadians)) < 1.001 * fastest + 1e-9);
            }
        }
    }
}

CameraPose anywhereFree(Random& random) {
    while (true) {
        CameraPose pose{kAppLimits.armCentre + random.direction() * random.between(0.02, 2.5),
                        random.between(-7, 7), random.between(-89, 89) * kRadiansPerDegree};
        pose.eye.z = std::max(pose.eye.z, -0.02);
        const bool overTable = std::fabs(pose.eye.x - 0.09) < 0.27 && std::fabs(pose.eye.y) < 0.21;
        const bool inFoot = pose.eye.x > -0.05 && pose.eye.x < 0.12 && std::fabs(pose.eye.y) < 0.08 &&
                            pose.eye.z < 0.13;
        if (!inFoot && (!overTable || pose.eye.z > kAppLimits.lowestEyeMetres)) return pose;
    }
}

void testGlidesFromAnywhereToView(Random& random) {
    test("camera: from anywhere to a view: never under the table, clear of the arm, "
         "the shorter way and without a jump");
    for (int i = 0; i < 4000; ++i) eyesAlongCheckedGlide(anywhereFree(random), kViews[i % 4]);
}

void testGlidesToAnywhere(Random& random) {
    test("camera: and to anywhere, as Home can be when it is a --camera");
    for (int i = 0; i < 2000; ++i) {
        eyesAlongCheckedGlide(i % 2 ? anywhereFree(random) : kViews[i / 2 % 4], anywhereFree(random));
    }
}

void testViewChosenOnTheWay(Random& random) {
    test("camera: another view chosen on the way goes there from the spot the camera is at");
    for (int i = 0; i < 2000; ++i) {
        const CameraGlide path(i % 2 ? anywhereFree(random) : kViews[i / 2 % 4], kViews[(i / 8 + 1) % 4], kAppLimits);
        const CameraPose spot = path.at(random.between(0, CameraGlide::kDurationSeconds));
        eyesAlongCheckedGlide(spot, kViews[i % 4]);
    }
}

void testGlidesFromCentre() {
    test("camera: from exactly over, under and at the point it circles round, and from close beside it");
    for (const Vec3 off : {Vec3{0, 0, 1}, Vec3{0, 0, 0.3}, Vec3{0, 0, -0.09}, Vec3{0, 0, 0},
                           Vec3{1e-9, 0, 0.5}, Vec3{0, 1e-4, 0.7}, Vec3{0.03, 0, 0.02}}) {
        for (const CameraPose& to : kViews) {
            eyesAlongCheckedGlide({kAppLimits.armCentre + off, 1.0, -0.4}, to);
            eyesAlongCheckedGlide(to, {kAppLimits.armCentre + off, 1.0, -0.4});
        }
    }
}

void testShortMoveIsStraight() {
    test("camera: a step of a few centimetres is taken straight, also beside the arm");
    const CameraPose from{{0.25, 0.1, 0.2}, 0.3, -0.2}, to{{0.27, 0.12, 0.21}, 0.5, -0.1};
    eyesAlongCheckedGlide(from, to);
    CHECK_VEC(CameraGlide(from, to, kAppLimits).at(kHalfGlideSeconds).eye, (Vec3{0.26, 0.11, 0.205}), 1e-9);
}

std::vector<double> anyJoints(const Robot& robot, bool onlyAtLimits, Random& random) {
    std::vector<double> joints;
    for (const Joint& joint : robot.joints) {
        if (onlyAtLimits) {
            joints.push_back(random.next() < 0.5 ? joint.lower : joint.upper);
        } else {
            joints.push_back(random.between(joint.lower, joint.upper));
        }
    }
    return joints;
}

double reachOverTable(const Robot& robot, const std::map<std::string, Mesh>& meshes,
                      const std::vector<Mat4>& linkPoses) {
    double reach = 0;
    for (size_t link = 0; link < robot.links.size(); ++link) {
        for (const Visual& visual : robot.links[link].visuals) {
            const Mesh& mesh = meshes.at(visual.meshPath);
            const Mat4 worldFromMesh = linkPoses[link] * visual.linkFromMesh;
            for (int i = 0; i < 8; ++i) {
                const Vec3 corner = transformPoint(worldFromMesh, boxCorner(mesh.low, mesh.high, i));
                if (corner.z > -0.03) reach = std::max(reach, length(corner - kAppLimits.armCentre));
            }
        }
    }
    return reach;
}

void checkReachOfArm(const Robot& robot, const std::map<std::string, Mesh>& meshes, Random& random) {
    double reach = 0;
    for (int i = 0; i < 20000; ++i) {
        const std::vector<double> joints = anyJoints(robot, i % 3 == 0, random);
        reach = std::max(reach, reachOverTable(robot, meshes, forwardKinematics(robot, joints)));
    }
    CHECK_MSG(reach > 0.3 && reach < kAppLimits.clearRadiusMetres - 0.05, "it reaches " + number(reach) + " m");
}

struct PointsOfMeshes {
    explicit PointsOfMeshes(const std::map<std::string, Mesh>& meshes) {
        for (const auto& [path, mesh] : meshes) {
            outlines[path] = outermostPoints(mesh, 160);
            surfaces[path] = thinnedSurfacePoints(mesh, 0.004);
        }
    }

    std::map<std::string, std::vector<Vec3>> outlines, surfaces;
};

struct StandingArm {
    StandingArm(const Robot& robot, const PointsOfMeshes& points, const std::vector<double>& joints) {
        const std::vector<Mat4> linkPoses = forwardKinematics(robot, joints);
        for (size_t link = 0; link < robot.links.size(); ++link) {
            const bool isBase = static_cast<int>(link) == robot.root;
            for (const Visual& visual : robot.links[link].visuals) {
                const Mat4 worldFromMesh = linkPoses[link] * visual.linkFromMesh;
                for (const Vec3& point : points.outlines.at(visual.meshPath)) {
                    outline.push_back(transformPoint(worldFromMesh, point));
                    outlineCloud.add(outline.back());
                    if (!isBase) lowestOfMovingLinks = std::min(lowestOfMovingLinks, outline.back().z);
                }
                for (const Vec3& point : points.surfaces.at(visual.meshPath)) {
                    surface.add(transformPoint(worldFromMesh, point));
                }
            }
        }
    }

    std::vector<Vec3> outline;
    Cloud outlineCloud, surface;
    double lowestOfMovingLinks = 9;
};

std::vector<double> foldedStretchedOrAny(int pose, const Robot& robot, Random& random) {
    const double foldedDegrees[] = {0, -108, 88, 72, 15, -4}, stretchedDegrees[] = {0, 0, 0, 0, 0, 20};
    std::vector<double> joints(robot.joints.size());
    for (int k = 0; k < 6; ++k) {
        const int joint = robot.findJoint(kStreamJoints[k]);
        const double low = robot.joints[joint].lower, high = robot.joints[joint].upper;
        if (pose > 1) {
            joints[joint] = random.between(low, high);
        } else {
            const double degrees = pose == 0 ? foldedDegrees[k] : stretchedDegrees[k];
            joints[joint] = std::clamp(degrees * kRadiansPerDegree, low, high);
        }
    }
    return joints;
}

CameraPose spotNear(const StandingArm& arm, bool isBehindArm, Random& random) {
    CameraPose spot{kAppLimits.armCentre + random.direction() * random.between(0.05, 0.58),
                    random.between(-7, 7), random.between(-89, 89) * kRadiansPerDegree};
    if (isBehindArm) {
        spot.eye = arm.outline[static_cast<size_t>(random.next() * arm.outline.size())] +
                   random.direction() * random.between(0.02, 0.1);
    }
    return spot;
}

bool isArmOnStraightWayOut(const StandingArm& arm, Vec3 eye) {
    const Vec3 out = eye - kAppLimits.armCentre;
    double nearest = 9;
    for (double away = length(out); away < kAppLimits.clearRadiusMetres; away += 0.01) {
        nearest = std::min(nearest, arm.surface.distanceUpToOneCell(kAppLimits.armCentre + normalize(out) * away));
    }
    return nearest <= 0.005;
}

void checkGlidePasses(const StandingArm& arm, const CameraPose& from, const CameraPose& to, Vec3 spotNearArm) {
    const double spotToOutline = arm.outlineCloud.distanceUpToOneCell(spotNearArm);
    const double spotToSurface = arm.surface.distanceUpToOneCell(spotNearArm);
    double toOutline = 9, toSurface = 9;
    for (const Vec3& eye : eyesAlongCheckedGlide(from, to, arm.outline)) {
        toOutline = std::min(toOutline, arm.outlineCloud.distanceUpToOneCell(eye));
        toSurface = std::min(toSurface, arm.surface.distanceUpToOneCell(eye));
    }
    const std::string which = "from " + words(from) + " to " + words(to) + ": ";
    CHECK_MSG(toOutline > std::min(0.02, 0.989 * spotToOutline),
              which + "it passes the points it was given at " + number(toOutline) + " m, and " +
                  number(spotToOutline) + " where it starts or ends");
    if (spotToSurface >= 0.03) {
        CHECK_MSG(toSurface >= 0.02,
                  which + "it passes the arm at " + number(toSurface) + " m, and is " +
                      number(spotToSurface) + " away where it starts or ends");
    }
}

bool wouldHitArmUnawares(const StandingArm& arm, const CameraPose& from, const CameraPose& to) {
    const CameraGlide unaware(from, to, kAppLimits);
    double nearest = 9;
    for (int i = 0; i <= 100; ++i) {
        const Vec3 eye = unaware.at(i * CameraGlide::kDurationSeconds / 100).eye;
        nearest = std::min(nearest, arm.surface.distanceUpToOneCell(eye));
    }
    return nearest < 0.01;
}

int checkGlidesPast(const StandingArm& arm, Random& random) {
    int inTheWay = 0;
    for (int spots = 0, tries = 0; spots < 80 && tries < 200000; ++tries) {
        const bool isBehindArm = spots % 4 != 0;
        const CameraPose spot = spotNear(arm, isBehindArm, random);
        if (spot.eye.z < kAppLimits.lowestEyeMetres || arm.surface.distanceUpToOneCell(spot.eye) < 0.02) continue;
        if (isBehindArm && !isArmOnStraightWayOut(arm, spot.eye)) continue;
        const CameraPose& view = kViews[spots / 4 % 4];
        ++spots;
        for (const auto& [from, to] : {std::pair(spot, view), std::pair(view, spot)}) {
            checkGlidePasses(arm, from, to, spot.eye);
            if (wouldHitArmUnawares(arm, from, to)) ++inTheWay;
        }
    }
    return inTheWay;
}

void testCameraAroundRealArm(Random& random) {
    test("camera: the arm reaches nowhere so far that a circling camera could meet it");
    const Robot robot = realArm();
    const std::map<std::string, Mesh> meshes = loadMeshesOf(robot);
    checkReachOfArm(robot, meshes, random);

    test("camera: from beside the arm and back it goes clear of the arm as it stands");
    const PointsOfMeshes points(meshes);
    int inTheWay = 0;
    for (int pose = 0; pose < 6;) {
        const StandingArm arm(robot, points, foldedStretchedOrAny(pose, robot, random));
        if (arm.lowestOfMovingLinks < 0) continue;
        ++pose;
        inTheWay += checkGlidesPast(arm, random);
    }
    CHECK_MSG(inTheWay > 500, "the arm is in the way only " + number(inTheWay) + " times, so this tested little");
}

void testCamera() {
    testGlideTiming();
    testGlidesBetweenViews();
    testShorterWayAcrossBack();
    testGlidesToTopDoNotSpin();

    Random random(11);
    testGlidesFromAnywhereToView(random);
    testGlidesToAnywhere(random);
    testViewChosenOnTheWay(random);
    testGlidesFromCentre();
    testShortMoveIsStraight();
    testCameraAroundRealArm(random);
}

struct UdpLink {
    UdpLink(UdpReceiver& toReceiver, int port) : receiver(toReceiver), sender(socket(AF_INET, SOCK_DGRAM, 0)) {
        to.sin_family = AF_INET;
        to.sin_port = htons(static_cast<uint16_t>(port));
        to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }
    ~UdpLink() { close(sender); }

    void send(const std::string& text) const {
        sendto(sender, text.data(), text.size(), 0, reinterpret_cast<const sockaddr*>(&to), sizeof to);
    }
    int drainFor(int samples, int bad) {
        const long long wantedMalformed = receiver.malformed + bad;
        int count = 0;
        waitUntil([&]() {
            count += receiver.drain(latest);
            return count >= samples && receiver.malformed >= wantedMalformed;
        }, 0.25);
        return count;
    }

    UdpReceiver& receiver;
    Sample latest;
    const int sender;
    sockaddr_in to{};
};

void testUnopenedUdp() {
    test("udp: a receiver that was never opened has nothing to give");
    UdpReceiver unopened;
    Sample sample;
    sample.seq = 77;
    CHECK(unopened.drain(sample) == 0);
    CHECK(sample.seq == 77 && unopened.received == 0 && unopened.lost == 0 && unopened.malformed == 0);
}

int testListeningOnFreePort(UdpReceiver& receiver) {
    test("udp: listens on a free port, and a second listener on it is refused");
    int port = 0;
    std::string error;
    for (int candidate = 47000 + getpid() % 1000; candidate < 47000 + getpid() % 1000 + 50 && !port; ++candidate) {
        if (receiver.open(candidate, error)) port = candidate;
    }
    CHECK_MSG(port != 0, "no free port found: " + error);
    if (port) {
        UdpReceiver second;
        std::string why;
        CHECK(!second.open(port, why));
        CHECK_MSG(why.find(std::to_string(port)) != std::string::npos, "the reason does not name the port: " + why);
        Sample sample;
        CHECK(second.drain(sample) == 0);
    }
    return port;
}

void testNothingWaiting(UdpLink& link) {
    test("udp: nothing waiting comes back at once");
    const auto start = std::chrono::steady_clock::now();
    Sample untouched;
    untouched.seq = 5;
    for (int i = 0; i < 1000; ++i) CHECK(link.receiver.drain(untouched) == 0);
    CHECK(secondsSince(start) < 0.5);
    CHECK(untouched.seq == 5);
}

void testFieldsOfSample(UdpLink& link) {
    test("udp: a sample is read field by field");
    link.send("0 1765000000.250000 0.10000 -0.20000 0.30000 -0.40000 0.50000 0.75000");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.latest.seq == 0);
    CHECK_NEAR(link.latest.sentAtUnixSeconds, 1765000000.25, 1e-6);
    const double expected[6] = {0.1, -0.2, 0.3, -0.4, 0.5, 0.75};
    for (int k = 0; k < 6; ++k) CHECK_NEAR(link.latest.measured[k], expected[k], 1e-12);
    CHECK(link.receiver.received == 1 && link.receiver.lost == 0 && link.receiver.malformed == 0);
}

void testSessionOfSample(UdpLink& link) {
    test("udp: a sample says which session it is of, and one without says none");
    link.send("7 1.5 1 1 1 1 1 1 4611686018427387905");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.latest.session == 4611686018427387905);
    link.send("8 1.5 1 1 1 1 1 1");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.latest.session == 0);
}

void testNewestSampleIsKept(UdpLink& link) {
    test("udp: several at once are counted, and the newest is the one kept");
    link.send("1 1.5 1 1 1 1 1 1");
    link.send("2 2.5 2 2 2 2 2 2");
    link.send("3 3.5 3 3 3 3 3 0.3");
    CHECK(link.drainFor(3, 0) == 3);
    CHECK(link.latest.seq == 3 && link.latest.sentAtUnixSeconds == 3.5 && link.latest.measured[0] == 3 &&
          link.latest.measured[5] == 0.3);
    CHECK(link.receiver.received == 4 && link.receiver.lost == 0);
}

void testLostSamples(UdpLink& link) {
    test("udp: a jump in the numbering is counted as that many lost");
    link.send("6 6.5 0 0 0 0 0 0");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.receiver.lost == 2);
    link.send("7 7.5 0 0 0 0 0 0");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.receiver.lost == 2 && link.receiver.received == 6);
    link.send("107 8.5 0 0 0 0 0 0");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.receiver.lost == 2 + 99);
}

void testNewSender(UdpLink& link) {
    test("udp: numbering that starts again lower is a new sender, not a loss");
    link.send("0 9.5 0 0 0 0 0 0.9");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.receiver.lost == 101);
    CHECK(link.latest.seq == 0 && link.latest.measured[5] == 0.9);
    link.send("1 9.6 0 0 0 0 0 0");
    link.send("3 9.7 0 0 0 0 0 0");
    CHECK(link.drainFor(2, 0) == 2);
    CHECK(link.receiver.lost == 102);
    link.send("3 9.8 0 0 0 0 0 0");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.receiver.lost == 102);
}

void testUnreadableDatagrams(UdpLink& link) {
    test("udp: datagrams that cannot be read are counted and change nothing else");
    const long long received = link.receiver.received, lost = link.receiver.lost;
    link.send("4 10.5 0.1 0.2 0.3 0.4 0.5 0.6");
    CHECK(link.drainFor(1, 0) == 1);
    const Sample good = link.latest;
    link.send("hello, simulator");
    link.send("");
    link.send("5 10.6 0.1 0.2 0.3 0.4 0.5");
    link.send("five 10.6 0.1 0.2 0.3 0.4 0.5 0.6");
    link.send("5 10.6 0.1 0.2 0.3 zero 0.5 0.6");
    CHECK(link.drainFor(0, 5) == 0);
    CHECK(link.receiver.malformed == 5);
    CHECK(link.receiver.received == received + 1 && link.receiver.lost == lost);
    CHECK(link.latest.seq == good.seq && link.latest.sentAtUnixSeconds == good.sentAtUnixSeconds &&
          link.latest.measured[3] == good.measured[3]);
    link.send("5 10.7 0 0 0 0 0 0");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.receiver.lost == lost);
}

void testOtherWaysOfWritingSamples(UdpLink& link) {
    test("udp: a recording's line, with its ninth field, is a sample too; so are other ways of writing numbers");
    const long long malformed = link.receiver.malformed;
    link.send("6 10.8 0.1 0.2 0.3 0.4 0.5 0.6 1.234");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.latest.seq == 6 && link.latest.measured[5] == 0.6);
    link.send("7\t1.0e1   -1e-3 +2.5 .5 -0 3 1\n");
    CHECK(link.drainFor(1, 0) == 1);
    CHECK(link.latest.seq == 7 && link.latest.sentAtUnixSeconds == 10 && link.latest.measured[0] == -0.001 &&
          link.latest.measured[1] == 2.5 && link.latest.measured[2] == 0.5);
    CHECK(link.receiver.malformed == malformed);
}

void testBurst(UdpLink& link) {
    test("udp: a burst of five hundred arrives whole and in order");
    const long long received = link.receiver.received, lost = link.receiver.lost;
    for (int i = 0; i < 500; ++i) {
        char text[128];
        std::snprintf(text, sizeof text, "%d %.6f %.5f 0 0 0 0 0", 8 + i, 20.0 + i, i * 0.001);
        link.send(text);
    }
    CHECK(link.drainFor(500, 0) == 500);
    CHECK(link.receiver.received == received + 500 && link.receiver.lost == lost);
    CHECK(link.latest.seq == 507);
    CHECK_NEAR(link.latest.measured[0], 0.499, 1e-12);
}

void testUdp() {
    testUnopenedUdp();
    UdpReceiver receiver;
    const int port = testListeningOnFreePort(receiver);
    if (!port) return;

    UdpLink link(receiver, port);
    testNothingWaiting(link);
    testFieldsOfSample(link);
    testNewestSampleIsKept(link);
    testLostSamples(link);
    testNewSender(link);
    testUnreadableDatagrams(link);
    testOtherWaysOfWritingSamples(link);
    testBurst(link);
    testSessionOfSample(link);
}

uint32_t bigEndian(const std::string& bytes, size_t at) {
    uint32_t value = 0;
    for (size_t i = at; i < at + 4; ++i) value = (value << 8) | static_cast<unsigned char>(bytes[i]);
    return value;
}

uint32_t crc32Of(const std::string& bytes, size_t from, size_t size) {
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
        CHECK_MSG(bigEndian(png, at + 8 + size) == crc32Of(png, at + 4, 4 + size),
                  "the " + chunks.back().type + " chunk's checksum is wrong");
        at += 12 + size;
    }
    CHECK(sound && at == png.size());
    return chunks;
}

uint32_t adler32Of(const std::string& bytes) {
    uint32_t a = 1;
    uint32_t b = 0;
    for (unsigned char byte : bytes) {
        a = (a + byte) % 65521;
        b = (b + a) % 65521;
    }
    return (b << 16) | a;
}

unsigned littleEndian16(const std::string& bytes, size_t at) {
    return static_cast<unsigned char>(bytes[at]) | (static_cast<unsigned char>(bytes[at + 1]) << 8);
}

std::string rowsInStoredBlocks(const std::string& zlib, size_t expected) {
    CHECK(zlib.size() >= 6);
    if (zlib.size() < 6) return "";
    const unsigned first = static_cast<unsigned char>(zlib[0]), second = static_cast<unsigned char>(zlib[1]);
    const unsigned method = first & 0x0F, kDeflate = 8, presetDictionary = second & 0x20;
    CHECK(method == kDeflate);
    CHECK((first * 256 + second) % 31 == 0);
    CHECK(presetDictionary == 0);
    std::string rows;
    size_t at = 2;
    bool last = false;
    int blocks = 0;
    while (!last && at + 5 <= zlib.size()) {
        const unsigned flags = static_cast<unsigned char>(zlib[at]);
        const unsigned blockType = flags & 0x06, kStored = 0, unusedBits = flags & 0xF8;
        const unsigned size = littleEndian16(zlib, at + 1), inverse = littleEndian16(zlib, at + 3);
        CHECK(blockType == kStored);
        CHECK(unusedBits == 0);
        CHECK(inverse == (~size & 0xFFFF));
        last = flags & 1;
        if (at + 5 + size > zlib.size()) break;
        rows.append(zlib, at + 5, size);
        at += 5 + size;
        ++blocks;
    }
    CHECK(last);
    CHECK_MSG(rows.size() == expected,
              "the blocks hold " + std::to_string(rows.size()) + " bytes, not " + std::to_string(expected));
    CHECK(blocks == static_cast<int>((expected + 65534) / 65535));
    CHECK(at + 4 == zlib.size());
    if (at + 4 != zlib.size() || rows.size() != expected) return "";
    CHECK(bigEndian(zlib, at) == adler32Of(rows));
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
    const int bitsPerChannel = header[8], colorType = header[9], kRgb = 2;
    const int compression = header[10], filter = header[11], interlace = header[12];
    CHECK(bitsPerChannel == 8);
    CHECK(colorType == kRgb);
    CHECK(compression == 0 && filter == 0 && interlace == 0);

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

std::vector<unsigned char> patternedPicture(int width, int height) {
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
}

void testPng(const std::string& folder) {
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
        const std::vector<unsigned char> rgb = patternedPicture(size.width, size.height);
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
        const std::vector<unsigned char> rgb = patternedPicture(40, 30);
        CHECK(writePng(folder + "/a.png", 40, 30, rgb));
        CHECK(writePng(folder + "/b.png", 40, 30, rgb));
        CHECK(readFile(folder + "/a.png") == readFile(folder + "/b.png"));
        CHECK(writePng(folder + "/a.png", 3, 2, patternedPicture(3, 2)));
        CHECK(readBackPng(folder + "/a.png", 3, 2) == patternedPicture(3, 2));
    }

    test("png: a file that cannot be written is reported");
    CHECK(!writePng(folder + "/no/such/folder/picture.png", 3, 2, patternedPicture(3, 2)));
    CHECK(!writePng(folder, 3, 2, patternedPicture(3, 2)));
}

double volumeOf(const Mesh& mesh) {
    double six = 0;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        const Triangle corners = triangleAt(mesh, t);
        six += dot(corners[0], cross(corners[1], corners[2]));
    }
    return six / 6;
}

struct Extent {
    Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
};

Extent extentOf(const Mesh& mesh) {
    Extent extent;
    for (const Vec3& corner : allCorners(mesh)) {
        extent.low = minPerAxis(extent.low, corner);
        extent.high = maxPerAxis(extent.high, corner);
    }
    return extent;
}

Vec3 windingNormal(const Triangle& t) { return cross(t[1] - t[0], t[2] - t[0]); }

void testSlab() {
    test("shapes: the platform is a slab with its top at z = 0");
    const double width = 0.52, depth = 0.40, height = 0.03, corner = 0.03, bevel = 0.003;
    const Mesh slab = makeSlab({width, depth, height, corner, bevel});
    CHECK(slab.triangleCount() == 4 * 17 * 6);
    CHECK_VEC(slab.low, Vec3({-width / 2, -depth / 2, -height}), 0);
    CHECK_VEC(slab.high, Vec3({width / 2, depth / 2, 0}), 0);
    const Extent extent = extentOf(slab);
    CHECK_VEC(extent.low, slab.low, 1e-7);
    CHECK_VEC(extent.high, slab.high, 1e-7);
    bool haveUnitNormals = true, topFacesUp = true;
    for (size_t corner = 0; corner < cornerCount(slab); ++corner) {
        haveUnitNormals = haveUnitNormals && std::fabs(length(cornerNormal(slab, corner)) - 1) < 1e-6;
    }
    int inwards = 0;
    for (size_t t = 0; t < slab.triangleCount(); ++t) {
        const Triangle corners = triangleAt(slab, t);
        const Vec3 normals[3] = {cornerNormal(slab, t * 3), cornerNormal(slab, t * 3 + 1),
                                 cornerNormal(slab, t * 3 + 2)};
        const bool isOnTop = corners[0].z == 0 && corners[1].z == 0 && corners[2].z == 0;
        if (isOnTop) topFacesUp = topFacesUp && normals[0].z > 0.99;
        const Vec3 winding = windingNormal(corners);
        if (length(winding) > 1e-12 && dot(winding, normals[0] + normals[1] + normals[2]) <= 0) ++inwards;
    }
    CHECK(haveUnitNormals);
    CHECK(topFacesUp);
    CHECK_MSG(inwards == 0, std::to_string(inwards) + " triangles face inwards");
    const double volumeWithRoundCorners = (width * depth - (4 - M_PI) * corner * corner) * height;
    CHECK(volumeOf(slab) > 0.99 * volumeWithRoundCorners && volumeOf(slab) < volumeWithRoundCorners);
}

void testSphere() {
    test("shapes: the ball that marks the gripper's target");
    for (double radius : {0.011, 1.0, 2.5}) {
        const Mesh ball = makeSphere(radius);
        CHECK(ball.triangleCount() == 16 * 32 * 2);
        CHECK_VEC(ball.low, Vec3({-radius, -radius, -radius}), 0);
        CHECK_VEC(ball.high, Vec3({radius, radius, radius}), 0);
        bool onSurface = true, outward = true;
        for (size_t c = 0; c < cornerCount(ball); ++c) {
            const Vec3 p = cornerPosition(ball, c), n = cornerNormal(ball, c);
            onSurface = onSurface && std::fabs(length(p) - radius) < 1e-6 * radius;
            outward = outward && std::fabs(length(n) - 1) < 1e-6 && length(n - p * (1 / radius)) < 1e-6;
        }
        CHECK(onSurface);
        CHECK(outward);
        int inwards = 0;
        for (size_t t = 0; t < ball.triangleCount(); ++t) {
            const Triangle corners = triangleAt(ball, t);
            const Vec3 winding = windingNormal(corners), outwards = corners[0] + corners[1] + corners[2];
            if (length(winding) > 1e-9 * radius * radius && dot(winding, outwards) <= 0) ++inwards;
        }
        CHECK_MSG(inwards == 0, std::to_string(inwards) + " triangles face inwards");
        const double whole = 4.0 / 3 * M_PI * radius * radius * radius;
        CHECK(volumeOf(ball) > 0.97 * whole && volumeOf(ball) < whole);
    }
}

long openEdgesOf(const Mesh& mesh) {
    using Point = std::array<float, 3>;
    const auto pointOf = [](Vec3 p) {
        return Point{static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
    };
    std::map<std::array<Point, 2>, int> forwardMinusBackward;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        const Triangle corners = triangleAt(mesh, t);
        for (int k = 0; k < 3; ++k) {
            const Point from = pointOf(corners[k]), to = pointOf(corners[(k + 1) % 3]);
            ++forwardMinusBackward[{from, to}];
            --forwardMinusBackward[{to, from}];
        }
    }
    return std::count_if(forwardMinusBackward.begin(), forwardMinusBackward.end(),
                         [](const auto& edge) { return edge.second != 0; });
}

int trianglesInOpening(const Mesh& mesh, Vec3 size, double wall) {
    int inOpening = 0;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        const Triangle corners = triangleAt(mesh, t);
        const Vec3 middle = (corners[0] + corners[1] + corners[2]) * (1.0 / 3);
        const bool isAboveTheFloor = middle.z > -size.z / 2 + 1.01 * wall;
        inOpening += isAboveTheFloor && std::fabs(middle.x) < 0.3 * (size.x - 2 * wall) &&
                     std::fabs(middle.y) < 0.3 * (size.y - 2 * wall);
    }
    return inOpening;
}

void checkHollowMesh(const Mesh& mesh, Vec3 size, double wall, double shareOfBox) {
    CHECK_VEC(mesh.low, size * -0.5, 0);
    CHECK_VEC(mesh.high, size * 0.5, 0);
    const Extent extent = extentOf(mesh);
    CHECK_VEC(extent.low, mesh.low, 1e-6);
    CHECK_VEC(extent.high, mesh.high, 1e-6);
    int inwards = 0, notUnit = 0;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        const Vec3 winding = windingNormal(triangleAt(mesh, t));
        for (int k = 0; k < 3; ++k) {
            const Vec3 normal = cornerNormal(mesh, t * 3 + k);
            inwards += dot(winding, normal) <= 0;
            notUnit += std::fabs(length(normal) - 1) > 1e-6;
        }
    }
    CHECK_MSG(inwards == 0 && notUnit == 0, std::to_string(inwards) + " " + std::to_string(notUnit));
    CHECK(trianglesInOpening(mesh, size, wall) == 0);
    const auto open = openEdgesOf(mesh);
    CHECK_MSG(open == 0, std::to_string(open));
    const double hollow = (size.x - 2 * wall) * (size.y - 2 * wall) * (size.z - wall);
    const double solid = (size.x * size.y * size.z - hollow) * shareOfBox;
    CHECK_MSG(volumeOf(mesh) > 0.96 * solid && volumeOf(mesh) < solid, number(volumeOf(mesh) / solid));
}

void testCupAndBin() {
    test("shapes: a cup and a bin are closed, open at the top, as large as asked and as thick as their wall");
    for (const Vec3 size :
         {Vec3{0.07, 0.07, 0.07}, Vec3{0.12, 0.09, 0.05}, Vec3{0.01, 0.04, 0.02}, Vec3{1, 0.3, 0.6}}) {
        const double wall = 0.05 * std::min({size.x, size.y, size.z}), corner = 1.5 * wall;
        checkHollowMesh(makeCup(size, wall), size, wall, M_PI / 4);
        checkHollowMesh(makeBin(size, wall, corner), size, wall, 1);
    }
}

void testShapes() {
    testSlab();
    testSphere();
    testCupAndBin();
}

std::vector<std::string> shell(const std::string& script, const std::string& argument = "") {
    std::vector<std::string> command = {"/bin/sh", "-c", script};
    if (!argument.empty()) command.push_back(argument);
    return command;
}

bool waitForExit(ChildProcess& child, double seconds = 4) {
    return waitUntil([&]() { return !child.pollRunning(); }, seconds);
}

void testLightRigs() {
    using namespace studio;

    test("light: the simulator starts in the Studio light, with the lamps and the sky it always had");
    {
        const LightRig& rig = lightRigs()[0];
        CHECK(std::string(rig.name) == "Studio");
        CHECK(rig.softboxes.size() == 2);
        const Softbox &front = rig.softboxes[0], &back = rig.softboxes[1];
        CHECK_VEC(front.centre, (Vec3{0.883484512108, 0, 1.0775555539}), 1e-10);
        CHECK_VEC(front.halfAcross, (Vec3{0, 0.3, 0}), 1e-10);
        CHECK_VEC(front.halfUp, (Vec3{-0.183850666349, 0, 0.154269026325}), 1e-10);
        CHECK_VEC(front.radiance, (Vec3{36, 35.46, 34.38}), 1e-10);
        CHECK_VEC(back.centre, (Vec3{-1.13785590128, -0.326323505246, 1.10505836052}), 1e-10);
        CHECK_VEC(back.halfAcross, (Vec3{0.116468570296, -0.43466662183, 0}), 1e-10);
        CHECK_VEC(back.halfUp, (Vec3{0.356809991561, 0.0956069490901, 0.472806452164}), 1e-10);
        CHECK_VEC(back.radiance, (Vec3{5.13, 5.292, 5.4}), 1e-10);
        CHECK_VEC(domeRadiance(rig, {0, 0, 1}), (Vec3{0.3332, 0.3366, 0.34}), 1e-10);
        CHECK_VEC(domeRadiance(rig, {1, 0, 0}), (Vec3{0.1666, 0.1683, 0.17}), 1e-10);
        Vec3 places{}, powers{};
        for (const LightPoint& point : lightPoints(rig)) {
            places = places + point.position;
            powers = powers + point.power;
        }
        CHECK_VEC(places, (Vec3{40.4686206143, -0.677557888983, 195.095999806}), 1e-8);
        CHECK_VEC(powers, (Vec3{40.835876038, 41.1064232155, 41.1652734083}), 1e-8);
        CHECK_NEAR(shadowEdgeSpacingPerHeight(rig), 0.02625, 1e-12);
        CHECK(lightOnMiddle(rig).x == 1 && lightOnMiddle(rig).y == 1 && lightOnMiddle(rig).z == 1);
    }

    test("light: every preset is one that both styles can draw");
    {
        std::set<std::string> names;
        for (const LightRig& rig : lightRigs()) {
            const std::string name = rig.name;
            CHECK_MSG(names.insert(name).second, name + " is there twice");
            CHECK_MSG(&lightRigs()[lightRigNamed(name)] == &rig, name);
            CHECK_MSG(!rig.softboxes.empty() && rig.softboxes.size() <= kMostSoftboxes, name);
            CHECK_MSG(lightPoints(rig).size() == kLightPoints, name + " has " + number(lightPoints(rig).size()));
            for (const Softbox& box : rig.softboxes) {
                const double kReachOfStudiosShadowsPerHeight = 1.6;
                const double shadowPerHeight = std::hypot(box.centre.x, box.centre.y) / box.centre.z;
                CHECK_MSG(shadowPerHeight < kReachOfStudiosShadowsPerHeight, name + ": " + number(shadowPerHeight));
            }
        }
        CHECK(lightRigNamed("Candle") == -1);
    }
}

const std::string kFinishesByItself = "cat > /dev/null; sleep 0.4; echo finished > \"$0\"";

void testProgramThatIsNotThere(const std::string& folder) {
    test("process: a program that is not there cannot be started");
    std::string error;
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

void testPrintedLines() {
    test("process: what a program prints arrives line by line, in order");
    std::string error;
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

void testCarriageReturns() {
    test("process: a carriage return ends a line too, as a redrawn status line does");
    std::string error;
    ChildProcess child;
    CHECK(child.start(shell("printf '10 Hz\\r20 Hz\\r30 Hz\\n'"), error));
    CHECK(waitForExit(child));
    CHECK(child.takeLines() == std::vector<std::string>({"10 Hz", "20 Hz", "30 Hz"}));
}

void testManyLines() {
    test("process: two thousand lines arrive whole");
    std::string error;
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

void testExitCodes() {
    test("process: the exit code is the program's own, and a signal shows as 128 plus its number");
    std::string error;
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

void testEnvironment() {
    test("process: programs are started with Python's output unbuffered and the simulator's own environment");
    std::string error;
    setenv("UNIT_TEST_MARK", "passed on", 1);
    ChildProcess child;
    CHECK(child.start(shell("echo \"$PYTHONUNBUFFERED\"; echo \"$UNIT_TEST_MARK\"; echo \"$0\"", "the argument"),
                      error));
    CHECK(waitForExit(child));
    CHECK(child.takeLines() == std::vector<std::string>({"1", "passed on", "the argument"}));
}

void testInput() {
    test("process: send reaches the program's input, and closing the input tells it nothing more is coming");
    std::string error;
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

void testWritingToOneThatStoppedListening() {
    test("process: writing to a program that has stopped listening does no harm");
    std::string error;
    ChildProcess child;
    CHECK(child.start(shell("exec 0<&-; sleep 0.4; echo still here"), error));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    for (int i = 0; i < 20; ++i) child.send("anyone?\n");
    CHECK(child.pollRunning());
    CHECK(waitForExit(child));
    CHECK(child.lastLine() == "still here" && child.exitCode() == 0);
}

void testInterrupt() {
    test("process: interrupt is one Ctrl-C, which the program can catch and act on");
    std::string error;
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

void testStop() {
    test("process: stop ends a program at once if Ctrl-C is enough");
    std::string error;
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

void testStopByForce() {
    test("process: stop waits two seconds for a program that ignores Ctrl-C, then ends it by force");
    std::string error;
    ChildProcess child;
    CHECK(child.start(shell("trap '' INT; echo ready; exec sleep 30"), error));
    CHECK(waitUntil([&]() { return child.pollRunning() && child.lastLine() == "ready"; }, 3));
    const auto start = std::chrono::steady_clock::now();
    child.stop();
    const double took = secondsSince(start);
    CHECK_MSG(took >= 2.0 && took < 2.5, "took " + number(took) + " s");
    CHECK(!child.pollRunning());
    CHECK(child.exitCode() == 128 + SIGKILL);
}

void testStartingAnother(const std::string& folder) {
    test("process: starting another program stops the one before it");
    std::string error;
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

void testStoppedWhenGone(const std::string& folder) {
    test("process: an ordinary program is stopped when its ChildProcess goes away");
    std::string error;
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

void testLeftToFinishWhenGone(const std::string& folder) {
    test("process: a program that finishes itself is not stopped when its ChildProcess goes away, only told to finish");
    std::string error;
    const std::string marker = folder + "/finished-by-itself";
    const auto start = std::chrono::steady_clock::now();
    {
        ChildProcess child;
        CHECK(child.start(shell(kFinishesByItself, marker), error, OnStop::LetFinish));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        CHECK(child.pollRunning());
    }
    CHECK(secondsSince(start) < 0.4);
    CHECK(!std::filesystem::exists(marker));
    CHECK_MSG(waitUntil([&]() { return std::filesystem::exists(marker); }, 4),
              "it never finished: it was cut short");
}

void testFinishesAfterClosedInput(const std::string& folder) {
    test("process: closing the input of a program that finishes itself lets it finish in its own time");
    std::string error;
    const std::string marker = folder + "/finished-when-told";
    ChildProcess child;
    CHECK(child.start(shell(kFinishesByItself + "; echo back at rest", marker), error, OnStop::LetFinish));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    child.closeInput();
    CHECK(child.pollRunning());
    CHECK(waitForExit(child));
    CHECK(std::filesystem::exists(marker));
    CHECK(child.lastLine() == "back at rest" && child.exitCode() == 0);
}

void testStopLetsItFinish(const std::string& folder) {
    test("process: stop() does not cut short a program that finishes itself");
    std::string error;
    const std::string marker = folder + "/finished-despite-stop";
    ChildProcess child;
    CHECK(child.start(shell("trap '' INT; cat > /dev/null; sleep 2.5; echo finished > \"$0\"", marker), error,
                      OnStop::LetFinish));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    child.stop();
    CHECK_MSG(waitUntil([&]() { return std::filesystem::exists(marker); }, 4),
              "stop() ended it by force after two seconds; it never got to finish");
}

void testProcess(const std::string& folder) {
    testProgramThatIsNotThere(folder);
    testPrintedLines();
    testCarriageReturns();
    testManyLines();
    testExitCodes();
    testEnvironment();
    testInput();
    testWritingToOneThatStoppedListening();
    testInterrupt();
    testStop();
    testStopByForce();
    testStartingAnother(folder);
    testStoppedWhenGone(folder);
    testLeftToFinishWhenGone(folder);
    testFinishesAfterClosedInput(folder);
    testStopLetsItFinish(folder);
}

}

int main(int argc, char** argv) {
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, SIG_DFL);

    if (argc == 5 && std::string(argv[1]) == "--grab") {
        return runGrabTrials(std::atoi(argv[2]), std::atoi(argv[3]), std::atoi(argv[4]));
    }
    if (argc == 2 && std::string(argv[1]) == "--grab-reach") {
        printWhereGrabReaches();
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--timing-of-arms") {
        printTimesOfArmsAtWork();
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--timing") {
        printTimesOfDefaultWorlds();
        printTimeOfTouches();
        return 0;
    }

    const auto start = std::chrono::steady_clock::now();
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / ("so101-unit-tests-" + std::to_string(getpid()));
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);
    const std::string scratch = folder.string();

    const std::vector<std::pair<std::string, std::function<void()>>> suites = {
        {"math", [&] { testMath(); }},
        {"stl", [&] { testStl(scratch); }},
        {"normals", [&] { testNormals(scratch); }},
        {"normal store", [&] { testNormalStore(scratch); }},
        {"urdf", [&] { testUrdf(scratch); }},
        {"kinematics", [&] { testKinematics(scratch); }},
        {"ik", [&] { testIk(); }},
        {"self collision", [&] { testSelfCollision(scratch); }},
        {"simulated arm", [&] { testSimulatedArm(); }},
        {"joint map", [&] { testJointMap(scratch); }},
        {"arm model", [&] { testArmModel(scratch); }},
        {"camera", [&] { testCamera(); }},
        {"view camera", [&] { testViewCamera(); }},
        {"udp", [&] { testUdp(); }},
        {"png", [&] { testPng(scratch); }},
        {"shapes", [&] { testShapes(); }},
        {"light", [&] { testLightRigs(); }},
        {"process", [&] { testProcess(scratch); }},
        {"touching", [&] { testTouching(scratch); }},
        {"placement", [&] { testPlacement(scratch); }},
        {"scenes", [&] { testScenes(scratch); }},
        {"worlds", [&] { testWorlds(scratch); }},
        {"table", [&] { testTables(scratch); }},
        {"default worlds", [&] { testDefaultWorlds(); }},
        {"scene physics", [&] { testScenePhysics(scratch); }},
        {"loose", [&] { testLooseScenes(); }},
        {"arm jobs", [&] { testArmJobs(scratch); }},
        {"real arm trial", [&] { testRealArmTrials(scratch); }},
        {"tries", [&] { testTries(); }},
        {"grab", [&] { testGrab(); }},
        {"recorded", [&] { testRecordedWorlds(scratch); }},
        {"touches", [&] { testPartTouches(); }},
        {"cables", [&] { testCables(scratch); }},
        {"openable", [&] { testOpenableParts(scratch); }},
        {"control part", [&] { testControlParts(scratch); }},
        {"session", [&] { testSession(scratch); }},
        {"drawing", [&] { testDrawing(); }},
        {"pad", [&] { testPads(); }},
    };
    const std::vector<std::string> askedNames(argv + 1, argv + argc);
    if (askedNames == std::vector<std::string>{"--speed"}) testSpeedOfTouching();
    if (askedNames == std::vector<std::string>{"--speed-of-drawing"}) testSpeedOfDrawing();
    for (const auto& suite : suites) {
        const auto isAsked = [&](const std::string& word) { return contains(suite.first, word); };
        if (askedNames.empty() || std::any_of(askedNames.begin(), askedNames.end(), isAsked)) suite.second();
    }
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
