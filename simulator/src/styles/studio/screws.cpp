#include "screws.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace studio {

namespace {

const double kPi = 3.14159265358979323846;

// Millimetres. Where a head rests on the bottom of its hole, and which way it looks.
struct Screw {
    Vec3 seat, out;
    double radius;
};

const double kHornScrew = 2.45, kCaseScrew = 1.75;

// The four screws of a servo's horn sit on a square with this half side.
const double kHornSquare = 4.95;

void addHorn(std::vector<Screw>& screws, Vec3 centre, Vec3 out) {
    const Vec3 a = std::fabs(out.x) > 0.5 ? Vec3{0, 1, 0} : Vec3{1, 0, 0}, b = cross(out, a);
    for (double u : {-kHornSquare, kHornSquare}) {
        for (double v : {-kHornSquare, kHornSquare}) screws.push_back({centre + a * u + b * v, out, kHornScrew});
    }
}

// Measured on the holes in the model's STL files. Those carry no names here, so the number of triangles tells which
// part it is; a changed file simply gets no screws.
std::vector<Screw> screwsOf(size_t triangles) {
    const Vec3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    std::vector<Screw> s;
    auto add = [&](double px, double py, double pz, Vec3 out) { s.push_back({{px, py, pz}, out, kCaseScrew}); };
    switch (triangles) {
    case 37540:  // base_motor_holder
        add(-20.6, 48.1, -4.5, x * -1), add(20.5, 48.1, -4.5, x);
        break;
    case 9430:  // base
        add(10.5, 64.2, 16.0, y), add(-10.5, 64.2, 16.0, y);
        break;
    case 22586:  // motor_holder_base
    case 21042:  // motor_holder_wrist
        add(-37.3, -47.45, -18.6, z * -1), add(-41.1, -47.45, 17.6, z);
        break;
    case 28270:  // moving_jaw
        addHorn(s, {0, 0, -22.65}, z * -1), addHorn(s, {0, 0, 20.85}, z);
        break;
    case 17672:  // rotation_pitch
        addHorn(s, {-12, 6.55, 0}, y * -1), addHorn(s, {-12, 50.05, 0}, y);
        add(-52.85, 71.6, -17.8, z * -1), add(-52.85, 67.8, 18.45, z);
        break;
    case 39516:  // under_arm
        addHorn(s, {64.85, -32.05, -21.88}, z * -1), addHorn(s, {64.85, -32.05, 21.72}, z);
        add(-37.25, -27.0, -18.7, z * -1), add(-41.05, -27.0, 17.7, z);
        break;
    case 26068:  // upper_arm
        addHorn(s, {65.08, 12.06, -21.66}, z * -1), addHorn(s, {65.08, 12.06, 21.56}, z);
        add(-57.7, 7.24, -18.5, z * -1), add(-37.2, 7.24, -18.5, z * -1);
        add(-57.65, 11.04, 17.6, z), add(-37.15, 11.04, 17.6, z);
        break;
    case 28796:  // wrist_roll_follower
        addHorn(s, {0.45, -0.25, 3.85}, z);
        add(-8.76, -18.4, 14.1, y * -1), add(-8.76, -18.4, 34.6, y * -1);
        add(-12.56, 18.1, 14.1, y), add(-12.56, 18.1, 34.6, y);
        break;
    case 53994:  // wrist_roll_pitch
        addHorn(s, {-21.25, 0, 28.0}, x * -1), addHorn(s, {21.25, 0, 28.0}, x);
        add(28.96, -10.25, -32.95, z * -1), add(28.96, 10.25, -32.95, z * -1);
        break;
    default:
        break;
    }
    return s;
}

}

IndexedMesh makeScrews(const Mesh& part) {
    // From the middle of the head outwards: how far, how high, both as a part of the radius, and how steep there.
    const double profile[][3] = {{0, 0.62, 0}, {0.45, 0.58, 0.15}, {0.75, 0.48, 0.45}, {0.93, 0.30, 0.90}, {1.0, 0.10, 1.45}, {1.0, 0, 1.57}};
    const int kRings = 6, kAround = 20;
    std::vector<float> vertices;
    std::vector<uint32_t> indices;
    int count = 0;
    for (const Screw& screw : screwsOf(part.triangleCount())) {
        const Vec3 side = std::fabs(screw.out.z) > 0.5 ? Vec3{1, 0, 0} : Vec3{0, 0, 1}, over = cross(screw.out, side);
        const double turned = 2.4 * count++;  // no two screws stop at the same angle
        const uint32_t first = static_cast<uint32_t>(vertices.size() / 9);
        for (const auto& ring : profile) {
            for (int i = 0; i < kAround; ++i) {
                const double angle = 2 * kPi * i / kAround;
                const Vec3 outward = side * std::cos(angle) + over * std::sin(angle);
                const Vec3 p = (screw.seat + (outward * ring[0] + screw.out * ring[1]) * screw.radius) * 0.001;
                const Vec3 n = outward * std::sin(ring[2]) + screw.out * std::cos(ring[2]);
                for (double value : {p.x, p.y, p.z, n.x, n.y, n.z, ring[0] * std::cos(angle - turned), ring[0] * std::sin(angle - turned), 1.0}) {
                    vertices.push_back(static_cast<float>(value));
                }
            }
        }
        for (uint32_t ring = 0; ring + 1 < kRings; ++ring) {
            for (uint32_t i = 0; i < kAround; ++i) {
                const uint32_t a = first + ring * kAround + i, b = first + ring * kAround + (i + 1) % kAround;
                indices.insert(indices.end(), {a, a + kAround, b + kAround, a, b + kAround, b});
            }
        }
    }
    return indices.empty() ? IndexedMesh() : uploadMesh(vertices, 9, indices);
}

}
