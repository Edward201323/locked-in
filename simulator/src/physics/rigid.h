#pragma once

#include "../math3d.h"

// Turns and poses. Lengths are in metres and z goes up, as in the scene.
namespace physics {

struct Mat3 {
    Vec3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};  // Its columns.
};

inline Vec3 operator*(const Mat3& m, Vec3 v) { return m.x * v.x + m.y * v.y + m.z * v.z; }
inline Mat3 operator*(const Mat3& a, const Mat3& b) { return {a * b.x, a * b.y, a * b.z}; }
inline Vec3 intoAxesOf(const Mat3& turn, Vec3 v) { return {dot(turn.x, v), dot(turn.y, v), dot(turn.z, v)}; }
inline Mat3 transposed(const Mat3& m) {
    return {{m.x.x, m.y.x, m.z.x}, {m.x.y, m.y.y, m.z.y}, {m.x.z, m.y.z, m.z.z}};
}
inline Mat3 scaledColumns(const Mat3& m, Vec3 s) { return {m.x * s.x, m.y * s.y, m.z * s.z}; }

struct Quat {
    double w = 1, x = 0, y = 0, z = 0;
};

inline Quat operator*(Quat a, Quat b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline Quat opposite(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }
inline Quat normalized(Quat q) {
    const double scale = 1 / std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w * scale, q.x * scale, q.y * scale, q.z * scale};
}
inline Mat3 mat3Of(Quat q) {
    return {{1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y + q.w * q.z), 2 * (q.x * q.z - q.w * q.y)},
            {2 * (q.x * q.y - q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z + q.w * q.x)},
            {2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)}};
}
Quat quatOf(const Mat3& turn);

// The way of a turn is its axis times its angle in radians.
inline Quat turnAlong(Vec3 way) {
    const double angle = length(way);
    const double scale = angle > 1e-6 ? std::sin(angle / 2) / angle : 0.5 - angle * angle / 48;
    return {std::cos(angle / 2), way.x * scale, way.y * scale, way.z * scale};
}
Vec3 wayBetween(Quat from, Quat to);

struct Pose {
    Vec3 position;
    Quat turn;
};

inline Pose operator*(const Pose& a, const Pose& b) {
    return {a.position + mat3Of(a.turn) * b.position, normalized(a.turn * b.turn)};
}
inline Pose opposite(const Pose& pose) {
    const Quat back = opposite(pose.turn);
    return {mat3Of(back) * (pose.position * -1), back};
}
Pose between(const Pose& from, const Pose& to, double share);

Mat4 matrixOf(const Pose& pose);
Pose poseOf(const Mat4& matrix);  // For one that only turns and moves.

}
