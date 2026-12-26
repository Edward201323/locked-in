#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

const double kRadiansPerDegree = M_PI / 180;

struct Vec3 {
    double x = 0, y = 0, z = 0;
};

inline double& alongAxis(Vec3& of, int axis) { return axis == 0 ? of.x : axis == 1 ? of.y : of.z; }
inline double alongAxis(const Vec3& of, int axis) { return axis == 0 ? of.x : axis == 1 ? of.y : of.z; }

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalize(Vec3 a) {
    double l = length(a);
    return l > 0 ? a * (1 / l) : a;
}
inline Vec3 minPerAxis(Vec3 a, Vec3 b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline Vec3 maxPerAxis(Vec3 a, Vec3 b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }

struct Mat4 {
    double m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    double& at(int row, int column) { return m[column * 4 + row]; }
    double at(int row, int column) const { return m[column * 4 + row]; }
};

inline Mat4 operator*(const Mat4& a, const Mat4& b) {
    Mat4 out;
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            double sum = 0;
            for (int k = 0; k < 4; ++k) sum += a.at(row, k) * b.at(k, column);
            out.at(row, column) = sum;
        }
    }
    return out;
}

inline Vec3 transformPoint(const Mat4& m, Vec3 p) {
    return {
        m.at(0, 0) * p.x + m.at(0, 1) * p.y + m.at(0, 2) * p.z + m.at(0, 3),
        m.at(1, 0) * p.x + m.at(1, 1) * p.y + m.at(1, 2) * p.z + m.at(1, 3),
        m.at(2, 0) * p.x + m.at(2, 1) * p.y + m.at(2, 2) * p.z + m.at(2, 3),
    };
}

inline Mat4 translation(Vec3 t) {
    Mat4 out;
    out.at(0, 3) = t.x;
    out.at(1, 3) = t.y;
    out.at(2, 3) = t.z;
    return out;
}

inline Mat4 scaling(Vec3 s) {
    Mat4 out;
    out.at(0, 0) = s.x;
    out.at(1, 1) = s.y;
    out.at(2, 2) = s.z;
    return out;
}

inline Mat4 rotationAboutAxis(Vec3 axis, double angle) {
    Vec3 a = normalize(axis);
    double c = std::cos(angle), s = std::sin(angle), t = 1 - c;
    Mat4 out;
    out.at(0, 0) = t * a.x * a.x + c;
    out.at(0, 1) = t * a.x * a.y - s * a.z;
    out.at(0, 2) = t * a.x * a.z + s * a.y;
    out.at(1, 0) = t * a.x * a.y + s * a.z;
    out.at(1, 1) = t * a.y * a.y + c;
    out.at(1, 2) = t * a.y * a.z - s * a.x;
    out.at(2, 0) = t * a.x * a.z - s * a.y;
    out.at(2, 1) = t * a.y * a.z + s * a.x;
    out.at(2, 2) = t * a.z * a.z + c;
    return out;
}

inline Mat4 rotationFromRpy(double roll, double pitch, double yaw) {
    return rotationAboutAxis({0, 0, 1}, yaw) * rotationAboutAxis({0, 1, 0}, pitch) *
           rotationAboutAxis({1, 0, 0}, roll);
}

inline Mat4 perspective(double verticalFovRadians, double aspect, double near, double far) {
    double f = 1 / std::tan(verticalFovRadians / 2);
    Mat4 out;
    out.at(0, 0) = f / aspect;
    out.at(1, 1) = f;
    out.at(2, 2) = (far + near) / (near - far);
    out.at(2, 3) = 2 * far * near / (near - far);
    out.at(3, 2) = -1;
    out.at(3, 3) = 0;
    return out;
}

inline Mat4 lookAt(Vec3 eye, Vec3 target, Vec3 up) {
    Vec3 forward = normalize(target - eye);
    Vec3 side = normalize(cross(forward, up));
    Vec3 above = cross(side, forward);
    Mat4 out;
    out.at(0, 0) = side.x;
    out.at(0, 1) = side.y;
    out.at(0, 2) = side.z;
    out.at(1, 0) = above.x;
    out.at(1, 1) = above.y;
    out.at(1, 2) = above.z;
    out.at(2, 0) = -forward.x;
    out.at(2, 1) = -forward.y;
    out.at(2, 2) = -forward.z;
    out.at(0, 3) = -dot(side, eye);
    out.at(1, 3) = -dot(above, eye);
    out.at(2, 3) = dot(forward, eye);
    return out;
}

inline Mat4 inverse(const Mat4& m) {
    double rows[4][8];
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            rows[row][column] = m.at(row, column);
            rows[row][column + 4] = row == column;
        }
    }
    for (int column = 0; column < 4; ++column) {
        int pivot = column;
        for (int row = column + 1; row < 4; ++row) {
            if (std::fabs(rows[row][column]) > std::fabs(rows[pivot][column])) pivot = row;
        }
        std::swap(rows[column], rows[pivot]);
        const double scale = 1 / rows[column][column];
        for (double& value : rows[column]) value *= scale;
        for (int row = 0; row < 4; ++row) {
            if (row == column) continue;
            const double factor = rows[row][column];
            for (int k = 0; k < 8; ++k) rows[row][k] -= factor * rows[column][k];
        }
    }
    Mat4 out;
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) out.at(row, column) = rows[row][column + 4];
    }
    return out;
}
