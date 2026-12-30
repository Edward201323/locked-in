#include "rigid.h"

namespace physics {

Quat quatOf(const Mat3& m) {
    const double trace = m.x.x + m.y.y + m.z.z;
    Quat q;
    if (trace > 0) {
        q = {1 + trace, m.y.z - m.z.y, m.z.x - m.x.z, m.x.y - m.y.x};
    } else if (m.x.x >= m.y.y && m.x.x >= m.z.z) {
        q = {m.y.z - m.z.y, 1 + m.x.x - m.y.y - m.z.z, m.x.y + m.y.x, m.x.z + m.z.x};
    } else if (m.y.y >= m.z.z) {
        q = {m.z.x - m.x.z, m.x.y + m.y.x, 1 + m.y.y - m.x.x - m.z.z, m.y.z + m.z.y};
    } else {
        q = {m.x.y - m.y.x, m.x.z + m.z.x, m.y.z + m.z.y, 1 + m.z.z - m.x.x - m.y.y};
    }
    return normalized(q);
}

Vec3 rotationVectorBetween(Quat from, Quat to) {
    Quat way = to * inverseOf(from);
    if (way.w < 0) way = {-way.w, -way.x, -way.y, -way.z};
    const Vec3 axis{way.x, way.y, way.z};
    const double sine = length(axis);
    return sine > 1e-9 ? axis * (2 * std::atan2(sine, way.w) / sine) : axis * 2;
}

Pose between(const Pose& from, const Pose& to, double share) {
    if (share <= 0) return from;
    if (share >= 1) return to;
    return {from.position + (to.position - from.position) * share,
            normalized(turnAlong(rotationVectorBetween(from.turn, to.turn) * share) * from.turn)};
}

Mat4 matrixOf(const Pose& pose) {
    const Mat3 turn = mat3Of(pose.turn);
    const Vec3 columns[4] = {turn.x, turn.y, turn.z, pose.position};
    Mat4 out;
    for (int column = 0; column < 4; ++column) {
        out.at(0, column) = columns[column].x;
        out.at(1, column) = columns[column].y;
        out.at(2, column) = columns[column].z;
    }
    return out;
}

Pose poseOf(const Mat4& m) {
    const auto column = [&](int k) { return Vec3{m.at(0, k), m.at(1, k), m.at(2, k)}; };
    return {column(3), quatOf({column(0), column(1), column(2)})};
}

}
