#include "mass.h"

namespace physics {

namespace {

Mat3 sum(const Mat3& a, const Mat3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }

// What a point of that mass there adds.
Mat3 inertiaOfPoint(double kg, Vec3 at) {
    const double square = dot(at, at);
    return {(Vec3{square, 0, 0} - at * at.x) * kg, (Vec3{0, square, 0} - at * at.y) * kg,
            (Vec3{0, 0, square} - at * at.z) * kg};
}

}

Mass together(const Mass& a, const Mass& b) {
    if (a.kg == 0) return b;
    Mass both;
    both.kg = a.kg + b.kg;
    both.centre = (a.centre * a.kg + b.centre * b.kg) * (1 / both.kg);
    both.inertia = sum(sum(a.inertia, inertiaOfPoint(a.kg, a.centre - both.centre)),
                       sum(b.inertia, inertiaOfPoint(b.kg, b.centre - both.centre)));
    return both;
}

Mass movedBy(const Mass& mass, const Pose& pose) {
    const Mat3 turn = mat3Of(pose.turn);
    return {mass.kg, pose.position + turn * mass.centre, turn * mass.inertia * transposed(turn)};
}

MainAxes mainAxesOf(const Mat3& inertia) {
    double m[3][3] = {{inertia.x.x, inertia.y.x, inertia.z.x},
                      {inertia.x.y, inertia.y.y, inertia.z.y},
                      {inertia.x.z, inertia.y.z, inertia.z.z}};
    double axes[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const double negligible = 1e-12 * (m[0][0] + m[1][1] + m[2][2]);
    bool isTurned = false;
    const int kMostRounds = 50;
    for (int round = 0; round < kMostRounds; ++round) {
        int p = 0, q = 1;
        if (std::fabs(m[0][2]) > std::fabs(m[p][q])) p = 0, q = 2;
        if (std::fabs(m[1][2]) > std::fabs(m[p][q])) p = 1, q = 2;
        if (std::fabs(m[p][q]) <= negligible) break;
        isTurned = true;
        // Jacobi's way: turn in the plane of p and q until nothing is left between them.
        const double angle = 0.5 * std::atan2(2 * m[p][q], m[q][q] - m[p][p]);
        const double c = std::cos(angle), s = std::sin(angle);
        for (int k = 0; k < 3; ++k) {
            const double a = m[k][p], b = m[k][q];
            m[k][p] = c * a - s * b, m[k][q] = s * a + c * b;
        }
        for (int k = 0; k < 3; ++k) {
            const double a = m[p][k], b = m[q][k];
            m[p][k] = c * a - s * b, m[q][k] = s * a + c * b;
        }
        for (int k = 0; k < 3; ++k) {
            const double a = axes[k][p], b = axes[k][q];
            axes[k][p] = c * a - s * b, axes[k][q] = s * a + c * b;
        }
    }
    MainAxes found;
    found.inertia = {m[0][0], m[1][1], m[2][2]};
    if (!isTurned) return found;
    Mat3 turn{{axes[0][0], axes[1][0], axes[2][0]}, {axes[0][1], axes[1][1], axes[2][1]}, {}};
    turn.z = cross(turn.x, turn.y);
    found.turn = quatOf(turn);
    return found;
}

}
