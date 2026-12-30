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

// From the sums of mass times x*x, x*y and so on, about the same point.
Mat3 inertiaOf(const double (&squares)[3][3]) {
    const double trace = squares[0][0] + squares[1][1] + squares[2][2];
    return {{trace - squares[0][0], -squares[0][1], -squares[0][2]},
            {-squares[1][0], trace - squares[1][1], -squares[1][2]},
            {-squares[2][0], -squares[2][1], trace - squares[2][2]}};
}

}

Mass ofDensity(double density, const Mass& perDensity) {
    return {density * perDensity.kg, perDensity.centre, scaledColumns(perDensity.inertia, {density, density, density})};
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

Mass stretched(const Mass& mass, Vec3 stretch) {
    const Mat3& inertia = mass.inertia;
    const double half = (inertia.x.x + inertia.y.y + inertia.z.z) / 2, larger = stretch.x * stretch.y * stretch.z;
    double squares[3][3] = {{half - inertia.x.x, -inertia.x.y, -inertia.x.z},
                            {-inertia.y.x, half - inertia.y.y, -inertia.y.z},
                            {-inertia.z.x, -inertia.z.y, half - inertia.z.z}};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) squares[i][j] *= larger * alongAxis(stretch, i) * alongAxis(stretch, j);
    }
    const Vec3 centre{mass.centre.x * stretch.x, mass.centre.y * stretch.y, mass.centre.z * stretch.z};
    return {mass.kg * larger, centre, inertiaOf(squares)};
}

void InsideOfTriangles::add(Vec3 a, Vec3 b, Vec3 c) {
    const Vec3 sum = a + b + c;
    const double determinant = dot(a, cross(b, c));
    volume_ += determinant / 6;
    first_ = first_ + sum * (determinant / 24);
    for (Vec3 v : {a, b, c, sum}) {
        const double along[3] = {v.x, v.y, v.z};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) squares_[i][j] += determinant / 120 * along[i] * along[j];
        }
    }
}

Mass InsideOfTriangles::massPerDensity() const {
    const Vec3 centre = first_ * (1 / volume_);
    const double at[3] = {centre.x, centre.y, centre.z};
    double squares[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) squares[i][j] = squares_[i][j] - volume_ * at[i] * at[j];
    }
    return {volume_, centre, inertiaOf(squares)};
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
        if (std::fabs(m[0][2]) > std::fabs(m[p][q])) {
            p = 0;
            q = 2;
        }
        if (std::fabs(m[1][2]) > std::fabs(m[p][q])) {
            p = 1;
            q = 2;
        }
        if (std::fabs(m[p][q]) <= negligible) break;
        isTurned = true;
        // Jacobi's way: turn in the plane of p and q until nothing is left between them.
        const double angle = 0.5 * std::atan2(2 * m[p][q], m[q][q] - m[p][p]);
        const double c = std::cos(angle), s = std::sin(angle);
        for (int k = 0; k < 3; ++k) {
            const double a = m[k][p], b = m[k][q];
            m[k][p] = c * a - s * b;
            m[k][q] = s * a + c * b;
        }
        for (int k = 0; k < 3; ++k) {
            const double a = m[p][k], b = m[q][k];
            m[p][k] = c * a - s * b;
            m[q][k] = s * a + c * b;
        }
        for (int k = 0; k < 3; ++k) {
            const double a = axes[k][p], b = axes[k][q];
            axes[k][p] = c * a - s * b;
            axes[k][q] = s * a + c * b;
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
