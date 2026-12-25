#include "shapes.h"

#include <cmath>
#include <vector>

namespace {

struct Corner {
    Vec3 position, normal;
};

void addTriangle(Mesh& mesh, const Corner& a, const Corner& b, const Corner& c) {
    for (const Corner* corner : {&a, &b, &c}) {
        const Vec3& p = corner->position;
        const Vec3& n = corner->normal;
        for (double value : {p.x, p.y, p.z, n.x, n.y, n.z}) mesh.vertices.push_back(static_cast<float>(value));
    }
}

void addQuad(Mesh& mesh, const Corner& a, const Corner& b, const Corner& c, const Corner& d) {
    addTriangle(mesh, a, b, c);
    addTriangle(mesh, a, c, d);
}

}

Mesh makeSlab(double width, double depth, double height, double cornerRadius, double bevel) {
    const double kPi = 3.14159265358979323846;
    const int kSegments = 16;

    struct OutlinePoint {
        Vec3 arcCentre, outward;
    };
    std::vector<OutlinePoint> outline;
    const double signs[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    for (int corner = 0; corner < 4; ++corner) {
        const Vec3 centre{signs[corner][0] * (width / 2 - cornerRadius), signs[corner][1] * (depth / 2 - cornerRadius), 0};
        for (int i = 0; i <= kSegments; ++i) {
            const double angle = (corner + static_cast<double>(i) / kSegments) * kPi / 2;
            outline.push_back({centre, {std::cos(angle), std::sin(angle), 0}});
        }
    }

    Mesh mesh;
    const Vec3 up{0, 0, 1}, down{0, 0, -1};
    const size_t count = outline.size();
    for (size_t i = 0; i < count; ++i) {
        const OutlinePoint& p = outline[i];
        const OutlinePoint& q = outline[(i + 1) % count];
        auto ring = [&](const OutlinePoint& o, double radius, double z) {
            return o.arcCentre + o.outward * radius + Vec3{0, 0, z};
        };
        const Vec3 pTop = ring(p, cornerRadius - bevel, 0), qTop = ring(q, cornerRadius - bevel, 0);
        const Vec3 pSide = ring(p, cornerRadius, -bevel), qSide = ring(q, cornerRadius, -bevel);
        const Vec3 pBottom = ring(p, cornerRadius, -height), qBottom = ring(q, cornerRadius, -height);
        const Vec3 pSlope = normalize(p.outward + up), qSlope = normalize(q.outward + up);

        addTriangle(mesh, {{0, 0, 0}, up}, {pTop, up}, {qTop, up});
        addQuad(mesh, {pSide, pSlope}, {qSide, qSlope}, {qTop, qSlope}, {pTop, pSlope});
        addQuad(mesh, {pBottom, p.outward}, {qBottom, q.outward}, {qSide, q.outward}, {pSide, p.outward});
        addTriangle(mesh, {{0, 0, -height}, down}, {qBottom, down}, {pBottom, down});
    }
    mesh.low = {-width / 2, -depth / 2, -height};
    mesh.high = {width / 2, depth / 2, 0};
    return mesh;
}

Mesh makeGround(double halfSize) {
    Mesh mesh;
    const Vec3 up{0, 0, 1};
    const double s = halfSize;
    addQuad(mesh, {{-s, -s, 0}, up}, {{s, -s, 0}, up}, {{s, s, 0}, up}, {{-s, s, 0}, up});
    mesh.low = {-s, -s, 0};
    mesh.high = {s, s, 0};
    return mesh;
}

Mesh makeSphere(double radius, int rings) {
    const double kPi = 3.14159265358979323846;
    const int kRings = rings, kSlices = 2 * rings;
    auto corner = [&](int ring, int slice) {
        const double polar = kPi * ring / kRings, around = 2 * kPi * slice / kSlices;
        const Vec3 outward{std::sin(polar) * std::cos(around), std::sin(polar) * std::sin(around), std::cos(polar)};
        return Corner{outward * radius, outward};
    };
    Mesh mesh;
    for (int ring = 0; ring < kRings; ++ring) {
        for (int slice = 0; slice < kSlices; ++slice) {
            addQuad(mesh, corner(ring, slice), corner(ring + 1, slice), corner(ring + 1, slice + 1), corner(ring, slice + 1));
        }
    }
    mesh.low = {-radius, -radius, -radius};
    mesh.high = {radius, radius, radius};
    return mesh;
}
