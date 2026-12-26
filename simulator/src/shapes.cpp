#include "shapes.h"

#include <cmath>
#include <vector>

namespace {

struct Vertex {
    Vec3 position, normal;
};

void addTriangle(Mesh& mesh, const Vertex& a, const Vertex& b, const Vertex& c) {
    for (const Vertex* vertex : {&a, &b, &c}) {
        const Vec3& p = vertex->position;
        const Vec3& n = vertex->normal;
        for (double value : {p.x, p.y, p.z, n.x, n.y, n.z}) mesh.vertices.push_back(static_cast<float>(value));
    }
}

void addQuad(Mesh& mesh, const Vertex& a, const Vertex& b, const Vertex& c, const Vertex& d) {
    addTriangle(mesh, a, b, c);
    addTriangle(mesh, a, c, d);
}

}

Mesh makeSlab(const Slab& slab) {
    const double cornerRadius = slab.cornerRadiusMetres;
    const double bevel = slab.bevelMetres;
    const double bottomBevel = slab.bottomBevelMetres;
    const double height = slab.heightMetres;
    const int kSegments = 16;

    struct OutlinePoint {
        Vec3 arcCentre, outward;
    };
    std::vector<OutlinePoint> outline;
    const double signs[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    for (int corner = 0; corner < 4; ++corner) {
        const double centreX = signs[corner][0] * (slab.widthMetres / 2 - cornerRadius);
        const double centreY = signs[corner][1] * (slab.depthMetres / 2 - cornerRadius);
        for (int i = 0; i <= kSegments; ++i) {
            const double angle = (corner + static_cast<double>(i) / kSegments) * M_PI / 2;
            outline.push_back({{centreX, centreY, 0}, {std::cos(angle), std::sin(angle), 0}});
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
        const Vec3 pLow = ring(p, cornerRadius, bottomBevel - height);
        const Vec3 qLow = ring(q, cornerRadius, bottomBevel - height);
        const Vec3 pBottom = ring(p, cornerRadius - bottomBevel, -height);
        const Vec3 qBottom = ring(q, cornerRadius - bottomBevel, -height);
        const Vec3 pSlope = normalize(p.outward + up), qSlope = normalize(q.outward + up);
        const Vec3 pLowSlope = normalize(p.outward + down), qLowSlope = normalize(q.outward + down);

        addTriangle(mesh, {{0, 0, 0}, up}, {pTop, up}, {qTop, up});
        addQuad(mesh, {pSide, pSlope}, {qSide, qSlope}, {qTop, qSlope}, {pTop, pSlope});
        addQuad(mesh, {pLow, p.outward}, {qLow, q.outward}, {qSide, q.outward}, {pSide, p.outward});
        if (bottomBevel > 0) {
            addQuad(mesh, {pBottom, pLowSlope}, {qBottom, qLowSlope}, {qLow, qLowSlope}, {pLow, pLowSlope});
        }
        addTriangle(mesh, {{0, 0, -height}, down}, {qBottom, down}, {pBottom, down});
    }
    mesh.low = {-slab.widthMetres / 2, -slab.depthMetres / 2, -height};
    mesh.high = {slab.widthMetres / 2, slab.depthMetres / 2, 0};
    return mesh;
}

Mesh makeSphere(double radius, int rings) {
    const int slices = 2 * rings;
    auto vertexAt = [&](int ring, int slice) {
        const double polar = M_PI * ring / rings;
        const double around = 2 * M_PI * slice / slices;
        const Vec3 outward{std::sin(polar) * std::cos(around), std::sin(polar) * std::sin(around), std::cos(polar)};
        return Vertex{outward * radius, outward};
    };
    Mesh mesh;
    for (int ring = 0; ring < rings; ++ring) {
        for (int slice = 0; slice < slices; ++slice) {
            addQuad(mesh, vertexAt(ring, slice), vertexAt(ring + 1, slice), vertexAt(ring + 1, slice + 1),
                    vertexAt(ring, slice + 1));
        }
    }
    mesh.low = {-radius, -radius, -radius};
    mesh.high = {radius, radius, radius};
    return mesh;
}
