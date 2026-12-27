#include "shapes.h"

#include <algorithm>
#include <cmath>
#include <functional>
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

// One of so many places around, `inwards` from the outline, with its normal. They go round to the left when seen from above.
using Outline = std::function<Vertex(double inwards, int place)>;

const double kUsualEdgeRadius = 0.3;  // Of the wall.

// The surface goes from the middle of the bottom outwards, up the wall, over the rim, down inside and back to the middle.
Mesh makeOpenAtTheTop(const Outline& outline, int places, Vec3 size, double wall, double rounding) {
    struct Step {
        double inwards, z;
        double outward, up;  // Where the surface looks.
    };
    const double bottom = -size.z / 2, top = size.z / 2;
    std::vector<std::vector<Step>> strips = {{{0, bottom + rounding, 1, 0}, {0, top - rounding, 1, 0}},
                                             {{rounding, top, 0, 1}, {wall - rounding, top, 0, 1}},
                                             {{wall, top - rounding, -1, 0}, {wall, bottom + wall, -1, 0}}};
    const auto addRound = [&](double inwards, double z, double fromAngle) {
        const int kSteps = 4;
        std::vector<Step> strip;
        for (int i = 0; i <= kSteps; ++i) {
            const double angle = fromAngle + M_PI / 2 * i / kSteps, outward = std::cos(angle), up = std::sin(angle);
            strip.push_back({inwards - rounding * outward, z + rounding * up, outward, up});
        }
        strips.push_back(strip);
    };
    addRound(rounding, bottom + rounding, -M_PI / 2);
    addRound(rounding, top - rounding, 0);
    addRound(wall - rounding, top - rounding, M_PI / 2);

    const auto at = [&](const Step& step, int place) {
        Vertex vertex = outline(step.inwards, place);
        vertex.position.z = step.z;
        vertex.normal = vertex.normal * step.outward + Vec3{0, 0, step.up};
        return vertex;
    };
    Mesh mesh;
    const auto add = [&](const Vertex& a, const Vertex& b, const Vertex& c) {
        const bool isNothing = length(cross(b.position - a.position, c.position - a.position)) == 0;  // At a sharp corner.
        if (!isNothing) addTriangle(mesh, a, b, c);
    };
    for (int place = 0; place < places; ++place) {
        for (const std::vector<Step>& strip : strips) {
            for (size_t i = 0; i + 1 < strip.size(); ++i) {
                const Vertex above = at(strip[i + 1], place + 1);
                add(at(strip[i], place), at(strip[i], place + 1), above);
                add(at(strip[i], place), above, at(strip[i + 1], place));
            }
        }
        const Step below{rounding, bottom, 0, -1}, inside{wall, bottom + wall, 0, 1};
        add({{0, 0, bottom}, {0, 0, -1}}, at(below, place + 1), at(below, place));
        add({{0, 0, bottom + wall}, {0, 0, 1}}, at(inside, place), at(inside, place + 1));
    }
    mesh.low = size * -0.5;
    mesh.high = size * 0.5;
    return mesh;
}

// Of a rectangle with round corners, each of them in so many steps.
Outline roundedRectangle(double width, double depth, double cornerRadius, int steps) {
    return [=](double inwards, int place) {
        const int corner = place / (steps + 1) % 4;
        const double angle = (corner + static_cast<double>(place % (steps + 1)) / steps) * M_PI / 2;
        const Vec3 outward{std::cos(angle), std::sin(angle), 0};
        const double left = std::max(inwards, cornerRadius), radius = std::max(cornerRadius - inwards, 0.0);
        const double x = corner == 0 || corner == 3 ? 1 : -1, y = corner < 2 ? 1 : -1;
        return Vertex{Vec3{x * (width / 2 - left), y * (depth / 2 - left), 0} + outward * radius, outward};
    };
}

}

Mesh makeRoundedSlab(Vec3 size, double cornerRadius, double edgeRadius) {
    const int kCornerSteps = 12, kEdgeSteps = 5, kPlaces = 4 * (kCornerSteps + 1);
    const Outline outline = roundedRectangle(size.x, size.y, cornerRadius, kCornerSteps);
    struct Ring {
        double inwards, z, outward, up;
    };
    std::vector<Ring> rings;  // From the top down.
    for (const double side : {1.0, -1.0}) {
        for (int i = 0; i <= kEdgeSteps; ++i) {
            const double fromLevel = M_PI / 2 * (side > 0 ? i : kEdgeSteps - i) / kEdgeSteps;
            const double outward = std::sin(fromLevel), up = std::cos(fromLevel);
            rings.push_back({edgeRadius * (1 - outward), side * (size.z / 2 - edgeRadius * (1 - up)), outward, side * up});
        }
    }
    const auto at = [&](const Ring& ring, int place) {
        Vertex vertex = outline(ring.inwards, place % kPlaces);
        vertex.position.z = ring.z;
        vertex.normal = vertex.normal * ring.outward + Vec3{0, 0, ring.up};
        return vertex;
    };
    Mesh mesh;
    for (int place = 0; place < kPlaces; ++place) {
        addTriangle(mesh, {{0, 0, size.z / 2}, {0, 0, 1}}, at(rings.front(), place), at(rings.front(), place + 1));
        for (size_t i = 0; i + 1 < rings.size(); ++i) {
            addQuad(mesh, at(rings[i + 1], place), at(rings[i + 1], place + 1), at(rings[i], place + 1), at(rings[i], place));
        }
        addTriangle(mesh, {{0, 0, -size.z / 2}, {0, 0, -1}}, at(rings.back(), place + 1), at(rings.back(), place));
    }
    mesh.low = size * -0.5;
    mesh.high = size * 0.5;
    return mesh;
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

Mesh makeCup(Vec3 size, double wall) {
    const int kPlaces = 128;
    const auto outline = [&](double inwards, int place) {
        const double angle = 2 * M_PI * (place % kPlaces) / kPlaces, x = std::cos(angle), y = std::sin(angle);
        const double wide = size.x / 2 - inwards, deep = size.y / 2 - inwards;
        return Vertex{{wide * x, deep * y, 0}, normalize({deep * x, wide * y, 0})};
    };
    return makeOpenAtTheTop(outline, kPlaces, size, wall, kUsualEdgeRadius * wall);
}

Mesh makeBin(Vec3 size, double wall, double cornerRadius) {
    return makeBin(size, wall, cornerRadius, kUsualEdgeRadius * wall);
}

Mesh makeBin(Vec3 size, double wall, double cornerRadius, double edgeRadius) {
    const int kSteps = 6, kPlaces = 4 * (kSteps + 1);
    return makeOpenAtTheTop(roundedRectangle(size.x, size.y, cornerRadius, kSteps), kPlaces, size, wall, edgeRadius);
}

Mesh joined(const std::vector<std::pair<Mesh, Mat4>>& meshes) {
    Mesh all;
    all.low = {1e300, 1e300, 1e300}, all.high = all.low * -1;
    for (const auto& [mesh, place] : meshes) {
        const Vec3 origin = transformPoint(place, {});
        for (size_t v = 0; v < mesh.vertices.size(); v += kFloatsPerVertex) {
            const float* const at = &mesh.vertices[v];
            const Vec3 position = transformPoint(place, {at[0], at[1], at[2]});
            const Vec3 normal = transformPoint(place, {at[3], at[4], at[5]}) - origin;
            for (double value : {position.x, position.y, position.z, normal.x, normal.y, normal.z}) {
                all.vertices.push_back(static_cast<float>(value));
            }
            all.low = minPerAxis(all.low, position), all.high = maxPerAxis(all.high, position);
        }
    }
    return all;
}
