#pragma once

#include <vector>

#include "physics/world.h"
#include "unit_testing.h"

struct PlacedShape {
    const physics::Shape* shape;
    physics::Pose pose;
};

inline std::vector<PlacedShape> placedShapesOf(const std::vector<physics::Piece>& pieces) {
    std::vector<PlacedShape> placed;
    for (const physics::Piece& piece : pieces) placed.push_back({piece.shape.get(), piece.pose});
    return placed;
}

inline double metresOutside(const PlacedShape& boxOrCylinder, Vec3 point) {
    const Vec3 at = (opposite(boxOrCylinder.pose) * physics::Pose{point, {}}).position, half = boxOrCylinder.shape->half;
    const double x = std::max(std::fabs(at.x) - half.x, 0.0), y = std::max(std::fabs(at.y) - half.y, 0.0);
    const double z = std::max(std::fabs(at.z) - half.z, 0.0);
    if (boxOrCylinder.shape->kind == physics::Shape::Kind::Box) return length({x, y, z});
    return std::hypot(std::max(std::hypot(at.x, at.y) - half.x, 0.0), z);
}
inline double metresOutside(const std::vector<PlacedShape>& pieces, Vec3 point) {
    double least = 1e300;
    for (const PlacedShape& piece : pieces) least = std::min(least, metresOutside(piece, point));
    return least;
}

struct SurfacePoint {
    Vec3 at, outward;
};
inline std::vector<SurfacePoint> surfacePointsOf(const PlacedShape& boxOrCylinder, double spacing) {
    std::vector<SurfacePoint> points;
    const physics::Mat3 turn = mat3Of(boxOrCylinder.pose.turn);
    const Vec3 half = boxOrCylinder.shape->half;
    const bool isBox = boxOrCylinder.shape->kind == physics::Shape::Kind::Box;
    const auto stepsOver = [&](double side) { return std::max(1, static_cast<int>(std::ceil(2 * side / spacing))); };
    const auto add = [&](Vec3 at, Vec3 outward) { points.push_back({boxOrCylinder.pose.position + turn * at, turn * outward}); };
    for (int axis = 0; axis < 3; ++axis) {
        if (!isBox && axis != 2) continue;
        const int u = (axis + 1) % 3, v = (axis + 2) % 3, along = stepsOver(alongAxis(half, u)), across = stepsOver(alongAxis(half, v));
        for (const double side : {-1.0, 1.0}) {
            for (int i = 0; i <= along; ++i) {
                for (int k = 0; k <= across; ++k) {
                    Vec3 at, outward;
                    alongAxis(at, axis) = side * alongAxis(half, axis);
                    alongAxis(outward, axis) = side;
                    alongAxis(at, u) = (2.0 * i / along - 1) * alongAxis(half, u);
                    alongAxis(at, v) = (2.0 * k / across - 1) * alongAxis(half, v);
                    if (isBox || std::hypot(at.x, at.y) <= half.x) add(at, outward);
                }
            }
        }
    }
    for (int i = 0; !isBox && i < 48; ++i) {
        const Vec3 outward{std::cos(i * M_PI / 24), std::sin(i * M_PI / 24), 0};
        for (int k = 0, steps = stepsOver(half.z); k <= steps; ++k) add(outward * half.x + Vec3{0, 0, (2.0 * k / steps - 1) * half.z}, outward);
    }
    return points;
}

inline double metresFromTriangle(Vec3 p, const Triangle& t) {
    const Vec3 ab = t[1] - t[0], ac = t[2] - t[0], normal = cross(ab, ac);
    const double area = dot(normal, normal);
    if (area > 0) {
        const Vec3 way = p - t[0];
        const double v = dot(cross(way, ac), normal) / area, w = dot(cross(ab, way), normal) / area;
        if (v >= 0 && w >= 0 && v + w <= 1) return std::fabs(dot(way, normal)) / std::sqrt(area);
    }
    double least = 1e300;
    for (int k = 0; k < 3; ++k) {
        const Vec3 from = t[k], side = t[(k + 1) % 3] - from;
        const double squared = dot(side, side);
        const double share = squared > 0 ? std::clamp(dot(p - from, side) / squared, 0.0, 1.0) : 0;
        least = std::min(least, length(p - from - side * share));
    }
    return least;
}

struct Mismatch {
    double drawnOutsideShapesMetres = 0, shapesFromDrawnMetres = 0;
};
inline Mismatch mismatchBetween(const std::vector<physics::Piece>& pieces, const Mesh& mesh) {
    Mismatch mismatch;
    const std::vector<PlacedShape> touches = placedShapesOf(pieces);
    std::vector<Triangle> drawn;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) drawn.push_back(triangleAt(mesh, t));
    for (const Vec3 point : surfacePoints(allCorners(mesh), 0.004)) mismatch.drawnOutsideShapesMetres = std::max(mismatch.drawnOutsideShapesMetres, metresOutside(touches, point));
    for (const PlacedShape& piece : touches) {
        for (const SurfacePoint& point : surfacePointsOf(piece, 0.012)) {
            const auto coversIt = [&](const PlacedShape& other) { return &other != &piece && metresOutside(other, point.at + point.outward * 1e-5) == 0; };
            if (std::any_of(touches.begin(), touches.end(), coversIt)) continue;
            double least = 1e300;
            for (const Triangle& triangle : drawn) least = std::min(least, metresFromTriangle(point.at, triangle));
            mismatch.shapesFromDrawnMetres = std::max(mismatch.shapesFromDrawnMetres, least);
        }
    }
    return mismatch;
}

struct MeshFaults {
    long openEdges = 0, wrongNormals = 0;
};
inline MeshFaults meshFaultsOf(const Mesh& mesh) {
    MeshFaults faults;
    std::map<std::array<std::array<float, 3>, 2>, int> edges;
    const auto keyOf = [](Vec3 at) { return std::array<float, 3>{static_cast<float>(at.x), static_cast<float>(at.y), static_cast<float>(at.z)}; };
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        const Triangle corners = triangleAt(mesh, t);
        const Vec3 wound = cross(corners[1] - corners[0], corners[2] - corners[0]);
        for (int k = 0; k < 3; ++k) {
            const Vec3 normal = cornerNormal(mesh, 3 * t + k);
            faults.wrongNormals += (length(wound) > 1e-14 && dot(wound, normal) <= 0) || std::fabs(length(normal) - 1) > 1e-5;
            ++edges[{keyOf(corners[k]), keyOf(corners[(k + 1) % 3])}];
            --edges[{keyOf(corners[(k + 1) % 3]), keyOf(corners[k])}];
        }
    }
    faults.openEdges = std::count_if(edges.begin(), edges.end(), [](const auto& edge) { return edge.second != 0; });
    return faults;
}
