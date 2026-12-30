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
    const Vec3 at = (inverseOf(boxOrCylinder.pose) * physics::Pose{point, {}}).position,
               half = boxOrCylinder.shape->half;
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

inline int stepsOver(double halfSide, double spacing) {
    return std::max(1, static_cast<int>(std::ceil(2 * halfSide / spacing)));
}

inline double positionOfStep(int step, int steps, double halfSide) { return (2.0 * step / steps - 1) * halfSide; }

inline void addFlatFacesAcross(int axis, const physics::Shape& boxOrCylinder, double spacing,
                               std::vector<SurfacePoint>& points) {
    const Vec3 half = boxOrCylinder.half;
    const bool isBox = boxOrCylinder.kind == physics::Shape::Kind::Box;
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    const int stepsAlongU = stepsOver(alongAxis(half, u), spacing),
              stepsAlongV = stepsOver(alongAxis(half, v), spacing);
    for (const double side : {-1.0, 1.0}) {
        for (int i = 0; i <= stepsAlongU; ++i) {
            for (int k = 0; k <= stepsAlongV; ++k) {
                Vec3 at, outward;
                alongAxis(at, axis) = side * alongAxis(half, axis);
                alongAxis(outward, axis) = side;
                alongAxis(at, u) = positionOfStep(i, stepsAlongU, alongAxis(half, u));
                alongAxis(at, v) = positionOfStep(k, stepsAlongV, alongAxis(half, v));
                if (isBox || std::hypot(at.x, at.y) <= half.x) points.push_back({at, outward});
            }
        }
    }
}

inline void addRoundSide(const physics::Shape& cylinder, double spacing, std::vector<SurfacePoint>& points) {
    const int kStepsAround = 48;
    const int stepsUp = stepsOver(cylinder.half.z, spacing);
    for (int i = 0; i < kStepsAround; ++i) {
        const double angle = i * M_PI / (kStepsAround / 2);
        const Vec3 outward{std::cos(angle), std::sin(angle), 0};
        for (int k = 0; k <= stepsUp; ++k) {
            points.push_back(
                {outward * cylinder.half.x + Vec3{0, 0, positionOfStep(k, stepsUp, cylinder.half.z)}, outward});
        }
    }
}

inline std::vector<SurfacePoint> surfacePointsOf(const PlacedShape& boxOrCylinder, double spacing) {
    const physics::Shape& shape = *boxOrCylinder.shape;
    std::vector<SurfacePoint> points;
    if (shape.kind == physics::Shape::Kind::Box) {
        for (int axis = 0; axis < 3; ++axis) addFlatFacesAcross(axis, shape, spacing, points);
    } else {
        addFlatFacesAcross(2, shape, spacing, points);
        addRoundSide(shape, spacing, points);
    }
    const physics::Mat3 turn = mat3Of(boxOrCylinder.pose.turn);
    for (SurfacePoint& point : points) point = {boxOrCylinder.pose.position + turn * point.at, turn * point.outward};
    return points;
}

inline double metresFromSegment(Vec3 point, Vec3 from, Vec3 to) {
    const Vec3 side = to - from;
    const double lengthSquared = dot(side, side);
    const double share = lengthSquared > 0 ? std::clamp(dot(point - from, side) / lengthSquared, 0.0, 1.0) : 0;
    return length(point - from - side * share);
}

inline double metresFromTriangle(Vec3 point, const Triangle& t) {
    const Vec3 ab = t[1] - t[0], ac = t[2] - t[0], normal = cross(ab, ac);
    const double normalSquared = dot(normal, normal);
    if (normalSquared > 0) {
        const Vec3 way = point - t[0];
        const double shareOfAb = dot(cross(way, ac), normal) / normalSquared;
        const double shareOfAc = dot(cross(ab, way), normal) / normalSquared;
        const bool isOverTriangle = shareOfAb >= 0 && shareOfAc >= 0 && shareOfAb + shareOfAc <= 1;
        if (isOverTriangle) return std::fabs(dot(way, normal)) / std::sqrt(normalSquared);
    }
    return std::min({metresFromSegment(point, t[0], t[1]), metresFromSegment(point, t[1], t[2]),
                     metresFromSegment(point, t[2], t[0])});
}

struct Mismatch {
    double drawnOutsideShapesMetres = 0, shapesFromDrawnMetres = 0;
};

inline Mismatch mismatchBetween(const std::vector<physics::Piece>& pieces, const Mesh& mesh) {
    const double kDrawnSpacingMetres = 0.004, kShapeSpacingMetres = 0.012, kJustOutsideMetres = 1e-5;
    Mismatch mismatch;
    const std::vector<PlacedShape> shapes = placedShapesOf(pieces);
    std::vector<Triangle> drawn;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) drawn.push_back(triangleAt(mesh, t));
    for (const Vec3 point : surfacePoints(allCorners(mesh), kDrawnSpacingMetres)) {
        mismatch.drawnOutsideShapesMetres = std::max(mismatch.drawnOutsideShapesMetres, metresOutside(shapes, point));
    }
    for (const PlacedShape& shape : shapes) {
        for (const SurfacePoint& point : surfacePointsOf(shape, kShapeSpacingMetres)) {
            const Vec3 justOutside = point.at + point.outward * kJustOutsideMetres;
            const auto coversIt = [&](const PlacedShape& other) {
                return &other != &shape && metresOutside(other, justOutside) == 0;
            };
            if (std::any_of(shapes.begin(), shapes.end(), coversIt)) continue;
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
    using Corner = std::array<float, 3>;
    MeshFaults faults;
    std::map<std::array<Corner, 2>, int> timesForthMinusBack;
    const auto keyOf = [](Vec3 at) {
        return Corner{static_cast<float>(at.x), static_cast<float>(at.y), static_cast<float>(at.z)};
    };
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        const Triangle corners = triangleAt(mesh, t);
        const Vec3 faceNormal = cross(corners[1] - corners[0], corners[2] - corners[0]);
        for (int k = 0; k < 3; ++k) {
            const Vec3 normal = cornerNormal(mesh, 3 * t + k);
            const bool looksInwards = length(faceNormal) > 1e-14 && dot(faceNormal, normal) <= 0;
            const bool isOfWrongLength = std::fabs(length(normal) - 1) > 1e-5;
            faults.wrongNormals += looksInwards || isOfWrongLength;
            const Corner from = keyOf(corners[k]), to = keyOf(corners[(k + 1) % 3]);
            ++timesForthMinusBack[{from, to}];
            --timesForthMinusBack[{to, from}];
        }
    }
    faults.openEdges = std::count_if(timesForthMinusBack.begin(), timesForthMinusBack.end(),
                                     [](const auto& edge) { return edge.second != 0; });
    return faults;
}
