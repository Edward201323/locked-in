#include "shape.h"

#include <algorithm>

namespace physics {

namespace {

double smallestOf(Vec3 v) { return std::min({v.x, v.y, v.z}); }

double marginFor(double smallestSide) {
    const double kShareOfSide = 0.05, kMostMetres = 0.001;
    return std::min(kShareOfSide * smallestSide, kMostMetres);
}

// Where three of the planes meet and no other cuts it off, once all are drawn in.
std::vector<Vec3> cornersInside(const std::vector<Plane>& planes, double drawnIn, double tolerance) {
    std::vector<Vec3> corners;
    const auto isNew = [&](Vec3 p) {
        return std::none_of(corners.begin(), corners.end(), [&](Vec3 c) { return length(c - p) <= 4 * tolerance; });
    };
    for (size_t i = 0; i < planes.size(); ++i) {
        for (size_t j = i + 1; j < planes.size(); ++j) {
            const Vec3 line = cross(planes[i].normal, planes[j].normal);
            for (size_t k = j + 1; k < planes.size(); ++k) {
                const double determinant = dot(line, planes[k].normal);
                if (std::fabs(determinant) < 1e-9) continue;
                const Vec3 p = (cross(planes[j].normal, planes[k].normal) * (planes[i].offset - drawnIn) +
                                cross(planes[k].normal, planes[i].normal) * (planes[j].offset - drawnIn) +
                                line * (planes[k].offset - drawnIn)) *
                               (1 / determinant);
                const bool isInside = std::all_of(planes.begin(), planes.end(), [&](const Plane& plane) {
                    return dot(plane.normal, p) <= plane.offset - drawnIn + tolerance;
                });
                if (isInside && isNew(p)) corners.push_back(p);
            }
        }
    }
    return corners;
}

void addFace(Shape& shape, const Plane& plane, double tolerance) {
    std::vector<int> around;
    Vec3 middle;
    for (size_t i = 0; i < shape.corners.size(); ++i) {
        if (std::fabs(dot(plane.normal, shape.corners[i]) - plane.offset) > 4 * tolerance) continue;
        around.push_back(static_cast<int>(i));
        middle = middle + shape.corners[i];
    }
    if (around.size() < 3) return;
    middle = middle * (1.0 / around.size());
    const Vec3 across = normalize(shape.corners[around[0]] - middle), up = cross(plane.normal, across);
    const auto angleOf = [&](int corner) {
        const Vec3 out = shape.corners[corner] - middle;
        return corner == around[0] ? 0.0 : std::fmod(std::atan2(dot(out, up), dot(out, across)) + 2 * M_PI, 2 * M_PI);
    };
    std::vector<std::pair<double, int>> sorted;
    for (int corner : around) sorted.push_back({angleOf(corner), corner});
    std::sort(sorted.begin(), sorted.end());

    shape.faces.push_back({plane, static_cast<int>(shape.faceCorners.size()), static_cast<int>(sorted.size())});
    for (size_t k = 0; k < sorted.size(); ++k) {
        const Vec3 from = shape.corners[sorted[k].second], to = shape.corners[sorted[(k + 1) % sorted.size()].second];
        const Vec3 outward = normalize(cross(to - from, plane.normal));
        shape.faceCorners.push_back(sorted[k].second);
        shape.faceSides.push_back({outward, dot(outward, from)});
    }
}

void weigh(Shape& shape) {
    double volume = 0;
    Vec3 first;            // Volume times centre.
    double squares[3][3]{};  // The sums of x*x, x*y and so on over the volume.
    for (const Shape::Face& face : shape.faces) {
        const auto corner = [&](int k) { return shape.corners[shape.faceCorners[face.first + k]]; };
        for (int k = 1; k + 1 < face.count; ++k) {
            const Vec3 a = corner(0), b = corner(k), c = corner(k + 1), sum = a + b + c;
            const double determinant = dot(a, cross(b, c));
            volume += determinant / 6;
            first = first + sum * (determinant / 24);
            for (Vec3 v : {a, b, c, sum}) {
                const double along[3] = {v.x, v.y, v.z};
                for (int i = 0; i < 3; ++i) {
                    for (int j = 0; j < 3; ++j) squares[i][j] += determinant / 120 * along[i] * along[j];
                }
            }
        }
    }
    const Vec3 centre = first * (1 / volume);
    const double at[3] = {centre.x, centre.y, centre.z};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) squares[i][j] -= volume * at[i] * at[j];
    }
    const double trace = squares[0][0] + squares[1][1] + squares[2][2];
    shape.volume = volume;
    shape.centreOfMass = centre;
    shape.inertiaPerDensity = {{trace - squares[0][0], -squares[0][1], -squares[0][2]},
                               {-squares[1][0], trace - squares[1][1], -squares[1][2]},
                               {-squares[2][0], -squares[2][1], trace - squares[2][2]}};
}

Mat3 diagonal(double x, double y, double z) { return {{x, 0, 0}, {0, y, 0}, {0, 0, z}}; }

Shape fromPlanes(const std::vector<Plane>& planes) {
    Shape shape;
    shape.kind = Shape::Kind::Polytope;
    double farthest = 0;
    shape.smallestSide = 1e300;
    for (const Plane& plane : planes) farthest = std::max(farthest, plane.offset);
    const double tolerance = 1e-10 * farthest;
    shape.corners = cornersInside(planes, 0, tolerance);
    for (const Plane& plane : planes) {
        double lowest = 1e300;
        for (Vec3 corner : shape.corners) lowest = std::min(lowest, dot(plane.normal, corner));
        shape.smallestSide = std::min(shape.smallestSide, plane.offset - lowest);
        addFace(shape, plane, tolerance);
    }
    shape.margin = marginFor(shape.smallestSide);
    shape.coreCorners = cornersInside(planes, shape.margin, tolerance);
    for (Vec3 corner : shape.corners) {
        shape.half = maxPerAxis(shape.half, {std::fabs(corner.x), std::fabs(corner.y), std::fabs(corner.z)});
    }
    for (Vec3 corner : shape.coreCorners) shape.coreReach = std::max(shape.coreReach, length(corner));
    weigh(shape);
    return shape;
}

}

Vec3 Shape::farthestOf(Vec3 halves, const std::vector<Vec3>& points, Vec3 d) const {
    switch (kind) {
        case Kind::Box:
            return {std::copysign(halves.x, d.x), std::copysign(halves.y, d.y), std::copysign(halves.z, d.z)};
        case Kind::Ball: {
            const Vec3 stretched{halves.x * d.x, halves.y * d.y, halves.z * d.z};
            const double size = length(stretched);
            if (!(size > 0)) return {};
            return {halves.x * stretched.x / size, halves.y * stretched.y / size, halves.z * stretched.z / size};
        }
        case Kind::Cylinder: {
            const double x = halves.x * d.x, y = halves.y * d.y, size = std::sqrt(x * x + y * y);
            const double z = std::copysign(halves.z, d.z);
            if (!(size > 0)) return {0, 0, z};
            return {halves.x * x / size, halves.y * y / size, z};
        }
        case Kind::Polytope: {
            size_t best = 0;
            double most = -1e300;
            for (size_t i = 0; i < points.size(); ++i) {
                const double along = dot(points[i], d);
                if (along > most) most = along, best = i;
            }
            return points[best];
        }
        case Kind::Floor:
            break;
    }
    return {};
}

ShapePtr polytope(const std::vector<Plane>& planes) {
    return std::make_shared<Shape>(fromPlanes(planes));
}

ShapePtr box(Vec3 size) {
    const Vec3 half = size * 0.5;
    Shape shape = fromPlanes({{{1, 0, 0}, half.x}, {{-1, 0, 0}, half.x}, {{0, 1, 0}, half.y},
                              {{0, -1, 0}, half.y}, {{0, 0, 1}, half.z}, {{0, 0, -1}, half.z}});
    shape.kind = Shape::Kind::Box;
    shape.half = half;
    shape.coreHalf = half - Vec3{shape.margin, shape.margin, shape.margin};
    shape.volume = size.x * size.y * size.z;
    shape.centreOfMass = {};
    const double part = shape.volume / 12;
    shape.inertiaPerDensity = diagonal(part * (size.y * size.y + size.z * size.z), part * (size.x * size.x + size.z * size.z),
                                       part * (size.x * size.x + size.y * size.y));
    return std::make_shared<Shape>(std::move(shape));
}

ShapePtr ball(Vec3 size) {
    Shape shape;
    shape.kind = Shape::Kind::Ball;
    shape.half = size * 0.5;
    shape.smallestSide = smallestOf(size);
    shape.margin = shape.isRoundBall() ? shape.half.x : marginFor(shape.smallestSide);
    shape.coreHalf = shape.half - Vec3{shape.margin, shape.margin, shape.margin};
    shape.coreReach = std::max({shape.coreHalf.x, shape.coreHalf.y, shape.coreHalf.z});
    const double xx = shape.half.x * shape.half.x, yy = shape.half.y * shape.half.y, zz = shape.half.z * shape.half.z;
    shape.volume = 4.0 / 3 * M_PI * shape.half.x * shape.half.y * shape.half.z;
    const double part = shape.volume / 5;
    shape.inertiaPerDensity = diagonal(part * (yy + zz), part * (xx + zz), part * (xx + yy));
    return std::make_shared<Shape>(std::move(shape));
}

ShapePtr cylinder(Vec3 size) {
    Shape shape;
    shape.kind = Shape::Kind::Cylinder;
    shape.half = size * 0.5;
    shape.smallestSide = smallestOf(size);
    shape.margin = marginFor(shape.smallestSide);
    shape.coreHalf = shape.half - Vec3{shape.margin, shape.margin, shape.margin};
    shape.coreReach = std::hypot(std::max(shape.coreHalf.x, shape.coreHalf.y), shape.coreHalf.z);
    const double xx = shape.half.x * shape.half.x, yy = shape.half.y * shape.half.y;
    shape.volume = M_PI * shape.half.x * shape.half.y * size.z;
    const double part = shape.volume / 12;
    shape.inertiaPerDensity =
        diagonal(part * (3 * yy + size.z * size.z), part * (3 * xx + size.z * size.z), part * 3 * (xx + yy));
    return std::make_shared<Shape>(std::move(shape));
}

ShapePtr table(Vec3 size, double cornerRadius) {
    const Vec3 half = size * 0.5;
    const double radius = std::min({cornerRadius, half.x, half.y});
    if (!(radius > 0)) return box(size);
    std::vector<Plane> planes = {{{0, 0, 1}, half.z}, {{0, 0, -1}, half.z}};
    const int kPlanesPerCorner = 6;
    for (int quarter = 0; quarter < 4; ++quarter) {
        for (int k = 0; k < kPlanesPerCorner; ++k) {
            const double angle = (quarter + static_cast<double>(k) / kPlanesPerCorner) * M_PI / 2;
            const Vec3 outward{std::cos(angle), std::sin(angle), 0};
            planes.push_back({outward, std::fabs(outward.x) * (half.x - radius) +
                                           std::fabs(outward.y) * (half.y - radius) + radius});
        }
    }
    return polytope(planes);
}

ShapePtr floorBelow() {
    Shape shape;
    shape.kind = Shape::Kind::Floor;
    shape.smallestSide = 1e300;
    return std::make_shared<Shape>(std::move(shape));
}

}
