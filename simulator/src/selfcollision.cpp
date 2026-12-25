#include "selfcollision.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace {

const double kCellMetres = 0.001;
const double kPointSpacingMetres = 0.002;
const double kClusterMetres = 0.012;
const int kPaddingCells = 3;

struct Grid {
    int nx, ny, nz;

    size_t rowStride() const { return nx; }
    size_t layerStride() const { return static_cast<size_t>(nx) * ny; }
    size_t cellCount() const { return layerStride() * nz; }
    size_t index(int i, int j, int k) const { return k * layerStride() + j * rowStride() + i; }
};

enum class Cell : char { Unknown, Surface, Outside };

template <typename Visit>
void forEachSurfacePoint(const std::vector<Vec3>& triangles, double spacingMetres, Visit visit) {
    for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
        const Vec3 a = triangles[t];
        const Vec3 b = triangles[t + 1];
        const Vec3 c = triangles[t + 2];
        const double longestSideMetres = std::max({length(b - a), length(c - b), length(a - c)});
        const bool isUsable = longestSideMetres < 1e6;
        if (!isUsable) continue;
        const int steps = std::max(1, static_cast<int>(std::ceil(longestSideMetres / spacingMetres)));
        for (int i = 0; i <= steps; ++i) {
            for (int j = 0; i + j <= steps; ++j) {
                visit(a + (b - a) * (static_cast<double>(i) / steps) + (c - a) * (static_cast<double>(j) / steps));
            }
        }
    }
}

const double kPracticallyInfinite = 1e12;

class LowerEnvelopeDistanceTransform {
public:
    explicit LowerEnvelopeDistanceTransform(int longestLine)
        : heights_(longestLine), envelope_(longestLine), regionStarts_(longestLine + 1) {}

    void transformLine(std::vector<float>& squaredDistances, size_t first, size_t stride, int count) {
        for (int i = 0; i < count; ++i) heights_[i] = squaredDistances[first + i * stride];
        findLowerEnvelopeOfParabolas(count);
        int region = 0;
        for (int i = 0; i < count; ++i) {
            while (regionStarts_[region + 1] < i) ++region;
            const int lowest = envelope_[region];
            squaredDistances[first + i * stride] =
                static_cast<float>(static_cast<double>(i - lowest) * (i - lowest) + heights_[lowest]);
        }
    }

private:
    void findLowerEnvelopeOfParabolas(int count) {
        int last = 0;
        envelope_[0] = 0;
        regionStarts_[0] = -kPracticallyInfinite;
        regionStarts_[1] = kPracticallyInfinite;
        for (int i = 1; i < count; ++i) {
            double crossing = crossingOfParabolas(i, envelope_[last]);
            while (crossing <= regionStarts_[last]) {
                --last;
                crossing = crossingOfParabolas(i, envelope_[last]);
            }
            ++last;
            envelope_[last] = i;
            regionStarts_[last] = crossing;
            regionStarts_[last + 1] = kPracticallyInfinite;
        }
    }

    double crossingOfParabolas(int right, int left) const {
        return ((heights_[right] + static_cast<double>(right) * right) -
                (heights_[left] + static_cast<double>(left) * left)) /
               (2.0 * (right - left));
    }

    std::vector<double> heights_;
    std::vector<int> envelope_;
    std::vector<double> regionStarts_;
};

std::vector<float> squaredDistancesInCells(const std::vector<char>& isTarget, const Grid& grid) {
    std::vector<float> distances(isTarget.size());
    for (size_t i = 0; i < distances.size(); ++i) {
        distances[i] = isTarget[i] ? 0 : static_cast<float>(kPracticallyInfinite);
    }
    LowerEnvelopeDistanceTransform transform(std::max({grid.nx, grid.ny, grid.nz}));
    for (int k = 0; k < grid.nz; ++k) {
        for (int j = 0; j < grid.ny; ++j) transform.transformLine(distances, grid.index(0, j, k), 1, grid.nx);
    }
    for (int k = 0; k < grid.nz; ++k) {
        for (int i = 0; i < grid.nx; ++i) {
            transform.transformLine(distances, grid.index(i, 0, k), grid.rowStride(), grid.ny);
        }
    }
    for (int j = 0; j < grid.ny; ++j) {
        for (int i = 0; i < grid.nx; ++i) {
            transform.transformLine(distances, grid.index(i, j, 0), grid.layerStride(), grid.nz);
        }
    }
    return distances;
}

void markSurface(const std::vector<Vec3>& triangles, Vec3 gridCorner, double cellMetres, const Grid& grid,
                 std::vector<Cell>& cells) {
    auto cellAlong = [&](double metres, int count) {
        return std::min(std::max(static_cast<int>(metres / cellMetres), 0), count - 1);
    };
    forEachSurfacePoint(triangles, 0.75 * cellMetres, [&](Vec3 p) {
        const int i = cellAlong(p.x - gridCorner.x, grid.nx);
        const int j = cellAlong(p.y - gridCorner.y, grid.ny);
        const int k = cellAlong(p.z - gridCorner.z, grid.nz);
        cells[grid.index(i, j, k)] = Cell::Surface;
    });
}

void floodOutsideFromBorder(const Grid& grid, std::vector<Cell>& cells) {
    std::vector<size_t> toVisit;
    auto visit = [&](int i, int j, int k) {
        if (i < 0 || j < 0 || k < 0 || i >= grid.nx || j >= grid.ny || k >= grid.nz) return;
        const size_t at = grid.index(i, j, k);
        if (cells[at] != Cell::Unknown) return;
        cells[at] = Cell::Outside;
        toVisit.push_back(at);
    };
    for (int k = 0; k < grid.nz; ++k) {
        for (int j = 0; j < grid.ny; ++j) {
            for (int i = 0; i < grid.nx; ++i) {
                const bool isOnBorder =
                    i == 0 || j == 0 || k == 0 || i == grid.nx - 1 || j == grid.ny - 1 || k == grid.nz - 1;
                if (isOnBorder) visit(i, j, k);
            }
        }
    }
    while (!toVisit.empty()) {
        const size_t at = toVisit.back();
        toVisit.pop_back();
        const int i = static_cast<int>(at % grid.rowStride());
        const int j = static_cast<int>(at / grid.rowStride() % grid.ny);
        const int k = static_cast<int>(at / grid.layerStride());
        visit(i - 1, j, k);
        visit(i + 1, j, k);
        visit(i, j - 1, k);
        visit(i, j + 1, k);
        visit(i, j, k - 1);
        visit(i, j, k + 1);
    }
}

std::vector<float> signedDistancesInMetres(const std::vector<Cell>& cells, const Grid& grid, double cellMetres) {
    const int kCellsFromOutsideToSurface = 1;
    std::vector<char> isOutside(cells.size());
    std::vector<char> isSolid(cells.size());
    for (size_t i = 0; i < cells.size(); ++i) {
        isOutside[i] = cells[i] == Cell::Outside;
        isSolid[i] = !isOutside[i];
    }
    const std::vector<float> squaredCellsToSolid = squaredDistancesInCells(isSolid, grid);
    const std::vector<float> squaredCellsToOutside = squaredDistancesInCells(isOutside, grid);
    std::vector<float> distances(cells.size());
    for (size_t i = 0; i < cells.size(); ++i) {
        const double distance =
            isOutside[i] ? cellMetres * std::sqrt(squaredCellsToSolid[i])
                         : -cellMetres * (std::sqrt(squaredCellsToOutside[i]) - kCellsFromOutsideToSurface);
        distances[i] = static_cast<float>(distance);
    }
    return distances;
}

double mix(double a, double b, double fraction) {
    return a + (b - a) * fraction;
}

double interpolated(const DistanceField& field, Vec3 positionInCells) {
    const int i = std::min(static_cast<int>(positionInCells.x), field.nx - 2);
    const int j = std::min(static_cast<int>(positionInCells.y), field.ny - 2);
    const int k = std::min(static_cast<int>(positionInCells.z), field.nz - 2);
    const double fractionX = positionInCells.x - i;
    const double fractionY = positionInCells.y - j;
    const double fractionZ = positionInCells.z - k;
    const Grid grid{field.nx, field.ny, field.nz};
    const size_t row = grid.rowStride();
    const size_t layer = grid.layerStride();
    const float* corner = &field.distancesMetres[grid.index(i, j, k)];
    auto alongX = [&](size_t offset) {
        return corner[offset] + (corner[offset + 1] - corner[offset]) * fractionX;
    };
    const double front = mix(alongX(0), alongX(row), fractionY);
    const double back = mix(alongX(layer), alongX(layer + row), fractionY);
    return mix(front, back, fractionZ);
}

Mat4 inverseOfRigid(const Mat4& m) {
    Mat4 out;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) out.at(row, column) = m.at(column, row);
    }
    for (int row = 0; row < 3; ++row) {
        out.at(row, 3) = -(out.at(row, 0) * m.at(0, 3) + out.at(row, 1) * m.at(1, 3) + out.at(row, 2) * m.at(2, 3));
    }
    return out;
}

int64_t cubeKey(Vec3 p, double cubeMetres) {
    const int kBitsPerAxis = 21;
    auto cubeAlong = [&](double x) {
        return static_cast<int64_t>(std::floor(x / cubeMetres)) & ((1 << kBitsPerAxis) - 1);
    };
    return cubeAlong(p.x) | (cubeAlong(p.y) << kBitsPerAxis) | (cubeAlong(p.z) << (2 * kBitsPerAxis));
}

std::vector<Vec3> trianglesOf(const Link& link, const std::map<std::string, Mesh>& meshes) {
    std::vector<Vec3> triangles;
    for (const Visual& visual : link.visuals) {
        const auto found = meshes.find(visual.meshPath);
        if (found == meshes.end()) continue;
        const std::vector<float>& vertices = found->second.vertices;
        for (size_t v = 0; v < vertices.size(); v += kFloatsPerVertex) {
            triangles.push_back(transformPoint(visual.linkFromMesh, {vertices[v], vertices[v + 1], vertices[v + 2]}));
        }
    }
    return triangles;
}

struct Box {
    Vec3 low{1e300, 1e300, 1e300};
    Vec3 high{-1e300, -1e300, -1e300};

    void add(Vec3 p) {
        low = minPerAxis(low, p);
        high = maxPerAxis(high, p);
    }
    Vec3 centre() const { return (low + high) * 0.5; }
};

}

std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacingMetres) {
    std::vector<Vec3> points;
    if (!(spacingMetres > 0)) return points;
    forEachSurfacePoint(triangles, spacingMetres, [&](Vec3 p) { points.push_back(p); });
    return points;
}

DistanceField makeDistanceField(const std::vector<Vec3>& triangles, double cellMetres) {
    DistanceField field;
    field.cellMetres = cellMetres;
    if (triangles.size() < 3 || !(cellMetres > 0)) return field;

    field.solidLow = triangles[0];
    field.solidHigh = triangles[0];
    for (const Vec3& p : triangles) {
        field.solidLow = minPerAxis(field.solidLow, p);
        field.solidHigh = maxPerAxis(field.solidHigh, p);
    }
    const Vec3 size = field.solidHigh - field.solidLow;
    auto cellsAcross = [&](double metres) {
        return static_cast<int>(std::floor(metres / cellMetres)) + 1 + 2 * kPaddingCells;
    };
    const Grid grid{cellsAcross(size.x), cellsAcross(size.y), cellsAcross(size.z)};
    const double padding = kPaddingCells * cellMetres;
    const Vec3 gridCorner = field.solidLow - Vec3{padding, padding, padding};
    field.nx = grid.nx;
    field.ny = grid.ny;
    field.nz = grid.nz;
    field.firstCellCentre = gridCorner + Vec3{cellMetres / 2, cellMetres / 2, cellMetres / 2};

    std::vector<Cell> cells(grid.cellCount(), Cell::Unknown);
    markSurface(triangles, gridCorner, cellMetres, grid, cells);
    floodOutsideFromBorder(grid, cells);
    field.distancesMetres = signedDistancesInMetres(cells, grid, cellMetres);
    return field;
}

double DistanceField::distanceAt(Vec3 p) const {
    if (distancesMetres.empty()) return 1e9;
    const Vec3 fromFirstCell = p - firstCellCentre;
    const Vec3 inCells{fromFirstCell.x / cellMetres, fromFirstCell.y / cellMetres, fromFirstCell.z / cellMetres};
    const Vec3 clampedInCells = minPerAxis(maxPerAxis(inCells, {0, 0, 0}), {nx - 1.0, ny - 1.0, nz - 1.0});
    const double fromClamped = interpolated(*this, clampedInCells);
    const bool isInsideGrid =
        inCells.x == clampedInCells.x && inCells.y == clampedInCells.y && inCells.z == clampedInCells.z;
    if (isInsideGrid) return fromClamped;

    const double toClamped = cellMetres * length(inCells - clampedInCells);
    const double leastByClampedPoint = std::sqrt(fromClamped * fromClamped + toClamped * toClamped);
    const double leastByBoundingBox = length(maxPerAxis(maxPerAxis(solidLow - p, p - solidHigh), {0, 0, 0}));
    return std::max(leastByBoundingBox, leastByClampedPoint);
}

SelfCollision::SelfCollision(const Robot& robot, const std::map<std::string, Mesh>& meshes) {
    std::vector<int> links;
    std::vector<std::vector<Vec3>> surfaces;
    for (size_t l = 0; l < robot.links.size(); ++l) {
        std::vector<Vec3> triangles = trianglesOf(robot.links[l], meshes);
        if (triangles.size() < 3) continue;
        links.push_back(static_cast<int>(l));
        surfaces.push_back(std::move(triangles));
    }

    solids_.resize(links.size());
    std::vector<std::thread> builders;
    for (size_t s = 0; s < solids_.size(); ++s) {
        builders.emplace_back([&, s] { solids_[s] = buildSolid(links[s], surfaces[s]); });
    }
    for (std::thread& builder : builders) builder.join();

    pairs_.resize(solids_.size() * solids_.size());
    for (size_t s = 0; s < solids_.size(); ++s) pairOf(s, s).isCompared = false;
    for (const Joint& joint : robot.joints) setCompared(joint.parent, joint.child, false);
}

SelfCollision::Solid SelfCollision::buildSolid(int link, const std::vector<Vec3>& triangles) {
    Solid solid;
    solid.link = link;
    solid.field = makeDistanceField(triangles, kCellMetres);
    solid.clusters = clusterSurfacePoints(triangles, solid.field);

    Box solidBox;
    for (Cluster& cluster : solid.clusters) {
        Box box;
        for (const Vec3& p : cluster.points) box.add(p);
        cluster.bounds.centre = box.centre();
        for (const Vec3& p : cluster.points) {
            cluster.bounds.radius = std::max(cluster.bounds.radius, length(p - cluster.bounds.centre));
        }
        solidBox.add(box.low);
        solidBox.add(box.high);
    }
    solid.bounds.centre = solidBox.centre();
    for (const Cluster& cluster : solid.clusters) {
        const double reach = length(cluster.bounds.centre - solid.bounds.centre) + cluster.bounds.radius;
        solid.bounds.radius = std::max(solid.bounds.radius, reach);
    }
    return solid;
}

std::vector<SelfCollision::Cluster> SelfCollision::clusterSurfacePoints(const std::vector<Vec3>& triangles,
                                                                        const DistanceField& field) {
    std::vector<Cluster> clusters;
    std::unordered_set<int64_t> cubesWithPoint;
    std::unordered_map<int64_t, size_t> clusterOfCube;
    forEachSurfacePoint(triangles, kPointSpacingMetres / 2, [&](Vec3 p) {
        const bool isFirstInCube = cubesWithPoint.insert(cubeKey(p, kPointSpacingMetres)).second;
        if (!isFirstInCube) return;
        const bool isDeepInside = field.distanceAt(p) < -1.5 * kCellMetres;
        if (isDeepInside) return;
        const auto [cluster, isNew] = clusterOfCube.emplace(cubeKey(p, kClusterMetres), clusters.size());
        if (isNew) clusters.emplace_back();
        clusters[cluster->second].points.push_back(p);
    });
    return clusters;
}

std::optional<size_t> SelfCollision::solidOfLink(int link) const {
    for (size_t s = 0; s < solids_.size(); ++s) {
        if (solids_[s].link == link) return s;
    }
    return std::nullopt;
}

void SelfCollision::setCompared(int linkA, int linkB, bool compared) {
    const std::optional<size_t> a = solidOfLink(linkA);
    const std::optional<size_t> b = solidOfLink(linkB);
    if (!a || !b || a == b) return;
    pairOf(*a, *b).isCompared = compared;
    pairOf(*b, *a).isCompared = compared;
}

bool SelfCollision::isCompared(int linkA, int linkB) const {
    const std::optional<size_t> a = solidOfLink(linkA);
    const std::optional<size_t> b = solidOfLink(linkB);
    return a && b && pairOf(*a, *b).isCompared;
}

std::vector<int> SelfCollision::links() const {
    std::vector<int> links;
    for (const Solid& solid : solids_) links.push_back(solid.link);
    return links;
}

double SelfCollision::distanceFromPointsToSurface(const Solid& points, const Solid& surface,
                                                  const Mat4& pointsToSurface, double limitMetres) {
    const DistanceField& field = surface.field;
    const double fieldError = 2 * field.cellMetres;
    double nearest = limitMetres;
    auto isFartherThanNearest = [&](const Sphere& sphere) {
        return field.distanceAt(transformPoint(pointsToSurface, sphere.centre)) - sphere.radius - fieldError >= nearest;
    };
    if (isFartherThanNearest(points.bounds)) return nearest;
    for (const Cluster& cluster : points.clusters) {
        if (isFartherThanNearest(cluster.bounds)) continue;
        for (const Vec3& p : cluster.points) {
            nearest = std::min(nearest, field.distanceAt(transformPoint(pointsToSurface, p)));
        }
    }
    return nearest;
}

SelfCollision::Nearest SelfCollision::nearest(const std::vector<Mat4>& linkPoses, double limitMetres) const {
    Nearest best;
    best.distanceMetres = limitMetres;
    const size_t solidCount = solids_.size();
    std::vector<Mat4> worldToSolid(solidCount);
    for (size_t s = 0; s < solidCount; ++s) worldToSolid[s] = inverseOfRigid(linkPoses[solids_[s].link]);
    for (size_t a = 0; a < solidCount; ++a) {
        for (size_t b = 0; b < solidCount; ++b) {
            const Pair& pair = pairOf(a, b);
            if (!pair.isCompared) continue;
            const Mat4 aToB = worldToSolid[b] * linkPoses[solids_[a].link];
            const double limit = best.distanceMetres - pair.ignoredMetres;
            const double distance = distanceFromPointsToSurface(solids_[a], solids_[b], aToB, limit);
            const double distanceAfterIgnoring = distance + pair.ignoredMetres;
            if (distance < limit) best = {distanceAfterIgnoring, solids_[a].link, solids_[b].link};
        }
    }
    return best;
}

void SelfCollision::ignoreContactsAlreadyIn(const std::vector<Mat4>& linkPoses, double clearanceMetres) {
    const double kExtraMetres = 0.0005;
    for (Pair& pair : pairs_) pair.ignoredMetres = 0;
    for (size_t a = 0; a < solids_.size(); ++a) {
        for (size_t b = a + 1; b < solids_.size(); ++b) {
            if (!pairOf(a, b).isCompared) continue;
            const Mat4 aToB = inverseOfRigid(linkPoses[solids_[b].link]) * linkPoses[solids_[a].link];
            const Mat4 bToA = inverseOfRigid(aToB);
            const double aPointsToB = distanceFromPointsToSurface(solids_[a], solids_[b], aToB, clearanceMetres);
            const double bPointsToA = distanceFromPointsToSurface(solids_[b], solids_[a], bToA, clearanceMetres);
            const double distance = std::min(aPointsToB, bPointsToA);
            if (distance >= clearanceMetres) continue;
            const double ignoredMetres = clearanceMetres - distance + kExtraMetres;
            pairOf(a, b).ignoredMetres = ignoredMetres;
            pairOf(b, a).ignoredMetres = ignoredMetres;
        }
    }
}
