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
void forEachSurfacePoint(const std::vector<Vec3>& triangles, double spacing, Visit visit) {
    for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
        const Vec3 a = triangles[t], b = triangles[t + 1], c = triangles[t + 2];
        const double longestSide = std::max({length(b - a), length(c - b), length(a - c)});
        const bool isUsable = longestSide < 1e6;
        if (!isUsable) continue;
        const int n = std::max(1, static_cast<int>(std::ceil(longestSide / spacing)));
        for (int i = 0; i <= n; ++i) {
            for (int j = 0; i + j <= n; ++j) {
                visit(a + (b - a) * (static_cast<double>(i) / n) + (c - a) * (static_cast<double>(j) / n));
            }
        }
    }
}

class SquaredDistanceSweep {
public:
    explicit SquaredDistanceSweep(int longestLine)
        : values_(longestLine), centres_(longestLine), regionStarts_(longestLine + 1) {}

    void run(std::vector<float>& distances, size_t first, size_t stride, int count) {
        for (int q = 0; q < count; ++q) values_[q] = distances[first + q * stride];
        findLowestParabolas(count);
        int region = 0;
        for (int q = 0; q < count; ++q) {
            while (regionStarts_[region + 1] < q) ++region;
            const int centre = centres_[region];
            distances[first + q * stride] =
                static_cast<float>(static_cast<double>(q - centre) * (q - centre) + values_[centre]);
        }
    }

    static constexpr double kNever = 1e12;

private:
    void findLowestParabolas(int count) {
        int last = 0;
        centres_[0] = 0;
        regionStarts_[0] = -kNever;
        regionStarts_[1] = kNever;
        for (int q = 1; q < count; ++q) {
            double crossing = crossingOfParabolas(q, centres_[last]);
            while (crossing <= regionStarts_[last]) {
                --last;
                crossing = crossingOfParabolas(q, centres_[last]);
            }
            ++last;
            centres_[last] = q;
            regionStarts_[last] = crossing;
            regionStarts_[last + 1] = kNever;
        }
    }

    double crossingOfParabolas(int right, int left) const {
        return ((values_[right] + static_cast<double>(right) * right) -
                (values_[left] + static_cast<double>(left) * left)) /
               (2.0 * (right - left));
    }

    std::vector<double> values_;
    std::vector<int> centres_;
    std::vector<double> regionStarts_;
};

std::vector<float> squaredCellDistancesTo(const std::vector<char>& isTarget, const Grid& grid) {
    std::vector<float> distances(isTarget.size());
    for (size_t i = 0; i < distances.size(); ++i) {
        distances[i] = isTarget[i] ? 0 : static_cast<float>(SquaredDistanceSweep::kNever);
    }
    SquaredDistanceSweep sweep(std::max({grid.nx, grid.ny, grid.nz}));
    for (int k = 0; k < grid.nz; ++k) {
        for (int j = 0; j < grid.ny; ++j) sweep.run(distances, grid.index(0, j, k), 1, grid.nx);
    }
    for (int k = 0; k < grid.nz; ++k) {
        for (int i = 0; i < grid.nx; ++i) sweep.run(distances, grid.index(i, 0, k), grid.rowStride(), grid.ny);
    }
    for (int j = 0; j < grid.ny; ++j) {
        for (int i = 0; i < grid.nx; ++i) sweep.run(distances, grid.index(i, j, 0), grid.layerStride(), grid.nz);
    }
    return distances;
}

void markSurface(const std::vector<Vec3>& triangles, Vec3 gridCorner, double cell, const Grid& grid,
                 std::vector<Cell>& cells) {
    auto cellAlong = [&](double distance, int count) {
        return std::min(std::max(static_cast<int>(distance / cell), 0), count - 1);
    };
    forEachSurfacePoint(triangles, 0.75 * cell, [&](Vec3 p) {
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

std::vector<float> signedDistances(const std::vector<Cell>& cells, const Grid& grid, double cell) {
    std::vector<char> isOutside(cells.size());
    std::vector<char> isSolid(cells.size());
    for (size_t at = 0; at < cells.size(); ++at) {
        isOutside[at] = cells[at] == Cell::Outside;
        isSolid[at] = !isOutside[at];
    }
    const std::vector<float> toSolid = squaredCellDistancesTo(isSolid, grid);
    const std::vector<float> toOutside = squaredCellDistancesTo(isOutside, grid);
    std::vector<float> distances(cells.size());
    for (size_t at = 0; at < cells.size(); ++at) {
        const double distance =
            isOutside[at] ? cell * std::sqrt(toSolid[at]) : -cell * (std::sqrt(toOutside[at]) - 1);
        distances[at] = static_cast<float>(distance);
    }
    return distances;
}

double mix(double a, double b, double part) {
    return a + (b - a) * part;
}

double interpolated(const DistanceField& field, Vec3 cellPosition) {
    const int i = std::min(static_cast<int>(cellPosition.x), field.nx - 2);
    const int j = std::min(static_cast<int>(cellPosition.y), field.ny - 2);
    const int k = std::min(static_cast<int>(cellPosition.z), field.nz - 2);
    const double partX = cellPosition.x - i;
    const double partY = cellPosition.y - j;
    const double partZ = cellPosition.z - k;
    const Grid grid{field.nx, field.ny, field.nz};
    const size_t row = grid.rowStride();
    const size_t layer = grid.layerStride();
    const float* corner = &field.values[grid.index(i, j, k)];
    auto alongX = [&](size_t offset) {
        return corner[offset] + (corner[offset + 1] - corner[offset]) * partX;
    };
    const double front = mix(alongX(0), alongX(row), partY);
    const double back = mix(alongX(layer), alongX(layer + row), partY);
    return mix(front, back, partZ);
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

int64_t cubeKey(Vec3 p, double cubeSize) {
    const int kBitsPerAxis = 21;
    auto cubeAlong = [&](double x) {
        return static_cast<int64_t>(std::floor(x / cubeSize)) & ((1 << kBitsPerAxis) - 1);
    };
    return cubeAlong(p.x) | (cubeAlong(p.y) << kBitsPerAxis) | (cubeAlong(p.z) << (2 * kBitsPerAxis));
}

std::vector<Vec3> trianglesOf(const Link& link, const std::map<std::string, Mesh>& meshes) {
    std::vector<Vec3> triangles;
    for (const Visual& visual : link.visuals) {
        const auto found = meshes.find(visual.meshPath);
        if (found == meshes.end()) continue;
        const std::vector<float>& vertices = found->second.vertices;
        for (size_t v = 0; v + 5 < vertices.size(); v += 6) {
            triangles.push_back(transformPoint(visual.origin, {vertices[v], vertices[v + 1], vertices[v + 2]}));
        }
    }
    return triangles;
}

}

std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacing) {
    std::vector<Vec3> points;
    if (!(spacing > 0)) return points;
    forEachSurfacePoint(triangles, spacing, [&](Vec3 p) { points.push_back(p); });
    return points;
}

DistanceField makeDistanceField(const std::vector<Vec3>& triangles, double cell) {
    DistanceField field;
    field.cell = cell;
    if (triangles.size() < 3 || !(cell > 0)) return field;

    field.solidLow = triangles[0];
    field.solidHigh = triangles[0];
    for (const Vec3& p : triangles) {
        field.solidLow = minPerAxis(field.solidLow, p);
        field.solidHigh = maxPerAxis(field.solidHigh, p);
    }
    const Vec3 size = field.solidHigh - field.solidLow;
    auto cellsAcross = [&](double metres) {
        return static_cast<int>(std::floor(metres / cell)) + 1 + 2 * kPaddingCells;
    };
    const Grid grid{cellsAcross(size.x), cellsAcross(size.y), cellsAcross(size.z)};
    const double padding = kPaddingCells * cell;
    const Vec3 gridCorner = field.solidLow - Vec3{padding, padding, padding};
    field.nx = grid.nx;
    field.ny = grid.ny;
    field.nz = grid.nz;
    field.low = gridCorner + Vec3{cell / 2, cell / 2, cell / 2};

    std::vector<Cell> cells(grid.cellCount(), Cell::Unknown);
    markSurface(triangles, gridCorner, cell, grid, cells);
    floodOutsideFromBorder(grid, cells);
    field.values = signedDistances(cells, grid, cell);
    return field;
}

double DistanceField::at(Vec3 p) const {
    if (values.empty()) return 1e9;
    const Vec3 inCells{(p.x - low.x) / cell, (p.y - low.y) / cell, (p.z - low.z) / cell};
    const Vec3 onGrid = minPerAxis(maxPerAxis(inCells, {0, 0, 0}), {nx - 1.0, ny - 1.0, nz - 1.0});
    const double distanceOnGrid = interpolated(*this, onGrid);
    const bool isInsideGrid = inCells.x == onGrid.x && inCells.y == onGrid.y && inCells.z == onGrid.z;
    if (isInsideGrid) return distanceOnGrid;

    const double beyondGrid = cell * length(inCells - onGrid);
    const double acrossGridEdge =
        distanceOnGrid > 0 ? std::sqrt(distanceOnGrid * distanceOnGrid + beyondGrid * beyondGrid) : beyondGrid;
    const Vec3 outsideSolid = maxPerAxis(maxPerAxis(solidLow - p, p - solidHigh), {0, 0, 0});
    return std::max(length(outsideSolid), acrossGridEdge);
}

SelfCollision::SelfCollision(const Robot& robot, const std::map<std::string, Mesh>& meshes) {
    std::vector<std::vector<Vec3>> surfaces;
    for (size_t l = 0; l < robot.links.size(); ++l) {
        std::vector<Vec3> triangles = trianglesOf(robot.links[l], meshes);
        if (triangles.size() < 3) continue;
        solids_.emplace_back();
        solids_.back().link = static_cast<int>(l);
        surfaces.push_back(std::move(triangles));
    }

    std::vector<std::thread> builders;
    for (size_t s = 0; s < solids_.size(); ++s) {
        builders.emplace_back([&, s] { buildSolid(surfaces[s], solids_[s]); });
    }
    for (std::thread& builder : builders) builder.join();

    pairs_.resize(solids_.size() * solids_.size());
    for (size_t s = 0; s < solids_.size(); ++s) pair(s, s).compared = false;
    for (const Joint& joint : robot.joints) setCompared(joint.parent, joint.child, false);
}

void SelfCollision::buildSolid(const std::vector<Vec3>& triangles, Solid& solid) {
    solid.field = makeDistanceField(triangles, kCellMetres);

    std::unordered_set<int64_t> cubesWithPoint;
    std::unordered_map<int64_t, size_t> clusterOfCube;
    forEachSurfacePoint(triangles, kPointSpacingMetres / 2, [&](Vec3 p) {
        const bool isFirstInCube = cubesWithPoint.insert(cubeKey(p, kPointSpacingMetres)).second;
        if (!isFirstInCube) return;
        const bool isDeepInside = solid.field.at(p) < -1.5 * kCellMetres;
        if (isDeepInside) return;
        const auto [cluster, isNew] = clusterOfCube.emplace(cubeKey(p, kClusterMetres), solid.clusters.size());
        if (isNew) solid.clusters.emplace_back();
        solid.clusters[cluster->second].points.push_back(p);
    });

    Vec3 low{1e300, 1e300, 1e300};
    Vec3 high{-1e300, -1e300, -1e300};
    for (Cluster& cluster : solid.clusters) {
        Vec3 clusterLow = cluster.points[0];
        Vec3 clusterHigh = cluster.points[0];
        for (const Vec3& p : cluster.points) {
            clusterLow = minPerAxis(clusterLow, p);
            clusterHigh = maxPerAxis(clusterHigh, p);
        }
        cluster.middle = (clusterLow + clusterHigh) * 0.5;
        for (const Vec3& p : cluster.points) cluster.radius = std::max(cluster.radius, length(p - cluster.middle));
        low = minPerAxis(low, clusterLow);
        high = maxPerAxis(high, clusterHigh);
    }
    solid.middle = (low + high) * 0.5;
    for (const Cluster& cluster : solid.clusters) {
        solid.radius = std::max(solid.radius, length(cluster.middle - solid.middle) + cluster.radius);
    }
}

void SelfCollision::setCompared(int linkA, int linkB, bool compared) {
    if (linkA == linkB) return;
    for (size_t a = 0; a < solids_.size(); ++a) {
        for (size_t b = 0; b < solids_.size(); ++b) {
            if (solids_[a].link != linkA || solids_[b].link != linkB) continue;
            pair(a, b).compared = compared;
            pair(b, a).compared = compared;
        }
    }
}

bool SelfCollision::compared(int linkA, int linkB) const {
    for (size_t a = 0; a < solids_.size(); ++a) {
        for (size_t b = 0; b < solids_.size(); ++b) {
            if (solids_[a].link == linkA && solids_[b].link == linkB) return pair(a, b).compared;
        }
    }
    return false;
}

std::vector<int> SelfCollision::links() const {
    std::vector<int> out;
    for (const Solid& solid : solids_) out.push_back(solid.link);
    return out;
}

double SelfCollision::distanceBetween(const Solid& points, const Solid& surface, const Mat4& pointsToSurface,
                                      double within) {
    const DistanceField& field = surface.field;
    const double fieldError = 2 * field.cell;
    auto isTooFar = [&](Vec3 middle, double radius, double nearest) {
        return field.at(transformPoint(pointsToSurface, middle)) - radius - fieldError >= nearest;
    };
    double nearest = within;
    if (isTooFar(points.middle, points.radius, nearest)) return nearest;
    for (const Cluster& cluster : points.clusters) {
        if (isTooFar(cluster.middle, cluster.radius, nearest)) continue;
        for (const Vec3& p : cluster.points) {
            nearest = std::min(nearest, field.at(transformPoint(pointsToSurface, p)));
        }
    }
    return nearest;
}

SelfCollision::Nearest SelfCollision::nearest(const std::vector<Mat4>& world, double within) const {
    Nearest best;
    best.distance = within;
    const size_t n = solids_.size();
    std::vector<Mat4> fromWorld(n);
    for (size_t s = 0; s < n; ++s) fromWorld[s] = inverseOfRigid(world[solids_[s].link]);
    for (size_t a = 0; a < n; ++a) {
        for (size_t b = 0; b < n; ++b) {
            if (!pair(a, b).compared) continue;
            const double forgiven = pair(a, b).forgivenMetres;
            const Mat4 aToB = fromWorld[b] * world[solids_[a].link];
            const double distance = distanceBetween(solids_[a], solids_[b], aToB, best.distance - forgiven);
            if (distance < best.distance - forgiven) best = {distance + forgiven, solids_[a].link, solids_[b].link};
        }
    }
    return best;
}

void SelfCollision::forgive(const std::vector<Mat4>& world, double clearance) {
    const double kExtraMetres = 0.0005;
    for (Pair& pair : pairs_) pair.forgivenMetres = 0;
    for (size_t a = 0; a < solids_.size(); ++a) {
        for (size_t b = a + 1; b < solids_.size(); ++b) {
            if (!pair(a, b).compared) continue;
            const Mat4 aToB = inverseOfRigid(world[solids_[b].link]) * world[solids_[a].link];
            const double aPointsToB = distanceBetween(solids_[a], solids_[b], aToB, clearance);
            const double bPointsToA = distanceBetween(solids_[b], solids_[a], inverseOfRigid(aToB), clearance);
            const double distance = std::min(aPointsToB, bPointsToA);
            if (distance >= clearance) continue;
            const double forgiven = clearance - distance + kExtraMetres;
            pair(a, b).forgivenMetres = forgiven;
            pair(b, a).forgivenMetres = forgiven;
        }
    }
}
