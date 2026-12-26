#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "math3d.h"
#include "stl.h"
#include "urdf.h"

struct Grid {
    int nx = 0, ny = 0, nz = 0;

    size_t rowStride() const { return nx; }
    size_t layerStride() const { return static_cast<size_t>(nx) * ny; }
    size_t cellCount() const { return layerStride() * nz; }
    size_t index(int i, int j, int k) const { return k * layerStride() + j * rowStride() + i; }
};

struct DistanceField {
    Vec3 firstCellCentre;
    double cellMetres = 0;
    Grid grid;
    std::vector<float> distancesMetres;
    Vec3 solidLow, solidHigh;

    double distanceAt(Vec3 p) const;
};

DistanceField makeDistanceField(const std::vector<Vec3>& triangles, double cellMetres);

class SelfCollision {
public:
    SelfCollision(const Robot& robot, const std::map<std::string, Mesh>& meshes);

    struct Nearest {
        double distanceMetres = 0;
        int linkA = -1, linkB = -1;
    };
    Nearest nearest(const std::vector<Mat4>& linkPoses, double limitMetres = kSearchLimitMetres) const;

    static constexpr double kSearchLimitMetres = 0.03;

    // The highest thing the links stand over, within `radius` of a place seen from above.
    using HighestWithin = std::function<double(double x, double y, double radius)>;
    // How far the links' surfaces go below that at the worst, or `atLeast` if it is no more than that.
    double deepestBelow(const HighestWithin& highestWithin, const std::vector<Mat4>& linkPoses, int linkLeftOut,
                        double atLeast) const;

    void ignoreContactsAlreadyIn(const std::vector<Mat4>& linkPoses, double clearanceMetres);

    void setCompared(int linkA, int linkB, bool compared);
    bool isCompared(int linkA, int linkB) const;
    std::vector<int> links() const;

private:
    struct Sphere {
        Vec3 centre;
        double radius = 0;
    };
    struct Cluster {
        Sphere bounds;
        std::vector<Vec3> points;
    };
    struct Solid {
        int link = -1;
        DistanceField field;
        Sphere bounds;
        std::vector<Cluster> clusters;
    };
    struct Pair {
        bool isCompared = true;
        double ignoredMetres = 0;
    };

    static Solid buildSolid(int link, const std::vector<Vec3>& triangles);
    static std::vector<Cluster> clusterSurfacePoints(const std::vector<Vec3>& triangles, const DistanceField& field);
    static double distanceFromPointsToSurface(const Solid& points, const Solid& surface, const Mat4& pointsToSurface,
                                              double limitMetres);

    std::optional<size_t> solidOfLink(int link) const;
    Pair& pairOf(size_t a, size_t b) { return pairs_[a * solids_.size() + b]; }
    const Pair& pairOf(size_t a, size_t b) const { return pairs_[a * solids_.size() + b]; }

    std::vector<Solid> solids_;
    std::vector<Pair> pairs_;
};
