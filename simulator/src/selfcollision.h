#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "math3d.h"
#include "stl.h"
#include "urdf.h"

struct DistanceField {
    Vec3 low;
    double cell = 0;
    int nx = 0, ny = 0, nz = 0;
    std::vector<float> values;
    Vec3 solidLow, solidHigh;

    double at(Vec3 p) const;
};

std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacingMetres);

DistanceField makeDistanceField(const std::vector<Vec3>& triangles, double cellMetres);

class SelfCollision {
public:
    SelfCollision(const Robot& robot, const std::map<std::string, Mesh>& meshes);

    struct Nearest {
        double distance = 0;
        int linkA = -1, linkB = -1;
    };
    Nearest nearest(const std::vector<Mat4>& linkPoses, double limitMetres = kFar) const;

    static constexpr double kFar = 0.03;

    void forgive(const std::vector<Mat4>& linkPoses, double clearanceMetres);

    void setCompared(int linkA, int linkB, bool compared);
    bool compared(int linkA, int linkB) const;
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
        double forgivenMetres = 0;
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
