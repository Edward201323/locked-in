#pragma once

#include <map>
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

std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacing);

DistanceField makeDistanceField(const std::vector<Vec3>& triangles, double cell);

class SelfCollision {
public:
    SelfCollision(const Robot& robot, const std::map<std::string, Mesh>& meshes);

    struct Nearest {
        double distance = 0;
        int linkA = -1, linkB = -1;
    };
    Nearest nearest(const std::vector<Mat4>& world, double within = kFar) const;

    static constexpr double kFar = 0.03;

    void forgive(const std::vector<Mat4>& world, double clearance);

    void setCompared(int linkA, int linkB, bool compared);
    bool compared(int linkA, int linkB) const;
    std::vector<int> links() const;

private:
    struct Cluster {
        Vec3 middle;
        double radius = 0;
        std::vector<Vec3> points;
    };
    struct Solid {
        int link = -1;
        DistanceField field;
        Vec3 middle;
        double radius = 0;
        std::vector<Cluster> clusters;
    };
    struct Pair {
        bool compared = true;
        double forgivenMetres = 0;
    };

    static void buildSolid(const std::vector<Vec3>& triangles, Solid& solid);
    static double distanceBetween(const Solid& points, const Solid& surface, const Mat4& pointsToSurface,
                                  double within);

    Pair& pair(size_t a, size_t b) { return pairs_[a * solids_.size() + b]; }
    const Pair& pair(size_t a, size_t b) const { return pairs_[a * solids_.size() + b]; }

    std::vector<Solid> solids_;
    std::vector<Pair> pairs_;
};
