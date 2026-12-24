#pragma once

#include <string>
#include <vector>

#include "math3d.h"

struct Mesh {
    std::vector<float> vertices;
    Vec3 low, high;

    size_t triangleCount() const { return vertices.size() / 18; }
};

bool loadStl(const std::string& path, Mesh& mesh, std::string& error);

void smoothNormals(Mesh& mesh, double creaseDegrees);

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directions);
