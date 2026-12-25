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

// Gives every corner the normal of the surface it came from: flat faces come out flat, round ones round. An edge that turns by
// more than `creaseDegrees` always stays an edge; one that turns by less does too if the surfaces beside it really meet at
// an angle.
void smoothNormals(Mesh& mesh, double creaseDegrees);

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directions);
