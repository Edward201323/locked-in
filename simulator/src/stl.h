#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "math3d.h"

struct Mesh {
    std::vector<float> vertices;
    Vec3 low, high;
    uint64_t fingerprint = 0;  // of the bytes of the file it was loaded from

    size_t triangleCount() const { return vertices.size() / 18; }
};

// Every corner gets the normal of its triangle, or, if the store has them for this file, its smooth one. That is told by `smooth`.
class NormalStore;
bool loadStl(const std::string& path, Mesh& mesh, std::string& error, const NormalStore* store = nullptr, bool* smooth = nullptr);

// A number that differs, as good as certainly, between any two pieces of data. It is no protection against someone who sets
// out to make two that agree.
uint64_t fingerprint(const char* data, size_t size);

// Gives every corner the normal of the surface it came from: flat faces come out flat, round ones round. An edge that turns by
// more than `creaseDegrees` stays an edge, up to where it fades out at an end; one that turns by less does too if the surfaces
// beside it really meet at an angle. Slivers folded out of a surface by the CAD program are lit as a part of it.
void smoothNormals(Mesh& mesh, double creaseDegrees);

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directions);
