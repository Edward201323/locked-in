#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "math3d.h"

class NormalStore;

const size_t kFloatsBeforeNormal = 3;
const size_t kFloatsPerVertex = 6;
const size_t kFloatsPerTriangle = 3 * kFloatsPerVertex;

struct Mesh {
    std::vector<float> vertices;
    Vec3 low, high;
    uint64_t fingerprint = 0;

    size_t triangleCount() const { return vertices.size() / kFloatsPerTriangle; }
};

bool loadStl(const std::string& path, Mesh& mesh, std::string& error);
bool loadStl(const std::string& path, Mesh& mesh, const NormalStore& store, bool& usedStore, std::string& error);

uint64_t fingerprint(const char* data, size_t size);

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directionCount);
