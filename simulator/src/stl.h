#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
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

bool parseStl(const std::string& data, Mesh& mesh, std::string& troubleAfterFileName);

struct BinaryStl {
    size_t trianglesPromised = 0;
    size_t trianglesPresent = 0;
    size_t bytesPromised = 0;
};
std::optional<BinaryStl> binaryStlWith(const std::string& beginning, size_t fileSize);
const size_t kBytesBeforeBinaryTriangles = 84;

std::string binaryStlOf(const Mesh& mesh, const std::string& madeBy);

void setFacetNormalsAndBounds(Mesh& mesh);

uint64_t fingerprint(const char* data, size_t size);

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directionCount);
