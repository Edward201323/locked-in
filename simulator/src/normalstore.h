#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>

#include "stl.h"

const double kCreaseDegrees = 35;
const size_t kFloatsBeforeNormal = 3;

struct StoredNormals {
    const float* normals = nullptr;
    const uint16_t* shortIndices = nullptr;
    const uint32_t* longIndices = nullptr;

    bool wereFound() const { return normals != nullptr; }

    void copyToTriangle(size_t triangle, float* triangleVertices) const {
        for (size_t i = 0; i < 3; ++i) {
            const size_t corner = triangle * 3 + i;
            const size_t index = shortIndices ? shortIndices[corner] : longIndices[corner];
            float* const vertex = triangleVertices + i * kFloatsPerVertex;
            std::memcpy(vertex + kFloatsBeforeNormal, normals + index * 3, 3 * sizeof(float));
        }
    }
};

class NormalStore {
public:
    NormalStore() = default;
    explicit NormalStore(const std::string& path);
    ~NormalStore();
    NormalStore(const NormalStore&) = delete;
    NormalStore& operator=(const NormalStore&) = delete;

    StoredNormals find(uint64_t stlFingerprint, size_t triangleCount) const;

    static bool write(const std::string& path, const std::map<std::string, Mesh>& meshes, std::string& error);

private:
    const char* data_ = nullptr;
    size_t size_ = 0;
    size_t partCount_ = 0;
};

bool loadParts(std::map<std::string, Mesh>& meshes, const NormalStore& store, int& partsNotInStore, std::string& error);
