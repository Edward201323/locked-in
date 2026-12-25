#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>

#include "stl.h"

// Edges between a part's surfaces stay sharp where they turn by more than this.
const double kCreaseDegrees = 35;

// The parts' smooth normals, worked out by the build so that the simulator need not do it every time it starts. The STL files
// stay in charge: a part's normals are used only if its file still has the very same bytes, if they were made by this version
// of smoothNormals, and if nothing has happened to them since. The file is build/normals.bin.
class NormalStore {
public:
    explicit NormalStore(const std::string& path);
    ~NormalStore();
    NormalStore(const NormalStore&) = delete;
    NormalStore& operator=(const NormalStore&) = delete;

    // One part's normals: the different ones, and for each corner of the mesh the number of its own. The numbers take two bytes
    // or four; the other kind is null, and both are if the store has nothing that fits.
    struct Normals {
        const float* different = nullptr;
        const uint16_t* numbers2 = nullptr;
        const uint32_t* numbers4 = nullptr;

        template <typename Number>
        void copy(const Number* numbers, size_t triangle, float* corners) const {
            for (size_t k = 0; k < 3; ++k) std::memcpy(corners + k * 6 + 3, different + numbers[triangle * 3 + k] * size_t{3}, 12);
        }
    };
    Normals find(uint64_t file, size_t corners) const;

    static bool write(const std::string& path, const std::map<std::string, Mesh>& meshes, std::string& error);

private:
    const char* data_ = nullptr;
    size_t size_ = 0, parts_ = 0;
};

// Loads the STL file each of the meshes is named after, several at a time, with smooth normals from the store or else from
// smoothNormals. `computed` counts the ones that were not in the store.
bool loadParts(std::map<std::string, Mesh>& meshes, const NormalStore& store, int& computed, std::string& error);
