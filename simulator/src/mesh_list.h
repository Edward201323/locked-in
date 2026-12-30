#pragma once

#include <memory>
#include <mutex>
#include <vector>

#include "ready_mesh.h"
#include "scene.h"
#include "stl.h"

// Never reuse an index: the styles keep what they made of a mesh by it, and would draw the old one.
// The list must outlive every handle: one that is let go later would write into freed memory.
class MeshList {
public:
    int add(Mesh mesh);

    MeshHandle addWhileUsed(Mesh mesh);
    MeshHandle addWhileUsed(std::shared_ptr<const ReadyMesh> mesh);

    bool has(int index) const;
    const Mesh& operator[](size_t index) const;
    std::shared_ptr<const ReadyMesh> readyIfAny(int index) const;

private:
    struct Entry {
        std::shared_ptr<const Mesh> mesh;
        std::shared_ptr<const ReadyMesh> readyIfAny;
    };

    int add(Entry entry);
    MeshHandle addWhileUsed(Entry entry);
    void remove(int index);

    mutable std::mutex mutex_;
    std::vector<Entry> entries_;
};
