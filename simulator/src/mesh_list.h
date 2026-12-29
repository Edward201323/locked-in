#pragma once

#include <memory>
#include <mutex>
#include <vector>

#include "ready_mesh.h"
#include "scene.h"
#include "stl.h"

// The tracer's thread reads this list while the window's thread adds to it. It has to outlive every handle.
// No index is given twice, as the styles keep what they made of a mesh by its index.
class MeshList {
public:
    int add(Mesh mesh);

    // These stay in the list until the last copy of the handle is gone. A picture that is still being traced has one.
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
