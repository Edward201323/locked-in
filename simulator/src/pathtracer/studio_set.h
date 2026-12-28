#pragma once

#include <map>
#include <memory>
#include <vector>

#include "../mesh_list.h"
#include "../scene.h"
#include "world.h"

namespace pathtracer {

class StudioSet {
public:
    std::shared_ptr<const World> arrange(const std::vector<DrawItem>& items, const MeshList& meshes, int lightRig,
                                         const std::optional<Vec3>& lampAt = std::nullopt);

private:
    struct PreparedMesh {
        std::shared_ptr<const Shape> shape;
        std::shared_ptr<const Shape> screwHeadsIfAny, crossRecessesIfAny;
        Vec3 printedAlong;
    };

    void forgetMeshesNotIn(const std::vector<DrawItem>& items);
    void prepareNewMeshes(const std::vector<DrawItem>& items, const MeshList& meshes);

    std::map<int, PreparedMesh> prepared_;
};

}
