#pragma once

#include <map>
#include <memory>
#include <vector>

#include "../scene.h"
#include "world.h"

namespace pathtracer {

class StudioSet {
public:
    std::shared_ptr<const World> arrange(const std::vector<DrawItem>& items, const std::vector<SceneMesh>& meshes,
                                         bool tableGrid);

private:
    struct PreparedMesh {
        std::shared_ptr<const Shape> shape;
        std::shared_ptr<const Shape> screwHeadsIfAny, crossRecessesIfAny;
        Vec3 printedAlong;
    };

    void prepareNewMeshes(const std::vector<DrawItem>& items, const std::vector<SceneMesh>& meshes);

    std::map<int, PreparedMesh> prepared_;
    std::shared_ptr<const Shape> tableSlab_;
};

}
