#pragma once

#include <map>
#include <memory>
#include <vector>

#include "../scene.h"
#include "world.h"

namespace pathtracer {

// Sets up the scene that the Studio style draws, for the path tracer: the same shapes in the same places, of the same
// materials, under the same lamps.
class StudioSet {
public:
    // `items` and `meshes` are what a style gets to draw (Frame in style.h). A mesh is prepared the first time it is seen, which
    // takes a moment; after that setting up a scene takes next to no time.
    std::shared_ptr<const World> arrange(const std::vector<DrawItem>& items, const std::vector<SceneMesh>& meshes, bool tableGrid);

    // How long the last arrange() spent on meshes it had not seen before.
    double preparedMs() const { return preparedMs_; }

private:
    struct Prepared {
        std::shared_ptr<const Shape> shape, screws, crosses;  // the last two are null if there are none
        Vec3 printedAlong;
    };

    std::map<int, Prepared> prepared_;
    std::shared_ptr<const Shape> plinth_;
    double preparedMs_ = 0;
};

}
