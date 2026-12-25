#pragma once

#include "../styles/studio/geometry.h"

namespace pathtracer {

struct ScrewHeads {
    studio::MeshData heads;
    studio::MeshData crossRecesses;
};
ScrewHeads makeScrewHeads(const Mesh& part);

Mesh closePinholes(const Mesh& part);

}
