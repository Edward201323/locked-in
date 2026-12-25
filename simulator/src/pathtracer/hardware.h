#pragma once

#include "../styles/studio/geometry.h"

namespace pathtracer {

// The heads of the screws that hold a printed part, in the part's own frame, as they are: rounded, with a cross cut into them that has
// a floor and walls, and standing on the bottom of their holes. The crosses are a shape of their own, because the metal in there looks
// different. Both are empty for a part that has no screws.
//
// Studio has simpler ones (makeScrews in screws.h), with a cross that is only painted on. Its picture stays as it is.
struct ScrewHeads {
    studio::MeshData heads, crosses;
};
ScrewHeads makeScrewHeads(const Mesh& part);

// The part with its pinholes closed but for a shallow dimple, as they come out of a printer: the rows of plastic it lays are 0.4 mm wide and
// run into each other round a hole of 1.5 mm. In the model they are open and look like dots drawn with a pen.
Mesh closePinholes(const Mesh& part);

}
