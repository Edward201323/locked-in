#pragma once

#include "pad_and_pencil.h"
#include "stl.h"

Mesh makeHolderOfPencil(const PencilForm& form);

Mesh makeStick(const PencilForm& form);
Mesh makeLacquer(const PencilForm& form);
Mesh makeDippedEnd(const PencilForm& form);
Mesh makeSharpenedWood(const PencilForm& form);
Mesh makeLead(const PencilForm& form);
