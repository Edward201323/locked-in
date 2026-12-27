#pragma once

#include "physics/openable_form.h"
#include "stl.h"

// What opens, to draw, in the axes in which it touches. Its edges are rounded so little that it is nowhere 0.5 mm away from that.
Mesh makeFrame(const physics::OpenableForm& form);
Mesh makeMovingPiece(const physics::OpenableForm& form);  // The lid, the door or the drawer, with its handle.
