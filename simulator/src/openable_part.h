#pragma once

#include <optional>
#include <vector>

#include "physics/openable_form.h"
#include "scene_layout.h"

// The parts that open: a box with a lid, a cabinet with a door and one with a drawer. Their front looks along their own -x.
// Only `isOpenable` may be asked of others.

std::optional<physics::OpenableKind> openableKindOf(PartShape shape);
bool isOpenable(const Part& part);

physics::OpenableForm formOf(const Part& part);
Vec3 smallestSizeOf(const Part& part);

// Where the lid, the door or the drawer is in the part's axes, open as it is placed.
physics::Pose movingPoseOf(const Part& part);
// In the part's axes, of all of it with its handle, open as it is placed. The farthest point in any direction is one of them.
std::vector<Vec3> cornersOf(const Part& part);

// How much harder it opens than a normal one.
double timesFriction(Moves moves);
