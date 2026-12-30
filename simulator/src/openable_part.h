#pragma once

#include <optional>
#include <vector>

#include "physics/openable_form.h"
#include "scene_layout.h"

std::optional<physics::OpenableKind> openableKindOf(PartShape shape);
bool isOpenable(const Part& part);

bool isOpenAlike(const Part& a, const Part& b);

physics::OpenableForm formOf(const Part& openable);
Vec3 smallestSizeOf(const Part& openable);

std::vector<Vec3> cornersOf(const Part& openable);
