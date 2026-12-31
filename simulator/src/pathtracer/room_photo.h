#pragma once

#include <string>

#include "scene_types.h"

namespace pathtracer {

void useRoomPhoto(const std::string& path);
bool addRoomPhoto(Room& room);
size_t photoTexelCountOf(const Room& room);

}
