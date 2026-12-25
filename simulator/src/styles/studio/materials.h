#pragma once

#include "../../scene.h"

namespace studio {

// What things are made of in a photograph. The arm model's own white and black are too pure for real plastic; objects
// keep the material they were given.
Material photographed(const DrawItem& item);

}
