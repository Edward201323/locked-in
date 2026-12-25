#pragma once

#include <vector>

#include "../scene.h"
#include "options.h"

bool traceToFile(const Options& options, const Scene& scene, const std::vector<DrawItem>& items,
                 const std::vector<SceneMesh>& meshes, int width, int height);
