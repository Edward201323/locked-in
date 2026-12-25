#pragma once

#include <vector>

#include "../scene.h"
#include "options.h"

bool traceToFile(const Options& options, const SceneView& scene, const std::vector<DrawItem>& items,
                 const std::vector<Mesh>& meshes, int width, int height);
