#pragma once

#include <vector>

#include "../mesh_list.h"
#include "../scene.h"
#include "options.h"

bool traceToFile(const Options& options, const SceneView& scene, const std::vector<DrawItem>& items,
                 const MeshList& meshes, int width, int height);
