#pragma once

#include <vector>

#include "light_rig.h"
#include "targets.h"

namespace studio {

const int kSoftboxTilesX = 8;
const int kSoftboxTilesY = 6;
const int kDomeTilesX = 16;
const int kDomeTilesY = 8;

struct ShadowMaps {
    TextureTarget softboxes, dome;
    unsigned int lightBuffer = 0;
};

ShadowMaps makeShadowMaps(int softboxTileSize, int domeTileSize);
void bindLightBuffer(const ShadowMaps& maps);
void aimAndBindLights(const ShadowMaps& maps, const std::vector<LightPoint>& points, Vec3 centre, double radius);

}
