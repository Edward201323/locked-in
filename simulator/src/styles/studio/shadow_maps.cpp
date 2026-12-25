#include "shadow_maps.h"

#include <algorithm>
#include <cmath>

namespace studio {

namespace {

struct LightBlock {
    float toTile[kLightPoints][16];
    float position[kLightPoints][4];
    float powerAndSolidAngle[kLightPoints][4];
};

TextureTarget makeDepthTiles(int width, int height) {
    const unsigned int texture = makeTexture(width, height, kShadowDepth, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    return {makeTarget(width, height, {}, texture), texture};
}

Mat4 fromClipToTextureRange() {
    Mat4 matrix;
    for (int i = 0; i < 3; ++i) {
        matrix.at(i, i) = 0.5;
        matrix.at(i, 3) = 0.5;
    }
    return matrix;
}

Mat4 viewOfSphere(Vec3 from, Vec3 centre, double radius) {
    const double kMostHalfAngleSine = 0.95;
    const double kNearest = 0.05;
    const Vec3 toCentre = centre - from;
    const double distance = length(toCentre);
    const double halfAngle = std::asin(std::min(1.03 * radius / distance, kMostHalfAngleSine));
    const Vec3 up = std::fabs(toCentre.z) > 0.9 * distance ? Vec3{1, 0, 0} : Vec3{0, 0, 1};
    const Mat4 projection = perspective(2 * halfAngle, 1, std::max(distance - radius, kNearest), distance + radius);
    return fromClipToTextureRange() * projection * lookAt(from, centre, up);
}

void setFour(float (&out)[4], Vec3 xyz, double w) {
    out[0] = static_cast<float>(xyz.x);
    out[1] = static_cast<float>(xyz.y);
    out[2] = static_cast<float>(xyz.z);
    out[3] = static_cast<float>(w);
}

}

ShadowMaps makeShadowMaps(int softboxTileSize, int domeTileSize) {
    ShadowMaps maps;
    maps.softboxes = makeDepthTiles(softboxTileSize * kSoftboxTilesX, softboxTileSize * kSoftboxTilesY);
    maps.dome = makeDepthTiles(domeTileSize * kDomeTilesX, domeTileSize * kDomeTilesY);
    glGenBuffers(1, &maps.lightBuffer);
    return maps;
}

void bindLights(const ShadowMaps& maps) {
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, maps.lightBuffer);
}

void aimLights(const ShadowMaps& maps, const std::vector<LightPoint>& points, Vec3 centre, double radius) {
    LightBlock block;
    for (int i = 0; i < kLightPoints; ++i) {
        const LightPoint& point = points[i];
        const Mat4 toTile = viewOfSphere(point.position, centre, radius);
        std::copy(toTile.m, toTile.m + 16, block.toTile[i]);
        setFour(block.position[i], point.position, 1);
        setFour(block.powerAndSolidAngle[i], point.power, point.solidAngle);
    }
    glBindBuffer(GL_UNIFORM_BUFFER, maps.lightBuffer);
    glBufferData(GL_UNIFORM_BUFFER, sizeof block, &block, GL_STREAM_DRAW);
    bindLights(maps);
}

}
