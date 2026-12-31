#pragma once

#include "lamps.h"
#include "paper.h"
#include "scene_types.h"

namespace pathtracer {

struct PhotoFace {
    int axis;
    bool isHigh;
};

inline bool isPhotoFloor(PhotoFace face) { return face.axis == 2 && !face.isHigh; }
inline bool isPhotoWindowWall(PhotoFace face) { return face.axis == 0 && face.isHigh; }

inline float distanceToPhotoRoom(METAL_CONSTANT const Room& room, Ray ray) {
    const float kAlmostLevel = 1e-12f;
    float entry = 0.0f, exit = kNoHitDistanceMetres;
    for (int axis = 0; axis < 3; ++axis) {
        const float along = ray.direction[axis];
        const float slope = abs(along) > kAlmostLevel ? along : kAlmostLevel;
        const float toLow = (room.photoLow[axis] - ray.origin[axis]) / slope;
        const float toHigh = (room.photoHigh[axis] - ray.origin[axis]) / slope;
        entry = max(entry, min(toLow, toHigh));
        exit = min(exit, max(toLow, toHigh));
    }
    return exit >= entry ? exit : kNoHitDistanceMetres;
}

inline PhotoFace photoFaceNearest(METAL_CONSTANT const Room& room, float3 position) {
    const float3 beyondLow = room.photoLow - position;
    const float3 beyondHigh = position - room.photoHigh;
    const float3 beyond = max(beyondLow, beyondHigh);
    PhotoFace face;
    face.axis = beyond.x >= max(beyond.y, beyond.z) ? 0 : beyond.y >= beyond.z ? 1 : 2;
    face.isHigh = beyondHigh[face.axis] > beyondLow[face.axis];
    return face;
}

inline int firstPhotoTexelOf(METAL_CONSTANT const Room& room, PhotoFace face) {
    const int x = room.photoTexelsAcross[0], y = room.photoTexelsAcross[1], z = room.photoTexelsAcross[2];
    const int sizeOfFace[3] = {y * z, x * z, x * y};
    int first = 0;
    for (int axis = 0; axis < face.axis; ++axis) first += 2 * sizeOfFace[axis];
    return face.isHigh ? first + sizeOfFace[face.axis] : first;
}

inline float3 unpackedPhotoColor(uint texel) {
    const uint kMostOfColor = 511u;
    const float unit = ldexp(1.0f, int(texel >> 27u) - 24);
    return vec3(float(texel & kMostOfColor), float((texel >> 9u) & kMostOfColor), float((texel >> 18u) & kMostOfColor)) *
           unit;
}

inline float3 photoColorAt(METAL_CONSTANT const Room& room, PhotoFace face, float3 position) {
    const int across = face.axis == 0 ? 1 : 0, up = face.axis == 2 ? 1 : 2;
    const int width = room.photoTexelsAcross[across], height = room.photoTexelsAcross[up];
    const float3 share = (position - room.photoLow) / (room.photoHigh - room.photoLow);
    const float u = clamp(share[across] * float(width) - 0.5f, 0.0f, float(width) - 1.001f);
    const float v = clamp(share[up] * float(height) - 0.5f, 0.0f, float(height) - 1.001f);
    const int column = int(u), row = int(v);
    METAL_DEVICE const uint* const texels = room.photoTexels + firstPhotoTexelOf(room, face) + row * width + column;
    const float3 below = mix(unpackedPhotoColor(texels[0]), unpackedPhotoColor(texels[1]), u - float(column));
    const float3 above =
        mix(unpackedPhotoColor(texels[width]), unpackedPhotoColor(texels[width + 1]), u - float(column));
    return mix(below, above, v - float(row));
}

inline bool isInPhotoWindow(METAL_CONSTANT const Room& room, PhotoFace face, float3 position) {
    const float2 onWall = vec2(position.y, position.z);
    return isPhotoWindowWall(face) && onWall.x > room.photoWindowLow.x && onWall.y > room.photoWindowLow.y &&
           onWall.x < room.photoWindowHigh.x && onWall.y < room.photoWindowHigh.y;
}

inline float3 photoWindowLightAt(METAL_CONSTANT const Room& room, float3 position) {
    PhotoFace windowWall;
    windowWall.axis = 0;
    windowWall.isHigh = true;
    return photoColorAt(room, windowWall, position) * room.photoBrightness;
}

inline Surface photoSurfaceAt(METAL_CONSTANT const Room& room, float3 position, bool windowIsCountedAsLamp) {
    const PhotoFace face = photoFaceNearest(room, position);
    const float3 color = photoColorAt(room, face, position);
    const bool isDark = windowIsCountedAsLamp && isInPhotoWindow(room, face, position);
    float3 normal = vec3(0.0f);
    normal[face.axis] = face.isHigh ? -1.0f : 1.0f;
    Surface surface;
    surface.position = position;
    surface.facetNormal = normal;
    surface.normal = normal;
    surface.rayStart = position + normal * 1e-5f;
    surface.matte = isPhotoFloor(face) ? color : vec3(0.0f);
    surface.mirror = vec3(0.0f);
    surface.glow = isPhotoFloor(face) || isDark ? vec3(0.0f) : color * room.photoBrightness;
    surface.roughness = 1.0f;
    surface.coat = 0.0f;
    return surface;
}

inline float distanceToBackground(METAL_CONSTANT const Room& room, Ray ray) {
    return room.hasPhoto ? distanceToPhotoRoom(room, ray) : distanceToPaper(room, ray);
}

inline Surface backgroundAt(METAL_CONSTANT const Room& room, float3 position, bool windowIsCountedAsLamp) {
    return room.hasPhoto ? photoSurfaceAt(room, position, windowIsCountedAsLamp) : paperSurfaceAt(room, position);
}

inline float3 lightBesideBackground(METAL_CONSTANT const Room& room, float3 direction) {
    const float kShareOfPhotoBrightness = 0.38f;
    return room.hasPhoto ? room.skyColor * (kShareOfPhotoBrightness * room.photoBrightness)
                         : skyRadianceToward(room, direction);
}

inline bool isPictureOnWall(METAL_CONSTANT const Room& room, METAL_THREAD const Surface& background) {
    return room.hasPhoto && brightest(background.matte) <= 0.0f;
}

}
