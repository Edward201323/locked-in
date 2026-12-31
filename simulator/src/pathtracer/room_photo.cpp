#include "room_photo.h"

#include <algorithm>
#include <cstdio>
#include <memory>
#include <utility>
#include <vector>

#include "../math3d.h"
#include "hdr_file.h"
#include "parallel.h"
#include "photo_room.h"
#include "world.h"

namespace pathtracer {

namespace {

const double kCameraHeightMetres = 1.557;
const Vec3 kLowFromCamera = Vec3{-1.59, -0.965, -1} * kCameraHeightMetres;
const Vec3 kHighFromCamera = Vec3{1.245, 0.965, 0.67} * kCameraHeightMetres;
const Vec3 kSizeMetres = kHighFromCamera - kLowFromCamera;
const double kWindowColumnOfPhoto = 1247.0 / 2048;
const float2 kWindowLowFromCamera = vec2(-0.50f, -1.32f);
const float2 kWindowHighFromCamera = vec2(0.57f, 0.62f);
const double kTexelMetres = 0.005;
const float kBrightness = 1.9f;

struct PhotoOnWalls {
    std::vector<uint> texels;
    int texelsAcross[3];
    float3 windowColor;
};

float cubicWeight(float x) {
    const float a = std::fabs(x);
    if (a < 1) return (1.5f * a - 2.5f) * a * a + 1;
    return a < 2 ? ((-0.5f * a + 2.5f) * a - 4) * a + 2 : 0;
}

float3 sharplyInterpolated(const HdrPicture& photo, double column, double row) {
    const int x = static_cast<int>(std::floor(column)), y = static_cast<int>(std::floor(row));
    const float u = static_cast<float>(column - x), v = static_cast<float>(row - y);
    float3 sum = vec3(0.0f), least = vec3(kPracticallyInfinite), most = vec3(0.0f);
    for (int j = -1; j <= 2; ++j) {
        for (int i = -1; i <= 2; ++i) {
            const int atX = ((x + i) % photo.width + photo.width) % photo.width;
            const float3 color = photo.at(atX, std::clamp(y + j, 0, photo.height - 1));
            sum += color * (cubicWeight(i - u) * cubicWeight(j - v));
            const bool isBeside = i >= 0 && i <= 1 && j >= 0 && j <= 1;
            if (!isBeside) continue;
            least = simd::min(least, color);
            most = simd::max(most, color);
        }
    }
    return simd::clamp(sum, least, most);
}

float3 photoToward(const HdrPicture& photo, Vec3 direction) {
    const double turnToLeft = std::atan2(direction.y, direction.x) / (2 * M_PI);
    const double share = kWindowColumnOfPhoto - turnToLeft;
    const double down = 0.5 - std::atan2(direction.z, std::hypot(direction.x, direction.y)) / M_PI;
    return sharplyInterpolated(photo, (share - std::floor(share)) * photo.width - 0.5, down * photo.height - 0.5);
}

struct Wall {
    PhotoFace face;
    int across, up;
    int width, height;
    std::vector<float3> colors;

    Vec3 centreFromCamera(double column, double row, int texelsInCell = 1) const {
        Vec3 place = face.isHigh ? kHighFromCamera : kLowFromCamera;
        alongAxis(place, across) = alongAxis(kLowFromCamera, across) +
                                   alongAxis(kSizeMetres, across) * (column + 0.5) * texelsInCell / width;
        alongAxis(place, up) =
            alongAxis(kLowFromCamera, up) + alongAxis(kSizeMetres, up) * (row + 0.5) * texelsInCell / height;
        return place;
    }
};

Wall photographedWall(const HdrPicture& photo, PhotoFace face, const int (&texelsAcross)[3]) {
    Wall wall{face, face.axis == 0 ? 1 : 0, face.axis == 2 ? 1 : 2, 0, 0, {}};
    wall.width = texelsAcross[wall.across];
    wall.height = texelsAcross[wall.up];
    wall.colors.resize(static_cast<size_t>(wall.width) * wall.height);
    inParallel(wall.height, 0, [&](int row) {
        for (int column = 0; column < wall.width; ++column) {
            wall.colors[static_cast<size_t>(row) * wall.width + column] =
                photoToward(photo, wall.centreFromCamera(column, row));
        }
    });
    return wall;
}

struct Patch {
    float3 position, light;
    int axis;
};

void addPatches(const Wall& wall, std::vector<Patch>& patches) {
    const int kTexelsInPatch = 10;
    const double area = alongAxis(kSizeMetres, wall.across) * alongAxis(kSizeMetres, wall.up) *
                        square(kTexelsInPatch) / (static_cast<double>(wall.width) * wall.height);
    for (int row = 0; row < wall.height / kTexelsInPatch; ++row) {
        for (int column = 0; column < wall.width / kTexelsInPatch; ++column) {
            float3 sum = vec3(0.0f);
            for (int i = 0; i < kTexelsInPatch * kTexelsInPatch; ++i) {
                const size_t texelRow = row * kTexelsInPatch + i / kTexelsInPatch;
                sum += wall.colors[texelRow * wall.width + column * kTexelsInPatch + i % kTexelsInPatch];
            }
            const float3 average = sum / square(kTexelsInPatch);
            patches.push_back({toFloat(wall.centreFromCamera(column, row, kTexelsInPatch)),
                               average * static_cast<float>(area), wall.face.axis});
        }
    }
}

float3 lightArriving(float3 onFloor, const std::vector<Patch>& patches) {
    float3 light = vec3(0.0f);
    for (const Patch& patch : patches) {
        const float3 toPatch = patch.position - onFloor;
        const float distance2 = dot(toPatch, toPatch);
        light += patch.light * (toPatch.z * std::fabs(toPatch[patch.axis]) / square(distance2));
    }
    return light;
}

void turnLightIntoPaint(Wall& floor, const std::vector<Patch>& patches) {
    const float kLightestPaint = 0.9f;
    const int kTexelsInCell = 20;
    const int columns = floor.width / kTexelsInCell, rows = floor.height / kTexelsInCell;
    std::vector<float3> arriving(static_cast<size_t>(columns) * rows);
    inParallel(rows, 0, [&](int row) {
        for (int column = 0; column < columns; ++column) {
            arriving[row * columns + column] =
                lightArriving(toFloat(floor.centreFromCamera(column, row, kTexelsInCell)), patches);
        }
    });
    const auto cellBefore = [&](int texel, int cells) {
        return std::clamp((texel + 0.5f) / kTexelsInCell - 0.5f, 0.0f, cells - 1.001f);
    };
    for (int row = 0; row < floor.height; ++row) {
        for (int column = 0; column < floor.width; ++column) {
            const float u = cellBefore(column, columns), v = cellBefore(row, rows);
            const float3* const cell = &arriving[static_cast<int>(v) * columns + static_cast<int>(u)];
            const float3 light = mix(mix(cell[0], cell[1], fract(u)), mix(cell[columns], cell[columns + 1], fract(u)),
                                     fract(v));
            float3& color = floor.colors[static_cast<size_t>(row) * floor.width + column];
            color = simd::min(color * kPi / light, vec3(kLightestPaint));
        }
    }
}

std::vector<size_t> texelsInWindow(const Wall& wall) {
    std::vector<size_t> texels;
    for (int row = 0; row < wall.height; ++row) {
        for (int column = 0; column < wall.width; ++column) {
            const float3 place = toFloat(wall.centreFromCamera(column, row));
            if (simd::any(place.yz < kWindowLowFromCamera) || simd::any(place.yz > kWindowHighFromCamera)) continue;
            texels.push_back(static_cast<size_t>(row) * wall.width + column);
        }
    }
    return texels;
}

struct WallWithLamp {
    Wall wall;
    float3 lampColor;
};

WallWithLamp withEvenLampForWindow(Wall wall) {
    const std::vector<size_t> window = texelsInWindow(wall);
    float3 sum = vec3(0.0f);
    for (const size_t texel : window) sum += wall.colors[texel];
    const float3 average = sum / static_cast<float>(window.size());
    for (const size_t texel : window) wall.colors[texel] = average;
    return {std::move(wall), average};
}

uint packed(float3 color) {
    const int kLeastExponent = -15, kMostExponent = 16, kMantissaBits = 9;
    const float most = brightest(color);
    int exponent = std::max(most > 0 ? std::ilogb(most) + 1 : kLeastExponent, kLeastExponent);
    const auto inUnits = [&](float x) {
        return static_cast<uint>(std::lround(std::ldexp(x, kMantissaBits - exponent)));
    };
    if (inUnits(most) > 511) ++exponent;
    if (exponent > kMostExponent) return packed(color * (std::ldexp(511.0f / 512, kMostExponent) / most));
    return inUnits(color.x) | inUnits(color.y) << 9 | inUnits(color.z) << 18 |
           static_cast<uint>(exponent - kLeastExponent) << 27;
}

std::unique_ptr<const PhotoOnWalls> photoOnWalls(const std::string& path) {
    const std::optional<HdrPicture> photo = readHdr(path);
    if (!photo) {
        std::fprintf(stderr, "Could not read the photo of the room, %s, so the grey paper stays.\n", path.c_str());
        return nullptr;
    }
    auto onWalls = std::make_unique<PhotoOnWalls>();
    for (int axis = 0; axis < 3; ++axis) {
        onWalls->texelsAcross[axis] = static_cast<int>(std::lround(alongAxis(kSizeMetres, axis) / kTexelMetres));
    }
    std::vector<Wall> walls;
    std::vector<Patch> patches;
    for (int axis = 0; axis < 3; ++axis) {
        for (const bool isHigh : {false, true}) {
            walls.push_back(photographedWall(*photo, {axis, isHigh}, onWalls->texelsAcross));
            const PhotoFace face = walls.back().face;
            if (isPhotoFloor(face)) continue;
            if (!isPhotoWindowWall(face)) {
                addPatches(walls.back(), patches);
                continue;
            }
            const WallWithLamp withLamp = withEvenLampForWindow(walls.back());
            onWalls->windowColor = withLamp.lampColor;
            addPatches(withLamp.wall, patches);
        }
    }
    for (Wall& wall : walls) {
        if (isPhotoFloor(wall.face)) turnLightIntoPaint(wall, patches);
        for (const float3 color : wall.colors) onWalls->texels.push_back(packed(color));
    }
    return onWalls;
}

std::string photoPath;

const PhotoOnWalls* photoIfReadable() {
    static const std::unique_ptr<const PhotoOnWalls> photo = photoOnWalls(photoPath);
    return photo.get();
}

}

void useRoomPhoto(const std::string& path) { photoPath = path; }

bool addRoomPhoto(Room& room) {
    const float kWindowBeforeWallMetres = 0.001f;
    const PhotoOnWalls* const photo = photoIfReadable();
    if (!photo) return false;
    const float3 camera = vec3(room.tableCentreMetres.x, room.tableCentreMetres.y,
                               room.paperFloorZMetres + static_cast<float>(kCameraHeightMetres));
    room.hasPhoto = true;
    room.photoTexels = photo->texels.data();
    std::copy_n(photo->texelsAcross, 3, room.photoTexelsAcross);
    room.photoBrightness = kBrightness;
    room.photoLow = camera + toFloat(kLowFromCamera);
    room.photoHigh = camera + toFloat(kHighFromCamera);
    room.photoWindowLow = camera.yz + kWindowLowFromCamera;
    room.photoWindowHigh = camera.yz + kWindowHighFromCamera;
    const float2 middle = (room.photoWindowLow + room.photoWindowHigh) / 2;
    const float2 half = (room.photoWindowHigh - room.photoWindowLow) / 2;
    const float3 light = photo->windowColor * kBrightness;
    room.softboxes[0] = makeSoftbox({room.photoHigh.x - kWindowBeforeWallMetres, middle.x, middle.y}, {0, half.x, 0},
                                    {0, 0, half.y}, {light.x, light.y, light.z}, 0, 0.30);
    room.softboxCount = 1;
    return true;
}

size_t photoTexelCountOf(const Room& room) {
    PhotoFace ceiling;
    ceiling.axis = 2;
    ceiling.isHigh = true;
    return firstPhotoTexelOf(room, ceiling) + room.photoTexelsAcross[0] * room.photoTexelsAcross[1];
}

}
