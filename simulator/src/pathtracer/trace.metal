#include "camera_ray.h"
#include "path.h"
#include "shader_types.h"

namespace pathtracer {

template <class Intersector>
inline void expectOpaqueTriangles(thread Intersector& intersector) {
    intersector.assume_geometry_type(raytracing::geometry_type::triangle);
    intersector.force_opacity(raytracing::forced_opacity::opaque);
}

struct HardwareTracer {
    raytracing::instance_acceleration_structure things;
    device const Placement* placements;
    device const MeshOnChip* meshes;

    bool nearestPoint(Ray ray, thread Found& found, thread device const Placement*& placement) const {
        raytracing::intersector<raytracing::triangle_data, raytracing::instancing> intersector;
        expectOpaqueTriangles(intersector);
        const auto hit =
            intersector.intersect(raytracing::ray(ray.origin, ray.direction, 0.0f, kNoHitDistanceMetres), things, 0xFF);
        if (hit.type == raytracing::intersection_type::none) return false;
        placement = &placements[hit.instance_id];
        describeHit(hit.instance_id, hit.distance, hit.primitive_id, hit.triangle_barycentric_coord, found);
        return true;
    }

    bool nearestOnThing(Ray localRay, float maxDistance, int thing, thread Found& found) const {
        raytracing::intersector<raytracing::triangle_data> intersector;
        expectOpaqueTriangles(intersector);
        const raytracing::ray ray(localRay.origin, localRay.direction, 0.0f, maxDistance);
        const auto hit = intersector.intersect(ray, meshes[thing].triangles);
        if (hit.type == raytracing::intersection_type::none) return false;
        describeHit(uint(thing), hit.distance, hit.primitive_id, hit.triangle_barycentric_coord, found);
        return true;
    }

    float blockerDistance(Ray ray, float maxDistance) const {
        raytracing::intersector<raytracing::instancing> intersector;
        expectOpaqueTriangles(intersector);
        intersector.accept_any_intersection(true);
        const auto hit =
            intersector.intersect(raytracing::ray(ray.origin, ray.direction, 0.0f, maxDistance), things, 0xFF);
        return hit.type == raytracing::intersection_type::none ? kNoHitDistanceMetres : hit.distance;
    }

    bool blocked(Ray ray, float maxDistance) const {
        raytracing::intersector<raytracing::instancing> intersector;
        expectOpaqueTriangles(intersector);
        intersector.accept_any_intersection(true);
        const auto hit =
            intersector.intersect(raytracing::ray(ray.origin, ray.direction, 0.0f, maxDistance), things, 0xFF);
        return hit.type != raytracing::intersection_type::none;
    }

private:
    void describeHit(uint thing, float distance, uint triangle, float2 uv, thread Found& found) const {
        device const MeshOnChip& mesh = meshes[thing];
        device const uint* corner = mesh.indices + triangle * 3;
        found.distance = distance;
        found.thing = int(thing);
        describeTrianglePoint(mesh.corners[corner[0]], mesh.corners[corner[1]], mesh.corners[corner[2]], uv.x, uv.y,
                              placements[thing], found);
    }
};

struct TracedSamples {
    PixelSums sums;
    uint notFinite;
};

inline Path startCameraPath(uint2 pixel, uint sample, constant Shot& shot, constant View& view) {
    Random random = shot.usesBlueNoise
                        ? zOrderBlueNoiseRandomFor(pixel.x, pixel.y, sample, shot.seed, shot.log2OfRandomSequenceLength)
                        : randomFor(pixel.x, pixel.y, sample, shot.seed);
    const Ray ray = cameraRay(view, pixel.x, pixel.y, random);
    return startPath(ray, random);
}

inline void addPath(thread const Path& path, thread TracedSamples& traced) {
    const float luminanceOfAll = luminance(path.light);
    const float luminanceOfMatte = luminance(path.lightViaFirstSurfaceMatte);
    const float4 light = float4(path.light, luminanceOfAll * luminanceOfAll);
    const float4 matteLight = float4(path.lightViaFirstSurfaceMatte, luminanceOfMatte * luminanceOfMatte);
    const float4 matteColor = float4(path.firstSurface.matte, square(luminanceOfAll - luminanceOfMatte));
    const float4 normal = float4(path.firstSurface.normal, 1.0f / path.firstSurface.distance);
    const bool isFinite = isfinite(luminanceOfAll);
    // Don't branch here: with an if around these sums, an M5 Pro on macOS 26.5 sometimes loses the sums of 32 threads.
    traced.sums.lightAndSquaredLuminance += select(float4(0.0f), light, isFinite);
    traced.sums.matteLightAndSquaredLuminance += select(float4(0.0f), matteLight, isFinite);
    traced.sums.matteColorAndSquaredRestLuminance += select(float4(0.0f), matteColor, isFinite);
    traced.sums.normalAndInverseDistance += select(float4(0.0f), normal, isFinite);
    traced.notFinite += isFinite ? 0u : 1u;
}

// One loop over all samples' surfaces: with a loop per sample, 32 threads would wait for the longest path every time.
inline TracedSamples traceSamples(uint2 pixel, uint firstSample, uint samples, constant Shot& shot, constant Room& room,
                                  constant View& view, device const float2* coatReflectance,
                                  thread const HardwareTracer& tracer) {
    TracedSamples traced{{float4(0.0f), float4(0.0f), float4(0.0f), float4(0.0f)}, 0};
    Path path;
    bool pathEnded = true;
    uint finished = 0;
    while (finished < samples) {
        if (pathEnded) path = startCameraPath(pixel, firstSample + finished, shot, view);
        pathEnded = !continuePathToNextSurface(tracer, room, coatReflectance, shot.mostBounces, path);
        if (!pathEnded) continue;
        ++finished;
        addPath(path, traced);
    }
    return traced;
}

inline void addSums(thread PixelSums& sum, PixelSums more) {
    sum.lightAndSquaredLuminance += more.lightAndSquaredLuminance;
    sum.matteLightAndSquaredLuminance += more.matteLightAndSquaredLuminance;
    sum.matteColorAndSquaredRestLuminance += more.matteColorAndSquaredRestLuminance;
    sum.normalAndInverseDistance += more.normalAndInverseDistance;
}

inline uint2 pixelInTile(uint tile, uint2 inTile, constant Shot& shot) {
    return uint2(tile % shot.tilesAcross, tile / shot.tilesAcross) * kTilePixels + inTile;
}

inline uint pixelOfBatch(uint listedBatch) { return listedBatch & ((1u << kPixelIndexBits) - 1u); }

}

using namespace pathtracer;

kernel void exposeTiles(uint2 inTile [[thread_position_in_threadgroup]],
                        uint2 group [[threadgroup_position_in_grid]],
                        constant Shot& shot [[buffer(kShotBuffer)]],
                        constant Room& room [[buffer(kRoomBuffer)]],
                        constant View& view [[buffer(kViewBuffer)]],
                        device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                        raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                        device const Placement* placements [[buffer(kPlacementsBuffer)]],
                        device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                        device const uint* tiles [[buffer(kTilesBuffer)]],
                        device PixelSums* pixels [[buffer(kPixelsBuffer)]],
                        device float* counts [[buffer(kCountsBuffer)]],
                        device uint* notFinite [[buffer(kNotFiniteBuffer)]]) {
    const uint2 pixel = pixelInTile(tiles[group.x], inTile, shot);
    if (pixel.x >= shot.width || pixel.y >= shot.height) return;
    const TracedSamples traced = traceSamples(pixel, shot.firstSample, shot.samples, shot, room, view, coatReflectance,
                                              HardwareTracer{things, placements, meshes});
    const uint index = pixel.y * shot.width + pixel.x;
    PixelSums sums = traced.sums;
    float samples = float(shot.samples);
    if (shot.firstSample > 0) {
        addSums(sums, pixels[index]);
        samples += counts[index];
    }
    pixels[index] = sums;
    counts[index] = samples;
    notFinite[index % kNotFiniteCounters] += traced.notFinite;
}

kernel void exposeBatches(uint index [[thread_position_in_grid]],
                          constant Shot& shot [[buffer(kShotBuffer)]],
                          constant Room& room [[buffer(kRoomBuffer)]],
                          constant View& view [[buffer(kViewBuffer)]],
                          device const float2* coatReflectance [[buffer(kCoatReflectanceBuffer)]],
                          raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]],
                          device const Placement* placements [[buffer(kPlacementsBuffer)]],
                          device const MeshOnChip* meshes [[buffer(kMeshesBuffer)]],
                          device const uint* batchList [[buffer(kBatchListBuffer)]],
                          device uint* notFinite [[buffer(kNotFiniteBuffer)]],
                          device PixelSums* batchSums [[buffer(kBatchSumsBuffer)]]) {
    const uint pixel = pixelOfBatch(batchList[index]);
    const uint batch = batchList[index] >> kPixelIndexBits;
    const TracedSamples traced =
        traceSamples(uint2(pixel % shot.width, pixel / shot.width), batch * kSamplesPerBatch, kSamplesPerBatch, shot,
                     room, view, coatReflectance, HardwareTracer{things, placements, meshes});
    batchSums[index] = traced.sums;
    notFinite[pixel % kNotFiniteCounters] += traced.notFinite;
}

kernel void addBatchSums(uint index [[thread_position_in_grid]],
                         uint batchCount [[threads_per_grid]],
                         device const uint* batchList [[buffer(kBatchListBuffer)]],
                         device PixelSums* pixels [[buffer(kPixelsBuffer)]],
                         device float* counts [[buffer(kCountsBuffer)]],
                         device const PixelSums* batchSums [[buffer(kBatchSumsBuffer)]]) {
    const uint pixel = pixelOfBatch(batchList[index]);
    const bool isFirstOfPixel = index == 0 || pixelOfBatch(batchList[index - 1]) != pixel;
    if (!isFirstOfPixel) return;
    PixelSums sum = pixels[pixel];
    uint end = index;
    while (end < batchCount && pixelOfBatch(batchList[end]) == pixel) {
        addSums(sum, batchSums[end]);
        ++end;
    }
    pixels[pixel] = sum;
    counts[pixel] += float((end - index) * kSamplesPerBatch);
}

kernel void measureTileNoise(uint2 inTile [[thread_position_in_threadgroup]],
                             uint2 group [[threadgroup_position_in_grid]],
                             uint simdGroup [[simdgroup_index_in_threadgroup]],
                             uint simdGroups [[simdgroups_per_threadgroup]],
                             constant Shot& shot [[buffer(kShotBuffer)]],
                             device const uint* tiles [[buffer(kTilesBuffer)]],
                             device const PixelSums* pixels [[buffer(kPixelsBuffer)]],
                             device const float* counts [[buffer(kCountsBuffer)]],
                             device float* tileNoise [[buffer(kTileNoiseBuffer)]],
                             threadgroup float2* squaredNoiseAndPixelsOfSimdGroup [[threadgroup(0)]]) {
    const uint tile = tiles[group.x];
    const uint2 pixel = pixelInTile(tile, inTile, shot);
    float squaredNoise = 0.0f;
    float pixelCount = 0.0f;
    if (pixel.x < shot.width && pixel.y < shot.height) {
        const uint index = pixel.y * shot.width + pixel.x;
        const float count = counts[index];
        const float4 average = pixels[index].lightAndSquaredLuminance / count;
        const float mean = luminance(average.xyz);
        const float variance =
            count < 2.0f ? kPracticallyInfinite : max(average.w - mean * mean, 0.0f) / (count - 1.0f);
        squaredNoise = variance * square(filmSlopeOutOf255(mean));
        pixelCount = 1.0f;
    }
    squaredNoiseAndPixelsOfSimdGroup[simdGroup] = float2(simd_sum(squaredNoise), simd_sum(pixelCount));
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (inTile.x != 0 || inTile.y != 0) return;
    float2 sum = float2(0.0f);
    for (uint i = 0; i < simdGroups; ++i) sum += squaredNoiseAndPixelsOfSimdGroup[i];
    tileNoise[tile] = min(sqrt(sum.x / max(sum.y, 1.0f)), 255.0f);
}

kernel void intersectAll(uint index [[thread_position_in_grid]],
                         device const Ray* rays [[buffer(kRaysBuffer)]],
                         device RayAnswer* answers [[buffer(kRayAnswersBuffer)]],
                         raytracing::instance_acceleration_structure things [[buffer(kThingsBuffer)]]) {
    const Ray ray = rays[index];
    raytracing::intersector<raytracing::triangle_data, raytracing::instancing> intersector;
    expectOpaqueTriangles(intersector);
    const auto hit =
        intersector.intersect(raytracing::ray(ray.origin, ray.direction, 0.0f, kNoHitDistanceMetres), things, 0xFF);
    RayAnswer answer;
    answer.thing = hit.type == raytracing::intersection_type::none ? -1 : int(hit.instance_id);
    answer.distance = hit.distance;
    answer.u = hit.triangle_barycentric_coord.x;
    answer.v = hit.triangle_barycentric_coord.y;
    answer.triangle = hit.primitive_id;
    answer.blocked = HardwareTracer{things, nullptr, nullptr}.blocked(ray, kNoHitDistanceMetres);
    answers[index] = answer;
}
