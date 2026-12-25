// The path tracer on the graphics chip. How light behaves is in kernel.h, which stands in front of this when it is compiled,
// and is the same for the reference on the processor. Here is only what a chip does differently: finding what a ray
// hits, with its ray tracing hardware, and keeping the books of a few million pixels at once.

#include <metal_raytracing>

namespace pathtracer {

// Where the triangles of a thing are. Both numbers are addresses in the chip's memory.
struct Mesh {
    device const Corner* corners;
    device const uint* indices;
};

struct Shot {
    uint width, height;
    uint firstSample, samples;
    uint seed;
    int mostBounces;
    uint tilesAcross, unused;
};

struct Tracer {
    raytracing::instance_acceleration_structure things;
    device const Placement* placements;
    device const Mesh* meshes;

    bool nearest(Ray ray, thread Found& found, thread device const Placement*& placement) const {
        raytracing::intersector<raytracing::triangle_data, raytracing::instancing> search;
        search.assume_geometry_type(raytracing::geometry_type::triangle);
        search.force_opacity(raytracing::forced_opacity::opaque);
        const auto hit = search.intersect(raytracing::ray(ray.origin, ray.direction, 0.0f, kFar), things, 0xFF);
        if (hit.type == raytracing::intersection_type::none) return false;
        const uint thing = hit.instance_id;
        placement = &placements[thing];
        const Mesh mesh = meshes[thing];
        device const uint* at = mesh.indices + hit.primitive_id * 3;
        found.away = hit.distance, found.thing = int(thing);
        foundOn(mesh.corners[at[0]], mesh.corners[at[1]], mesh.corners[at[2]], hit.triangle_barycentric_coord.x, hit.triangle_barycentric_coord.y,
                *placement, found);
        return true;
    }

    bool blocked(Ray ray, float distance) const {
        raytracing::intersector<raytracing::instancing> search;
        search.assume_geometry_type(raytracing::geometry_type::triangle);
        search.force_opacity(raytracing::forced_opacity::opaque);
        search.accept_any_intersection(true);
        return search.intersect(raytracing::ray(ray.origin, ray.direction, 0.0f, distance), things, 0xFF).type != raytracing::intersection_type::none;
    }
};

FIXED uint kTile = 16;

}

using namespace pathtracer;

// One batch of samples for each pixel of the tiles in the list, a group of threads for each tile.
kernel void expose(uint2 inTile [[thread_position_in_threadgroup]], uint2 group [[threadgroup_position_in_grid]],
                   uint index [[simdgroup_index_in_threadgroup]], constant Shot& shot [[buffer(0)]],
                   constant Room& room [[buffer(1)]], constant View& view [[buffer(2)]], device const float2* gloss [[buffer(3)]],
                   raytracing::instance_acceleration_structure things [[buffer(4)]], device const Placement* placements [[buffer(5)]],
                   device const Mesh* meshes [[buffer(6)]], device const uint* tiles [[buffer(7)]], device float4* light [[buffer(8)]],
                   device uint* lost [[buffer(9)]]) {
    const uint tile = tiles[group.x];
    const uint2 at = uint2(tile % shot.tilesAcross, tile / shot.tilesAcross) * kTile + inTile;
    if (at.x >= shot.width || at.y >= shot.height) return;
    const Tracer tracer{things, placements, meshes};
    float4 sum = float4(0.0f);
    uint bad = 0;
    for (uint i = 0; i < shot.samples; ++i) {
        Random random = randomFor(at.x, at.y, shot.firstSample + i, shot.seed);
        const Ray ray = cameraRay(view, at.x, at.y, random);
        const Seen seen = tracePath(tracer, room, gloss, ray, random, shot.mostBounces);
        const float brightness = luminance(seen.light);
        // No branch here: with one around the sum, and counting the bad ones atomically in it, now and then a whole group of 32 threads
        // ended with nothing in the sum, on an M5 Pro with macOS 26.5.
        const bool good = isfinite(brightness);
        sum += select(float4(0.0f), float4(seen.light, brightness * brightness), good);
        bad += good ? 0u : 1u;
    }
    light[at.y * shot.width + at.x] += sum;
    lost[tile * 8 + index % 8] += simd_sum(bad);
}

// How much noise is left in each tile of the finished picture, from how far the samples of its pixels were apart.
kernel void judge(uint2 inTile [[thread_position_in_threadgroup]], uint2 group [[threadgroup_position_in_grid]], uint index [[simdgroup_index_in_threadgroup]],
                  uint groups [[simdgroups_per_threadgroup]], constant Shot& shot [[buffer(0)]], device const uint* tiles [[buffer(7)]], device const float4* light [[buffer(8)]],
                  device const uint* samples [[buffer(9)]], device float* noise [[buffer(10)]], threadgroup float* sums [[threadgroup(0)]]) {
    const uint tile = tiles[group.x];
    const uint2 at = uint2(tile % shot.tilesAcross, tile / shot.tilesAcross) * kTile + inTile;
    float error = 0.0f, pixels = 0.0f;
    if (at.x < shot.width && at.y < shot.height) {
        const float4 sum = light[at.y * shot.width + at.x] / float(samples[tile]);
        const float mean = luminance(sum.xyz), variance = max(sum.w - mean * mean, 0.0f) / float(max(samples[tile], 2u) - 1u);
        error = variance * square(filmSlope(mean)), pixels = 1.0f;
    }
    error = simd_sum(error), pixels = simd_sum(pixels);
    sums[index * 2] = error, sums[index * 2 + 1] = pixels;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (inTile.x != 0 || inTile.y != 0) return;
    float all = 0.0f, count = 0.0f;
    for (uint i = 0; i < groups; ++i) all += sums[i * 2], count += sums[i * 2 + 1];
    noise[tile] = samples[tile] < 2 ? 255.0f : sqrt(all / max(count, 1.0f));
}

// What rays hit, for comparing with the reference.
struct RayHit {
    float away, u, v;
    int thing;
    uint triangle, blocked;
};
kernel void intersectAll(uint index [[thread_position_in_grid]], device const Ray* rays [[buffer(0)]], device RayHit* hits [[buffer(1)]],
                         raytracing::instance_acceleration_structure things [[buffer(4)]]) {
    raytracing::intersector<raytracing::triangle_data, raytracing::instancing> search;
    search.assume_geometry_type(raytracing::geometry_type::triangle);
    search.force_opacity(raytracing::forced_opacity::opaque);
    const auto hit = search.intersect(raytracing::ray(rays[index].origin, rays[index].direction, 0.0f, kFar), things, 0xFF);
    RayHit out;
    out.thing = hit.type == raytracing::intersection_type::none ? -1 : int(hit.instance_id);
    out.away = hit.distance, out.u = hit.triangle_barycentric_coord.x, out.v = hit.triangle_barycentric_coord.y, out.triangle = hit.primitive_id;
    const Tracer tracer{things, nullptr, nullptr};
    out.blocked = tracer.blocked(rays[index], kFar);
    hits[index] = out;
}
