// The path tracer on the graphics chip. How light behaves is in kernel.h, which stands in front of this when it is compiled,
// and is the same for the reference on the processor. Here is only what a chip does differently: finding what a ray
// hits, with its ray tracing hardware, and keeping the books of a few million pixels at once.

#include <metal_raytracing>

namespace pathtracer {

// Where the triangles of a thing are: addresses in the chip's memory, and what its hardware finds them by.
struct Mesh {
    device const Corner* corners;
    device const uint* indices;
    raytracing::primitive_acceleration_structure triangles;
};

struct Shot {
    uint width, height;
    uint firstSample, samples;
    uint seed;
    int mostBounces;
    uint tilesAcross;
    int order;  // for evenlyFor(), or -1 for randomFor()
};

// What is kept of each pixel: sums over its samples. The fourth numbers are sums of squares of the brightness, for telling how
// far the samples are apart.
struct Pixel {
    float4 light;   // all of it
    float4 matte;   // the part from the matte ground of what is seen there
    float4 ground;  // the colour of that ground; fourth: squares of the light that is not from there
    float4 shape;   // the normal; fourth: one over how far away it is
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
        fill(thing, hit.distance, hit.primitive_id, hit.triangle_barycentric_coord, found);
        return true;
    }

    bool leaves(Ray ray, float distance, int thing, thread Found& found) const {
        raytracing::intersector<raytracing::triangle_data> search;
        search.assume_geometry_type(raytracing::geometry_type::triangle);
        search.force_opacity(raytracing::forced_opacity::opaque);
        const auto hit = search.intersect(raytracing::ray(ray.origin, ray.direction, 0.0f, distance), meshes[thing].triangles);
        if (hit.type == raytracing::intersection_type::none) return false;
        fill(uint(thing), hit.distance, hit.primitive_id, hit.triangle_barycentric_coord, found);
        return true;
    }

    void fill(uint thing, float away, uint triangle, float2 where, thread Found& found) const {
        device const Mesh& mesh = meshes[thing];
        device const uint* at = mesh.indices + triangle * 3;
        found.away = away, found.thing = int(thing);
        foundOn(mesh.corners[at[0]], mesh.corners[at[1]], mesh.corners[at[2]], where.x, where.y, placements[thing], found);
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

struct Exposed {
    Pixel sum;
    uint bad;
};

// `samples` samples of one pixel, from number `first` on.
inline Exposed samplesOf(uint2 at, uint first, uint samples, constant Shot& shot, constant Room& room, constant View& view, device const float2* gloss,
                         thread const Tracer& tracer) {
    Exposed all{{float4(0.0f), float4(0.0f), float4(0.0f), float4(0.0f)}, 0};
    // The chip runs 32 threads in step. If each sample were a loop of its own, they would all wait for the longest path every time, so
    // there is one loop over the surfaces of all samples, and a thread whose path ends sets out on the next at once.
    Path path;
    bool ended = true;
    for (uint i = 0; i < samples;) {
        if (ended) {
            const uint sample = first + i;
            Random random = shot.order >= 0 ? evenlyFor(at.x, at.y, sample, shot.seed, uint(shot.order)) : randomFor(at.x, at.y, sample, shot.seed);
            const Ray ray = cameraRay(view, at.x, at.y, random);
            path = setOut(ray, random);
        }
        ended = !oneFurther(tracer, room, gloss, shot.mostBounces, path);
        if (!ended) continue;
        ++i;
        const Seen seen = path.seen;
        const float brightness = luminance(seen.light), matte = luminance(seen.matteLight);
        // No branch here: with one around the sums, and counting the bad ones atomically in it, now and then a whole group of 32 threads
        // ended with nothing in a sum, on an M5 Pro with macOS 26.5.
        const bool good = isfinite(brightness);
        all.sum.light += select(float4(0.0f), float4(seen.light, brightness * brightness), good);
        all.sum.matte += select(float4(0.0f), float4(seen.matteLight, matte * matte), good);
        all.sum.ground += select(float4(0.0f), float4(seen.matte, square(brightness - matte)), good);
        all.sum.shape += select(float4(0.0f), float4(seen.normal, 1.0f / seen.away), good);
        all.bad += good ? 0u : 1u;
    }
    return all;
}

// For each pixel of the tiles in the list, a group of threads for each tile.
kernel void expose(uint2 inTile [[thread_position_in_threadgroup]], uint2 group [[threadgroup_position_in_grid]], constant Shot& shot [[buffer(0)]],
                   constant Room& room [[buffer(1)]], constant View& view [[buffer(2)]], device const float2* gloss [[buffer(3)]],
                   raytracing::instance_acceleration_structure things [[buffer(4)]], device const Placement* placements [[buffer(5)]],
                   device const Mesh* meshes [[buffer(6)]], device const uint* tiles [[buffer(7)]], device Pixel* pixels [[buffer(8)]],
                   device float* counts [[buffer(9)]], device uint* lost [[buffer(10)]]) {
    const uint tile = tiles[group.x];
    const uint2 at = uint2(tile % shot.tilesAcross, tile / shot.tilesAcross) * kTile + inTile;
    if (at.x >= shot.width || at.y >= shot.height) return;
    const Exposed more = samplesOf(at, shot.firstSample, shot.samples, shot, room, view, gloss, Tracer{things, placements, meshes});
    const uint index = at.y * shot.width + at.x;
    const float kept = shot.firstSample > 0 ? 1.0f : 0.0f;  // what is there before the first sample is from the last picture
    device Pixel& pixel = pixels[index];
    pixel.light = pixel.light * kept + more.sum.light, pixel.matte = pixel.matte * kept + more.sum.matte;
    pixel.ground = pixel.ground * kept + more.sum.ground, pixel.shape = pixel.shape * kept + more.sum.shape;
    counts[index] = counts[index] * kept + float(shot.samples);
    lost[index % 4096] += more.bad;  // two threads may meet here and one count be lost, but not all of them
}

// Blocks of work on a list: so many samples of one pixel, see askForMore(). Several threads can be at the same pixel at once, so each
// block's sums are first kept apart, and then added one after the other. In whatever order they were done, the picture is the same.
FIXED uint kBlock = 8, kPixelBits = 24;

inline uint pixelOf(uint listed) { return listed & ((1u << kPixelBits) - 1u); }

kernel void exposeListed(uint index [[thread_position_in_grid]], constant Shot& shot [[buffer(0)]], constant Room& room [[buffer(1)]],
                         constant View& view [[buffer(2)]], device const float2* gloss [[buffer(3)]],
                         raytracing::instance_acceleration_structure things [[buffer(4)]], device const Placement* placements [[buffer(5)]],
                         device const Mesh* meshes [[buffer(6)]], device const uint* list [[buffer(7)]], device uint* lost [[buffer(10)]],
                         device Pixel* sums [[buffer(11)]]) {
    const uint pixel = pixelOf(list[index]), block = list[index] >> kPixelBits;
    const Exposed more = samplesOf(uint2(pixel % shot.width, pixel / shot.width), block * kBlock, kBlock, shot, room, view, gloss,
                                   Tracer{things, placements, meshes});
    sums[index] = more.sum;
    lost[pixel % 4096] += more.bad;
}

// The blocks of a pixel are next to each other on the list; the thread that comes to the first one adds them all.
kernel void addListed(uint index [[thread_position_in_grid]], uint count [[threads_per_grid]], device const uint* list [[buffer(7)]],
                      device Pixel* pixels [[buffer(8)]], device float* counts [[buffer(9)]], device const Pixel* sums [[buffer(11)]]) {
    const uint pixel = pixelOf(list[index]);
    if (index > 0 && pixelOf(list[index - 1]) == pixel) return;
    Pixel sum = pixels[pixel];
    uint next = index;
    for (; next < count && pixelOf(list[next]) == pixel; ++next) {
        sum.light += sums[next].light, sum.matte += sums[next].matte, sum.ground += sums[next].ground, sum.shape += sums[next].shape;
    }
    pixels[pixel] = sum;
    counts[pixel] += float((next - index) * kBlock);
}

// How much noise is left in each tile of the finished picture, from how far the samples of its pixels were apart.
kernel void judge(uint2 inTile [[thread_position_in_threadgroup]], uint2 group [[threadgroup_position_in_grid]], uint index [[simdgroup_index_in_threadgroup]],
                  uint groups [[simdgroups_per_threadgroup]], constant Shot& shot [[buffer(0)]], device const uint* tiles [[buffer(7)]], device const Pixel* pixels [[buffer(8)]],
                  device const float* counts [[buffer(9)]], device float* noise [[buffer(10)]], threadgroup float* sums [[threadgroup(0)]]) {
    const uint tile = tiles[group.x];
    const uint2 at = uint2(tile % shot.tilesAcross, tile / shot.tilesAcross) * kTile + inTile;
    float error = 0.0f, inside = 0.0f;
    if (at.x < shot.width && at.y < shot.height) {
        const float count = counts[at.y * shot.width + at.x];
        const float4 sum = pixels[at.y * shot.width + at.x].light / count;
        const float mean = luminance(sum.xyz), variance = count < 2.0f ? kFar : max(sum.w - mean * mean, 0.0f) / (count - 1.0f);
        error = variance * square(filmSlope(mean)), inside = 1.0f;
    }
    error = simd_sum(error), inside = simd_sum(inside);
    sums[index * 2] = error, sums[index * 2 + 1] = inside;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (inTile.x != 0 || inTile.y != 0) return;
    float all = 0.0f, count = 0.0f;
    for (uint i = 0; i < groups; ++i) all += sums[i * 2], count += sums[i * 2 + 1];
    noise[tile] = min(sqrt(all / max(count, 1.0f)), 255.0f);
}

// ---- Taking out the noise ------------------------------------------------------------------------------------------
//
// What is left of the noise is averaged away over neighbours that show the same surface under the same light. The light from the
// matte ground is taken without the ground's colour, so that specks and lines in that colour never meet the filter, and the
// rest, which is mostly reflections, goes separately. A neighbour counts less the more its normal, its place and its
// brightness differ, and the brightness is measured against the noise both have: with more samples the noise goes down, ever
// smaller differences are taken for real, and in the end every pixel stands for itself alone. So the picture still
// converges to the true one (Dammertz et al., "Edge-Avoiding A-Trous Wavelet Transform"; Schied et al., "Spatiotemporal
// Variance-Guided Filtering").

struct Filter {
    uint width, height;
    int step;          // how far apart the neighbours looked at are
    float strictness;  // how many times the noise two pixels may differ
    int scattered;     // 1: each somewhere about its place, another for every pixel, or their grid would show in the picture
};

// The ground's colour, but never quite black, so that one can divide by it.
inline float3 groundOf(device const Pixel& pixel, float samples) { return max(pixel.ground.xyz / samples, 0.004f); }

// To the nearest number that the filter's textures can hold. Left to itself the chip cuts off, and a part in a thousand of the light
// is gone after a few rounds. The largest they hold is 65504; the spread of a black pixel's few bright samples can be more, and
// without end it would blot out everything around.
inline float4 rounded(float4 v) { return float4(half4(min(v, 65000.0f))); }

kernel void sortLight(uint2 at [[thread_position_in_grid]], constant Shot& shot [[buffer(0)]], device const Pixel* pixels [[buffer(8)]],
                      device const float* counts [[buffer(9)]], texture2d<float, access::write> matteOut [[texture(0)]],
                      texture2d<float, access::write> restOut [[texture(1)]], texture2d<float, access::write> shapeOut [[texture(2)]]) {
    device const Pixel& pixel = pixels[at.y * shot.width + at.x];
    const float count = max(counts[at.y * shot.width + at.x], 1.0f), others = max(count - 1.0f, 1.0f);
    const float3 ground = groundOf(pixel, count), matte = pixel.matte.xyz / count, rest = max(pixel.light.xyz / count - matte, 0.0f);
    const float ofMatte = max(pixel.matte.w / count - square(luminance(matte)), 0.0f) / others;
    const float ofRest = max(pixel.ground.w / count - square(luminance(rest)), 0.0f) / others;
    matteOut.write(rounded(float4(matte / ground, ofMatte / square(luminance(ground)))), at);
    restOut.write(rounded(float4(rest, ofRest)), at);
    const float3 normal = pixel.shape.xyz;
    const float size = length(normal);
    shapeOut.write(float4(size > 0.0f ? normal / size : float3(0.0f), pixel.shape.w / count), at);
}

kernel void smooth(uint2 at [[thread_position_in_grid]], constant Filter& filter [[buffer(0)]], constant View& view [[buffer(2)]],
                   texture2d<float, access::read> matteIn [[texture(0)]], texture2d<float, access::read> restIn [[texture(1)]],
                   texture2d<float, access::read> shape [[texture(2)]], texture2d<float, access::write> matteOut [[texture(3)]],
                   texture2d<float, access::write> restOut [[texture(4)]], texture2d<float, access::read> matteGuide [[texture(5)]],
                   texture2d<float, access::read> restGuide [[texture(6)]]) {
    const int2 here = int2(at), size = int2(int(filter.width), int(filter.height));
    const float4 matte = matteIn.read(at), rest = restIn.read(at), own = shape.read(at);
    if (own.w <= 1e-19f) {
        matteOut.write(matte, at), restOut.write(rest, at);
        return;
    }
    // The noise of a single pixel is itself a rough guess.
    float2 noise = float2(0.0f);
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const uint2 there = uint2(clamp(here + int2(x, y), int2(0), size - 1));
            noise += float2(matteGuide.read(there).w, restGuide.read(there).w) * (x == 0 ? 0.5f : 0.25f) * (y == 0 ? 0.5f : 0.25f);
        }
    }
    const float2 allowed = 1.0f / (filter.strictness * sqrt(noise) + 1e-6f);
    const float2 bright = float2(luminance(matteGuide.read(at).xyz), luminance(restGuide.read(at).xyz));
    const auto along = [&](int2 p) {
        return view.forward + view.right * ((float(p.x) + 0.5f) / float(filter.width) * 2.0f - 1.0f) + view.up * (1.0f - (float(p.y) + 0.5f) / float(filter.height) * 2.0f);
    };
    const float3 place = normalize(along(here)) / own.w;
    const float pixelWide = 2.0f * length(view.up) / float(filter.height) / own.w;
    float4 matteSum = matte, restSum = rest;
    float2 weights = float2(1.0f);
    const float nearness[3] = {1.0f, 2.0f / 3.0f, 1.0f / 6.0f};
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            int2 there = here + int2(x, y) * filter.step;
            if (filter.scattered) {
                const float2 off = vec2(noise2(float2(at) + float(5 * y + x) * 7.31f), noise2(float2(at) + float(5 * y + x) * 3.77f + 91.0f));
                there += int2(floor((off - 0.5f) * float(filter.step) + 0.5f));
            }
            if ((x == 0 && y == 0) || any(there < 0) || any(there >= size)) continue;
            const float4 other = shape.read(uint2(there));
            if (other.w <= 1e-19f) continue;
            const float3 way = normalize(along(there)) / other.w - place;
            const float off = max(abs(dot(way, own.xyz)), abs(dot(way, other.xyz))) / (0.12f * length(way) + 0.5f * pixelWide);
            const float bent = pow(max(dot(own.xyz, other.xyz), 0.0f), 128.0f);
            const float alike = nearness[abs(x)] * nearness[abs(y)] * bent * exp(-off * off);
            if (alike < 1e-4f) continue;
            const float4 matteThere = matteIn.read(uint2(there)), restThere = restIn.read(uint2(there));
            const float2 differ = abs(float2(luminance(matteGuide.read(uint2(there)).xyz), luminance(restGuide.read(uint2(there)).xyz)) - bright) * allowed;
            const float2 weight = alike * exp(-differ);
            matteSum += matteThere * float4(float3(weight.x), weight.x * weight.x);
            restSum += restThere * float4(float3(weight.y), weight.y * weight.y);
            weights += weight;
        }
    }
    matteOut.write(rounded(matteSum / float4(float3(weights.x), weights.x * weights.x)), at);
    restOut.write(rounded(restSum / float4(float3(weights.y), weights.y * weights.y)), at);
}

// Light and colour together again.
kernel void joinLight(uint2 at [[thread_position_in_grid]], constant Shot& shot [[buffer(0)]], device const Pixel* pixels [[buffer(8)]],
                      device const float* counts [[buffer(9)]], texture2d<float, access::read> matte [[texture(0)]],
                      texture2d<float, access::read> rest [[texture(1)]], texture2d<float, access::write> lightOut [[texture(2)]]) {
    const float count = max(counts[at.y * shot.width + at.x], 1.0f);
    lightOut.write(float4(matte.read(at).xyz * groundOf(pixels[at.y * shot.width + at.x], count) + rest.read(at).xyz, 1.0f), at);
}

// Along edges and in narrow gaps a pixel has few neighbours like itself, and the filter leaves its noise in. How much, it says
// itself: next to the light it hands on the noise that goes with it. Noise is seen by area, not by pixel, so it is the neighbourhood
// that has to be calm enough. The fewest samples that achieve this go to pixels in proportion to how far each one's samples
// are apart. They are put on a list in blocks of a few each, so that the chip's threads all have about the same to do.
struct Asking {
    uint width, height;
    uint tilesAcross, tilesDown;
    float allowed;  // steps of the finished picture's 255
    uint most;      // samples for one pixel
};

// How far one sample of a pixel is from the next, in steps of the finished picture's 255, as far as the filter cannot help it.
kernel void measureSpread(uint2 at [[thread_position_in_grid]], constant Asking& asking [[buffer(0)]], device const Pixel* pixels [[buffer(8)]],
                          device const float* counts [[buffer(9)]], texture2d<float, access::read> matte [[texture(0)]],
                          texture2d<float, access::read> rest [[texture(1)]], texture2d<float, access::write> spread [[texture(3)]]) {
    const uint index = at.y * asking.width + at.x;
    const float3 ground = groundOf(pixels[index], counts[index]);
    const float4 ofMatte = matte.read(at), ofRest = rest.read(at);
    const float bright = luminance(ofMatte.xyz * ground + ofRest.xyz);
    spread.write(float4(sqrt((ofMatte.w * square(luminance(ground)) + ofRest.w) * counts[index]) * filmSlope(bright)), at);
}

kernel void averageSpread(uint2 tile [[thread_position_in_grid]], constant Asking& asking [[buffer(0)]], device float* spreads [[buffer(3)]],
                          texture2d<float, access::read> spread [[texture(3)]]) {
    float sum = 0.0f, count = 0.0f;
    for (uint y = tile.y * kTile; y < min(tile.y * kTile + kTile, asking.height); ++y) {
        for (uint x = tile.x * kTile; x < min(tile.x * kTile + kTile, asking.width); ++x) sum += spread.read(uint2(x, y)).x, count += 1.0f;
    }
    spreads[tile.y * asking.tilesAcross + tile.x] = sum / count;
}

// How many blocks each pixel wants, and how many all in a row together, which is how much of the list the row will take.
kernel void askForMore(uint2 at [[thread_position_in_grid]], constant Asking& asking [[buffer(0)]], device ushort* wanted [[buffer(1)]],
                       device atomic_uint* rows [[buffer(2)]], device const float* spreads [[buffer(3)]], device const float* counts [[buffer(9)]],
                       texture2d<float, access::read> spread [[texture(3)]]) {
    float own = 0.0f, around = 0.0f;
    const int2 tile = int2(at / kTile), size = int2(int(asking.width), int(asking.height)), tiles = int2(int(asking.tilesAcross), int(asking.tilesDown));
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            const float share = (x == 0 ? 0.5f : 0.25f) * (y == 0 ? 0.5f : 0.25f);
            // One pixel alone may by chance not have noticed yet how far its samples are apart.
            own += spread.read(uint2(clamp(int2(at) + int2(x, y), int2(0), size - 1))).x * share;
            const int2 there = clamp(tile + int2(x, y), int2(0), tiles - 1);
            around += spreads[there.y * tiles.x + there.x] * share;
        }
    }
    const uint index = at.y * asking.width + at.x;
    const uint has = uint(counts[index]) / kBlock;
    const uint blocks = uint(clamp(own * around / square(asking.allowed), 0.0f, float(asking.most)) / float(kBlock) + 0.5f);
    wanted[index] = blocks > has ? ushort(blocks - has) : ushort(0);
    if (blocks > has) atomic_fetch_add_explicit(&rows[at.y], blocks - has, memory_order_relaxed);
}

// Puts the wishes of some rows on the list: as many rows as it has room for.
kernel void listWanted(uint2 inRows [[thread_position_in_grid]], constant Asking& asking [[buffer(0)]], device const ushort* wanted [[buffer(1)]],
                       device uint* list [[buffer(3)]], device atomic_uint& length [[buffer(4)]], constant int& firstRow [[buffer(5)]],
                       device const float* counts [[buffer(9)]]) {
    const uint index = (uint(firstRow) + inRows.y) * asking.width + inRows.x, blocks = wanted[index];
    if (blocks == 0) return;
    const uint has = uint(counts[index]) / kBlock, first = atomic_fetch_add_explicit(&length, blocks, memory_order_relaxed);
    for (uint i = 0; i < blocks; ++i) list[first + i] = index | (has + i) << kPixelBits;
}

// The light as it was found.
kernel void rawLight(uint2 at [[thread_position_in_grid]], constant Shot& shot [[buffer(0)]], device const Pixel* pixels [[buffer(8)]],
                     device const float* counts [[buffer(9)]], texture2d<float, access::write> lightOut [[texture(2)]]) {
    const float count = max(counts[at.y * shot.width + at.x], 1.0f);
    lightOut.write(float4(pixels[at.y * shot.width + at.x].light.xyz / count, 1.0f), at);
}

// ---- Developing: as film.cpp does it -------------------------------------------------------------------------------

struct Glow {
    uint2 cells;  // how many there are across and down
    uint cell;    // how many pixels wide one is
};

// The average of each square of pixels; fourth: how many there are in it.
kernel void blurPixels(uint2 at [[thread_position_in_grid]], constant Glow& glow [[buffer(0)]], device float4* averages [[buffer(1)]],
                       texture2d<float, access::read> light [[texture(2)]]) {
    const uint2 from = at * glow.cell, to = min(from + glow.cell, uint2(light.get_width(), light.get_height()));
    float3 sum = float3(0.0f);
    for (uint y = from.y; y < to.y; ++y) {
        float3 row = float3(0.0f);
        for (uint x = from.x; x < to.x; ++x) row += light.read(uint2(x, y)).xyz;
        sum += row;
    }
    const float count = float((to.x - from.x) * (to.y - from.y));
    averages[at.y * glow.cells.x + at.x] = float4(sum / count, count);
}
// The same for squares of 4 x 4 of those.
kernel void blurAgain(uint2 at [[thread_position_in_grid]], constant Glow& from [[buffer(0)]], device const float4* averages [[buffer(1)]],
                      constant Glow& to [[buffer(2)]], device float4* wide [[buffer(3)]]) {
    float4 sum = float4(0.0f);
    for (uint y = at.y * 4; y < min(at.y * 4 + 4, from.cells.y); ++y) {
        for (uint x = at.x * 4; x < min(at.x * 4 + 4, from.cells.x); ++x) {
            const float4 one = averages[y * from.cells.x + x];
            sum += float4(one.xyz * one.w, one.w);
        }
    }
    wide[at.y * to.cells.x + at.x] = float4(sum.xyz / sum.w, sum.w);
}

inline float3 glowAt(device const float4* averages, constant Glow& glow, float2 at) {
    const float2 cell = clamp(at / float(glow.cell) - 0.5f, 0.0f, float2(glow.cells - 1u));
    const uint2 low = uint2(cell), high = min(low + 1u, glow.cells - 1u);
    const float2 part = cell - float2(low);
    const float3 above = mix(averages[low.y * glow.cells.x + low.x].xyz, averages[low.y * glow.cells.x + high.x].xyz, part.x);
    const float3 below = mix(averages[high.y * glow.cells.x + low.x].xyz, averages[high.y * glow.cells.x + high.x].xyz, part.x);
    return mix(above, below, part.y);
}

kernel void develop(uint2 at [[thread_position_in_grid]], constant Glow& near [[buffer(0)]], device const float4* nearGlow [[buffer(1)]],
                    constant Glow& far [[buffer(2)]], device const float4* farGlow [[buffer(3)]], device uchar* print [[buffer(4)]],
                    texture2d<float, access::read> light [[texture(2)]]) {
    const float2 middle = float2(at) + 0.5f;
    const uint width = light.get_width(), height = light.get_height();
    const float3 glow = 0.5f * (glowAt(nearGlow, near, middle) + glowAt(farGlow, far, middle));
    const uchar3 done = uchar3(clamp(developed(light.read(at).xyz, glow, at.x, at.y, int(width), int(height)) + 0.5f, 0.0f, 255.0f));
    device uchar* to = print + (at.y * width + at.x) * 3;
    to[0] = done.x, to[1] = done.y, to[2] = done.z;
}

// ---- For checking --------------------------------------------------------------------------------------------------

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
