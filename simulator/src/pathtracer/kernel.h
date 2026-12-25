// What the path tracer knows about light: surfaces, lamps, chance, and the walk of one path through the scene.
//
// This file is written in what C++ and Metal's shading language have in common, so that an engine on the graphics chip
// runs the very same lines as the reference on the processor and cannot drift away from it. Whoever includes it brings a
// `Tracer`, which finds what a ray hits; see tracePath() at the end. Four words stand for the memory something is in,
// which only Metal wants to know: LOCAL for a function's own, SHARED for what all paths read, GIVEN for the few things that
// are the same for a whole picture, FIXED for constants.
//
// Lengths are metres, colours are linear, and light is measured as in Studio (light_rig.h): in the picture a surface of
// colour c under light E looks c / pi * E bright.

#pragma once

#ifdef __METAL_VERSION__
#include <metal_stdlib>
using namespace metal;
#define LOCAL thread
#define SHARED device
#define GIVEN constant
#define FIXED constant
#else
#include <cmath>
#include <cstdint>

#include <simd/simd.h>
#define LOCAL
#define SHARED
#define GIVEN
#define FIXED inline constexpr
#endif

namespace pathtracer {

#ifndef __METAL_VERSION__
using uint = uint32_t;
using simd::float2;
using simd::float3;
using simd::float4;
using simd::uint2;
using simd::uint4;
using simd::cross;
using simd::dot;
using simd::length;
using simd::normalize;
using std::abs;
using std::atan2;
using std::cos;
using std::exp;
using std::floor;
using std::fmod;
using std::isfinite;
using std::log;
using std::pow;
using std::sin;
using std::sqrt;

inline float min(float a, float b) { return a < b ? a : b; }
inline float max(float a, float b) { return a > b ? a : b; }
inline float clamp(float x, float low, float high) { return min(max(x, low), high); }
inline float saturate(float x) { return clamp(x, 0.0f, 1.0f); }
inline float fract(float x) { return x - floor(x); }
inline float round(float x) { return std::nearbyint(x); }
inline float mix(float a, float b, float t) { return a + (b - a) * t; }
inline float3 mix(float3 a, float3 b, float t) { return a + (b - a) * t; }
inline float smoothstep(float low, float high, float x) {
    const float t = saturate((x - low) / (high - low));
    return t * t * (3.0f - 2.0f * t);
}
inline float2 floor(float2 v) { return simd::floor(v); }
inline float3 fract(float3 v) { return v - simd::floor(v); }
inline float2 fract(float2 v) { return v - simd::floor(v); }
inline float2 abs(float2 v) { return simd::fabs(v); }
inline float3 abs(float3 v) { return simd::fabs(v); }
inline float2 max(float2 a, float2 b) { return simd::max(a, b); }
inline float3 max(float3 a, float3 b) { return simd::max(a, b); }
#endif

// What Metal's own fast sine gets wrong in the last digits, the pattern of a printed part would multiply by 43758.
#ifdef __METAL_VERSION__
inline float exactSin(float x) { return precise::sin(x); }
#else
inline float exactSin(float x) { return sin(x); }
#endif

inline float2 vec2(float x, float y) { float2 v; v.x = x, v.y = y; return v; }
inline float3 vec3(float x, float y, float z) { float3 v; v.x = x, v.y = y, v.z = z; return v; }
inline float3 vec3(float all) { return vec3(all, all, all); }

FIXED float kPi = 3.14159265358979f;
FIXED float kFar = 1e20f;

inline float square(float x) { return x * x; }
inline float brightest(float3 c) { return max(c.x, max(c.y, c.z)); }
inline float luminance(float3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

// ---- What is in the scene ------------------------------------------------------------------------------------------

struct Ray {
    float3 origin, direction;
};

// How a thing is drawn. Everything but a Plain one has a pattern worked out from where on it one looks.
enum LookKind { kPlain, kPrinted, kServo, kTable };

struct Look {
    float3 color;
    float3 printedAlong;  // the way a printed part stood in the printer, in its own frame
    float roughness;
    float metallic;
    int kind;
    // For plastic that light gets into: how far it goes there on average before it is turned aside, in metres, and how much of it
    // goes on each time. 0: it stays at the surface. Only for shapes without holes, see Shape::closed().
    float step = 0.0f;
    float3 goesOn = vec3(0.0f);
};

// One corner of a shape's triangles, in the shape's own frame.
struct Corner {
    float3 position, normal;
};

// Where a shape stands. The rows of the matrices; the fourth number of each is the shift.
struct Placement {
    float4 toWorld[3];
    float4 toLocal[3];
    Look look;
};

inline float3 turned(SHARED const float4* rows, float3 v) {
    return vec3(dot(rows[0].xyz, v), dot(rows[1].xyz, v), dot(rows[2].xyz, v));
}
inline float3 moved(SHARED const float4* rows, float3 p) {
    return turned(rows, p) + vec3(rows[0].w, rows[1].w, rows[2].w);
}
// A normal goes the other way through the transposed matrix, so `rows` are those of the inverse.
inline float3 normalTurned(SHARED const float4* rows, float3 n) {
    return normalize(rows[0].xyz * n.x + rows[1].xyz * n.y + rows[2].xyz * n.z);
}

// A softbox: a sheet of cloth with a lamp behind it, so it is brightest in the middle. `lamp` of its power comes from a
// round spot that fades out over `spread` of its half width and height, the rest evenly from all of it. It shines
// to its front only, the camera does not see it, and nothing bumps into it.
struct Softbox {
    float3 centre, across, up;  // across and up reach from the middle to the edges
    float3 front;               // unit length, towards the scene
    float3 radiance;            // the average over the box
    float lamp, spread;
    float spotInside;  // how much of the spot falls on the cloth; the rest of its light is not lost, the spot is that much brighter
};

FIXED int kMostBoxes = 4;

// Everything that is not made of triangles: the lamps, the light of the room, and the paper.
struct Room {
    Softbox boxes[kMostBoxes];
    int boxCount;
    // The room itself, in every direction in which there is nothing else.
    float3 domeColor;
    float domeLevel, domeRise;  // how bright at the horizon, and how much more overhead
    // The paper: flat around the table, then a wide curve up into a wall, the same all the way round. Light passes over its
    // top edge, but to the camera it goes on for ever.
    int hasPaper;
    float3 paperColor;
    float2 tableCentre, tableHalf;
    float paperHeight, tableTop, paperFlat, paperCurve, paperTop;
    float wallLamps;  // see wallLight(); 0: there are none, and the paper has only the light that falls on it
    int grid;         // lines every 10 cm on the table
};

// ---- Chance --------------------------------------------------------------------------------------------------------

// Random numbers that follow from the pixel, the number of the sample and the seed alone, in whatever order paths are
// traced and on whatever machine. They come in pairs, and there are two kinds.
//
// randomFor(): each sample's are independent of all others.
//
// evenlyFor(): the pairs of 2^order samples of a pixel lie evenly in the square, those of neighbouring pixels fall between them,
// and so on for ever larger blocks of pixels: one point set for the whole picture, dealt out along a curve that goes through it
// quarter by quarter. What is too bright in one pixel is then too dark in the next, and to an eye, or a filter, the noise is gone
// long before it is gone from the pixels (Ahmed and Wonka, "Screen-Space Blue-Noise Diffusion of Monte Carlo Sampling Error via
// Hierarchical Ordering of Pixels"). The points are Sobol's, shuffled anew for each pair a path draws (Burley, "Practical
// Hash-based Owen Scrambling").
struct Random {
    uint index, seed;
    uint pairs;  // drawn so far
    float spare;
    bool hasSpare;
};

inline uint turnedRound(uint v) {
#ifdef __METAL_VERSION__
    return reverse_bits(v);
#else
    return __builtin_bitreverse32(v);
#endif
}

// Jarzynski and Olano, "Hash Functions for GPU Rendering".
inline uint4 scrambled(uint4 v) {
    v = v * 1664525u + 1013904223u;
    v.x += v.y * v.w, v.y += v.z * v.x, v.z += v.x * v.y, v.w += v.y * v.z;
    v ^= v >> 16u;
    v.x += v.y * v.w, v.y += v.z * v.x, v.z += v.x * v.y, v.w += v.y * v.z;
    return v;
}
inline uint4 scrambled(uint a, uint b, uint c, uint d) {
    uint4 v;
    v.x = a, v.y = b, v.z = c, v.w = d;
    return scrambled(v);
}

// Changes each bit depending on those below it alone (Vegdahl, "Building a Better LK Hash").
inline uint upwards(uint v, uint seed) {
    v ^= v * 0x3d20adeau;
    v += seed;
    v *= (seed >> 16u) | 1u;
    v ^= v * 0x05526c56u;
    v ^= v * 0x53a22864u;
    return v;
}

inline Random randomFor(uint x, uint y, uint sample, uint seed) {
    Random random;
    random.index = 0, random.seed = scrambled(x, y, sample, seed).x;
    random.pairs = 0, random.spare = 0.0f, random.hasSpare = false;
    return random;
}

// The bits of a number below 256, each followed by a 0.
inline uint spreadOut(uint v) {
    v = (v | (v << 4u)) & 0x0f0fu;
    v = (v | (v << 2u)) & 0x3333u;
    return (v | (v << 1u)) & 0x5555u;
}

inline Random evenlyFor(uint x, uint y, uint sample, uint seed, uint order) {
    Random random;
    random.index = ((spreadOut(x & 255u) | (spreadOut(y & 255u) << 1u)) << order) | (sample & ((1u << order) - 1u));
    random.seed = scrambled(x >> 8u, y >> 8u, sample >> order, seed ^ 0x5bd1e995u).x;
    random.pairs = 0, random.spare = 0.0f, random.hasSpare = false;
    return random;
}

inline float fromBits(uint v) { return float(v >> 8u) * 5.9604644775390625e-8f; }

// Two numbers from 0 up to but not including 1.
inline float2 nextPair(LOCAL Random& random) {
    const uint4 key = scrambled(random.seed, random.pairs++, 0x9e3779b9u, 0x7f4a7c15u);
    const uint i = turnedRound(upwards(turnedRound(random.index), key.x));
    // The second number of Sobol's pairs: bit k of i goes into every bit whose own number is part of k's.
    uint j = i;
    j ^= (j >> 16u) & 0x0000ffffu;
    j ^= (j >> 8u) & 0x00ff00ffu;
    j ^= (j >> 4u) & 0x0f0f0f0fu;
    j ^= (j >> 2u) & 0x33333333u;
    j ^= (j >> 1u) & 0x55555555u;
    return vec2(fromBits(turnedRound(upwards(i, key.y))), fromBits(turnedRound(upwards(j, key.z))));
}

inline float next(LOCAL Random& random) {
    if (random.hasSpare) {
        random.hasSpare = false;
        return random.spare;
    }
    const float2 pair = nextPair(random);
    random.spare = pair.y, random.hasSpare = true;
    return pair.x;
}

// Whether the first number of a pair says yes, with this chance. What is left of the number is as good as new.
inline bool drawn(LOCAL float2& pair, float chance) {
    const bool yes = pair.x < chance;
    pair.x = min(yes ? pair.x / chance : (pair.x - chance) / (1.0f - chance), 0.99999994f);
    return yes;
}

// ---- Directions ----------------------------------------------------------------------------------------------------

// Two directions square to a normal and to each other (Duff et al., "Building an Orthonormal Basis, Revisited").
inline void frameAround(float3 n, LOCAL float3& side, LOCAL float3& over) {
    const float sign = n.z >= 0.0f ? 1.0f : -1.0f;
    const float a = -1.0f / (sign + n.z), b = n.x * n.y * a;
    side = vec3(1.0f + sign * n.x * n.x * a, sign * b, -sign * n.x);
    over = vec3(b, sign + n.y * n.y * a, -n.y);
}

inline float3 cosineDirection(float u, float v) {
    const float r = sqrt(u), turn = 2.0f * kPi * v;
    return vec3(r * cos(turn), r * sin(turn), sqrt(max(1.0f - u, 0.0f)));
}

// ---- How surfaces send light back ----------------------------------------------------------------------------------

// A coat with a rough finish over a matte ground, or bare metal, which has no ground. The finish is GGX with the
// height-correlated Smith term. Light that hits it more than once is not lost: what the finish does not send back at the first
// go is either spread evenly (Kulla and Conty) or reaches the ground, so that a white thing in a white room disappears.
//
// For that it takes how much light the finish sends back in all, by the angle and the roughness. The table has pairs:
// that for a perfect mirror is x + y, and for one that sends back f straight on it is f * x + y.
FIXED int kGlossAngles = 64, kGlossRoughnesses = 32;  // after them come the averages over all angles, one for each roughness

struct Surface {
    float3 position;
    float3 start;   // where rays that leave it begin: clear of the triangle, on the round surface it stands for
    float3 facet;   // the triangle's own normal, towards the viewer
    float3 normal;  // the one light goes by
    float3 matte, mirror, glow;
    float roughness;
    float coat;  // 0: only the matte ground, as paper
    bool deep = false;  // light goes into it and comes out somewhere else, see wander()
};

inline float2 glossAverage(SHARED const float2* gloss, float roughness) {
    const float r = saturate(roughness) * float(kGlossRoughnesses - 1);
    const int row = int(min(r, float(kGlossRoughnesses - 2)));
    SHARED const float2* averages = gloss + kGlossRoughnesses * kGlossAngles;
    return averages[row] + (averages[row + 1] - averages[row]) * (r - float(row));
}

inline float2 glossAt(SHARED const float2* gloss, float cosine, float roughness) {
    const float r = saturate(roughness) * float(kGlossRoughnesses - 1), a = sqrt(saturate(cosine)) * float(kGlossAngles - 1);
    const int row = int(min(r, float(kGlossRoughnesses - 2))), column = int(min(a, float(kGlossAngles - 2)));
    SHARED const float2* at = gloss + row * kGlossAngles + column;
    const float2 here = at[0] + (at[1] - at[0]) * (a - float(column));
    const float2 above = at[kGlossAngles] + (at[kGlossAngles + 1] - at[kGlossAngles]) * (a - float(column));
    return here + (above - here) * (r - float(row));
}

inline float alphaOf(float roughness) { return max(roughness * roughness, 0.001f); }

inline float ggx(float nh, float alpha2) {
    const float d = (nh * alpha2 - nh) * nh + 1.0f;
    return alpha2 / (kPi * d * d);
}
// The part of the microfacets one sees from an angle, and the same for two angles, over 4 * nl * nv.
inline float smithOne(float nv, float alpha2) { return 2.0f * nv / (nv + sqrt(alpha2 + (1.0f - alpha2) * nv * nv)); }
inline float smithBoth(float nl, float nv, float alpha2) {
    return 0.5f / (nv * sqrt(alpha2 + (1.0f - alpha2) * nl * nl) + nl * sqrt(alpha2 + (1.0f - alpha2) * nv * nv));
}

// A microfacet's normal out of those that can be seen from `v`, in the frame where the normal is z (Heitz 2018).
inline float3 visibleFacet(float3 v, float alpha, float u1, float u2) {
    const float3 stretched = normalize(vec3(alpha * v.x, alpha * v.y, v.z));
    const float flat = stretched.x * stretched.x + stretched.y * stretched.y;
    const float3 side = flat > 1e-12f ? vec3(-stretched.y, stretched.x, 0.0f) / sqrt(flat) : vec3(1.0f, 0.0f, 0.0f);
    const float3 over = cross(stretched, side);
    const float r = sqrt(u1), turn = 2.0f * kPi * u2, s = 0.5f * (1.0f + stretched.z);
    const float x = r * cos(turn), y = (1.0f - s) * sqrt(max(1.0f - x * x, 0.0f)) + s * r * sin(turn);
    const float3 h = side * x + over * y + stretched * sqrt(max(1.0f - x * x - y * y, 0.0f));
    return normalize(vec3(alpha * h.x, alpha * h.y, max(h.z, 1e-6f)));
}

// All of a surface's reflection that depends on the viewer alone, worked out once for each point.
struct Reflection {
    float3 normal, side, over, toEye;
    float3 mirror;
    float3 again;     // what the finish sends back after more than one hit, evenly in all directions
    float3 ground;    // what the matte ground sends back, before the way out through the coat
    float3 lostAgain; // the average colour of light hit more than once
    float3 letIn;     // what the coat leaves of the light from inside on its way to the viewer
    float roughness, alpha, nv, coat;
    float pickMirror; // how often a path follows the mirror rather than the matte ground
    bool deep;        // then the ground is not in here, but at the far end of wander()
};

// How a surface at `surface` looks from `toEye`.
inline Reflection reflectionOf(LOCAL const Surface& surface, float3 toEye, SHARED const float2* gloss) {
    Reflection r;
    r.normal = surface.normal, r.toEye = toEye, r.mirror = surface.mirror, r.coat = surface.coat;
    frameAround(r.normal, r.side, r.over);
    r.roughness = surface.roughness, r.alpha = alphaOf(surface.roughness);
    r.nv = max(dot(r.normal, toEye), 1e-4f);
    r.deep = surface.deep, r.letIn = vec3(1.0f);
    r.again = r.lostAgain = vec3(0.0f);
    r.ground = surface.matte / kPi;
    r.pickMirror = 0.0f;
    if (r.coat == 0.0f) return r;
    const float2 here = glossAt(gloss, r.nv, r.roughness), all = glossAverage(gloss, r.roughness);
    const float once = here.x + here.y, onceAll = all.x + all.y;
    const float3 average = r.mirror * (20.0f / 21.0f) + 1.0f / 21.0f;
    // For deep plastic this little goes into it instead: a path that has either the mirror or the plastic to follow would seldom find it,
    // and then it would be a spark.
    if (!r.deep) r.lostAgain = average * average * onceAll / (vec3(1.0f) - average * (1.0f - onceAll));
    r.again = r.lostAgain * (1.0f - once) / (kPi * max(1.0f - onceAll, 1e-6f));
    const float3 sent = r.mirror * here.x + here.y, sentInAll = sent + r.lostAgain * (1.0f - once);
    const float3 sentAverage = r.mirror * all.x + all.y + r.lostAgain * (1.0f - onceAll);
    r.letIn = (vec3(1.0f) - sentInAll) / max(vec3(1.0f) - sentAverage, vec3(1e-6f));
    r.ground = surface.deep ? vec3(0.0f) : surface.matte / kPi * r.letIn;
    const float byMirror = luminance(sent), evenly = luminance(r.lostAgain) * (1.0f - once) + luminance(surface.matte * (vec3(1.0f) - sentInAll));
    r.pickMirror = clamp(byMirror / max(byMirror + evenly, 1e-6f), 0.05f, 0.95f);
    return r;
}

// The part of the light arriving at an angle that gets through the coat; `once`: the part that the coat sends back at the first go.
inline float3 through(LOCAL const Reflection& r, float cosine, SHARED const float2* gloss, LOCAL float& once) {
    const float2 there = glossAt(gloss, cosine, r.roughness);
    once = there.x + there.y;
    return vec3(1.0f) - (r.mirror * there.x + there.y + r.lostAgain * (1.0f - once));
}

// The part of the light from `toLight` that goes to the viewer, times the cosine, and how likely directionFrom() is to pick
// that direction, for each unit of solid angle. `matte` is what of it comes from the ground.
inline float3 sentBack(LOCAL const Reflection& r, float3 toLight, SHARED const float2* gloss, LOCAL float& chance, LOCAL float3& matte) {
    const float nl = dot(r.normal, toLight);
    chance = 0.0f, matte = vec3(0.0f);
    if (nl <= 0.0f) return vec3(0.0f);
    chance = r.deep ? 0.0f : (1.0f - r.pickMirror) * nl / kPi;
    if (r.coat == 0.0f) return matte = r.ground * nl;
    const float3 halfway = normalize(toLight + r.toEye);
    const float nh = saturate(dot(r.normal, halfway)), vh = saturate(dot(r.toEye, halfway)), alpha2 = r.alpha * r.alpha;
    const float facets = ggx(nh, alpha2), away = 1.0f - vh, away2 = away * away;
    const float3 fresnel = r.mirror + (vec3(1.0f) - r.mirror) * (away2 * away2 * away);
    chance += r.pickMirror * facets * smithOne(r.nv, alpha2) / (4.0f * r.nv);
    float once;
    matte = r.ground * through(r, nl, gloss, once) * nl;
    return (fresnel * (facets * smithBoth(nl, r.nv, alpha2)) + r.again * (1.0f - once)) * nl + matte;
}
inline float3 sentBack(LOCAL const Reflection& r, float3 toLight, SHARED const float2* gloss, LOCAL float& chance) {
    float3 matte;
    return sentBack(r, toLight, gloss, chance, matte);
}

inline float3 directionFrom(LOCAL const Reflection& r, LOCAL Random& random) {
    float2 u = nextPair(random);
    float3 local;
    if (r.deep || drawn(u, r.pickMirror)) {
        const float3 eye = vec3(dot(r.toEye, r.side), dot(r.toEye, r.over), r.nv);
        const float3 h = visibleFacet(normalize(eye), r.alpha, u.x, u.y);
        local = h * (2.0f * dot(eye, h)) - eye;
    } else {
        local = cosineDirection(u.x, u.y);
    }
    return normalize(r.side * local.x + r.over * local.y + r.normal * local.z);
}

// ---- Lamps ---------------------------------------------------------------------------------------------------------

// How likely a point of the box is picked, u and v going from -1 to 1, and how bright it is there next to the box's average.
// Both go up and down together, so that every point of the box brings about the same.
inline float2 softboxDensity(GIVEN const Softbox& box, float u, float v) {
    const float spot = exp(-0.5f * (u * u + v * v) / square(box.spread)) / (2.0f * kPi * square(box.spread));
    const float even = (1.0f - box.lamp) * 0.25f;
    return vec2(even + box.lamp * spot, 4.0f * (even + box.lamp * spot / box.spotInside));
}

struct LampLight {
    float3 radiance;
    float3 toward;
    float distance;
    float chance;  // for each unit of solid angle, as seen from the point it lights; 0: nothing comes from there
};

inline LampLight softboxSample(GIVEN const Softbox& box, float3 from, LOCAL Random& random) {
    float2 pick = nextPair(random);
    float u, v;
    if (drawn(pick, box.lamp)) {
        const float r = box.spread * sqrt(-2.0f * log(max(1.0f - pick.x, 1e-12f)));
        u = r * cos(2.0f * kPi * pick.y), v = r * sin(2.0f * kPi * pick.y);
    } else {
        u = 2.0f * pick.x - 1.0f, v = 2.0f * pick.y - 1.0f;
    }
    LampLight light;
    light.chance = 0.0f, light.radiance = vec3(0.0f), light.distance = 0.0f, light.toward = box.front;
    if (max(abs(u), abs(v)) > 1.0f) return light;
    const float3 to = box.centre + box.across * u + box.up * v - from;
    const float distance2 = dot(to, to);
    light.distance = sqrt(distance2);
    light.toward = to / light.distance;
    const float facing = -dot(light.toward, box.front);
    if (facing <= 0.0f) return light;
    const float2 density = softboxDensity(box, u, v);
    light.radiance = box.radiance * density.y;
    light.chance = density.x / (length(box.across) * length(box.up)) * distance2 / facing;
    return light;
}

// How often each lamp is asked at a surface: every time, if there is time to ask them `all`, or else one of them only, picked by about
// how much each would give there if nothing were in the way.
struct Asked {
    float often[kMostBoxes];
    int first, after;  // those to ask now
};
inline Asked lampsToAsk(GIVEN const Room& room, float3 from, float3 normal, bool all, LOCAL Random& random) {
    Asked asked;
    asked.first = 0, asked.after = room.boxCount;
    float sum = 0.0f;
    for (int i = 0; i < kMostBoxes; ++i) {
        asked.often[i] = i < room.boxCount ? 1.0f : 0.0f;
        if (all || i >= room.boxCount) continue;
        const float3 to = room.boxes[i].centre - from;
        const float away2 = dot(to, to), away = sqrt(away2);
        // The middle of the box says little about its rims, and the normal little about a mirror, so none is left out.
        asked.often[i] = luminance(room.boxes[i].radiance) * length(room.boxes[i].across) * length(room.boxes[i].up) / away2 *
                         max(dot(to, normal) / away, 0.05f) * max(-dot(to, room.boxes[i].front) / away, 0.05f);
        sum += asked.often[i];
    }
    if (all || room.boxCount == 0) return asked;
    float left = next(random) * sum;
    asked.first = room.boxCount - 1;
    for (int i = 0; i + 1 < room.boxCount; ++i) {
        if (left < asked.often[i]) {
            asked.first = i;
            break;
        }
        left -= asked.often[i];
    }
    asked.after = asked.first + 1;
    for (int i = 0; i < room.boxCount; ++i) asked.often[i] /= sum;
    return asked;
}

// The box as a ray runs into it.
inline LampLight softboxSeen(GIVEN const Softbox& box, Ray ray) {
    LampLight light;
    light.chance = 0.0f, light.radiance = vec3(0.0f), light.distance = kFar, light.toward = ray.direction;
    const float facing = -dot(ray.direction, box.front);
    if (facing <= 1e-6f) return light;
    const float away = dot(ray.origin - box.centre, box.front) / facing;
    if (away <= 0.0f) return light;
    const float3 at = ray.origin + ray.direction * away - box.centre;
    const float u = dot(at, box.across) / dot(box.across, box.across), v = dot(at, box.up) / dot(box.up, box.up);
    if (max(abs(u), abs(v)) > 1.0f) return light;
    const float2 density = softboxDensity(box, u, v);
    light.radiance = box.radiance * density.y;
    light.distance = away;
    light.chance = density.x / (length(box.across) * length(box.up)) * away * away / facing;
    return light;
}

inline float3 domeSeen(GIVEN const Room& room, float3 direction) {
    return room.domeColor * (room.domeLevel + room.domeRise * max(direction.z, 0.0f));
}

// Two ways of finding the same light share it out by how likely each was to find it.
inline float shareOf(float own, float other) {
    const float a = own * own, b = other * other;
    return a > 0.0f ? a / (a + b) : 0.0f;
}

// ---- The paper -----------------------------------------------------------------------------------------------------

// How far a point is outside the bowl the paper makes, negative inside, and which way that is. `p` is from the middle of
// the paper's flat part.
inline float outsidePaper(GIVEN const Room& room, float3 p, LOCAL float3& outward) {
    const float across = length(p.xy);
    const float2 out = across > 1e-6f ? p.xy / across : vec2(1.0f, 0.0f);
    const float intoCurve = across - room.paperFlat, under = room.paperCurve - p.z;
    if (intoCurve > 0.0f && under > 0.0f) {
        const float reach = sqrt(intoCurve * intoCurve + under * under);
        outward = vec3(out.x * intoCurve, out.y * intoCurve, -under) / max(reach, 1e-6f);
        return reach - room.paperCurve;
    }
    const float wall = across - room.paperFlat - room.paperCurve;
    if (wall > -p.z) {
        outward = vec3(out.x, out.y, 0.0f);
        return wall;
    }
    outward = vec3(0.0f, 0.0f, -1.0f);
    return -p.z;
}

// Where a ray from inside the bowl reaches it, or kFar. The bowl is convex, so stepping back from outside by the slope of
// the distance never steps past the surface, and is there after a few steps.
inline float paperAlong(GIVEN const Room& room, Ray ray) {
    const float3 from = ray.origin - vec3(room.tableCentre.x, room.tableCentre.y, room.paperHeight);
    const float radius = room.paperFlat + room.paperCurve;
    if (dot(from.xy, from.xy) > radius * radius || from.z < 0.0f) return kFar;
    float t = ray.direction.z < 0.0f ? -from.z / ray.direction.z : kFar;
    const float a = dot(ray.direction.xy, ray.direction.xy);
    if (a > 1e-12f) {
        const float b = dot(from.xy, ray.direction.xy), c = dot(from.xy, from.xy) - radius * radius;
        t = min(t, (sqrt(max(b * b - a * c, 0.0f)) - b) / a);
    }
    if (t >= kFar) return kFar;
    for (int i = 0; i < 12; ++i) {
        float3 outward;
        const float outside = outsidePaper(room, from + ray.direction * t, outward), slope = dot(outward, ray.direction);
        if (outside < 1e-6f || slope < 1e-6f) break;
        t -= outside / slope;
    }
    return max(t, 0.0f);
}

// The light on the wall by lamps of its own, as in any studio, or it would go dark towards the top. They also make up for
// what the softboxes do not give it: those shine forwards, and where the wall passes behind one there would be an edge.
// `along` is how far the point is from the middle, on the paper.
FIXED float kWallFrom = 1.8f;
inline float3 wallLight(GIVEN const Room& room, float3 position, float3 normal, float along) {
    if (room.wallLamps <= 0.0f) return vec3(0.0f);
    float3 light = vec3(0.98f, 0.99f, 1.02f) * (room.wallLamps * smoothstep(0.35f, 3.2f, along));
    const float share = smoothstep(0.35f, kWallFrom, along);
    for (int i = 0; i < room.boxCount; ++i) {
        GIVEN const Softbox& box = room.boxes[i];
        const float3 to = box.centre - position;
        const float distance2 = dot(to, to);
        const float3 toward = to / sqrt(distance2);
        const float missing = 1.0f - max(-dot(toward, box.front), 0.0f);
        light += box.radiance * (share * 4.0f * length(box.across) * length(box.up) * missing * max(dot(normal, toward), 0.0f) / distance2);
    }
    return light;
}

inline Surface paperAt(GIVEN const Room& room, float3 position) {
    const float3 p = position - vec3(room.tableCentre.x, room.tableCentre.y, room.paperHeight);
    float3 outward;
    outsidePaper(room, p, outward);
    // How far one would have to walk on the paper from its middle.
    const float across = length(p.xy);
    const float angle = atan2(max(across - room.paperFlat, 0.0f), max(room.paperCurve - p.z, 1e-6f));
    const float along = min(across, room.paperFlat) + (across > room.paperFlat ? room.paperCurve * angle : 0.0f) + max(p.z - room.paperCurve, 0.0f);
    Surface surface;
    surface.position = position;
    surface.facet = surface.normal = -outward;
    surface.start = position + surface.facet * 1e-5f;
    surface.matte = room.paperColor;
    surface.mirror = vec3(0.0f);
    surface.glow = room.paperColor / kPi * wallLight(room, position, surface.normal, along);
    surface.roughness = 1.0f, surface.coat = 0.0f, surface.deep = false;
    return surface;
}

// ---- What things look like up close --------------------------------------------------------------------------------
// The patterns are those of Studio's shaders.h, which says more about each. Studio has to fade them out where they get
// smaller than a pixel; here many samples share a pixel, and their average does that by itself.

inline float noise1(float n) { return fract(exactSin(n * 12.9898f) * 43758.5453f); }

inline float smoothNoise(float x) {
    const float whole = floor(x), part = x - whole;
    return mix(noise1(whole), noise1(whole + 1.0f), part * part * (3.0f - 2.0f * part)) * 2.0f - 1.0f;
}

inline float noise2(float2 p) {
    float3 q = fract(vec3(p.x, p.y, p.x) * 0.1031f);
    q += dot(q, q.yzx + 33.33f);
    return fract((q.x + q.y) * q.z);
}

inline float blots(float2 at, float size) {
    const float2 p = at / size, whole = floor(p);
    float2 part = p - whole;
    part = part * part * (3.0f - 2.0f * part);
    return mix(mix(noise2(whole), noise2(whole + vec2(1.0f, 0.0f)), part.x),
               mix(noise2(whole + vec2(0.0f, 1.0f)), noise2(whole + vec2(1.0f, 1.0f)), part.x), part.y) * 2.0f - 1.0f;
}

inline float outsideTable(GIVEN const Room& room, float2 fromCentre) {
    const float kCorner = 0.03f;
    const float2 q = abs(fromCentre) - room.tableHalf + kCorner;
    return length(max(q, vec2(0.0f, 0.0f))) + min(max(q.x, q.y), 0.0f) - kCorner;
}

// The table's top: a sheet of dark grey linoleum. `shiny` is how strong its reflection is, against the average.
inline float3 linoleum(GIVEN const Room& room, float2 at, LOCAL float& shiny) {
    const float mottled = 0.045f * blots(at, 0.0009f) + 0.035f * blots(at + 0.3f, 0.0027f) + 0.02f * blots(at + 0.7f, 0.06f);
    float3 matte = vec3(0.115f, 0.118f, 0.122f) * (1.0f + mottled);
    shiny = 1.0f + 0.16f * blots(at + 1.7f, 0.038f) + 0.10f * blots(vec2(0.8f * at.x + 0.6f * at.y, -0.6f * at.x + 0.8f * at.y), 0.011f);
    const float2 cell = floor(at / 0.012f), inCell = at / 0.012f - cell;
    const float chance = noise2(cell);
    if (chance > 0.62f) {
        const float2 speck = vec2(0.15f + 0.7f * noise2(cell + 17.0f), 0.15f + 0.7f * noise2(cell + 31.0f));
        // Larger and fainter than Studio's: bright ones a pixel wide pass for noise.
        const float size = mix(0.00035f, 0.00080f, fract(chance * 37.0f)), away = length(inCell - speck) * 0.012f;
        matte += 0.035f * (1.0f - smoothstep(0.5f * size, 1.2f * size, away));
    }
    if (room.grid) {
        const float2 lines = abs(fract(at / 0.1f - 0.5f) - 0.5f) * 0.1f;
        if (min(lines.x, lines.y) < 0.00035f && -outsideTable(room, at - room.tableCentre) > 0.012f) {
            matte = mix(matte, vec3(0.46f, 0.47f, 0.47f), 0.42f * (0.9f + 0.1f * blots(at + 2.3f, 0.004f)));
        }
    }
    return matte;
}

// The table's edge: birch plywood, every second layer turned.
inline float3 plywood(GIVEN const Room& room, float3 position, float3 normal) {
    const float along = position.x + position.y;
    const float height = position.z - room.paperHeight + 0.00012f * blots(vec2(along, position.z * 0.5f), 0.02f);
    const float layer = height / 0.00139f, joint = round(layer), away = layer - joint, which = away > 0.0f ? joint : joint - 1.0f;
    const float alongX = square(normal.y) / max(dot(normal.xy, normal.xy), 1e-6f);
    const float ends = which - 2.0f * floor(which / 2.0f) < 0.5f ? alongX : 1.0f - alongX;
    const float grain = mix(blots(vec2(along * 0.08f, position.z), 0.0003f), blots(vec2(along, position.z), 0.00035f), ends);
    const float3 own = mix(vec3(0.620f, 0.480f, 0.325f), vec3(0.450f, 0.325f, 0.205f), ends) *
                       (1.0f + 0.10f * grain + 0.14f * (noise2(vec2(which, 3.0f)) - 0.5f) + 0.08f * blots(vec2(along, 20.0f * position.z), 0.045f));
    return abs(away) < 0.075f ? own * 0.55f : own;
}

// What a ray found on a shape, as a Tracer hands it over. `local` is in the shape's own frame. surfaceOf() adds the pattern of the
// material to the normal light goes by, and rounds the edges that the model has sharp.
struct Found {
    float away;
    int thing;  // which of the things in the scene
    float3 position, rounded, facet, normal;  // facet and normal point out of the shape; for rounded see roundedPoint()
    float3 local, localFacet;
};

// Where rays should leave a flat triangle that stands for a piece of a round surface: on the round surface, or its neighbours
// would throw shadows with corners on it (Hanika, "Hacking the Shadow Terminator"). u and v belong to b and c.
inline float3 roundedPoint(float3 p, float3 a, float3 b, float3 c, float3 na, float3 nb, float3 nc, float u, float v) {
    const float3 fromA = p - a, fromB = p - b, fromC = p - c;
    return p - (na * (min(dot(fromA, na), 0.0f) * (1.0f - u - v)) + nb * (min(dot(fromB, nb), 0.0f) * u) + nc * (min(dot(fromC, nc), 0.0f) * v));
}

// So far from a surface that a ray leaving it does not hit it again.
inline float clearance(float3 p) { return 4e-6f * (1.0f + brightest(abs(p))); }

// Fills in what there is to know about a point on a triangle. u and v are how much of b and c there is in it. The normals say
// which side is out, whichever way around the corners go.
inline void foundOn(SHARED const Corner& a, SHARED const Corner& b, SHARED const Corner& c, float u, float v, SHARED const Placement& placement,
                    LOCAL Found& found) {
    const float w = 1.0f - u - v;
    found.local = a.position * w + b.position * u + c.position * v;
    const float3 normal = a.normal * w + b.normal * u + c.normal * v, across = cross(b.position - a.position, c.position - a.position);
    found.localFacet = normalize(dot(across, normal) < 0.0f ? -across : across);
    found.position = moved(placement.toWorld, found.local);
    found.rounded = moved(placement.toWorld, roundedPoint(found.local, a.position, b.position, c.position, a.normal, b.normal, c.normal, u, v));
    found.facet = normalTurned(placement.toLocal, found.localFacet);
    found.normal = dot(normal, normal) > 0.0f ? normalTurned(placement.toLocal, normal) : found.facet;
}

// The case of a servo has round edges, which are what one sees of a black thing: each catches light from somewhere. In the model they are
// sharp. The normal of the round edge at `p`, in millimetres, or 0 where the case is flat. The four long edges at the ends of its slanted
// corners have a radius of 2 mm; the rims of both ends are as wide here as they look in photographs of the arm, which is a little more than on
// the maker's drawing. `rubbed` goes from 0 to 1 on the way to such an edge, where hands have worn the grain off.
FIXED float kRim = 0.7f;
inline float3 servoNormal(float3 p, float3 facet, LOCAL float& rubbed) {
    const float2 at = vec2(p.x, abs(p.y));  // both sides are the same
    const float up = p.z < 0.0f ? -1.0f : 1.0f, top = p.x < 7.2f ? 15.9f : 14.4f;
    float3 out = facet;
    float into = kRim;  // how far from the sharp edge
    if (abs(facet.z) < 0.5f) {
        const float2 first = at - vec2(18.87f, 10.40f), second = at - vec2(20.70f, 8.57f);  // from the middles of the two circles
        const bool onFirst = first.x > 0.0f && first.y > first.x, onSecond = second.y > 0.0f && second.x > second.y;
        const float2 round = onFirst ? first : second;
        const float reach = length(round);
        if ((onFirst || onSecond) && abs(reach - 2.0f) < 0.3f) out = vec3(round.x, p.y < 0.0f ? -round.y : round.y, 0.0f) / reach;
        into = top - abs(p.z);
        if (into >= 0.0f && into < kRim) out = normalize(out + vec3(0.0f, 0.0f, up * (1.0f - into / kRim)));
    } else if (abs(abs(p.z) - top) < 0.1f) {
        // The sides of the outline: along y, along x and the slanted ones. The nearest is the one whose edge this is.
        const float overY = 12.4f - at.y, overX = 22.7f - abs(at.x), slanted = 22.70f - (at.x + at.y) * 0.70711f;
        into = min(min(overY, overX), slanted);
        const float right = p.y < 0.0f ? -1.0f : 1.0f;
        const float3 side = into == overY ? vec3(0.0f, right, 0.0f) : into == overX ? vec3(p.x < 0.0f ? -1.0f : 1.0f, 0.0f, 0.0f) : vec3(0.70711f, 0.70711f * right, 0.0f);
        if (into >= 0.0f && into < kRim) out = normalize(out + side * (1.0f - into / kRim));
    }
    rubbed = into >= 0.0f ? saturate(1.0f - into / kRim) : 0.0f;
    return dot(out, facet) > 0.99999f ? vec3(0.0f) : out;
}

// A thing that is not `inSight`, but only sends light on to a matte surface, can be simpler. The way through the plastic is followed only where one
// sees it: it costs more than all the rest in the hollows of the arm. But light that would seep through several walls in turn is left out there.
// There are no print lines. And mirrors are duller. A lamp's sharp image in the table or a screw is seldom found from a matte surface by chance, and
// then it is a spark; now the same light falls there, spread over a wider patch.
// Dull mirrors count as matte here, see kMirrored. So what the table's top mirrors is in part the simpler arm: a fiftieth of that light if one looks
// along the table and a fifth from straight above. In its wooden edge it is nearly all, unless one looks along that.
inline Surface surfaceOf(LOCAL const Found& found, SHARED const Placement& placement, GIVEN const Room& room, float3 toEye, bool inSight) {
    SHARED const Look& look = placement.look;
    Surface s;
    s.position = found.position, s.facet = found.facet, s.normal = found.normal;
    s.glow = vec3(0.0f), s.coat = 1.0f;
    s.deep = look.step > 0.0f && inSight;
    s.matte = look.color * (1.0f - look.metallic);
    s.mirror = mix(vec3(0.04f), look.color, look.metallic);
    s.roughness = clamp(look.roughness, 0.03f, 1.0f);
    const bool behind = dot(s.facet, toEye) < 0.0f;
    if (behind) s.facet = -s.facet, s.normal = -s.normal;
    if (look.kind == kPrinted && inSight) {
        // The printer's traces: rows of plastic, one for each layer on the sides and one for each stroke of the nozzle on
        // flat tops. Each is a little rounded, and no two came out quite the same.
        const bool flatTop = abs(dot(found.localFacet, look.printedAlong)) > 0.95f;
        const float3 p = look.printedAlong;
        const float3 along = flatTop ? normalize(vec3(p.y + p.z, p.z + p.x, p.x + p.y)) : p;
        const float rows = dot(found.local, along) / (flatTop ? 0.00042f : 0.0002f);
        const float shade = smoothNoise(rows) + smoothNoise(rows / 5.0f + 7.0f) + smoothNoise(rows / 23.0f + 14.0f);
        float3 across = turned(placement.toWorld, along);
        across -= s.normal * dot(across, s.normal);
        s.normal = normalize(s.normal + across * (0.16f * sin(2.0f * kPi * fract(rows)) + 0.03f * shade));
        s.matte *= 1.0f + 0.008f * shade;
        s.roughness = clamp(s.roughness + (flatTop ? -0.08f : 0.06f * shade), 0.3f, 0.7f);
    } else if (look.kind == kServo) {
        // The servo's model is one piece, but its discs are metal. The rest is a black case in three pieces with a fine groove between
        // them, and on top a glossy label. The sizes are from the maker's drawing (Feetech ST-3215-C044), in millimetres.
        const float3 p = found.local * 1000.0f;
        const bool disc = length(p.xy - vec2(12.4f, 0.0f)) < 10.15f && (p.z > 16.15f || p.z < -15.55f), plug = abs(p.x + 1.6f) < 1.1f && p.z < -15.95f;
        s.mirror = vec3(0.010f);  // the moulded grain swallows most of the 0.04 that smooth plastic has
        if (disc) {
            s.matte = vec3(0.0f), s.mirror = vec3(0.80f), s.roughness = abs(found.localFacet.z) > 0.5f ? 0.35f : 0.20f;
        } else if (plug && p.z < -19.3f) {
            // Where the cables go in, the model has two rows of three thick pegs. On the real one these are dark holes, each with a thin
            // contact in it.
            const float along = abs(p.y), hole = along < 3.85f ? 2.73f : along < 6.3f ? 5.0f : 7.6f, away = length(vec2(p.x + 1.55f, along - hole));
            if (away < 0.32f) s.matte = vec3(0.0f), s.mirror = vec3(0.70f, 0.60f, 0.40f), s.roughness = 0.40f;
            else if (away < 0.80f) s.matte = vec3(0.002f), s.mirror = vec3(0.004f);
        } else if (!plug) {
            const float groove = min(abs(p.z - 8.4f), abs(p.z + 4.4f));
            s.matte *= 1.0f - 0.2f * (1.0f - smoothstep(0.07f, 0.13f, groove));
            if (p.z > 16.9f && abs(p.x + 9.9f) < 7.95f && abs(p.y) < 5.5f) s.mirror = vec3(0.04f), s.roughness = 0.30f;
            float rubbed;
            const float3 round = servoNormal(p, found.localFacet, rubbed);
            // Worn edges shine, so they are bright only where one of them mirrors something bright. They are a little lighter too, more in some
            // places than in others: an even line all the way round looks like an outline drawn with a pen.
            s.mirror = mix(s.mirror, vec3(0.04f), rubbed), s.roughness = mix(s.roughness, 0.35f, rubbed);
            s.matte += vec3(0.03f) * (rubbed * rubbed * saturate(0.5f + blots(vec2(p.x + p.z, p.y - p.z), 4.0f)));
            if (dot(round, round) > 0.5f) s.normal = normalTurned(placement.toLocal, behind ? -round : round);
        }
    } else if (look.kind == kTable) {
        // Studio says 0.27 for both, but then shows the arm in the linoleum as sharply as this does, and so do photographs.
        const bool onTop = room.tableTop - s.position.z < 0.0021f;
        s.roughness = onTop ? 0.15f : 0.27f;
        float shiny = 0.5f;
        s.matte = onTop ? linoleum(room, s.position.xy, shiny) : plywood(room, s.position, s.normal);
        s.mirror = vec3(0.04f * shiny);
    }
    if (!inSight) s.roughness = max(s.roughness, 0.45f);
    // Round shapes are made of flat triangles, so near its outline the normal of the round one can point away from the viewer.
    const float seen = dot(s.normal, toEye);
    if (seen < 0.01f) s.normal = normalize(s.normal + toEye * (0.01f - seen));
    s.start = (behind ? found.position : found.rounded) + s.facet * clearance(found.position);
    return s;
}

// ---- Inside the plastic --------------------------------------------------------------------------------------------

// Light goes back and forth at random on a line and fades as it goes. How much of it comes out at the end that is `near` away, when
// the other is `far` away: sinh(fades * far) / sinh(fades * (near + far)).
inline float3 endOfLine(float3 fades, float near, float far) {
    const float3 both = fades * (-2.0f * (near + far)), beyond = fades * (-2.0f * far), way = fades * (-near);
    return vec3(exp(way.x) * (1.0f - exp(beyond.x)) / (1.0f - exp(both.x)), exp(way.y) * (1.0f - exp(beyond.y)) / (1.0f - exp(both.y)),
                exp(way.z) * (1.0f - exp(beyond.z)) / (1.0f - exp(both.z)));
}

// White plastic is not white at its surface. Light goes in, is turned aside again and again by the pigment, and comes out where it
// happens to meet the surface: a little further on, round an edge, or on the other side of a thin wall. This follows it. From
// `found`, where it goes in, to where it comes out, which is then in `found`; `weight` is how much of it is left. False if nothing is.
//
// Going in and coming out it takes any direction, more often a steep one, as through a rough surface. A third of the light is turned
// more than a dozen times, some of it for ever, and on the graphics chip 32 paths wait for the slowest. So after kMostTurns the rest
// is worked out: along the line on which it is going, how much would come out at either end if it went on at random between them.
// Against exact answers, solid pieces 10 steps thick then come out 4% too bright, and walls of 4 steps let through 8% too little.
FIXED int kMostTurns = 4;

template <class Tracer>
inline bool wander(LOCAL const Tracer& tracer, SHARED const Placement& placement, LOCAL Found& found, LOCAL Random& random, LOCAL float3& weight) {
    const int thing = found.thing;
    const float3 in = -found.localFacet;
    float3 side, over;
    frameAround(in, side, over);
    float2 u = nextPair(random);
    const float3 way = cosineDirection(u.x, u.y);
    Ray ray;
    ray.origin = found.local + in * clearance(found.local);
    ray.direction = side * way.x + over * way.y + in * way.z;
    weight = vec3(1.0f);
    for (int turn = 0; turn < kMostTurns; ++turn) {
        const float far = -log(max(1.0f - next(random), 1e-12f)) * placement.look.step;
        if (tracer.nearestOnThing(ray, far, thing, found)) return true;
        weight *= placement.look.goesOn;
        u = nextPair(random);
        const float up = 1.0f - 2.0f * u.x, out = sqrt(max(1.0f - up * up, 0.0f));
        ray.origin += ray.direction * far;
        ray.direction = vec3(out * cos(2.0f * kPi * u.y), out * sin(2.0f * kPi * u.y), up);
    }
    Found behind;
    const bool ahead = tracer.nearestOnThing(ray, kFar, thing, found);
    ray.direction = -ray.direction;
    if (!tracer.nearestOnThing(ray, kFar, thing, behind) || !ahead) return false;
    // In steps, and a little beyond the surface, where the light would run out. 0.4: most lines run aslant, the way out is shorter.
    const float a = found.away / placement.look.step + 0.71f, b = behind.away / placement.look.step + 0.71f;
    const float3 lost = max(vec3(1.0f) - placement.look.goesOn, vec3(1e-6f));
    const float3 fades = vec3(sqrt(lost.x), sqrt(lost.y), sqrt(lost.z)) * (0.4f * sqrt(3.0f));
    const float3 atA = endOfLine(fades, a, b), atB = endOfLine(fades, b, a);
    const float toA = luminance(atA) / max(luminance(atA + atB), 1e-30f);
    if (next(random) < toA) {
        weight *= atA / toA;
    } else {
        found = behind;
        weight *= atB / (1.0f - toA);
    }
    return true;
}

// How much has to go on at each turn for a thick piece to look as bright as `color` (Chiang and others 2016, "Practical and
// Controllable Subsurface Scattering").
inline float3 goesOnFor(float3 color) {
    const float3 power = color * (-5.09406f) + color * color * 2.61188f - color * color * color * 4.31805f;
    return vec3(1.0f - exp(power.x), 1.0f - exp(power.y), 1.0f - exp(power.z));
}

// ---- The camera ----------------------------------------------------------------------------------------------------

struct View {
    float3 eye, forward;
    float3 right, up;  // to the edges of the picture, one metre ahead
    int width, height;
    float lens, focus;  // the radius of the opening, and how far ahead everything is sharp; with an opening of 0 all is
};

// Through pixel (x, y), counted from the top left. A pixel collects light like a tent, from up to one pixel around its middle.
inline Ray cameraRay(GIVEN const View& view, uint x, uint y, LOCAL Random& random) {
    const float2 a = nextPair(random);
    const float dx = a.x < 0.5f ? sqrt(2.0f * a.x) - 1.0f : 1.0f - sqrt(2.0f - 2.0f * a.x);
    const float dy = a.y < 0.5f ? sqrt(2.0f * a.y) - 1.0f : 1.0f - sqrt(2.0f - 2.0f * a.y);
    const float px = (float(x) + 0.5f + dx) / float(view.width) * 2.0f - 1.0f, py = 1.0f - (float(y) + 0.5f + dy) / float(view.height) * 2.0f;
    Ray ray;
    ray.origin = view.eye;
    ray.direction = view.forward + view.right * px + view.up * py;
    if (view.lens > 0.0f) {
        const float2 b = nextPair(random);
        const float r = view.lens * sqrt(b.x), turn = 2.0f * kPi * b.y;
        const float3 on = (normalize(view.right) * cos(turn) + normalize(view.up) * sin(turn)) * r;
        ray.origin += on;
        ray.direction = ray.direction * view.focus - on;
    }
    ray.direction = normalize(ray.direction);
    return ray;
}

// Goes on with another of the pairs. The samples of a pixel lie evenly only where all of them use the same pair for the same thing,
// so what comes after a choice, or after a walk of any length, has to start from a fixed one.
inline Random startingAt(Random random, uint pair) {
    random.pairs = pair, random.hasSpare = false;
    return random;
}

// ---- One path ------------------------------------------------------------------------------------------------------

FIXED int kNothing = -1, kPaper = -2;
FIXED float kMirrored = 2.0f;  // a path likelier than this, for each unit of solid angle, to go where it went came off a mirror; a matte surface has 0.3 at most

struct Seen {
    float3 light;
    float3 matteLight;  // the part of it that comes from the matte ground of the first surface
    // Of that surface, for a denoiser: the colour of its ground and of its finish, its normal, how rough and how far away it is,
    // and which thing it belongs to, or one of the two above.
    float3 matte, mirror, normal;
    float roughness, away;
    int thing;
};

struct Path {
    Ray ray;  // on to the next surface
    Random random;
    Seen seen;                // so far
    float3 carried, byMatte;  // how much of the light from there on arrives, and how much of that goes by the first surface's ground
    float chance;             // how likely the last surface was to send the path this way
    float often[kMostBoxes];  // how often each lamp is asked at such a surface
    int bounce;               // how many surfaces it has met
};

inline Path setOut(Ray ray, Random random) {
    Path path;
    path.ray = ray, path.random = random;
    path.seen.light = path.seen.matteLight = path.seen.matte = path.seen.mirror = path.seen.normal = vec3(0.0f);
    path.seen.roughness = 1.0f, path.seen.away = kFar, path.seen.thing = kNothing;
    path.carried = vec3(1.0f), path.byMatte = vec3(0.0f), path.chance = 0.0f, path.bounce = 0;
    for (int i = 0; i < kMostBoxes; ++i) path.often[i] = 1.0f;
    return path;
}

// Follows light backwards from the camera, one surface further, and adds up what the lamps send along that way. False: this was the
// last. At each surface it asks the lamps straight on, and also goes where the surface would reflect; a lamp found both ways counts
// once.
//
// Tracer has   bool nearest(Ray, LOCAL Found&, SHARED const Placement* LOCAL&) const
//              bool blocked(Ray, float distance) const
// and          bool nearestOnThing(Ray, float distance, int thing, LOCAL Found&) const, which is nearest() for the triangles of that one thing,
//                                                          with a ray in the thing's own frame.
// This is all it needs to know about triangles.
template <class Tracer>
inline bool oneFurther(LOCAL const Tracer& tracer, GIVEN const Room& room, SHARED const float2* gloss, int mostBounces, LOCAL Path& path) {
    LOCAL Ray& ray = path.ray;
    LOCAL Random& random = path.random;
    LOCAL Seen& seen = path.seen;
    LOCAL float3& carried = path.carried;
    LOCAL float3& byMatte = path.byMatte;
    LOCAL float& chance = path.chance;
    const int bounce = path.bounce++;
    random = startingAt(random, uint(bounce) * 64u + 4u);
    Found found;
    SHARED const Placement* placement = nullptr;
    const bool onThing = tracer.nearest(ray, found, placement);
    float away = onThing ? found.away : kFar;
    if (bounce > 0) {
        for (int i = 0; i < room.boxCount; ++i) {
            const LampLight lamp = softboxSeen(room.boxes[i], ray);
            if (lamp.chance <= 0.0f || lamp.distance >= away) continue;
            const float3 light = lamp.radiance * shareOf(chance, lamp.chance * path.often[i]);
            seen.light += carried * light, seen.matteLight += byMatte * light;
        }
    }
    const float3 toEye = -ray.direction;
    Surface surface;
    if (onThing) {
        surface = surfaceOf(found, *placement, room, toEye, bounce == 0 || chance >= kMirrored);
    } else {
        if (room.hasPaper) away = paperAlong(room, ray);
        const float3 at = ray.origin + ray.direction * min(away, 1e6f);
        if (away >= kFar || (bounce > 0 && at.z - room.paperHeight > room.paperTop)) {
            const float3 light = domeSeen(room, ray.direction);
            seen.light += carried * light, seen.matteLight += byMatte * light;
            return false;
        }
        surface = paperAt(room, at);
    }
    if (bounce == 0) {
        seen.matte = surface.matte, seen.mirror = surface.coat * surface.mirror, seen.normal = surface.normal;
        seen.roughness = surface.roughness, seen.away = away, seen.thing = onThing ? found.thing : kPaper;
    }
    seen.light += carried * surface.glow, seen.matteLight += byMatte * surface.glow;
    if (bounce >= mostBounces) return false;

    const Reflection reflection = reflectionOf(surface, toEye, gloss);
    Asked asked = lampsToAsk(room, surface.start, surface.normal, bounce == 0, random);
    for (int i = asked.first; i < asked.after; ++i) {
        LampLight lamp = softboxSample(room.boxes[i], surface.start, random);
        lamp.chance *= asked.often[i];
        if (lamp.chance <= 0.0f || dot(lamp.toward, surface.facet) <= 0.0f) continue;
        float other;
        float3 matte;
        const float3 back = sentBack(reflection, lamp.toward, gloss, other, matte);
        if (brightest(back) <= 0.0f) continue;
        Ray shadow;
        shadow.origin = surface.start, shadow.direction = lamp.toward;
        if (tracer.blocked(shadow, lamp.distance * 0.9999f)) continue;
        const float3 light = lamp.radiance * (shareOf(lamp.chance, other) / lamp.chance);
        seen.light += carried * back * light, seen.matteLight += (bounce == 0 ? matte : byMatte * back) * light;
    }

    if (surface.deep && next(random) >= reflection.pickMirror) {
        // Into the plastic. Where the light comes out again the lamps are asked as at any matte surface.
        float3 left;
        random = startingAt(random, uint(bounce) * 64u + 24u);
        if (!wander(tracer, *placement, found, random, left)) return false;
        random = startingAt(random, uint(bounce) * 64u + 48u);
        left *= surface.matte / placement->look.color * reflection.letIn / (1.0f - reflection.pickMirror);
        carried *= left, byMatte = bounce == 0 ? carried : byMatte * left;
        const float3 start = found.rounded + found.facet * clearance(found.position);
        float once;
        asked = lampsToAsk(room, start, found.normal, bounce == 0, random);
        for (int i = asked.first; i < asked.after; ++i) {
            LampLight lamp = softboxSample(room.boxes[i], start, random);
            lamp.chance *= asked.often[i];
            const float cosine = dot(lamp.toward, found.normal);
            if (lamp.chance <= 0.0f || cosine <= 0.0f || dot(lamp.toward, found.facet) <= 0.0f) continue;
            Ray shadow;
            shadow.origin = start, shadow.direction = lamp.toward;
            if (tracer.blocked(shadow, lamp.distance * 0.9999f)) continue;
            const float3 light = through(reflection, cosine, gloss, once) * lamp.radiance *
                                 (cosine / kPi * shareOf(lamp.chance, cosine / kPi) / lamp.chance);
            seen.light += carried * light, seen.matteLight += byMatte * light;
        }
        float3 side, over;
        frameAround(found.normal, side, over);
        const float2 u = nextPair(random);
        const float3 way = cosineDirection(u.x, u.y);
        ray.origin = start;
        ray.direction = normalize(side * way.x + over * way.y + found.normal * way.z);
        if (dot(ray.direction, found.facet) <= 0.0f) return false;
        chance = way.z / kPi;
        const float3 back = through(reflection, way.z, gloss, once);
        carried *= back, byMatte *= back;
    } else {
        ray.origin = surface.start;
        ray.direction = directionFrom(reflection, random);
        if (dot(ray.direction, surface.facet) <= 0.0f) return false;
        float3 matte;
        const float3 back = sentBack(reflection, ray.direction, gloss, chance, matte);
        if (chance <= 0.0f) return false;
        // `chance` has pickMirror in it already, for deep plastic too.
        carried *= back / chance;
        byMatte = bounce == 0 ? matte / chance : byMatte * back / chance;
    }
    for (int i = 0; i < kMostBoxes; ++i) path.often[i] = asked.often[i];
    // A path that carries little is not worth its time. It ends by chance, and those that go on carry more for it.
    const float dice = next(random);
    if (bounce >= 2) {
        const float goesOn = min(0.7f * brightest(carried), 0.95f);
        if (dice >= goesOn) return false;
        carried /= goesOn, byMatte /= goesOn;
    }
    return true;
}

template <class Tracer>
inline Seen tracePath(LOCAL const Tracer& tracer, GIVEN const Room& room, SHARED const float2* gloss, Ray ray, Random random, int mostBounces) {
    Path path = setOut(ray, random);
    while (oneFurther(tracer, room, gloss, mostBounces, path)) {}
    return path.seen;
}

// ---- The film ------------------------------------------------------------------------------------------------------

// How bright this much light comes out, from 0 to 1, without glow, corners and grain.
inline float onFilm(float light) {
    const float bent = pow(max(light * 1.12f, 0.0f), 1.45f), print = bent / (bent + 0.60f);
    return print > 0.0031308f ? 1.055f * pow(print, 1.0f / 2.4f) - 0.055f : 12.92f * print;
}

// How much brighter the finished picture gets there for a little more light, in steps of its 255.
inline float filmSlope(float light) {
    const float step = max(light * 0.01f, 1e-4f);
    return (onFilm(light + step) - onFilm(light)) / step * 255.0f;
}

// Three independent random numbers, each the sum of two and so more often small than large.
inline float3 grainAt(uint x, uint y) {
    uint a = x * 1664525u + 1013904223u, b = y * 1013904223u + 1013904223u, c = 7u * 2654435761u + 1013904223u;
    a += b * c, b += c * a, c += a * b;
    a ^= a >> 16, b ^= b >> 16, c ^= c >> 16;
    a += b * c, b += c * a, c += a * b;
    const float3 coarse = vec3(float(a >> 16), float(b >> 16), float(c >> 16)), fine = vec3(float(a & 65535u), float(b & 65535u), float(c & 65535u));
    return (coarse + fine) / 65536.0f - 1.0f;
}

// The finished photograph in one pixel, from 0 to 255: a little glow, darker corners, the film's curve and its grain, just as Studio
// does it (kDevelopFragment in shaders.h), down to the same grain in the same pixel. `glow` is the light around it, blurred.
inline float3 developed(float3 light, float3 glow, uint x, uint y, int width, int height) {
    light = mix(light, glow, 0.025f);
    const float offX = ((float(x) + 0.5f) / float(width) - 0.5f) * float(width) / float(height), offY = (float(y) + 0.5f) / float(height) - 0.5f;
    light /= square(1.0f + 0.16f * (offX * offX + offY * offY));
    const float3 noise = grainAt(x, uint(height) - 1u - y);
    const float3 grain = vec3(noise.x) * 0.8f + noise.yzx * 0.45f;
    return vec3(onFilm(light.x), onFilm(light.y), onFilm(light.z)) * 255.0f + grain * 0.9f;
}

}
