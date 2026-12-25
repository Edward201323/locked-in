#pragma once

#include "metal_compat.h"

namespace pathtracer {

struct Random {
    uint index, seed;
    uint pairsDrawn;
    float spareNumber;
    bool hasSpareNumber;
};

// Jarzynski and Olano, "Hash Functions for GPU Rendering"
inline uint4 pcg4d(uint4 v) {
    v = v * 1664525u + 1013904223u;
    v.x += v.y * v.w;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    v.w += v.y * v.z;
    v ^= v >> 16u;
    v.x += v.y * v.w;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    v.w += v.y * v.z;
    return v;
}
inline uint4 pcg4d(uint a, uint b, uint c, uint d) {
    uint4 v;
    v.x = a;
    v.y = b;
    v.z = c;
    v.w = d;
    return pcg4d(v);
}

// Vegdahl, "Building a Better LK Hash"
inline uint laineKarrasHash(uint v, uint seed) {
    v ^= v * 0x3d20adeau;
    v += seed;
    v *= (seed >> 16u) | 1u;
    v ^= v * 0x05526c56u;
    v ^= v * 0x53a22864u;
    return v;
}
inline uint owenScrambled(uint v, uint seed) { return reverseBits(laineKarrasHash(reverseBits(v), seed)); }

inline Random startRandom(uint index, uint seed) {
    Random random;
    random.index = index;
    random.seed = seed;
    random.pairsDrawn = 0;
    random.spareNumber = 0.0f;
    random.hasSpareNumber = false;
    return random;
}

inline Random randomFor(uint x, uint y, uint sample, uint seed) { return startRandom(0, pcg4d(x, y, sample, seed).x); }

inline uint spreadLowByteToEvenBits(uint v) {
    v = (v | (v << 4u)) & 0x0f0fu;
    v = (v | (v << 2u)) & 0x3333u;
    return (v | (v << 1u)) & 0x5555u;
}
inline uint mortonIndexInBlockOf256(uint x, uint y) {
    return spreadLowByteToEvenBits(x & 255u) | (spreadLowByteToEvenBits(y & 255u) << 1u);
}

// Ahmed and Wonka, "Screen-Space Blue-Noise Diffusion of Monte Carlo Sampling Error via Hierarchical Ordering of Pixels"
inline Random blueNoiseRandomFor(uint x, uint y, uint sample, uint seed, uint log2SamplesPerBlock) {
    const uint sampleInBlock = sample & ((1u << log2SamplesPerBlock) - 1u);
    const uint sampleBlock = sample >> log2SamplesPerBlock;
    const uint index = (mortonIndexInBlockOf256(x, y) << log2SamplesPerBlock) | sampleInBlock;
    return startRandom(index, pcg4d(x >> 8u, y >> 8u, sampleBlock, seed ^ 0x5bd1e995u).x);
}

inline uint secondSobolDimension(uint i) {
    i ^= (i >> 16u) & 0x0000ffffu;
    i ^= (i >> 8u) & 0x00ff00ffu;
    i ^= (i >> 4u) & 0x0f0f0f0fu;
    i ^= (i >> 2u) & 0x33333333u;
    i ^= (i >> 1u) & 0x55555555u;
    return i;
}

inline float toFloatBelowOne(uint v) { return float(v >> 8u) * 5.9604644775390625e-8f; }

// Burley, "Practical Hash-based Owen Scrambling"
inline float2 nextRandomPair(METAL_THREAD Random& random) {
    const uint4 key = pcg4d(random.seed, random.pairsDrawn, 0x9e3779b9u, 0x7f4a7c15u);
    ++random.pairsDrawn;
    const uint shuffledIndex = owenScrambled(random.index, key.x);
    const uint first = reverseBits(laineKarrasHash(shuffledIndex, key.y));
    const uint second = reverseBits(laineKarrasHash(secondSobolDimension(shuffledIndex), key.z));
    return vec2(toFloatBelowOne(first), toFloatBelowOne(second));
}

inline float nextRandom(METAL_THREAD Random& random) {
    if (random.hasSpareNumber) {
        random.hasSpareNumber = false;
        return random.spareNumber;
    }
    const float2 pair = nextRandomPair(random);
    random.spareNumber = pair.y;
    random.hasSpareNumber = true;
    return pair.x;
}

inline bool chooseAndReuse(METAL_THREAD float2& randomPair, float probability) {
    const float kLargestBelowOne = 0.99999994f;
    const float x = randomPair.x;
    const bool chosen = x < probability;
    const float reusable = chosen ? x / probability : (x - probability) / (1.0f - probability);
    randomPair.x = min(reusable, kLargestBelowOne);
    return chosen;
}

inline void continueAtPair(METAL_THREAD Random& random, uint pair) {
    random.pairsDrawn = pair;
    random.hasSpareNumber = false;
}

}
