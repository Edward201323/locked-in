// Quick pictures, one after the other, while things move. There is no time for the hundreds of samples that light needs, but what is where
// takes a single ray for each pixel. So shapes and colours are looked up finely, and the light on them is traced for one pixel in four,
// with two samples, which is still far too few. But what a pixel shows was somewhere in the picture before as well, and the light found
// there counts too, unless it has changed. What noise is left goes to a filter like the one in trace.metal, but one that takes a fraction
// of the time. In the end every fine pixel takes the light from the coarse ones that show the same surface.
//
// All of this is only for pictures that are gone again a moment later: none of it finds its way into the finished one.

struct Quick {
    uint width, height;        // coarse pixels, of 2 x 2 fine ones each
    uint2 sizeBefore;          // of the picture before
    uint2 within;              // which of its fine pixels a coarse one was traced for, and in the picture before
    uint2 withinBefore;
    uint firstRow;             // of this piece of work
    uint firstSample, samples;
    uint seed;
    int mostBounces;
    int fromBefore;            // 1: there is a picture before this one
    float mostBefore;          // pictures whose light counts, at most
};

// What is where: which way the surface faces, one over how deep in the picture it is, and whose it is, in two numbers.
struct Spot {
    float3 normal;
    float nearness;  // 0: there is nothing
    uint whose;      // 1: the paper's, and then the things', and kMetal more where a thing is bare metal
};
constant uint kThings = 127u, kMetal = 128u, kWhose = 255u;

inline uint2 packed(Spot spot) {
    const float3 n = spot.normal / max(abs(spot.normal.x) + abs(spot.normal.y) + abs(spot.normal.z), 1e-9f);
    const float2 folded = (1.0f - abs(n.yx)) * select(float2(-1.0f), float2(1.0f), n.xy >= 0.0f);
    return uint2(pack_float_to_snorm2x16(n.z < 0.0f ? folded : n.xy), (as_type<uint>(spot.nearness) & ~kWhose) | spot.whose);
}
inline Spot unpacked(uint2 v) {
    const float2 p = unpack_snorm2x16_to_float(v.x);
    float3 n = float3(p, 1.0f - abs(p.x) - abs(p.y));
    const float under = max(-n.z, 0.0f);
    n.xy -= select(float2(-under), float2(under), n.xy >= 0.0f);
    return {normalize(n), as_type<float>(v.y & ~kWhose), v.y & kWhose};
}

// From the eye through a place in the picture (0 to 1 from the top left), as far as to the plane one metre ahead.
inline float3 through(constant View& view, float2 at) { return view.forward + view.right * (at.x * 2.0f - 1.0f) + view.up * (1.0f - at.y * 2.0f); }
inline float3 throughFine(constant Quick& quick, constant View& view, uint2 fine) {
    return through(view, (float2(fine) + 0.5f) / float2(2u * quick.width, 2u * quick.height));
}
inline float3 throughCoarse(constant Quick& quick, constant View& view, uint2 at) { return throughFine(quick, view, at * 2u + quick.within); }

// What is there, and its colour.
kernel void quickLook(uint2 at [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], constant Room& room [[buffer(1)]], constant View& view [[buffer(2)]],
                      raytracing::instance_acceleration_structure things [[buffer(4)]], device const Placement* placements [[buffer(5)]],
                      device const Mesh* meshes [[buffer(6)]], texture2d<uint, access::write> fineOut [[texture(0)]],
                      texture2d<float, access::write> groundOut [[texture(1)]], texture2d<uint, access::write> spotsOut [[texture(2)]]) {
    const Tracer tracer{things, placements, meshes};
    Ray ray;
    ray.origin = view.eye, ray.direction = normalize(throughFine(quick, view, at));
    Found found;
    device const Placement* placement = nullptr;
    Spot spot{float3(0.0f), 0.0f, 0u};
    float3 ground = float3(1.0f);
    float away = kFar;
    if (tracer.nearest(ray, found, placement)) {
        away = found.distance;
        // The shape's own normal: the fine pattern of the material would only keep the filter from finding out who is alike.
        spot.normal = dot(found.normal, ray.direction) > 0.0f ? -found.normal : found.normal;
        ground = surfaceOf(found, *placement, room, -ray.direction, true).matte;
        spot.whose = min(2u + uint(found.thing), kThings) | (all(ground < 0.002f) ? kMetal : 0u);
    } else if (room.hasPaper) {
        away = distanceToPaper(room, ray);
        if (away < kFar) {
            const Surface paper = paperSurfaceAt(room, ray.origin + ray.direction * away);
            spot.normal = paper.normal, spot.whose = 1u, ground = paper.matte;
        }
    }
    if (away < kFar) spot.nearness = 1.0f / (away * dot(ray.direction, view.forward));
    const uint4 one = uint4(packed(spot), 0u, 0u);
    fineOut.write(one, at);
    groundOut.write(float4(max(ground, 0.004f), 0.0f), at);
    if (all(at % 2u == quick.within)) spotsOut.write(one, at / 2u);
}

kernel void quickExpose(uint2 inPiece [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], constant Room& room [[buffer(1)]], constant View& view [[buffer(2)]],
                        device const float2* gloss [[buffer(3)]], raytracing::instance_acceleration_structure things [[buffer(4)]],
                        device const Placement* placements [[buffer(5)]], device const Mesh* meshes [[buffer(6)]], texture2d<float, access::write> matteOut [[texture(0)]],
                        texture2d<float, access::write> restOut [[texture(1)]]) {
    const uint2 at = uint2(inPiece.x, inPiece.y + quick.firstRow);
    const Tracer tracer{things, placements, meshes};
    float3 light = float3(0.0f), matteLight = float3(0.0f), matte = float3(0.0f);
    float ofMatte = 0.0f, ofRest = 0.0f;
    // All samples go through the same place, so that a pixel's light is that of a single surface.
    Ray ray;
    ray.origin = view.eye, ray.direction = normalize(throughCoarse(quick, view, at));
    Path path;
    bool ended = true;
    for (uint i = 0; i < quick.samples;) {  // see samplesOf() in trace.metal
        if (ended) path = startPath(ray, blueNoiseRandomFor(at.x, at.y, quick.firstSample + i, quick.seed, 6u));
        ended = !continuePathToNextSurface(tracer, room, gloss, quick.mostBounces, path);
        if (!ended) continue;
        ++i;
                const float ofAll = luminance(path.light), own = luminance(path.lightViaFirstMatte);
        const bool good = isfinite(ofAll);
        light += select(float3(0.0f), path.light, good), matteLight += select(float3(0.0f), path.lightViaFirstMatte, good), matte = path.firstSurface.matte;
        ofMatte += select(0.0f, own * own, good), ofRest += select(0.0f, square(ofAll - own), good);
    }
    const float count = float(quick.samples), others = max(count - 1.0f, 1.0f);
    const float3 ground = max(matte, 0.004f), own = matteLight / count, rest = max(light / count - own, 0.0f);
    matteOut.write(rounded(float4(own / ground, sqrt(max(ofMatte / count - square(luminance(own)), 0.0f) / others) / luminance(ground))), at);
    restOut.write(rounded(float4(rest, sqrt(max(ofRest / count - square(luminance(rest)), 0.0f) / others))), at);
}

// How much two pixels show the same surface, from 0 to 1: by which way they face, and by how far each is from the plane the other lies in.
struct Plane {
    float3 normal, point;
    float pixelWide;
};
inline float alike(thread const Plane& own, Spot other, float3 toOther) {
    const float3 way = toOther / other.nearness - own.point;
    const float off = max(abs(dot(way, own.normal)), abs(dot(way, other.normal))) / (0.12f * length(way) + 0.5f * own.pixelWide);
    float bent = max(dot(own.normal, other.normal), 0.0f);
    bent *= bent, bent *= bent, bent *= bent, bent *= bent, bent *= bent;  // to the 32nd
    return bent * exp(-off * off);
}
inline Plane planeOf(constant Quick& quick, constant View& view, Spot spot, float3 toIt) {
    return {spot.normal, toIt / spot.nearness, 2.0f * length(view.up) / float(quick.height) / spot.nearness};
}

constant int2 kAround[8] = {int2(-1, -1), int2(0, -1), int2(1, -1), int2(-1, 0), int2(1, 0), int2(-1, 1), int2(0, 1), int2(1, 1)};
constant float kNearness[8] = {0.25f, 0.5f, 0.25f, 0.5f, 0.5f, 0.25f, 0.5f, 0.25f};

// How bright it is around each pixel, on the same surface: a calmer picture, that the others ask who is alike. Two numbers for the light
// from the matte ground, brightness and noise, and two for the rest. The noise is kept as a length, as in trace.metal: its square would be
// nothing for dark things. But it is the squares that add up.
inline float4 withSquares(float4 v) { return float4(v.x, v.y * v.y, v.z, v.w * v.w); }
inline float4 withLengths(float4 v) { return float4(v.x, sqrt(v.y), v.z, sqrt(v.w)); }

kernel void quickGuide(uint2 at [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], constant int& step [[buffer(1)]], constant View& view [[buffer(2)]],
                       texture2d<float, access::read> matte [[texture(0)]], texture2d<float, access::read> rest [[texture(1)]],
                       texture2d<uint, access::read> spots [[texture(3)]], texture2d<float, access::read> guideIn [[texture(5)]],
                       texture2d<float, access::write> guideOut [[texture(6)]]) {
    const auto valueAt = [&](uint2 p) {
        if (step > 1) return withSquares(guideIn.read(p));
        const float4 a = matte.read(p), b = rest.read(p);
        return withSquares(float4(luminance(a.xyz), a.w, luminance(b.xyz), b.w));
    };
    float4 sum = valueAt(at);
    const Spot own = unpacked(spots.read(at).xy);
    if (own.nearness > 0.0f) {
        const Plane plane = planeOf(quick, view, own, throughCoarse(quick, view, at));
        float weights = 1.0f;
        for (int i = 0; i < 8; ++i) {
            const int2 there = int2(at) + kAround[i] * step;
            if (any(there < 0) || any(there >= int2(quick.width, quick.height))) continue;
            const Spot other = unpacked(spots.read(uint2(there)).xy);
            if (other.nearness <= 0.0f || other.whose != own.whose) continue;
            const float weight = kNearness[i] * alike(plane, other, throughCoarse(quick, view, uint2(there)));
            sum += valueAt(uint2(there)) * float2(weight, weight * weight).xyxy, weights += weight;
        }
        sum /= float2(weights, weights * weights).xyxy;
    }
    guideOut.write(rounded(withLengths(sum)), at);
}

// The light of the pictures before, where it still holds. Out go this picture's light with theirs, and how many pictures are in it.
kernel void quickRejoin(uint2 at [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], constant View& view [[buffer(2)]],
                        device const Placement* placements [[buffer(5)]], constant View& viewBefore [[buffer(7)]], device const Placement* placementsBefore [[buffer(8)]],
                        texture2d<float, access::read> matteIn [[texture(0)]], texture2d<float, access::read> restIn [[texture(1)]],
                        texture2d<uint, access::read> spots [[texture(3)]], texture2d<float, access::read> guideIn [[texture(5)]],
                        texture2d<float, access::write> guideOut [[texture(6)]], texture2d<float, access::write> matteOut [[texture(7)]],
                        texture2d<float, access::write> restOut [[texture(8)]], texture2d<float, access::write> countsOut [[texture(9)]],
                        texture2d<float, access::read> matteBefore [[texture(10)]], texture2d<float, access::read> restBefore [[texture(11)]],
                        texture2d<uint, access::read> spotsBefore [[texture(12)]], texture2d<float, access::read> guideBefore [[texture(13)]],
                        texture2d<float, access::read> countsBefore [[texture(14)]]) {
    float4 matte = matteIn.read(at), rest = restIn.read(at), guide = withSquares(guideIn.read(at));
    float2 counts = float2(0.0f);
    const Spot own = unpacked(spots.read(at).xy);
    float2 from = float2(-1.0f);
    float nearnessThen = 0.0f, turnedBy = 1.0f;
    if (quick.fromBefore && own.nearness > 0.0f && (own.whose & kThings) < kThings) {
        // Where it was then, seen from where the eye was then, and by how much the direction one sees it from has changed.
        const float3 point = view.eye + throughCoarse(quick, view, at) / own.nearness;
        const bool onThing = (own.whose & kThings) >= 2u;
        const uint thing = onThing ? (own.whose & kThings) - 2u : 0u;
        const float3 then = onThing ? moved(placementsBefore[thing].toWorld, moved(placements[thing].toLocal, point)) : point;
        const float3 way = then - viewBefore.eye;
        const float deep = dot(way, viewBefore.forward);
        if (deep > 1e-6f) {
            from.x = 0.5f + 0.5f * dot(way, viewBefore.right) / (deep * dot(viewBefore.right, viewBefore.right));
            from.y = 0.5f - 0.5f * dot(way, viewBefore.up) / (deep * dot(viewBefore.up, viewBefore.up));
            nearnessThen = 1.0f / deep;
            const float3 seenThen = normalize(way), seenNow = normalize(point - view.eye);
            turnedBy = length((onThing ? turned(placements[thing].toWorld, turned(placementsBefore[thing].toLocal, seenThen)) : seenThen) - seenNow);
        }
    }
    if (from.x >= 0.0f && from.x <= 1.0f && from.y >= 0.0f && from.y <= 1.0f) {
        const int2 size = int2(quick.sizeBefore);
        const float2 there = from * float2(size) - 0.5f * (float2(quick.withinBefore) + 0.5f), low = floor(there), part = there - low;
        float4 oldMatte = float4(0.0f), oldRest = float4(0.0f), oldGuide = float4(0.0f);
        float2 oldCounts = float2(0.0f);
        float weights = 0.0f;
        for (int i = 0; i < 4; ++i) {
            const int2 corner = int2(i & 1, i >> 1), p = int2(low) + corner;
            if (any(p < 0) || any(p >= size)) continue;
            const Spot old = unpacked(spotsBefore.read(uint2(p)).xy);
            if (old.whose != own.whose || abs(old.nearness - nearnessThen) > 0.03f * nearnessThen) continue;
            const float weight = (corner.x ? part.x : 1.0f - part.x) * (corner.y ? part.y : 1.0f - part.y);
            oldMatte += matteBefore.read(uint2(p)) * weight, oldRest += restBefore.read(uint2(p)) * weight;
            oldGuide += withSquares(guideBefore.read(uint2(p))) * weight, oldCounts += countsBefore.read(uint2(p)).xy * weight;
            weights += weight;
        }
        if (weights > 0.01f) {
            oldMatte /= weights, oldRest /= weights, oldGuide /= weights, oldCounts /= weights;
            // Where the light around here is another than it was by more than its noise explains, the old one does not hold: a shadow has moved.
            // What this picture's noise is, the pictures before know as well: samples that have all missed the light look calm, and going by
            // that would throw away the light that others had found.
            const float2 now = guide.xz, before = oldGuide.xz, slack = 0.03f * max(now, before);
            const float2 noise = max(guide.yw, oldGuide.yw * (oldCounts + 1.0f)) + oldGuide.yw + slack * slack + 1e-8f;
            const float2 far = (now - before) * (now - before) / noise;
            counts = min(oldCounts * (1.0f - smoothstep(2.0f, 9.0f, far)), quick.mostBefore);
            counts.y = min(counts.y, 0.1f / max(turnedBy, 1e-4f));  // a reflection moves over a surface as one goes round it
            const float2 fresh = 1.0f / (counts + 1.0f), old = 1.0f - fresh;
            matte = matte * fresh.x + oldMatte * old.x, rest = rest * fresh.y + oldRest * old.y;
            guide = guide * float4(fresh.x, fresh.x * fresh.x, fresh.y, fresh.y * fresh.y) + oldGuide * float4(old.x, old.x * old.x, old.y, old.y * old.y);
        }
    }
    matteOut.write(rounded(matte), at), restOut.write(rounded(rest), at), guideOut.write(rounded(withLengths(guide)), at);
    countsOut.write(float4(counts + 1.0f, 0.0f, 0.0f), at);
}

kernel void quickSmooth(uint2 at [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], constant int& step [[buffer(1)]], constant View& view [[buffer(2)]],
                        texture2d<float, access::read> matteIn [[texture(0)]], texture2d<float, access::read> restIn [[texture(1)]],
                        texture2d<uint, access::read> spots [[texture(3)]], texture2d<float, access::read> guide [[texture(5)]],
                        texture2d<float, access::write> matteOut [[texture(7)]], texture2d<float, access::write> restOut [[texture(8)]]) {
    float3 matte = matteIn.read(at).xyz, rest = restIn.read(at).xyz;
    const Spot own = unpacked(spots.read(at).xy);
    if (own.nearness > 0.0f) {
        const Plane plane = planeOf(quick, view, own, throughCoarse(quick, view, at));
        const float4 mine = withSquares(guide.read(at));
        float2 weights = float2(1.0f), darkest = float2(kFar), lightest = float2(0.0f), darker = darkest, lighter = lightest;
        int others = 0;
        for (int i = 0; i < 8; ++i) {
            int2 there = int2(at) + kAround[i] * step;
            if (step > 1) {  // each somewhere about its place, another for every pixel, or their grid would show in the picture
                const float2 off = vec2(randomFromPoint(float2(at) + float(i) * 7.31f), randomFromPoint(float2(at) + float(i) * 3.77f + 91.0f));
                there += int2(floor((off - 0.5f) * float(step) + 0.5f));
            }
            if (any(there < 0) || any(there >= int2(quick.width, quick.height))) continue;
            const Spot other = unpacked(spots.read(uint2(there)).xy);
            // Not from one thing to another, even in the same plane: beside black plastic there is metal with a lamp in it.
            if (other.nearness <= 0.0f || other.whose != own.whose) continue;
            if (step == 1) {
                const float2 bright = float2(luminance(matteIn.read(uint2(there)).xyz), luminance(restIn.read(uint2(there)).xyz));
                darker = min(darker, max(darkest, bright)), darkest = min(darkest, bright);
                lighter = max(lighter, min(lightest, bright)), lightest = max(lightest, bright), ++others;
            }
            const float same = kNearness[i] * alike(plane, other, throughCoarse(quick, view, uint2(there)));
            if (same < 1e-3f) continue;
            // By the noise of both, or a dark pixel would leave the bright ones out more often than they leave out it.
            const float4 theirs = withSquares(guide.read(uint2(there)));
            const float2 weight = same * exp(-abs(theirs.xz - mine.xz) / (3.0f * sqrt(mine.yw + theirs.yw) + 0.01f * mine.xz + 1e-6f));
            matte += matteIn.read(uint2(there)).xyz * weight.x, rest += restIn.read(uint2(there)).xyz * weight.y, weights += weight;
        }
        matte /= weights.x, rest /= weights.y;
        // In corners and on edges nobody may be alike, and such a pixel keeps the noise it has. But it is not darker or brighter than all
        // others around it on the same thing but one: dots come alone or in twos, and lines go on.
        if (others >= 4) {
            const float2 bright = float2(luminance(matte), luminance(rest)), held = min(max(bright, darker), lighter);
            matte *= held.x / max(bright.x, 1e-6f), rest *= held.y / max(bright.y, 1e-6f);
        }
    }
    matteOut.write(rounded(float4(matte, 0.0f)), at), restOut.write(rounded(float4(rest, 0.0f)), at);
}

// The whole light in the coarse pixels, for the glow.
kernel void quickJoin(uint2 at [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], texture2d<float, access::read> matte [[texture(0)]],
                      texture2d<float, access::read> rest [[texture(1)]], texture2d<float, access::read> ground [[texture(2)]],
                      texture2d<float, access::write> lightOut [[texture(7)]]) {
    lightOut.write(rounded(float4(matte.read(at).xyz * ground.read(at * 2u + quick.within).xyz + rest.read(at).xyz, 1.0f)), at);
}

// blurPixels() and blurAgain() in trace.metal, for a picture that does not fill its texture.
kernel void quickBlur(uint2 at [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], constant Glow& glow [[buffer(1)]],
                      device float4* averages [[buffer(3)]], texture2d<float, access::read> light [[texture(7)]]) {
    const uint2 from = at * glow.cell, to = min(from + glow.cell, uint2(quick.width, quick.height));
    float3 sum = float3(0.0f);
    for (uint y = from.y; y < to.y; ++y) {
        for (uint x = from.x; x < to.x; ++x) sum += light.read(uint2(x, y)).xyz;
    }
    const float count = float((to.x - from.x) * (to.y - from.y));
    averages[at.y * glow.cells.x + at.x] = float4(sum / count, count);
}
kernel void quickBlurAgain(uint2 at [[thread_position_in_grid]], constant Glow& from [[buffer(1)]], device const float4* averages [[buffer(3)]],
                           constant Glow& to [[buffer(4)]], device float4* wide [[buffer(5)]]) {
    float4 sum = float4(0.0f);
    for (uint y = at.y * 4; y < min(at.y * 4 + 4, from.cells.y); ++y) {
        for (uint x = at.x * 4; x < min(at.x * 4 + 4, from.cells.x); ++x) {
            const float4 one = averages[y * from.cells.x + x];
            sum += float4(one.xyz * one.w, one.w);
        }
    }
    wide[at.y * to.cells.x + at.x] = float4(sum.xyz / sum.w, sum.w);
}

// Every fine pixel gets the light of the coarse ones around it that show the same surface, and is developed as by develop() in trace.metal,
// in the order in which the screen has its colours.
kernel void quickDevelop(uint2 at [[thread_position_in_grid]], constant Quick& quick [[buffer(0)]], constant Glow& near [[buffer(1)]], constant View& view [[buffer(2)]],
                         device const float4* nearGlow [[buffer(3)]], constant Glow& far [[buffer(4)]], device const float4* farGlow [[buffer(5)]],
                         device uchar4* print [[buffer(6)]], texture2d<float, access::read> matte [[texture(0)]], texture2d<float, access::read> rest [[texture(1)]],
                         texture2d<float, access::read> ground [[texture(2)]], texture2d<uint, access::read> spots [[texture(3)]],
                         texture2d<uint, access::read> fine [[texture(4)]]) {
    const Spot own = unpacked(fine.read(at).xy);
    const float2 there = 0.5f * (float2(at) - float2(quick.within)), low = floor(there), part = there - low;
    const int2 size = int2(int(quick.width), int(quick.height));
    float3 ofMatte = float3(0.0f), ofRest = float3(0.0f);
    float weights = 0.0f;
    const Plane plane = planeOf(quick, view, own, throughFine(quick, view, at));
    const auto take = [&](int2 p, float weight) {
        p = clamp(p, int2(0), size - 1);
        if (own.nearness > 0.0f) {
            const Spot other = unpacked(spots.read(uint2(p)).xy);
            weight *= other.nearness > 0.0f ? (other.whose == own.whose ? alike(plane, other, throughCoarse(quick, view, uint2(p))) + 1e-4f : 1e-6f) : 1e-9f;
        }
        ofMatte += matte.read(uint2(p)).xyz * weight, ofRest += rest.read(uint2(p)).xyz * weight, weights += weight;
    };
    for (int i = 0; i < 4; ++i) {
        const int2 corner = int2(i & 1, i >> 1);
        take(int2(low) + corner, (corner.x ? part.x : 1.0f - part.x) * (corner.y ? part.y : 1.0f - part.y) + 1e-3f);
    }
    if (weights < 0.02f) {  // none of them shows it: it is thin, or just came to light. A wider circle.
        for (int y = -1; y <= 2; ++y) {
            for (int x = -1; x <= 2; ++x) {
                if (x < 0 || x > 1 || y < 0 || y > 1) take(int2(low) + int2(x, y), 0.1f);
            }
        }
    }
    const float3 light = ofMatte / weights * ground.read(at).xyz + ofRest / weights;
    const float2 middle = 0.5f * (float2(at) + 0.5f);
    const float3 glow = 0.5f * (glowAt(nearGlow, near, middle) + glowAt(farGlow, far, middle));
    const uchar3 done = uchar3(clamp(developPixel(light, glow, at.x, at.y, 2 * size.x, 2 * size.y) + 0.5f, 0.0f, 255.0f));
    print[at.y * 2u * quick.width + at.x] = uchar4(done.zyx, 255);
}
