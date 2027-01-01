#include "preview.metal"

namespace pathtracer {

struct LensHere {
    float2x2 pixelsPerSlope, slopesPerPixel;
    float slopesAcrossPixel;
};

struct Spread {
    float radius;
    float2 smear;
};

struct BlurredPixel {
    float3 light;
    float inverseDepth;
    Spread spread;
};

inline LensHere lensAt(constant View& view, uint2 at, uint2 size) {
    const float kStep = 0.01f;
    const float2 share = (float2(at) + 0.5f) / float2(size);
    const float3 ahead = directionThrough(view, share);
    const float2 here = placeInPicture(view, ahead, 1.0f);
    const float2 right = placeInPicture(view, ahead + kStep * normalize(view.right), 1.0f);
    const float2 up = placeInPicture(view, ahead + kStep * normalize(view.up), 1.0f);
    LensHere lens;
    lens.pixelsPerSlope = float2x2((right - here) * float2(size) / kStep, (up - here) * float2(size) / kStep);
    const float2 a = lens.pixelsPerSlope[0], b = lens.pixelsPerSlope[1];
    const float area = a.x * b.y - b.x * a.y;
    lens.slopesPerPixel = float2x2(float2(b.y, -a.y) / area, float2(-b.x, a.x) / area);
    lens.slopesAcrossPixel = 1.0f / sqrt(abs(area));
    return lens;
}

inline float discRadius(constant View& view, float inverseDepth) {
    return view.lensRadiusMetres * abs(1.0f / view.focusMetres - inverseDepth);
}

inline float shareLandingAt(float2 offset, Spread spread) {
    const float smear = length(spread.smear);
    const float along = smear > 0.0f ? dot(offset, spread.smear) / smear : offset.x;
    const float squaredHalfChord = square(spread.radius) - max(dot(offset, offset) - along * along, 0.0f);
    if (squaredHalfChord <= 0.0f) return 0.0f;
    const float halfChord = sqrt(squaredHalfChord), perArea = 1.0f / (kPi * square(spread.radius));
    if (smear < 0.01f * spread.radius) return abs(along) < halfChord ? perArea : 0.0f;
    const float inside = min(along + 0.5f * smear, halfChord) - max(along - 0.5f * smear, -halfChord);
    return max(inside, 0.0f) / smear * perArea;
}

inline float2 placeInSpread(Spread spread, float3 random) {
    const float fromMiddle = spread.radius * sqrt(random.x), turn = 2.0f * kPi * random.y;
    return fromMiddle * float2(cos(turn), sin(turn)) + (random.z - 0.5f) * spread.smear;
}

}

kernel void previewPrepareBlur(uint2 at [[thread_position_in_grid]],
                               constant Preview& preview [[buffer(kPreviewBuffer)]],
                               constant Blur& blur [[buffer(kBlurBuffer)]],
                               texture2d<float, access::read> light [[texture(kLightTexture)]],
                               texture2d<float, access::read> depth [[texture(kFineDepthTexture)]],
                               texture2d<float, access::read> motion [[texture(kFineMotionTexture)]],
                               texture2d<float, access::write> lightAndInverseDepthOut [[texture(kBlurLightTexture)]],
                               texture2d<float, access::write> smearOut [[texture(kBlurSmearTexture)]]) {
    const uint across = preview.enlargedPixelsAcrossPrintPixel;
    float3 sum = float3(0.0f);
    for (uint i = 0; i < across * across; ++i) sum += max(light.read(at * across + uint2(i % across, i / across)).xyz, 0.0f);
    const float2 finePerPrintPixel = float2(sizeInFinePixels(preview)) / float2(preview.printSize);
    const float2 inFine = (float2(at) + 0.5f) * finePerPrintPixel - preview.jitter;
    const uint2 fine = uint2(clamp(int2(floor(inFine)), int2(0), int2(sizeInFinePixels(preview)) - 1));
    const float inverseDepth = depth.read(fine).x / kNearestDepth;
    const float2 smear = motion.read(fine).xy / finePerPrintPixel * blur.smearPerMotion;
    const float shrink = min(1.0f, 2.0f * float(blur.tilePixels) / max(length(smear), 1e-6f));
    lightAndInverseDepthOut.write(float4(sum / float(across * across), inverseDepth), at);
    smearOut.write(float4(smear * shrink, 0.0f, 0.0f), at);
}

kernel void previewWidestBlurInTile(uint2 at [[thread_position_in_grid]],
                                    constant Preview& preview [[buffer(kPreviewBuffer)]],
                                    constant View& view [[buffer(kViewBuffer)]],
                                    constant Blur& blur [[buffer(kBlurBuffer)]],
                                    texture2d<float, access::read> lightAndInverseDepth [[texture(kBlurLightTexture)]],
                                    texture2d<float, access::read> smear [[texture(kBlurSmearTexture)]],
                                    texture2d<float, access::write> widestOut [[texture(kBlurTilesOutTexture)]]) {
    const uint2 from = at * blur.tilePixels, to = min(from + blur.tilePixels, preview.printSize);
    float widest = 0.0f, longest = -1.0f;
    float2 longestSmear = float2(0.0f);
    for (uint y = from.y; y < to.y; ++y) {
        for (uint x = from.x; x < to.x; ++x) {
            widest = max(widest, discRadius(view, lightAndInverseDepth.read(uint2(x, y)).w));
            const float2 own = smear.read(uint2(x, y)).xy;
            if (dot(own, own) <= longest) continue;
            longest = dot(own, own);
            longestSmear = own;
        }
    }
    widestOut.write(float4(longestSmear, widest, 0.0f), at);
}

kernel void previewBlur(uint2 at [[thread_position_in_grid]],
                        constant Preview& preview [[buffer(kPreviewBuffer)]],
                        constant View& view [[buffer(kViewBuffer)]],
                        constant Blur& blur [[buffer(kBlurBuffer)]],
                        texture2d<float, access::read> lightAndInverseDepth [[texture(kBlurLightTexture)]],
                        texture2d<float, access::read> smears [[texture(kBlurSmearTexture)]],
                        texture2d<float, access::read> widest [[texture(kBlurTilesTexture)]],
                        texture2d<float, access::write> lightOut [[texture(kLightTexture)]]) {
    const float4 ownLight = lightAndInverseDepth.read(at);
    const LensHere lens = lensAt(view, at, preview.printSize);
    const float leastRadius = 0.5f * lens.slopesAcrossPixel;

    const int2 tile = int2(at / blur.tilePixels);
    Spread around = {leastRadius, float2(0.0f)};
    float longest = 0.0f;
    for (int i = 0; i < 9; ++i) {
        const int2 beside = clamp(tile + int2(i % 3, i / 3) - 1, int2(0), int2(blur.tiles) - 1);
        const float4 there = widest.read(uint2(beside));
        around.radius = max(around.radius, there.z);
        if (dot(there.xy, there.xy) <= longest) continue;
        longest = dot(there.xy, there.xy);
        around.smear = there.xy;
    }
    const bool isSharp = around.radius < 1.2f * leastRadius && longest < 0.25f;
    if (isSharp) {
        lightOut.write(float4(ownLight.xyz, 1.0f), at);
        return;
    }
    around.smear = lens.slopesPerPixel * around.smear;
    const Spread own = {max(discRadius(view, ownLight.w), leastRadius), lens.slopesPerPixel * smears.read(at).xy};

    const float widestPixels = 2.0f * around.radius / lens.slopesAcrossPixel + sqrt(longest);
    const Spread kinds[3] = {own, {around.radius, float2(0.0f)}, around};
    const uint looksPerKind = uint(clamp(0.5f * widestPixels, 14.0f, 22.0f)), looks = 3u * looksPerKind;
    const float shuffled = saturate(widestPixels / float(looks) - 1.0f);
    const float noise = fract(52.9829189f * fract(dot(float2(at), float2(0.06711056f, 0.00583715f))));
    const float otherNoise = fract(52.9829189f * fract(dot(float2(at.yx) + 47.0f, float2(0.06711056f, 0.00583715f))));
    float4 before = float4(0.0f), beside = float4(0.0f), behind = float4(0.0f);
    float behindShare = 0.0f;
    for (uint i = 0; i < looks; ++i) {
        const Spread lookedOver = kinds[i % 3u];
        const bool isLong = length(lookedOver.smear) > lookedOver.radius;
        const float number = float(i / 3u), ofKind = float(i % 3u) / 3.0f;
        const float evenly = (number + 0.5f + shuffled * (noise - 0.5f)) / float(looksPerKind);
        const float turned = ofKind + shuffled * otherNoise;
        const float3 random = isLong ? float3(fract(number * 0.75487767f + turned), fract(number * 0.56984029f + turned), evenly)
                                     : float3(evenly, fract(number * 0.61803399f + turned), fract(number * 0.75487767f + turned));
        const float2 offset = placeInSpread(lookedOver, random);
        const int2 pixel = clamp(int2(floor(float2(at) + 0.5f + lens.pixelsPerSlope * offset)), int2(0), int2(preview.printSize) - 1);
        const float4 light = lightAndInverseDepth.read(uint2(pixel));
        const Spread there = {max(discRadius(view, light.w), leastRadius), lens.slopesPerPixel * smears.read(uint2(pixel)).xy};
        const float fromOwn = shareLandingAt(offset, own);
        const float lookedHere = (fromOwn + shareLandingAt(offset, kinds[1]) + shareLandingAt(offset, around)) / 3.0f;
        if (lookedHere <= 0.0f) continue;
        const float fromThere = shareLandingAt(offset, there) / lookedHere;
        const float fromHere = fromOwn / lookedHere;
        const float nearer = light.w / ownLight.w;
        const float isBefore = smoothstep(1.03f, 1.1f, nearer), isBehind = smoothstep(1.03f, 1.1f, 1.0f / nearer);
        const float kFillsGaps = 0.01f;
        before += isBefore * fromThere * float4(light.xyz, 1.0f);
        beside += (1.0f - isBefore - isBehind) * fromThere * float4(light.xyz, 1.0f);
        behind += isBehind * (fromThere + kFillsGaps * fromHere) * float4(light.xyz, 1.0f);
        behindShare += isBehind * fromHere;
    }
    const float3 behindLight = behind.w > 0.0f ? behind.xyz / behind.w : ownLight.xyz;
    const float restShare = beside.w + behindShare;
    const float3 rest = restShare > 0.0f ? (beside.xyz + behindShare * behindLight) / restShare : ownLight.xyz;
    const float covered = saturate(before.w / float(looks));
    lightOut.write(float4(before.w > 0.0f ? mix(rest, before.xyz / before.w, covered) : rest, 1.0f), at);
}
