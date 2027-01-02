#pragma once

namespace studio {

// Without the flat vSteady in alpha, the chip shades the edges between triangles differently in equal pictures.
const char* const kArmVertex = R"(
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aHeadPositionAndIsScrew;
layout(location = 3) in float aOpenness;
uniform mat4 uModel;
uniform mat4 uNormalModel;
uniform mat4 uViewProjection;
centroid out vec3 vPosition;
centroid out vec3 vNormal;
centroid out vec3 vLocal;
centroid out vec3 vHeadPositionAndIsScrew;
centroid out float vOpenness;
flat out float vSteady;

void main() {
    vSteady = 1.0;
    vec4 world = uModel * vec4(aPosition, 1.0);
    vPosition = world.xyz;
    vNormal = mat3(uNormalModel) * aNormal;
    vLocal = aPosition;
    vHeadPositionAndIsScrew = aHeadPositionAndIsScrew;
    vOpenness = aOpenness;
    gl_Position = uViewProjection * world;
}
)";

const char* const kArmShapeFragment = R"(
centroid in vec3 vPosition;
centroid in vec3 vNormal;
centroid in float vOpenness;
uniform vec3 uEye;
uniform vec3 uColor;
uniform float uMetallic;
uniform bool uIsReflection;
layout(location = 0) out vec4 outNormalAndSpreadShare;
layout(location = 1) out vec4 outColorAndMetallic;

void main() {
    bool isBelowTop = vPosition.z < uTableTop - kTableToleranceMetres;
    bool isBelowTable = isTableOpenBelow() && vPosition.z < uTableTop - uTableThickness + kTableToleranceMetres;
    bool isInTable = isBelowTop && !isBelowTable && distanceOutsideTable(onTableFromCentre(vPosition.xy)) < -kTableToleranceMetres;
    if (isInTable || (uIsReflection && isBelowTop)) discard;
    vec3 facet = normalize(cross(dFdx(vPosition), dFdy(vPosition)));
    if (dot(facet, uEye - vPosition) < 0.0) facet = -facet;
    vec3 normal = uIsReflection ? facet : normalize(vNormal);
    if (dot(normal, facet) < 0.0) normal = -normal;
    float spreadShare = smoothstep(0.75, 0.98, vOpenness);
    outNormalAndSpreadShare = vec4(normal * 0.5 + 0.5, spreadShare);
    outColorAndMetallic = vec4(uColor, uMetallic);
}
)";

const char* const kArmLightFragment = R"(
in vec2 vTexCoord;
uniform sampler2D uShapeNormalAndSpreadShare;
uniform sampler2D uShapeColorAndMetallic;
uniform sampler2D uShapeDepth;
uniform mat4 uUnproject;
uniform vec3 uEye;
uniform bool uIsReflection;
out vec4 fragColor;

const float kSimplifiedShapeErrorMetres = 0.0025;
const float kTypicalRoughness = 0.42;
const float kSoftboxPointSpreadMetres = 0.0025;

float unblockedFromSoftboxPoint(int i, vec3 from, vec3 across, vec3 along, float spreadShare) {
    float turn = kGoldenAngle * float(i);
    vec3 one = kSoftboxPointSpreadMetres * spreadShare * (across * cos(turn) + along * sin(turn));
    vec3 other = kSoftboxPointSpreadMetres * spreadShare * (along * cos(turn) - across * sin(turn));
    return 0.25 * (unblockedInShadowMap(i, from + one) + unblockedInShadowMap(i, from - one) +
                   unblockedInShadowMap(i, from + other) + unblockedInShadowMap(i, from - other));
}

vec4 lightAndUnblockedHighlight(vec3 position, vec3 normal, float spreadShare, vec3 toEye, int quarter) {
    vec3 from = position + normal * kSimplifiedShapeErrorMetres;
    vec3 across = normalize(abs(normal.z) < 0.9 ? vec3(-normal.y, normal.x, 0.0) : vec3(0.0, -normal.z, normal.y));
    vec3 along = cross(normal, across);
    float squaredAlpha = square(square(kTypicalRoughness));
    bool isBesideTable = position.z < uTableTop - kTableToleranceMetres;
    vec3 light = vec3(0.0);
    float highlightUnblocked = 0.0;
    float highlightTotal = 1e-6;
    for (int i = quarter; i < kLightPoints; i += kLightQuarters) {
        vec3 toLight = uLightPositionAndHalfAngle[i].xyz - position;
        float squaredDistance = dot(toLight, toLight);
        toLight *= inversesqrt(squaredDistance);
        float cosine = dot(normal, toLight);
        if (cosine <= 0.0) continue;
        bool isBelow = i >= kFirstPointBelow;
        vec3 arriving = lightArriving(i, position, toLight, squaredDistance);
        float unblocked = i < kSoftboxPoints ? unblockedFromSoftboxPoint(i, from, across, along, spreadShare)
                                             : unblockedInShadowMap(i, from);
        if (isBesideTable && isBelow) arriving *= unblockedByObjectsWhereRayMeetsPaper(position, toLight);
        if (isBesideTable && !isBelow) {
            unblocked *= unblockedByTable(onTableFromCentre(position.xy), uTableTop - position.z, toLight, uLightPositionAndHalfAngle[i].w);
        }
        light += cosine * mix(uLightOnMiddleOverUsual * kBlockerRadiance * uLightPowerAndSolidAngle[i].w, arriving, unblocked);
        if (isBelow) continue;
        float normalDotHalfway = dot(normal, normalize(toLight + toEye));
        float ggxDenominator = square(normalDotHalfway * normalDotHalfway * (squaredAlpha - 1.0) + 1.0);
        float highlight = cosine * arriving.g / ggxDenominator;
        highlightUnblocked += highlight * unblocked;
        highlightTotal += highlight;
    }
    return vec4(light * float(kLightQuarters), highlightUnblocked / highlightTotal);
}

vec4 reflectionColorAndHeight(vec4 lightAndUnblockedHighlight, vec3 position, vec3 normal, vec3 toEye,
                              vec4 colorAndMetallic) {
    const float kLeastHeightMetres = kNoArmHeight + 0.001;
    vec3 own = colorAndMetallic.rgb;
    float metallic = colorAndMetallic.a;
    vec3 color = own * (1.0 - metallic) * lightAndUnblockedHighlight.rgb / PI;
    vec3 reflected = environmentReflection(reflect(-toEye, normal), kTypicalRoughness);
    color += mix(vec3(0.05), own, metallic) * reflected * lightAndUnblockedHighlight.a;
    return vec4(color, max(position.z - uTableTop, 0.0) + kLeastHeightMetres);
}

void main() {
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    float depth = texelFetch(uShapeDepth, pixel, 0).r;
    if (depth == 1.0) {
        fragColor = vec4(vec3(0.0), kNoArmHeight);
        return;
    }
    vec4 world = uUnproject * vec4(vec3(vTexCoord, depth) * 2.0 - 1.0, 1.0);
    vec3 position = world.xyz / world.w;
    vec3 toEye = normalize(uEye - position);
    vec4 normalAndSpreadShare = texelFetch(uShapeNormalAndSpreadShare, pixel, 0);
    vec3 normal = normalize(normalAndSpreadShare.xyz * 2.0 - 1.0);
    fragColor = lightAndUnblockedHighlight(position, normal, normalAndSpreadShare.a, toEye, lightQuarterOf(pixel));
    if (uIsReflection) {
        vec4 colorAndMetallic = texelFetch(uShapeColorAndMetallic, pixel, 0);
        fragColor = reflectionColorAndHeight(fragColor, position, normal, toEye, colorAndMetallic);
    }
}
)";

const char* const kReflectionBoxes = R"(
uniform int uReflectionBoxCount;
uniform int uOwnReflectionBox;
uniform mat4 uWorldToReflectionBox[kMostReflectionBoxes];
uniform vec4 uReflectionBoxHalfSizeAndIsTable[kMostReflectionBoxes];
uniform vec3 uReflectionBoxColor[kMostReflectionBoxes];
uniform float uShareFilledOfReflectionBox[kMostReflectionBoxes];
uniform vec2 uGroundLightingReflectionBox[kMostReflectionBoxes];

float distanceToGround(vec3 from, vec3 direction) {
    if (direction.z >= 0.0) return 1e6;
    float toTable = (from.z - uTableTop) / -direction.z;
    bool missesTable = distanceOutsideTable(onTableFromCentre(from.xy + direction.xy * toTable)) > 0.0;
    if (toTable < 0.0 || missesTable) return (from.z - uPaperHeight) / -direction.z;
    return toTable;
}

float rayDistanceNearestToBox(vec3 start, vec3 ray, vec3 halfSize, float firstGuess, out vec3 onBox) {
    float rayDistance = firstGuess;
    onBox = vec3(0.0);
    for (int k = 0; k < 8; ++k) {
        onBox = clamp(start + ray * rayDistance, -halfSize, halfSize);
        rayDistance = max(dot(onBox - start, ray), 0.0);
    }
    return rayDistance;
}

float rayDistanceToBoxEntry(vec3 start, vec3 ray, vec3 halfSize, float ifItMisses) {
    vec3 slope = 1.0 / (abs(ray) + 1e-6) * sign(ray + 1e-9);
    vec3 toLowSides = (-halfSize - start) * slope;
    vec3 toHighSides = (halfSize - start) * slope;
    vec3 enter = min(toLowSides, toHighSides);
    vec3 leave = max(toLowSides, toHighSides);
    float lastEntered = max(enter.x, max(enter.y, enter.z));
    float firstLeft = min(leave.x, min(leave.y, leave.z));
    return lastEntered < firstLeft ? max(lastEntered, 0.0) : ifItMisses;
}

vec3 roundedBoxNormal(vec3 onBox, vec3 halfSize) {
    vec3 side = onBox / halfSize;
    return normalize(pow(abs(side), vec3(12.0)) * sign(side) + 1e-6);
}

vec3 groundLight(vec2 inRoom) {
    vec2 fromTableCentre = onTableFromCentre(inRoom);
    if (distanceOutsideTable(fromTableCentre) > 0.0) {
        return textureLod(uPaperLight, paperToTexture(inRoom - uPaperCentre), 5.0).rgb;
    }
    return textureLod(uTableLight, 0.5 + 0.5 * fromTableCentre / uTableHalf, 3.0).rgb;
}

vec4 reflectionOfBoxes(vec3 from, vec3 direction, float coneWidthPerMetre, vec3 towardMainLight) {
    const float kLightOnSides = 0.5;
    const float kLightOnUndersides = 0.16;
    float groundDistance = distanceToGround(from, direction);
    vec4 sum = vec4(0.0);
    float past = 1.0;
    for (int i = 0; i < uReflectionBoxCount; ++i) {
        if (i == uOwnReflectionBox) continue;
        mat4 toBox = uWorldToReflectionBox[i];
        vec3 halfSize = uReflectionBoxHalfSizeAndIsTable[i].xyz;
        bool boxIsTable = uReflectionBoxHalfSizeAndIsTable[i].w > 0.5;
        vec3 start = (toBox * vec4(from, 1.0)).xyz;
        vec3 ray = mat3(toBox) * direction;

        float rayDistance = max(dot(-start, ray), 0.0);
        float coneWidth = coneWidthPerMetre * rayDistance + 0.0004;
        vec3 core = max(halfSize - coneWidth, 0.25 * halfSize);
        vec3 onCore;
        rayDistance = rayDistanceNearestToBox(start, ray, core, rayDistance, onCore);
        float covered = 1.0 - smoothstep(0.0, 2.0 * coneWidth, distance(start + ray * rayDistance, onCore));
        if (covered <= 0.0) continue;

        rayDistance = rayDistanceToBoxEntry(start, ray, halfSize, rayDistance);
        vec3 normalInBox = roundedBoxNormal(start + ray * rayDistance, halfSize);
        vec3 normal = normalInBox * mat3(toBox);
        covered *= smoothstep(-coneWidth, coneWidth, groundDistance - rayDistance + 0.001);
        covered *= uShareFilledOfReflectionBox[i] * square(min(length(halfSize) / (2.0 * coneWidth), 1.0));
        if (boxIsTable) covered *= from.z < uTableTop ? 1.0 - smoothstep(0.3, 0.7, abs(normal.z)) : 0.0;

        vec3 light = groundLight(uGroundLightingReflectionBox[i]);
        float lightAwayFromLamp = mix(kLightOnSides, kLightOnUndersides, max(-normal.z, 0.0));
        light *= mix(lightAwayFromLamp, 1.0, max(dot(normal, towardMainLight), 0.0) / towardMainLight.z);
        float nearness = pow(rayDistance + 0.01, -3.0);
        sum += covered * nearness * vec4(uReflectionBoxColor[i] * light / PI, 1.0);
        past *= 1.0 - covered;
    }
    return vec4(sum.rgb / max(sum.a, 1e-6), 1.0 - past);
}
)";

const char* const kArmFragment = R"(
centroid in vec3 vPosition;
centroid in vec3 vNormal;
centroid in vec3 vLocal;
centroid in vec3 vHeadPositionAndIsScrew;
centroid in float vOpenness;
uniform vec3 uColor;
uniform float uRoughness;
uniform sampler2D uShapeNormalAndSpreadShare;
uniform sampler2D uShapeDepth;
uniform sampler2D uArmLightAndUnblockedHighlight;
uniform vec2 uDepthRange;
uniform mat4 uModel;
uniform vec3 uPrintedAlong;
uniform vec3 uTowardMainLight;
uniform bool uIsObject;
uniform bool uIsServo;
uniform float uMetallic;
uniform int uPattern;
uniform vec3 uPatternAlong;
uniform int uGridOn;
uniform vec3 uGridCrossing;
uniform vec2 uGridHalf;
uniform bool uIsDrawnOn;
uniform sampler2D uDrawnPaper;
flat in float vSteady;
out vec4 fragColor;

struct Surface {
    vec3 matte;
    vec3 reflectanceHeadOn;
    float roughness;
};

float distanceOf(float depth) {
    return uDepthRange.x * uDepthRange.y / (uDepthRange.y - depth * (uDepthRange.y - uDepthRange.x));
}

vec4 gatherLightFromPixelsBeside(vec3 normal) {
    const ivec2 k2x2ThenItsNeighbours[9] = ivec2[9](ivec2(0, 0), ivec2(1, 0), ivec2(0, 1), ivec2(1, 1), ivec2(-1, 0),
                                                    ivec2(0, -1), ivec2(-1, -1), ivec2(1, -1), ivec2(-1, 1));
    const float kUnlikenessPerMetre = 60.0;
    ivec2 here = ivec2(gl_FragCoord.xy);
    ivec2 last = textureSize(uShapeDepth, 0) - 1;
    float distance = distanceOf(gl_FragCoord.z);
    vec4 quarters[kLightQuarters] = vec4[kLightQuarters](vec4(0.0), vec4(0.0), vec4(0.0), vec4(0.0));
    vec4 weights = vec4(0.0);
    vec4 fallback = vec4(0.0);
    float fallbackWeights = 1e-9;
    for (int i = 0; i < 9; ++i) {
        bool is2x2Enough = i == kLightQuarters && dot(weights, vec4(1.0)) > 3.5;
        if (is2x2Enough) break;
        ivec2 at = clamp(here + k2x2ThenItsNeighbours[i], ivec2(0), last);
        float depth = texelFetch(uShapeDepth, at, 0).r;
        if (depth == 1.0) continue;
        vec3 otherNormal = texelFetch(uShapeNormalAndSpreadShare, at, 0).xyz * 2.0 - 1.0;
        float likeness = dot(otherNormal, normal) - abs(distanceOf(depth) - distance) * kUnlikenessPerMetre;
        vec4 light = texelFetch(uArmLightAndUnblockedHighlight, at, 0);
        float fallbackWeight = exp(6.0 * max(likeness, -2.0));
        fallback += light * fallbackWeight;
        fallbackWeights += fallbackWeight;
        float weight = smoothstep(0.80, 0.95, likeness);
        int quarter = lightQuarterOf(at);
        quarters[quarter] += light * weight;
        weights[quarter] += weight;
    }
    fallback /= fallbackWeights;
    vec4 sum = vec4(0.0);
    for (int i = 0; i < kLightQuarters; ++i) {
        sum += mix(fallback, quarters[i] / max(weights[i], 1e-4), min(weights[i], 1.0)) / float(kLightQuarters);
    }
    return sum;
}

bool isMetalOfServo() {
    vec3 mm = vLocal * 1000.0;
    bool isHorn = length(mm.xy - vec2(12.4, 0.0)) < 10.15 && abs(mm.z) > 15.95;
    bool isPlugPin = abs(mm.x + 1.6) < 1.1 && mm.z < -15.95;
    return isHorn || isPlugPin;
}

Surface withGroovesAndLabelOfServo(Surface surface) {
    vec3 mm = vLocal * 1000.0;
    float pixel = max(fwidth(mm.x), max(fwidth(mm.y), fwidth(mm.z)));
    float toGroove = min(abs(mm.z - 10.6), abs(mm.z + 10.2));
    if (abs(mm.z) < 14.0) {
        float inGroove = 1.0 - smoothstep(0.12, 0.22 + pixel, toGroove);
        surface.matte *= 1.0 - 0.85 * inGroove * min(0.4 / max(pixel, 0.4), 1.0);
    }
    vec2 outsideLabel = abs(mm.xy - vec2(-9.6, 0.0)) - vec2(11.2, 6.2);
    float insideLabel = -max(outsideLabel.x, outsideLabel.y);
    if (mm.z > 16.9 && insideLabel > 0.0) {
        const vec3 kRedEdge = vec3(0.42, 0.018, 0.016);
        surface.roughness = 0.30;
        surface.matte = mix(surface.matte, kRedEdge, 1.0 - smoothstep(0.7, 0.7 + pixel, insideLabel));
    }
    return surface;
}

float hash(float n) {
    return fract(sin(n * 12.9898) * 43758.5453);
}

float smoothNoise(float x) {
    float whole = floor(x);
    float fraction = x - whole;
    return mix(hash(whole), hash(whole + 1.0), fraction * fraction * (3.0 - 2.0 * fraction)) * 2.0 - 1.0;
}

vec2 slopeAndShadeOfPrintedRows(vec3 place, vec3 across, float rowHeightMetres) {
    float rows = dot(place, across) / rowHeightMetres;
    float width = fwidth(rows);
    float slope = sin(2.0 * PI * rows) * (1.0 - smoothstep(0.25, 0.7, width));
    float shade = 0.0;
    for (int i = 0; i < 3; ++i) {
        float size = float[3](1.0, 5.0, 23.0)[i];
        shade += smoothNoise(rows / size + 7.0 * float(i)) * (1.0 - smoothstep(0.3, 0.9, width / size));
    }
    return vec2(slope, shade);
}

struct PrintedRows {
    vec3 normal;
    float brightness;
    float extraRoughness;
};

PrintedRows printedRowsHere(vec3 smoothNormal, vec3 along, float lean, float flatTopCosine) {
    const float kNozzleStrokeMetres = 0.00042;
    const float kLayerHeightMetres = 0.0002;
    vec3 facet = normalize(cross(dFdx(vLocal), dFdy(vLocal)));
    vec3 stretch = vec3(length(uModel[0].xyz), length(uModel[1].xyz), length(uModel[2].xyz));
    bool isFlatTop = abs(dot(facet, along)) > flatTopCosine;
    vec3 diagonalOfFlatTop = normalize(along.yzx + along.zxy);
    vec3 acrossRows = isFlatTop ? diagonalOfFlatTop : along;
    vec2 slopeAndShade = slopeAndShadeOfPrintedRows(vLocal * stretch, acrossRows, isFlatTop ? kNozzleStrokeMetres : kLayerHeightMetres);
    vec3 slopeDirection = mat3(uModel) * (acrossRows / stretch);
    slopeDirection -= smoothNormal * dot(slopeDirection, smoothNormal);
    vec3 normal = normalize(smoothNormal + slopeDirection * slopeAndShade.x * lean);
    float grazing = 1.0 - abs(dot(smoothNormal, uTowardMainLight));
    float brightness =
        1.0 + (0.008 + 0.030 * grazing) * slopeAndShade.y + 1.1 * dot(normal - smoothNormal, uTowardMainLight);
    return PrintedRows(normal, brightness, isFlatTop ? -0.08 : 0.06 * slopeAndShade.y);
}

float brightnessOutsideScrewSlot() {
    float pixel = max(fwidth(vHeadPositionAndIsScrew.x), fwidth(vHeadPositionAndIsScrew.y)) + 1e-5;
    vec2 onHead = abs(vHeadPositionAndIsScrew.xy);
    float outsideSlot = max(min(onHead.x, onHead.y) - 0.15, max(onHead.x, onHead.y) - 0.62);
    return mix(0.10, 1.0, smoothstep(-0.5, 0.5, outsideSlot / pixel));
}

vec3 colorOfPatternAndLeanNormal(inout vec3 normal) {
    vec3 stretch = vec3(length(uModel[0].xyz), length(uModel[1].xyz), length(uModel[2].xyz));
    vec3 place = inAxesWithZAlongPattern(vLocal * stretch, uPatternAlong);
    float pixelMetres = length(fwidth(place.xy));
    if (uPattern == kWoodGrain) return woodColor(uColor, place, pixelMetres);
    if (uPattern == kSharpenedWood) return sharpenedWoodColor(uColor, place, pixelMetres);
    if (uPattern == kOak) return oakColor(uColor, place, pixelMetres);
    if (uPattern == kCable) return cableColor(vLocal.x);
    if (uPattern != kBrushed) return uColor;
    vec3 along = normalize(mat3(uModel) * uPatternAlong);
    float lean = leanOfScratches(place, pixelMetres);
    vec3 color = uColor * brightnessOfScratches(normal, along, lean);
    normal = normalOnScratches(normal, along, lean);
    return color;
}

Surface withDrawing(Surface surface, vec3 normal) {
    vec3 stretch = vec3(length(uModel[0].xyz), length(uModel[1].xyz), length(uModel[2].xyz));
    vec3 onPad = vLocal * stretch;
    vec2 place = cellsOfPaper(onPad) / vec2(textureSize(uDrawnPaper, 0));
    float shownGrey = texture(uDrawnPaper, place).r;
    if (dot(normal, uModel[2].xyz) / stretch.z < 0.5) {
        surface.matte *= brightnessOfSheetEdges(onPad, length(fwidth(onPad)));
        return surface;
    }
    if (!uIsDrawnOn) return surface;
    float reflected = reflectedOfShownGrey(shownGrey);
    float graphite = graphiteOnPaper(reflected);
    return Surface(surface.matte * reflected / paperReflects(), vec3(mirroredWithGraphite(graphite)),
                   roughnessWithGraphite(surface.roughness, graphite));
}

Surface withGrid(Surface surface, vec3 normal) {
    const float kMarginMetres = 0.012;
    vec3 stretch = vec3(length(uModel[0].xyz), length(uModel[1].xyz), length(uModel[2].xyz));
    vec3 at = vLocal * stretch;
    vec3 across = dFdx(at), down = dFdy(at);
    vec3 pixel = 1.3 * sqrt(across * across + down * down) + 1e-7;
    vec3 normalInThing = vec3(dot(normal, uModel[0].xyz), dot(normal, uModel[1].xyz), dot(normal, uModel[2].xyz)) / stretch;
    bool isDark = isDarkUnderGrid(uColor);
    float covered = shareOfPixelInGrid(at - uGridCrossing, normalInThing, halfOfGridLineOn(isDark), pixel);
    if (uGridOn == kGridOnTop) {
        vec2 q = abs(at.xy) - uGridHalf + kTableCornerRadiusMetres;
        float outside = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - kTableCornerRadiusMetres;
        covered *= normalInThing.z > 0.99 ? smoothstep(0.0, max(pixel.x, pixel.y), -outside - kMarginMetres) : 0.0;
    }
    float strength = covered * gridStrengthOn(isDark) * (0.9 + 0.1 * signedValueNoise(at / 0.004) *
                                                                        visibleShareOfDetail(max(pixel.x, max(pixel.y, pixel.z)), 0.004));
    surface.matte = mix(surface.matte, gridInkOn(isDark), strength);
    surface.reflectanceHeadOn = mix(surface.reflectanceHeadOn, vec3(0.04), strength);
    return surface;
}

Surface surfaceHere(bool isScrew, float extraRoughness, vec3 colorOfObject) {
    if (isScrew) return Surface(vec3(0.0), vec3(0.90, 0.88, 0.85) * brightnessOutsideScrewSlot(), 0.42);
    if (uIsServo) {
        if (isMetalOfServo()) return Surface(vec3(0.0), vec3(0.62, 0.61, 0.59), 0.34);
        return withGroovesAndLabelOfServo(Surface(uColor, vec3(0.028), clamp(uRoughness + extraRoughness, 0.3, 0.7)));
    }
    if (uIsObject) {
        return Surface(colorOfObject * (1.0 - uMetallic), mix(vec3(0.04), colorOfObject, uMetallic),
                       clamp(uRoughness, 0.1, 1.0));
    }
    return Surface(uColor, vec3(0.04), clamp(uRoughness + extraRoughness, 0.3, 0.7));
}

vec3 withSurroundingsOfMetalObject(vec3 reflected, vec3 toward, float headOn, float roughness,
                                   vec3 nearbyArmRadiance) {
    float coneWidthPerMetre = 2.0 * square(roughness);
    vec3 down = normalize(vec3(toward.xy, min(toward.z, -0.03 - 0.3 * coneWidthPerMetre)));
    vec3 below = lightFromBelow(vPosition, down, coneWidthPerMetre);
    vec3 unblocked = unblockedByObjectsWhereRayMeetsPaper(vPosition, down);
    float brighterThanAnyShadow = smoothstep(0.018, 0.045, below.g);
    float outsideObjects = smoothstep(0.12, 0.40, unblocked.g);
    below = mix(nearbyArmRadiance, below * unblocked, brighterThanAnyShadow * outsideObjects);
    vec2 onWall = unrolledMeetingWithPaper(vPosition - vec3(uPaperCentre, uPaperHeight), toward);
    vec3 wall = uPaperColor / PI * textureLod(uPaperLight, paperToTexture(onWall), 5.0).rgb;
    float radiusOfWall = uPaperFlatRadiusMetres + kPaperCurveRadiusMetres;
    float towardTopOfWall = kPaperCurveRadiusMetres / length(vec2(radiusOfWall, kPaperCurveRadiusMetres));
    float belowTopOfWall = 1.0 - smoothstep(-coneWidthPerMetre, coneWidthPerMetre, toward.z - towardTopOfWall);
    reflected = mix(reflected, max(reflected, wall), belowTopOfWall * uMetallic);
    reflected = mix(reflected, below, smoothstep(-coneWidthPerMetre, coneWidthPerMetre, -toward.z) * uMetallic);
    float widerWhenGrazing = inversesqrt(max(headOn, 0.1));
    vec4 boxes = reflectionOfBoxes(vPosition, toward, coneWidthPerMetre * widerWhenGrazing, uTowardMainLight);
    return mix(reflected, boxes.rgb, boxes.a * uMetallic);
}

void main() {
    const float kLightInDeepestHoles = 0.10;
    vec3 normal = normalize(vNormal);
    vec3 toEye = normalize(uEye - vPosition);
    if (!gl_FrontFacing) normal = -normal;
    vec4 lightAndUnblockedHighlight = gatherLightFromPixelsBeside(normal);
    vec3 light = lightAndUnblockedHighlight.rgb;
    float unblockedHighlight = lightAndUnblockedHighlight.a;
    float extraRoughness = 0.0;
    vec3 smoothNormal = normal;
    bool isPrintedThing = uIsObject && uPattern == kPrintLines;
    bool isPrinted = uPrintedAlong != vec3(0.0);
    bool isScrew = vHeadPositionAndIsScrew.z > 0.5;
    if (isPrinted || isPrintedThing) {
        const float kLeanOnScrews = 0.16;
        float leanOnArm = isScrew ? kLeanOnScrews : leanOfArmsPrintLines();
        PrintedRows rows = isPrintedThing ? printedRowsHere(normal, uPatternAlong, leanOfThingsPrintLines(), 0.9995)
                                          : printedRowsHere(normal, uPrintedAlong, leanOnArm, 0.95);
        normal = rows.normal;
        light *= rows.brightness;
        extraRoughness = rows.extraRoughness;
    }
    if (isScrew) unblockedHighlight = 1.0;
    vec3 colorOfObject = colorOfPatternAndLeanNormal(normal);
    Surface surface = surfaceHere(isScrew, extraRoughness, colorOfObject);
    if (uIsObject && uPattern == kPaperSheets) surface = withDrawing(surface, smoothNormal);
    if (uIsObject && uGridOn != kNoGrid) surface = withGrid(surface, smoothNormal);
    float lightReachingIn = smoothstep(0.02, 0.42, vOpenness);
    light *= mix(kLightInDeepestHoles, 1.0, lightReachingIn);
    unblockedHighlight *= lightReachingIn;

    float headOn = max(dot(normal, toEye), 0.0);
    vec3 shine = fresnel(surface.reflectanceHeadOn, headOn, surface.roughness);
    vec3 color = surface.matte * (1.0 - shine) * light / PI;
    vec3 toward = reflect(-toEye, normal);
    vec3 nearbyArmRadiance = 0.5 * light / PI;
    vec3 reflected = mix(nearbyArmRadiance, environmentReflection(toward, surface.roughness), unblockedHighlight);
    if (uIsObject && uMetallic > 0.0) {
        reflected = withSurroundingsOfMetalObject(reflected, toward, headOn, surface.roughness, nearbyArmRadiance);
    }
    color += shine * reflected;
    fragColor = vec4(color, vSteady);
}
)";

}
