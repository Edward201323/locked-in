#pragma once

namespace studio {

const char* const kShadowVertex = R"(
layout(location = 0) in vec3 aPosition;
uniform mat4 uModel;
uniform int uFirst;
uniform ivec2 uTiles;

void main() {
    vec4 inTile = uToTile[uFirst + gl_InstanceID] * (uModel * vec4(aPosition, 1.0));
    vec2 tile = vec2(gl_InstanceID % uTiles.x, gl_InstanceID / uTiles.x);
    vec2 onAllTiles = (tile * inTile.w + inTile.xy) / vec2(uTiles) * 2.0 - inTile.w;
    gl_Position = vec4(onAllTiles, inTile.z * 2.0 - inTile.w, inTile.w);
}
)";

const char* const kTableLightFragment = R"(
in vec2 vTexCoord;
uniform int uStage;
uniform sampler2D uDomeOnTable;
uniform sampler2D uSoftboxLightAndBlockerHeight;
out vec4 fragColor;

const int kDomeStage = 0;
const int kSoftboxStage = 1;

vec4 softboxLightAndBlockerHeight(vec3 position, int quarter) {
    vec4 lightAndHeight = vec4(0.0);
    for (int i = quarter; i < kSoftboxPoints; i += kLightQuarters) {
        vec3 toLight = uLightPositionAndHalfAngle[i].xyz - position;
        float squaredDistance = dot(toLight, toLight);
        float unblocked = unblockedInShadowMap(i, position);
        lightAndHeight.rgb += float(kLightQuarters) * unblocked * toLight.z * inversesqrt(squaredDistance) *
                              uLightPowerAndSolidAngle[i].rgb / squaredDistance;
        if (unblocked < 1.0) lightAndHeight.a = max(lightAndHeight.a, blockerHeight(i, position));
    }
    return lightAndHeight;
}

vec3 smoothedSoftboxLight() {
    const int kTaps = 12;
    const int kAlphaChannel = 3;
    float radius = radiusMergingShadowEdges(uSoftboxLightAndBlockerHeight, kAlphaChannel, vTexCoord, uTableHalf);
    if (radius == 0.0) return textureLod(uSoftboxLightAndBlockerHeight, vTexCoord, 0.0).rgb;
    vec3 sum = vec3(0.0);
    for (int i = 0; i < kTaps; ++i) {
        vec2 tap = vTexCoord + pointOnDisc(i, kTaps, radius) / (2.0 * uTableHalf);
        sum += textureLod(uSoftboxLightAndBlockerHeight, tap, 0.0).rgb;
    }
    return sum / float(kTaps);
}

void main() {
    vec3 position = vec3(uTableCentre + fromTableToRoom((vTexCoord * 2.0 - 1.0) * uTableHalf), uTableTop);
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    if (uStage == kDomeStage) {
        const float kSoftenRadiusMetres = 0.022;
        vec3 up = vec3(0.0, 0.0, 1.0);
        fragColor = vec4(collectLight(position, up, kSoftboxPoints, kFirstPointBelow, kSoftenRadiusMetres, pixel), 1.0);
        return;
    }
    if (uStage == kSoftboxStage) {
        fragColor = softboxLightAndBlockerHeight(position, lightQuarterOf(pixel));
        return;
    }
    fragColor = vec4(smoothedSoftboxLight(), 1.0);
    vec2 pixelSize = 1.0 / vec2(textureSize(uDomeOnTable, 0));
    for (int i = 0; i < 4; ++i) {
        vec2 toQuarterOf4x4 = (vec2(i & 1, i >> 1) * 2.0 - 1.0) * pixelSize;
        fragColor.rgb += 0.25 * textureLod(uDomeOnTable, vTexCoord + toQuarterOf4x4, 0.0).rgb;
    }
}
)";

const char* const kPaperLightFragment = R"(
in vec2 vTexCoord;
uniform int uStage;
uniform vec3 uWallLight;
uniform int uStandBlockCount;
uniform vec3 uStandAbovePaper[kMostStandBlocks];
uniform vec3 uStandHalf[kMostStandBlocks];
out vec4 fragColor;

const int kArmAndObjectsStage = 0;
const float kJustOutsideTableMetres = 0.001;
const int kDomePointStep = 2;

struct PaperPoint {
    vec3 position;
    vec3 normal;
    vec2 fromTableCentre;
    bool isNearTable;
};

struct PaperLight {
    float cosine;
    vec3 direct;
    vec3 fromTableEdge;
};

struct LitPaper {
    vec3 lightWithOnlyTable;
    float unblockedByArmAndObjects;
};

vec2 movedOutsideTable(vec2 fromCentre, float outside) {
    vec2 q = abs(fromCentre) - uTableHalf + kTableCornerRadiusMetres;
    vec2 towardNearestSide = q.x > q.y ? vec2(1.0, 0.0) : vec2(0.0, 1.0);
    vec2 outward = max(q.x, q.y) > 0.0 ? normalize(max(q, 0.0)) : towardNearestSide;
    return fromCentre + sign(fromCentre) * outward * (kJustOutsideTableMetres - outside);
}

vec3 wallLampLight(float fromCentre) {
    return uWallLight * (vec3(0.98, 0.99, 1.02) * 0.95 * smoothstep(0.35, 3.2, fromCentre));
}

int nextPointLightingPaper(int i) {
    return i < kSoftboxPoints ? i + 1 : i + kDomePointStep;
}

float unblockedByStand(vec3 from, vec3 toLight, float halfAngle) {
    const float kSharpestMetres = 0.002;
    float unblocked = 1.0;
    for (int i = 0; i < uStandBlockCount; ++i) {
        vec3 halfSize = uStandHalf[i];
        vec3 along = halfSize.z > max(halfSize.x, halfSize.y) ? vec3(0.0, 0.0, 1.0)
                     : halfSize.x > halfSize.y ? vec3(1.0, 0.0, 0.0) : vec3(0.0, 1.0, 0.0);
        vec3 across = toLight - along * dot(toLight, along);
        float squaredAcross = dot(across, across);
        if (squaredAcross < 1e-4) continue;
        vec3 toMiddle = uStandAbovePaper[i] - from;
        float toBar = dot(toMiddle, across) / squaredAcross;
        if (toBar <= 0.0) continue;
        vec3 beside = cross(along, across) / sqrt(squaredAcross);
        float soft = max(kSharpestMetres, 1.5 * halfAngle * toBar);
        float covered = shareCoveredByBar(dot(toMiddle, beside), dot(abs(beside), halfSize), soft) *
                        shareCoveredByBar(dot(toMiddle - toLight * toBar, along), dot(along, halfSize), soft);
        unblocked *= 1.0 - covered;
    }
    return unblocked;
}

PaperLight paperLightFrom(int i, PaperPoint point) {
    const float kUndersideLitByPaperOverTop = 0.2;
    vec3 tableRadiance = uLightOnMiddleOverUsual * uTableColor * (isTableOpenBelow() ? kUndersideLitByPaperOverTop : 0.35);
    bool isDome = i >= kSoftboxPoints;
    float pointsRepresented = isDome ? float(kDomePointStep) : 1.0;
    vec3 toLight = uLightPositionAndHalfAngle[i].xyz - (isDome ? uOriginOfDomeDirections : point.position);
    float squaredDistance = dot(toLight, toLight);
    toLight *= inversesqrt(squaredDistance);
    float cosine = dot(point.normal, toLight);
    float unblocked = 1.0, unblockedByLegs = 1.0;
    float halfAngle = uLightPositionAndHalfAngle[i].w * sqrt(pointsRepresented);
    if (point.isNearTable) unblocked = unblockedByTable(point.fromTableCentre, uTableTop - point.position.z, toLight, halfAngle);
    if (point.isNearTable && uStage != kArmAndObjectsStage) {
        vec3 from = vec3(point.fromTableCentre, point.position.z - uPaperHeight);
        unblockedByLegs = unblockedByStand(from, vec3(alongTable(toLight.xy), toLight.z), halfAngle);
    }
    vec3 arriving = uLightPowerAndSolidAngle[i].rgb / squaredDistance;
    vec3 direct = pointsRepresented * cosine * unblocked * unblockedByLegs * arriving;
    vec3 fromTableEdge =
        pointsRepresented * cosine * (1.0 - unblocked) * tableRadiance * uLightPowerAndSolidAngle[i].w;
    return PaperLight(cosine, direct, fromTableEdge);
}

LitPaper lightPaper(PaperPoint point) {
    const float kShadowSpreadMetres = 0.045;
    int placeIn4x4 = indexIn4x4(ivec2(gl_FragCoord.xy));
    float radius = kShadowSpreadMetres * sqrt((float(placeIn4x4) + 0.5) / 16.0);
    vec3 light = vec3(0.0);
    float unblockedLight = 0.0;
    float allLight = 1e-6;
    for (int i = 0; i < kFirstPointBelow; i = nextPointLightingPaper(i)) {
        PaperLight fromPoint = paperLightFrom(i, point);
        if (fromPoint.cosine <= 0.0) continue;
        light += fromPoint.direct + fromPoint.fromTableEdge;
        allLight += fromPoint.direct.g;
        if (uStage == kArmAndObjectsStage && fromPoint.direct.g > 0.0) {
            float turn = float(i) + kGoldenAngle * float(placeIn4x4);
            vec3 besidePoint = point.position + vec3(cos(turn), sin(turn), 0.0) * radius;
            unblockedLight += fromPoint.direct.g * unblockedInShadowMap(i, besidePoint);
        }
    }
    light += wallLampLight(length(textureToPaper(vTexCoord)));
    return LitPaper(light, unblockedLight / allLight);
}

void main() {
    const float kUnderTableEdgeMetres = -0.04;
    const float kNearSlabMetres = 0.6;
    bool isArmAndObjectsStage = uStage == kArmAndObjectsStage;
    vec3 position, normal;
    paperSurface(textureToPaper(vTexCoord), position, normal);
    vec2 fromCentre = onTableFromCentre(position.xy);
    float outside = distanceOutsideTable(fromCentre);
    if (outside < kUnderTableEdgeMetres && !isTableOpenBelow()) {
        fragColor = vec4(vec3(isArmAndObjectsStage ? 1.0 : 0.0), 1.0);
        return;
    }
    if (outside < kJustOutsideTableMetres && !isTableOpenBelow()) {
        fromCentre = movedOutsideTable(fromCentre, outside);
        position.xy = uTableCentre + fromTableToRoom(fromCentre);
    }
    PaperPoint point = PaperPoint(position, normal, fromCentre, isTableOpenBelow() || outside < kNearSlabMetres);
    LitPaper lit = lightPaper(point);
    fragColor = vec4(isArmAndObjectsStage ? vec3(lit.unblockedByArmAndObjects) : lit.lightWithOnlyTable, 1.0);
}
)";

const char* const kPatchLightFragment = R"(
in vec2 vTexCoord;
uniform int uStage;
uniform sampler2D uLightWithAndWithoutObjects;
uniform sampler2D uBlockerHeights;
uniform vec2 uPatchFromPaperCentre;
uniform vec2 uPatchHalf;
uniform vec3 uSoftboxTint;
uniform vec3 uSkyTint;
layout(location = 0) out vec4 outLightWithAndWithoutObjects;
layout(location = 1) out float outBlockerHeight;

const int kMeasureStage = 0;

float lightWithoutObjects(int i, vec3 toLight, vec2 fromTableCentre) {
    float squaredDistance = dot(toLight, toLight);
    float light = toLight.z * inversesqrt(squaredDistance) * uLightPowerAndSolidAngle[i].g / squaredDistance;
    return light * unblockedByTable(fromTableCentre, uTableTop - uPaperHeight, normalize(toLight), uLightPositionAndHalfAngle[i].w);
}

void measure() {
    const float kSoftenRadiusMetres = 0.006;
    vec3 position = vec3(uPaperCentre + uPatchFromPaperCentre + (vTexCoord * 2.0 - 1.0) * uPatchHalf, uPaperHeight);
    vec2 fromTableCentre = onTableFromCentre(position.xy);
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    vec2 fromSoftboxes = vec2(0.0, 1e-6);
    vec2 fromDome = vec2(0.0, 1e-6);
    outBlockerHeight = 0.0;
    for (int i = lightQuarterOf(pixel); i < kSoftboxPoints; i += kLightQuarters) {
        vec3 toLight = uLightPositionAndHalfAngle[i].xyz - position;
        float unblocked = unblockedInShadowMap(i, position);
        float light = lightWithoutObjects(i, toLight, fromTableCentre);
        fromSoftboxes += vec2(unblocked, 1.0) * light;
        if (unblocked < 1.0) outBlockerHeight = max(outBlockerHeight, blockerHeight(i, position));
    }
    int placeIn4x4 = indexIn4x4(pixel);
    float radius = kSoftenRadiusMetres * sqrt((float(placeIn4x4) + 0.5) / 16.0);
    for (int i = kSoftboxPoints; i < kFirstPointBelow; ++i) {
        float light = lightWithoutObjects(i, uLightPositionAndHalfAngle[i].xyz - uOriginOfDomeDirections, fromTableCentre);
        float turn = float(i) + kGoldenAngle * float(placeIn4x4);
        float unblocked = unblockedInShadowMap(i, position + vec3(cos(turn), sin(turn), 0.0) * radius);
        fromDome += vec2(unblocked, 1.0) * light / float(kLightQuarters);
    }
    outLightWithAndWithoutObjects = vec4(fromSoftboxes, fromDome);
}

void smoothOut() {
    const int kTaps = 16;
    const int kRedChannel = 0;
    const float kFadeAtPatchEdge = 0.08;
    vec2 pixelSize = 1.0 / vec2(textureSize(uLightWithAndWithoutObjects, 0));
    float radius = radiusMergingShadowEdges(uBlockerHeights, kRedChannel, vTexCoord, uPatchHalf);
    vec2 spread = max(vec2(radius) / (2.0 * uPatchHalf), 1.5 * pixelSize);
    vec2 fromSoftboxes = vec2(0.0);
    vec2 fromDome = vec2(0.0);
    for (int i = 0; i < kTaps; ++i) {
        vec2 softboxTap = vTexCoord + pointOnDisc(i, kTaps, 1.0) * spread;
        vec2 domeTap = vTexCoord + (vec2(i & 3, i >> 2) - 1.5) * pixelSize;
        fromSoftboxes += textureLod(uLightWithAndWithoutObjects, softboxTap, 0.0).xy;
        fromDome += textureLod(uLightWithAndWithoutObjects, domeTap, 0.0).zw;
    }
    vec3 withObjects = fromSoftboxes.x * uSoftboxTint + fromDome.x * uSkyTint;
    vec3 withoutObjects = fromSoftboxes.y * uSoftboxTint + fromDome.y * uSkyTint;
    vec2 toEdge = 1.0 - abs(vTexCoord * 2.0 - 1.0);
    float inPatch = smoothstep(0.0, kFadeAtPatchEdge, min(toEdge.x, toEdge.y));
    vec3 unblocked = withObjects / withoutObjects;
    outLightWithAndWithoutObjects = vec4(mix(vec3(1.0), unblocked, inPatch), 1.0);
    outBlockerHeight = 0.0;
}

void main() {
    if (uStage == kMeasureStage) {
        measure();
    } else {
        smoothOut();
    }
}
)";

const char* const kEnvironmentFragment = R"(
in vec2 vTexCoord;
out vec4 fragColor;

uniform int uBoxCount;
uniform vec3 uBoxCentre[kMostSoftboxes];
uniform vec3 uBoxHalfAcross[kMostSoftboxes];
uniform vec3 uBoxHalfUp[kMostSoftboxes];
uniform vec3 uBoxRadiance[kMostSoftboxes];
uniform bool uBoxIsAllSpot[kMostSoftboxes];
uniform bool uBoxIsRound[kMostSoftboxes];
uniform float uSpotSigma[kMostSoftboxes];
uniform vec3 uSkyColor;
uniform float uSkyAtHorizon;
uniform float uSkyAddedOverhead;
uniform vec3 uLightOnMiddleOverUsual;
uniform float uRoughness;
uniform int uRays;

const vec3 kSoftboxAim = vec3(0.08, 0.0, 0.12);

const vec3 kFloorRadiance = vec3(0.27, 0.27, 0.275);

vec3 domeRadiance(vec3 direction) {
    return uSkyColor * (uSkyAtHorizon + uSkyAddedOverhead * direction.z);
}

float brightnessOfSpot(int i, vec2 onBox) {
    float variance = square(uSpotSigma[i]);
    return 2.0 / (PI * variance) * exp(-0.5 * dot(onBox, onBox) / variance);
}

bool isTooSmallForRaysToFind(int i, float ggxAlpha) {
    float halfWidth = length(uBoxHalfAcross[i]) / length(uBoxCentre[i] - kSoftboxAim);
    return uBoxIsRound[i] || (uBoxIsAllSpot[i] && halfWidth < 2.0 * ggxAlpha);
}

vec3 environmentRadiance(vec3 direction, float ggxAlpha) {
    vec3 radiance = direction.z > 0.0 ? domeRadiance(direction) : uLightOnMiddleOverUsual * kFloorRadiance;
    for (int i = 0; i < uBoxCount; ++i) {
        if (isTooSmallForRaysToFind(i, ggxAlpha)) continue;
        vec3 normal = normalize(cross(uBoxHalfAcross[i], uBoxHalfUp[i]));
        float distance = dot(uBoxCentre[i] - kSoftboxAim, normal) / dot(direction, normal);
        if (distance <= 0.0) continue;
        vec3 fromBoxCentre = kSoftboxAim + direction * distance - uBoxCentre[i];
        vec2 onBox = vec2(dot(fromBoxCentre, uBoxHalfAcross[i]) / dot(uBoxHalfAcross[i], uBoxHalfAcross[i]),
                          dot(fromBoxCentre, uBoxHalfUp[i]) / dot(uBoxHalfUp[i], uBoxHalfUp[i]));
        float inside = (1.0 - smoothstep(0.96, 1.0, abs(onBox.x))) * (1.0 - smoothstep(0.96, 1.0, abs(onBox.y)));
        float brighterInMiddle =
            uBoxIsAllSpot[i] ? brightnessOfSpot(i, onBox) : 1.25 - 0.45 * dot(onBox, onBox);
        radiance += uBoxRadiance[i] * inside * brighterInMiddle;
    }
    return radiance;
}

vec3 lampSummedOnGrid(int i, vec3 normal, float surfaceGgxAlpha) {
    const int kAcross = 16;
    const float kGgxAlphaAsWideAsTexel = 0.012;
    float ggxAlpha = max(surfaceGgxAlpha, kGgxAlphaAsWideAsTexel);
    float sum = 0.0;
    for (int k = 0; k < kAcross * kAcross; ++k) {
        vec2 cell = (vec2(k % kAcross, k / kAcross) + 0.5) / float(kAcross);
        float turn = 2.0 * PI * cell.y;
        vec2 onBox = uBoxIsRound[i] ? sqrt(cell.x) * vec2(cos(turn), sin(turn)) : cell * 2.0 - 1.0;
        vec3 toLamp = uBoxCentre[i] + uBoxHalfAcross[i] * onBox.x + uBoxHalfUp[i] * onBox.y - kSoftboxAim;
        vec3 direction = normalize(toLamp);
        float cosine = dot(normal, direction);
        if (cosine <= 0.0) continue;
        float halfwayCosine = dot(normal, normalize(normal + direction));
        float ggx = square(ggxAlpha) / (PI * square(square(halfwayCosine) * (square(ggxAlpha) - 1.0) + 1.0));
        sum += (uBoxIsRound[i] ? 1.0 : brightnessOfSpot(i, onBox)) * cosine * 0.25 * ggx;
    }
    vec3 toCentre = uBoxCentre[i] - kSoftboxAim;
    float solidAngle = 4.0 * length(uBoxHalfAcross[i]) * length(uBoxHalfUp[i]) / dot(toCentre, toCentre);
    return uBoxRadiance[i] * (sum * solidAngle / float(kAcross * kAcross));
}

void main() {
    float turn = vTexCoord.x * 2.0 * PI;
    float tilt = vTexCoord.y * PI;
    vec3 normal = vec3(sin(tilt) * cos(turn), sin(tilt) * sin(turn), cos(tilt));
    vec3 side = normalize(cross(abs(normal.z) < 0.9 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0), normal));
    vec3 over = cross(normal, side);
    float ggxAlpha = max(uRoughness * uRoughness, 1e-3);
    vec3 sum = vec3(0.0);
    float weights = 0.0;
    for (int i = 0; i < uRays; ++i) {
        float fraction = (float(i) + 0.5) / float(uRays);
        float around = float(i) * kGoldenAngle;
        float cosine = sqrt((1.0 - fraction) / (1.0 + (ggxAlpha * ggxAlpha - 1.0) * fraction));
        float sine = sqrt(1.0 - cosine * cosine);
        vec3 halfway = side * (cos(around) * sine) + over * (sin(around) * sine) + normal * cosine;
        vec3 direction = 2.0 * dot(normal, halfway) * halfway - normal;
        float weight = dot(normal, direction);
        if (weight <= 0.0) continue;
        sum += environmentRadiance(direction, ggxAlpha) * weight;
        weights += weight;
    }
    for (int i = 0; i < uBoxCount; ++i) {
        if (isTooSmallForRaysToFind(i, ggxAlpha)) sum += float(uRays) * lampSummedOnGrid(i, normal, ggxAlpha);
    }
    fragColor = vec4(sum / weights, 1.0);
}
)";

}
