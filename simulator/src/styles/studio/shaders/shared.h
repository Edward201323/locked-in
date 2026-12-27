#pragma once

namespace studio {

const char* const kVersion = "#version 410 core\n";

const char* const kCommon = R"(
const float PI = 3.14159265;
const float kGoldenAngle = 2.39996323;

uniform vec3 uTableColor;
uniform float uTableTop;
uniform float uTableThickness;  // Of its top, if it is open below. A slab reaches down to the paper.
uniform float uPaperHeight;
uniform vec2 uPaperCentre;
uniform vec2 uTableCentre;
uniform vec2 uTableHalf;
uniform vec2 uTableAcross;
uniform float uPaperFlatRadiusMetres;
const float kTableToleranceMetres = 0.001;
const float kNoArmHeight = 0.0;

float square(float x) {
    return x * x;
}

bool isTableOpenBelow() {
    return uTableTop - uTableThickness > uPaperHeight + 0.01;
}

vec2 alongTable(vec2 way) {
    return vec2(dot(way, uTableAcross), dot(way, vec2(-uTableAcross.y, uTableAcross.x)));
}

vec2 fromTableToRoom(vec2 way) {
    return way.x * uTableAcross + way.y * vec2(-uTableAcross.y, uTableAcross.x);
}

vec2 onTableFromCentre(vec2 inRoom) {
    return alongTable(inRoom - uTableCentre);
}

float distanceOutsideTable(vec2 fromCentre) {
    vec2 q = abs(fromCentre) - uTableHalf + kTableCornerRadiusMetres;
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - kTableCornerRadiusMetres;
}

vec2 pointOnDisc(int i, int count, float radius) {
    float fromCentre = radius * sqrt((float(i) + 0.5) / float(count));
    float angle = kGoldenAngle * float(i);
    return fromCentre * vec2(cos(angle), sin(angle));
}

const int kLightQuarters = 4;

int lightQuarterOf(ivec2 pixel) {
    return (pixel.x & 1) + 2 * (pixel.y & 1);
}

int indexIn4x4(ivec2 pixel) {
    return (pixel.x & 3) + 4 * (pixel.y & 3);
}

const float kPaperFineRadiusMetres = 0.35;

vec2 paperToTexture(vec2 unrolled) {
    return 0.5 + 0.5 * unrolled / (kPaperFineRadiusMetres + abs(unrolled));
}

vec2 textureToPaper(vec2 at) {
    vec2 u = at * 2.0 - 1.0;
    return u * kPaperFineRadiusMetres / max(1.0 - abs(u), 0.02);
}

void paperSurface(vec2 unrolled, out vec3 position, out vec3 normal) {
    float alongPaper = length(unrolled);
    vec2 outward = alongPaper > 1e-5 ? unrolled / alongPaper : vec2(1.0, 0.0);
    float angle = clamp((alongPaper - uPaperFlatRadiusMetres) / kPaperCurveRadiusMetres, 0.0, 0.5 * PI);
    float radius = min(alongPaper, uPaperFlatRadiusMetres) + kPaperCurveRadiusMetres * sin(angle);
    float aboveCurve = max(alongPaper - uPaperFlatRadiusMetres - kPaperCurveRadiusMetres * 0.5 * PI, 0.0);
    float height = kPaperCurveRadiusMetres * (1.0 - cos(angle)) + aboveCurve;
    position = vec3(uPaperCentre + outward * radius, uPaperHeight + height);
    normal = vec3(-outward * sin(angle), cos(angle));
}
)";

const char* const kFullScreenVertex = R"(
out vec2 vTexCoord;

void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vTexCoord = corner * 0.5 + 0.5;
    gl_Position = vec4(corner, 1.0, 1.0);
}
)";

const char* const kNothingFragment = R"(
void main() {}
)";

const char* const kLights = R"(
layout(std140) uniform Lights {
    mat4 uToTile[kLightPoints];
    vec4 uLightPosition[kLightPoints];  // And in w half the angle that each point stands for.
    vec4 uLightPowerAndSolidAngle[kLightPoints];
};
)";

const char* const kLightFromBelow = R"(
uniform sampler2D uTableLight;
uniform sampler2D uPaperLight;

vec3 lightFromBelow(vec3 from, vec3 direction, float coneWidthPerMetre) {
    float toPaper = (from.z - uPaperHeight) / -direction.z;
    vec2 onPaper = from.xy + direction.xy * toPaper - uPaperCentre;
    vec3 paper = kPaperColor / PI * textureLod(uPaperLight, paperToTexture(onPaper), 5.0).rgb;
    float toTable = (from.z - uTableTop) / -direction.z;
    if (toTable < -kTableToleranceMetres) return paper;
    vec2 onTable = onTableFromCentre(from.xy + direction.xy * toTable);
    float spread = coneWidthPerMetre * max(toTable, 0.0);
    float level = log2(max(spread * float(textureSize(uTableLight, 0).x) / (2.0 * uTableHalf.x), 2.0));
    vec3 table = uTableColor / PI * textureLod(uTableLight, 0.5 + 0.5 * onTable / uTableHalf, level).rgb;
    return mix(table, paper, smoothstep(-0.5 * spread - 1e-4, 0.5 * spread + 1e-4, distanceOutsideTable(onTable)));
}
)";

const char* const kMeetingWithPaper = R"(
float distanceToPaper(vec3 at) {
    float wallRadius = uPaperFlatRadiusMetres + kPaperCurveRadiusMetres;
    float radius = length(at.xy);
    vec2 intoCurve = max(vec2(radius - uPaperFlatRadiusMetres, kPaperCurveRadiusMetres - at.z), 0.0);
    if (min(intoCurve.x, intoCurve.y) > 0.0) return kPaperCurveRadiusMetres - length(intoCurve);
    return min(wallRadius - radius, at.z);
}

vec2 unrolledMeetingWithCurveOrWall(vec3 from, vec3 ray) {
    float alongRay = 0.0;
    vec3 at = from;
    for (int i = 0; i < 48; ++i) {
        at = from + ray * alongRay;
        float distance = distanceToPaper(at);
        alongRay += max(distance, 0.0);
        if (distance < 0.002) break;
    }
    vec2 outward = normalize(at.xy);
    float angle = atan(max(length(at.xy) - uPaperFlatRadiusMetres, 0.0), max(kPaperCurveRadiusMetres - at.z, 0.0));
    float aboveCurve = max(at.z - kPaperCurveRadiusMetres, 0.0);
    return outward * (uPaperFlatRadiusMetres + kPaperCurveRadiusMetres * angle + aboveCurve);
}

vec2 unrolledMeetingWithPaper(vec3 from, vec3 ray) {
    float toFloor = ray.z < 0.0 ? -from.z / ray.z : 1e6;
    vec2 onFloor = from.xy + ray.xy * toFloor;
    if (length(onFloor) < uPaperFlatRadiusMetres) return onFloor;
    return unrolledMeetingWithCurveOrWall(from, ray);
}
)";

const char* const kObjectsOnPaper = R"(
uniform bool uAnyObjectsOnPaper;
uniform sampler2D uUnblockedOnPatch;
uniform vec2 uPatchFromPaperCentre;
uniform vec2 uPatchHalf;

vec3 unblockedByObjects(vec2 onPaper) {
    if (!uAnyObjectsOnPaper) return vec3(1.0);
    vec2 onPatch = (onPaper - uPatchFromPaperCentre) / uPatchHalf;
    bool isInPatch = max(abs(onPatch.x), abs(onPatch.y)) < 1.0;
    return isInPatch ? textureLod(uUnblockedOnPatch, 0.5 + 0.5 * onPatch, 0.0).rgb : vec3(1.0);
}

vec3 unblockedByObjectsWhereRayMeetsPaper(vec3 from, vec3 directionDown) {
    vec2 meeting = from.xy + directionDown.xy * (from.z - uPaperHeight) / -directionDown.z;
    return unblockedByObjects(meeting - uPaperCentre);
}
)";

const char* const kCollectLight = R"(
uniform sampler2DShadow uSoftboxShadows;
uniform sampler2DShadow uDomeShadows;

const float kBelowConeWidthPerMetre = 0.3;
const vec3 kBlockerRadiance = vec3(0.120, 0.116, 0.108);

uniform vec3 uOriginOfDomeDirections;
uniform vec3 uLightOnMiddle;  // 1 in the light that the brightness of the blockers, the table and the floor is for.

vec2 onSoftboxTiles(int i, vec2 inTile) {
    return (vec2(i % kSoftboxTilesX, i / kSoftboxTilesX) + inTile) / vec2(kSoftboxTilesX, kSoftboxTilesY);
}

vec2 onDomeTiles(int i, vec2 inTile) {
    return (vec2(i % kDomeTilesX, i / kDomeTilesX) + inTile) / vec2(kDomeTilesX, kDomeTilesY);
}

// How much of a strip that is 2 * soft wide a bar covers.
float coveredByBar(float fromMiddle, float halfBar, float soft) {
    return clamp((min(fromMiddle + soft, halfBar) - max(fromMiddle - soft, -halfBar)) / (2.0 * soft), 0.0, 1.0);
}

// A point of light stands for a patch of it. Seen from below the table's top, that patch is a spot on the top, longer the
// lower the light, and the top covers a share of it. So the shadow of one point runs into that of the next.
float unblockedByTopAbove(vec2 fromCentre, float depthBelowTop, vec3 toLight, float halfAngle) {
    const float kSharpestMetres = 0.003;
    float z = max(toLight.z, 1e-3);
    vec2 way = alongTable(toLight.xy) / z;
    float depthBelowBottom = depthBelowTop - uTableThickness;
    if (depthBelowBottom <= 0.0) return 1.0;
    vec2 middle = fromCentre + way * (depthBelowTop - 0.5 * uTableThickness);
    vec2 halfTop = uTableHalf + 0.5 * uTableThickness * abs(way);
    vec2 soft = kSharpestMetres + 1.5 * halfAngle * depthBelowBottom / z * sqrt(1.0 + way * way);
    return 1.0 - coveredByBar(middle.x, halfTop.x, soft.x) * coveredByBar(middle.y, halfTop.y, soft.y);
}

float unblockedByTable(vec2 fromCentre, float depthBelowTop, vec3 toLight, float halfAngle) {
    if (isTableOpenBelow()) return unblockedByTopAbove(fromCentre, depthBelowTop, toLight, halfAngle);
    const int kSteps = 4;
    const float kSoftMetres = 0.003;
    vec2 acrossTopLayer = alongTable(toLight.xy) / max(toLight.z, 1e-3) * depthBelowTop;
    float nearest = 1.0;
    for (int i = 0; i <= kSteps; ++i) {
        nearest = min(nearest, distanceOutsideTable(fromCentre + acrossTopLayer * float(i) / float(kSteps)));
    }
    return smoothstep(-kSoftMetres, kSoftMetres, nearest);
}

float unblockedInShadowMap(int i, vec3 from) {
    vec4 projected = uToTile[i] * vec4(from, 1.0);
    vec2 inTile = projected.xy / projected.w;
    if (any(lessThan(inTile, vec2(0.0))) || any(greaterThan(inTile, vec2(1.0)))) return 1.0;
    float depth = min(projected.z / projected.w, 1.0);
    if (i < kSoftboxPoints) return texture(uSoftboxShadows, vec3(onSoftboxTiles(i, inTile), depth));
    return texture(uDomeShadows, vec3(onDomeTiles(i - kSoftboxPoints, inTile), depth));
}

vec3 lightArriving(int i, vec3 position, vec3 toLight, float squaredDistance) {
    if (i < kFirstPointBelow) return uLightPowerAndSolidAngle[i].rgb / squaredDistance;
    return lightFromBelow(position, toLight, kBelowConeWidthPerMetre) * uLightPowerAndSolidAngle[i].w;
}

vec3 collectLight(vec3 position, vec3 normal, int first, int last, float softenRadiusMetres, ivec2 pixel) {
    vec3 light = vec3(0.0);
    for (int i = first; i < last; ++i) {
        vec3 toLight = uLightPosition[i].xyz - position;
        float squaredDistance = dot(toLight, toLight);
        toLight *= inversesqrt(squaredDistance);
        float cosine = dot(normal, toLight);
        if (cosine <= 0.0) continue;
        vec3 arriving = lightArriving(i, position, toLight, squaredDistance);
        float unblocked = 0.0;
        if (softenRadiusMetres > 0.0) {
            float spin = float(i) + kGoldenAngle * float(indexIn4x4(pixel));
            for (int k = 0; k < 2; ++k) {
                float turn = spin + PI * float(k);
                float radius = softenRadiusMetres * sqrt((float(k) + 0.5) / 2.0);
                unblocked += 0.5 * unblockedInShadowMap(i, position + vec3(cos(turn), sin(turn), 0.0) * radius);
            }
        } else {
            unblocked = unblockedInShadowMap(i, position);
        }
        light += cosine * mix(uLightOnMiddle * kBlockerRadiance * uLightPowerAndSolidAngle[i].w, arriving, unblocked);
    }
    return light;
}
)";

const char* const kBlockers = R"(
uniform sampler2D uSoftboxDepths;
uniform float uShadowEdgeSpacingPerHeight;

float blockerHeight(int i, vec3 from) {
    mat4 rows = transpose(uToTile[i]);
    vec4 depthRow = rows[2];
    vec4 distanceRow = rows[3];
    vec4 projected = uToTile[i] * vec4(from, 1.0);
    vec2 inTile = projected.xy / projected.w;
    float depthOfBlocker = textureLod(uSoftboxDepths, onSoftboxTiles(i, inTile), 0.0).r;
    bool isBlocked = depthOfBlocker < min(projected.z / projected.w, 1.0);
    if (!isBlocked) return 0.0;
    float depthAtInfinity = dot(depthRow.xyz, distanceRow.xyz);
    float depthPerInverseDistance = depthRow.w - depthAtInfinity * distanceRow.w;
    float distanceLightToBlocker = depthPerInverseDistance / (depthOfBlocker - depthAtInfinity);
    float distanceLightToHere = projected.w;
    float blockerShareOfWayToLight = 1.0 - distanceLightToBlocker / distanceLightToHere;
    float heightOfLight = uLightPosition[i].z - from.z;
    return blockerShareOfWayToLight * heightOfLight;
}

float radiusMergingShadowEdges(sampler2D blockerHeights, int heightChannel, vec2 at, vec2 areaHalf) {
    const int kTaps = 8;
    const float kSearchRadiusMetres = 0.018;
    float sum = 0.0;
    float hits = 0.0;
    for (int i = 0; i < kTaps; ++i) {
        vec2 tap = at + pointOnDisc(i, kTaps, kSearchRadiusMetres) / (2.0 * areaHalf);
        float height = textureLod(blockerHeights, tap, 0.0)[heightChannel];
        if (height > 0.0) {
            sum += height;
            hits += 1.0;
        }
    }
    return hits > 0.0 ? uShadowEdgeSpacingPerHeight * sum / hits : 0.0;
}
)";

const char* const kEnvironmentReflection = R"(
uniform sampler2D uEnvironment;

vec3 environmentReflection(vec3 direction, float roughness) {
    vec2 at = vec2(atan(direction.y, direction.x) / (2.0 * PI), acos(clamp(direction.z, -1.0, 1.0)) / PI);
    return textureLod(uEnvironment, at, roughness * float(kEnvironmentLevels - 1)).rgb;
}
)";

const char* const kCamera = R"(
uniform vec3 uEye;
uniform vec3 uForward;

vec3 fresnel(vec3 reflectanceHeadOn, float cosine, float roughness) {
    vec3 reflectanceGrazing = max(vec3(1.0 - roughness), reflectanceHeadOn);
    return reflectanceHeadOn + (reflectanceGrazing - reflectanceHeadOn) * pow(1.0 - cosine, 5.0);
}
)";

}
