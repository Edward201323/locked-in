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
uniform sampler2D uSoftboxesOnTable;
out vec4 fragColor;

const int kDomeStage = 0;
const int kSoftboxStage = 1;

vec4 softboxLightAndBlockerHeight(vec3 position, int quarter) {
    vec4 lightAndHeight = vec4(0.0);
    for (int i = quarter; i < kSoftboxPoints; i += kLightQuarters) {
        vec3 toLight = uLightPosition[i].xyz - position;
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
    float radius = penumbraRadius(uSoftboxesOnTable, 3, vTexCoord, uTableHalf);
    if (radius == 0.0) return textureLod(uSoftboxesOnTable, vTexCoord, 0.0).rgb;
    vec3 sum = vec3(0.0);
    for (int i = 0; i < kTaps; ++i) {
        vec2 tap = vTexCoord + pointOnDisc(i, kTaps, radius) / (2.0 * uTableHalf);
        sum += textureLod(uSoftboxesOnTable, tap, 0.0).rgb;
    }
    return sum / float(kTaps);
}

void main() {
    vec3 position = vec3(uTableCentre + (vTexCoord * 2.0 - 1.0) * uTableHalf, uTableTop);
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    if (uStage == kDomeStage) {
        const float kSoftenRadius = 0.022;
        vec3 up = vec3(0.0, 0.0, 1.0);
        fragColor = vec4(collectLight(position, up, kSoftboxPoints, kFirstPointBelow, kSoftenRadius, pixel), 1.0);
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
uniform bool uMeasureLightPastArm;
out vec4 fragColor;

const float kArmShadowSpread = 0.045;
const float kUnderTableEdge = -0.04;
const float kJustOutsideTable = 0.001;
const float kNearTable = 0.6;

vec2 movedOutsideTable(vec2 fromCentre, float outside) {
    vec2 step = vec2(1e-4, 0.0);
    vec2 slope = vec2(distanceOutsideTable(fromCentre + step) - outside, distanceOutsideTable(fromCentre + step.yx) - outside);
    return fromCentre + normalize(slope) * (kJustOutsideTable - outside);
}

vec3 wallLampLight(float fromTable) {
    return vec3(0.98, 0.99, 1.02) * 0.95 * smoothstep(0.35, 3.2, fromTable);
}

void main() {
    vec3 position, normal;
    paperSurface(textureToPaper(vTexCoord), position, normal);
    vec2 fromCentre = position.xy - uTableCentre;
    float outside = distanceOutsideTable(fromCentre);
    if (outside < kUnderTableEdge) {
        fragColor = vec4(vec3(uMeasureLightPastArm ? 1.0 : 0.0), 1.0);
        return;
    }
    if (outside < kJustOutsideTable) {
        fromCentre = movedOutsideTable(fromCentre, outside);
        position.xy = uTableCentre + fromCentre;
    }
    int place = indexIn4x4(ivec2(gl_FragCoord.xy));
    float reach = kArmShadowSpread * sqrt((float(place) + 0.5) / 16.0);
    float pastArm = 0.0;
    float total = 1e-6;
    vec3 tableRadiance = kTableColor * 0.35;
    vec3 light = vec3(0.0);
    for (int i = 0; i < kFirstPointBelow; i += i < kSoftboxPoints ? 1 : 2) {
        bool isDome = i >= kSoftboxPoints;
        float pointsRepresented = isDome ? 2.0 : 1.0;
        vec3 toLight = uLightPosition[i].xyz - (isDome ? vec3(uTableCentre, uTableTop) : position);
        float squaredDistance = dot(toLight, toLight);
        toLight *= inversesqrt(squaredDistance);
        float cosine = dot(normal, toLight);
        if (cosine <= 0.0) continue;
        float reached = 1.0;
        if (outside < kNearTable) reached = unblockedByTable(fromCentre, uTableTop - uPaperHeight, toLight);
        vec3 arriving = uLightPowerAndSolidAngle[i].rgb / squaredDistance;
        vec3 arrived = pointsRepresented * cosine * reached * arriving;
        light += arrived + pointsRepresented * cosine * (1.0 - reached) * tableRadiance * uLightPowerAndSolidAngle[i].w;
        if (uMeasureLightPastArm) {
            float turn = float(i) + kGoldenAngle * float(place);
            pastArm += arrived.g * unblockedInShadowMap(i, position + vec3(cos(turn), sin(turn), 0.0) * reach);
        }
        total += arrived.g;
    }
    light += wallLampLight(length(textureToPaper(vTexCoord)));
    fragColor = vec4(uMeasureLightPastArm ? vec3(pastArm / total) : light, 1.0);
}
)";

const char* const kContactLightFragment = R"(
in vec2 vTexCoord;
uniform int uStage;
uniform sampler2D uReachedAndUnblocked;
uniform sampler2D uBlockerHeights;
uniform vec2 uPatchFromTableCentre;
uniform vec2 uPatchHalf;
layout(location = 0) out vec4 outReachedAndUnblocked;
layout(location = 1) out float outBlockerHeight;

const int kMeasureStage = 0;

float unblockedLight(int i, vec3 toLight, vec2 fromCentre) {
    float squaredDistance = dot(toLight, toLight);
    float light = toLight.z * inversesqrt(squaredDistance) * uLightPowerAndSolidAngle[i].g / squaredDistance;
    return light * unblockedByTable(fromCentre, uTableTop - uPaperHeight, toLight);
}

void measure() {
    const float kSoftenRadius = 0.006;
    vec3 position = vec3(uTableCentre + uPatchFromTableCentre + (vTexCoord * 2.0 - 1.0) * uPatchHalf, uPaperHeight);
    vec2 fromCentre = position.xy - uTableCentre;
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    vec2 fromSoftboxes = vec2(0.0, 1e-6);
    vec2 fromDome = vec2(0.0, 1e-6);
    outBlockerHeight = 0.0;
    for (int i = lightQuarterOf(pixel); i < kSoftboxPoints; i += 4) {
        vec3 toLight = uLightPosition[i].xyz - position;
        float reached = unblockedInShadowMap(i, position);
        float unblocked = unblockedLight(i, toLight, fromCentre);
        fromSoftboxes += vec2(reached, 1.0) * unblocked;
        if (reached < 1.0) outBlockerHeight = max(outBlockerHeight, blockerHeight(i, position));
    }
    int place = indexIn4x4(pixel);
    float reach = kSoftenRadius * sqrt((float(place) + 0.5) / 16.0);
    for (int i = kSoftboxPoints; i < kFirstPointBelow; ++i) {
        float unblocked = unblockedLight(i, uLightPosition[i].xyz - vec3(uTableCentre, uTableTop), fromCentre);
        float turn = float(i) + kGoldenAngle * float(place);
        float reached = unblockedInShadowMap(i, position + vec3(cos(turn), sin(turn), 0.0) * reach);
        fromDome += vec2(reached, 1.0) * unblocked * 0.25;
    }
    outReachedAndUnblocked = vec4(fromSoftboxes, fromDome);
}

void smoothOut() {
    const int kTaps = 16;
    const float kFadeAtPatchEdge = 0.08;
    vec2 pixelSize = 1.0 / vec2(textureSize(uReachedAndUnblocked, 0));
    float spacing = penumbraRadius(uBlockerHeights, 0, vTexCoord, uPatchHalf);
    vec2 spread = max(vec2(spacing) / (2.0 * uPatchHalf), 1.5 * pixelSize);
    vec2 fromSoftboxes = vec2(0.0);
    vec2 fromDome = vec2(0.0);
    for (int i = 0; i < kTaps; ++i) {
        vec2 softboxTap = vTexCoord + pointOnDisc(i, kTaps, 1.0) * spread;
        vec2 domeTap = vTexCoord + (vec2(i & 3, i >> 2) - 1.5) * pixelSize;
        fromSoftboxes += textureLod(uReachedAndUnblocked, softboxTap, 0.0).xy;
        fromDome += textureLod(uReachedAndUnblocked, domeTap, 0.0).zw;
    }
    vec2 all = fromSoftboxes + fromDome;
    vec2 toEdge = 1.0 - abs(vTexCoord * 2.0 - 1.0);
    float inPatch = smoothstep(0.0, kFadeAtPatchEdge, min(toEdge.x, toEdge.y));
    outReachedAndUnblocked = vec4(mix(1.0, all.x / all.y, inPatch));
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

const int kBoxes = 2;
uniform vec3 uBoxCentre[kBoxes];
uniform vec3 uBoxAcross[kBoxes];
uniform vec3 uBoxUp[kBoxes];
uniform vec3 uBoxRadiance[kBoxes];
uniform float uRoughness;

const vec3 kSoftboxAim = vec3(0.08, 0.0, 0.12);

vec3 domeRadiance(vec3 direction) {
    if (direction.z > 0.0) return vec3(0.98, 0.99, 1.00) * (0.17 + 0.17 * direction.z);
    return vec3(0.27, 0.27, 0.275);
}

vec3 environmentRadiance(vec3 direction) {
    vec3 radiance = domeRadiance(direction);
    for (int i = 0; i < kBoxes; ++i) {
        vec3 normal = normalize(cross(uBoxAcross[i], uBoxUp[i]));
        float distance = dot(uBoxCentre[i] - kSoftboxAim, normal) / dot(direction, normal);
        if (distance <= 0.0) continue;
        vec3 fromBoxCentre = kSoftboxAim + direction * distance - uBoxCentre[i];
        vec2 onBox = vec2(dot(fromBoxCentre, uBoxAcross[i]) / dot(uBoxAcross[i], uBoxAcross[i]),
                          dot(fromBoxCentre, uBoxUp[i]) / dot(uBoxUp[i], uBoxUp[i]));
        float inside = (1.0 - smoothstep(0.96, 1.0, abs(onBox.x))) * (1.0 - smoothstep(0.96, 1.0, abs(onBox.y)));
        float brighterInMiddle = 1.25 - 0.45 * dot(onBox, onBox);
        radiance += uBoxRadiance[i] * inside * brighterInMiddle;
    }
    return radiance;
}

void main() {
    float turn = vTexCoord.x * 2.0 * PI;
    float tilt = vTexCoord.y * PI;
    vec3 normal = vec3(sin(tilt) * cos(turn), sin(tilt) * sin(turn), cos(tilt));
    vec3 side = normalize(cross(abs(normal.z) < 0.9 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0), normal));
    vec3 over = cross(normal, side);
    float ggxAlpha = max(uRoughness * uRoughness, 1e-3);
    const int kRays = 1024;
    vec3 sum = vec3(0.0);
    float weights = 0.0;
    for (int i = 0; i < kRays; ++i) {
        float fraction = (float(i) + 0.5) / float(kRays);
        float around = float(i) * kGoldenAngle;
        float cosine = sqrt((1.0 - fraction) / (1.0 + (ggxAlpha * ggxAlpha - 1.0) * fraction));
        float sine = sqrt(1.0 - cosine * cosine);
        vec3 halfway = side * (cos(around) * sine) + over * (sin(around) * sine) + normal * cosine;
        vec3 direction = 2.0 * dot(normal, halfway) * halfway - normal;
        float weight = dot(normal, direction);
        if (weight <= 0.0) continue;
        sum += environmentRadiance(direction) * weight;
        weights += weight;
    }
    fragColor = vec4(sum / weights, 1.0);
}
)";

}
