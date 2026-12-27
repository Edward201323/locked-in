#pragma once

namespace studio {

const char* const kTableVertex = R"(
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
uniform mat4 uModel;
uniform mat4 uViewProjection;
flat out float vSteady;  // As in kArmVertex.
out vec3 cPosition;
out vec3 cNormal;
out vec3 cLight;
out vec3 cOnTable;
out vec2 cNormalOnTable;

void main() {
    vSteady = 1.0;
    cPosition = (uModel * vec4(aPosition, 1.0)).xyz;
    cNormal = mat3(uModel) * aNormal;
    cLight = collectLight(cPosition, cNormal, 0, kLightPoints, 0.0, ivec2(0));
    cOnTable = aPosition;
    cNormalOnTable = aNormal.xy;
    gl_Position = uViewProjection * vec4(cPosition, 1.0);
}
)";

const char* const kTableFragment = R"(
in vec3 cPosition;
in vec3 cNormal;
in vec3 cLight;
in vec3 cOnTable;
in vec2 cNormalOnTable;
uniform sampler2D uTableLight;
uniform sampler2D uReflectionAndHeight;
uniform vec2 uPictureSize;
uniform bool uGrid;
uniform int uPattern;
uniform vec3 uPatternAlong;
uniform float uRoughness;
uniform vec2 uPatternFromTableCentre;
flat in float vSteady;
out vec4 fragColor;

// Taken at the middle of the pixel or, where that is not on the table, of the part of it that the triangle covers.
vec3 vPosition;
vec3 vNormal;
vec3 vLight;
vec3 vOnTable;
vec2 vNormalOnTable;

const float kLinoleumThicknessMetres = 0.0021;

float hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

float blots(vec2 at, float sizeMetres) {
    vec2 p = at / sizeMetres;
    vec2 whole = floor(p);
    vec2 blend = p - whole;
    blend *= blend * (3.0 - 2.0 * blend);
    float value = mix(mix(hash(whole), hash(whole + vec2(1.0, 0.0)), blend.x),
                      mix(hash(whole + vec2(0.0, 1.0)), hash(whole + vec2(1.0, 1.0)), blend.x), blend.y);
    vec2 pixel = max(abs(dFdx(p)), abs(dFdy(p)));
    return (value * 2.0 - 1.0) * (1.0 - smoothstep(0.35, 0.9, max(pixel.x, pixel.y)));
}

vec3 mottledLinoleumColor(vec2 at) {
    float mottled = 0.045 * blots(at, 0.0009) + 0.035 * blots(at + 0.3, 0.0027) + 0.02 * blots(at + 0.7, 0.06);
    return uTableColor * (1.0 + mottled);
}

void addLinoleumSpeck(vec2 at, inout vec3 color) {
    const float kSpeckCellMetres = 0.012;
    vec2 cell = floor(at / kSpeckCellMetres);
    vec2 inCell = at / kSpeckCellMetres - cell;
    float chance = hash(cell);
    float pixel = fwidth(at.x) + fwidth(at.y);
    bool cellHasSpeck = chance > 0.62;
    if (cellHasSpeck) {
        vec2 speck = 0.15 + 0.7 * vec2(hash(cell + 17.0), hash(cell + 31.0));
        float sizeMetres = mix(0.00012, 0.00030, fract(chance * 37.0));
        float shownSizeMetres = max(sizeMetres, 0.9 * pixel);
        float away = length(inCell - speck) * kSpeckCellMetres;
        color += 0.30 * square(sizeMetres / shownSizeMetres) *
                 (1.0 - smoothstep(0.6 * shownSizeMetres, 1.2 * shownSizeMetres, away));
    }
}

float linoleumShine(vec2 at) {
    const mat2 kTurned = mat2(0.8, 0.6, -0.6, 0.8);
    return 1.0 + 0.16 * blots(at + 1.7, 0.038) + 0.10 * blots(at * kTurned, 0.011);
}

vec2 coveredByLine(vec2 toLine, float halfLine, vec2 pixel) {
    vec2 upTo = clamp(toLine + 0.5 * pixel, -halfLine, halfLine);
    vec2 from = clamp(toLine - 0.5 * pixel, -halfLine, halfLine);
    return (upTo - from) / pixel;
}

float printedGrid(vec2 at, float lineMetres) {
    const float kCellMetres = 0.1;
    const float kMarginMetres = 0.012;
    vec2 pixel = 1.3 * vec2(length(vec2(dFdx(at.x), dFdy(at.x))), length(vec2(dFdx(at.y), dFdy(at.y)))) + 1e-7;
    vec2 toLine = abs(fract(at / kCellMetres - 0.5) - 0.5) * kCellMetres;
    vec2 covered = coveredByLine(toLine, 0.5 * lineMetres, pixel);
    float inside = smoothstep(0.0, max(pixel.x, pixel.y), -distanceOutsideTable(vOnTable.xy) - kMarginMetres);
    return max(covered.x, covered.y) * inside * (0.9 + 0.1 * blots(at + 2.3, 0.004));
}

const vec3 kLongFibres = vec3(0.620, 0.480, 0.325);
const vec3 kFibreEnds = vec3(0.450, 0.325, 0.205);

vec3 plywoodLayer(float index, float edgeRunsAlongX, float alongEdge) {
    float endsShown = mod(index, 2.0) < 0.5 ? edgeRunsAlongX : 1.0 - edgeRunsAlongX;
    float longGrain = blots(vec2(alongEdge * 0.08, vPosition.z), 0.0003);
    float endGrain = blots(vec2(alongEdge, vPosition.z), 0.00035);
    float grain = mix(longGrain, endGrain, endsShown);
    float tone = 0.14 * (hash(vec2(index, 3.0)) - 0.5);
    float stains = 0.08 * blots(vec2(alongEdge, 20.0 * vPosition.z), 0.045);
    return mix(kLongFibres, kFibreEnds, endsShown) * (1.0 + 0.10 * grain + tone + stains);
}

vec3 plywoodColor(vec2 at) {
    const float kLayerMetres = 0.00139;
    float alongEdge = at.x + at.y;
    float height = vPosition.z - uPaperHeight + 0.00012 * blots(vec2(alongEdge, vPosition.z * 0.5), 0.02);
    float layer = height / kLayerMetres;
    float pixel = fwidth(layer) + 1e-4;
    float joint = round(layer);
    float fromJoint = layer - joint;
    float softPixel = 1.3 * pixel;
    float halfGlue = 0.075 + 0.5 * pixel;
    float aboveJoint = clamp(fromJoint / softPixel + 0.5, 0.0, 1.0);
    float glue = coveredByLine(vec2(fromJoint), halfGlue, vec2(softPixel)).x;
    float edgeRunsAlongX = square(vNormalOnTable.y) / max(dot(vNormalOnTable, vNormalOnTable), 1e-6);
    vec3 layerBelow = plywoodLayer(joint - 1.0, edgeRunsAlongX, alongEdge);
    vec3 layerAbove = plywoodLayer(joint, edgeRunsAlongX, alongEdge);
    vec3 layers = mix(layerBelow, layerAbove, aboveJoint);
    layers *= 1.0 - 0.45 * glue;
    vec3 average = 0.47 * (kLongFibres + kFibreEnds);
    return mix(layers, average, smoothstep(0.45, 1.1, pixel));
}

vec3 lightOnTop() {
    vec2 at = 0.5 + 0.5 * vOnTable.xy / uTableHalf;
    vec2 pixelSize = 1.0 / vec2(textureSize(uTableLight, 0));
    vec3 light = vec3(0.0);
    for (int i = 0; i < 4; ++i) {
        vec2 in2x2 = (vec2(i & 1, i >> 1) - 0.5) * pixelSize;
        light += 0.25 * textureLod(uTableLight, at + in2x2, 0.0).rgb;
    }
    return light;
}

vec2 offsetOnScreen(int i, float radius) {
    const float kVerticalStretchOfReflection = 1.6;
    float angle = float(i) * kGoldenAngle;
    return vec2(cos(angle) * uPictureSize.y / uPictureSize.x, sin(angle) * kVerticalStretchOfReflection) * radius;
}

float meanReflectedHeight(vec2 screen, float screenHeightsPerMetreOfBlur) {
    const int kTaps = 6;
    const float kSearchRadiusMetres = 0.05;
    float sum = 0.0;
    float hits = 0.0;
    for (int i = 0; i < kTaps; ++i) {
        float radius = sqrt((float(i) + 0.5) / float(kTaps)) * kSearchRadiusMetres * screenHeightsPerMetreOfBlur;
        vec2 tap = screen + offsetOnScreen(i, radius);
        float height = textureLod(uReflectionAndHeight, tap, 0.0).a;
        if (height > kNoArmHeight) {
            sum += height;
            hits += 1.0;
        }
    }
    return hits > 0.0 ? sum / hits : kNoArmHeight;
}

vec3 withArmReflection(vec3 reflected) {
    const int kTaps = 10;
    const float kScreenHeightsPerMetreOfBlurAtOneMetre = 0.55;
    const float kNearestMetres = 0.05;
    float wider = square(uRoughness / 0.27);
    float blurRadiusPerHeight = 0.20 * wider;
    const float kLeastBlurRadiusMetres = 0.0015;
    float mostBlurRadiusMetres = 0.05 * wider;
    vec2 screen = gl_FragCoord.xy / uPictureSize;
    float distanceAhead = max(dot(vPosition - uEye, uForward), kNearestMetres);
    float screenHeightsPerMetreOfBlur = kScreenHeightsPerMetreOfBlurAtOneMetre / distanceAhead;
    float height = meanReflectedHeight(screen, screenHeightsPerMetreOfBlur);
    if (height == kNoArmHeight) return reflected;
    float blurRadiusMetres = clamp(height * blurRadiusPerHeight, kLeastBlurRadiusMetres, mostBlurRadiusMetres);
    float blurRadius = blurRadiusMetres * screenHeightsPerMetreOfBlur;
    vec2 size = vec2(textureSize(uReflectionAndHeight, 0));
    vec4 colorAndCover = vec4(0.0);
    for (int i = 0; i < kTaps; ++i) {
        float radius = sqrt((float(i) + 0.5) / float(kTaps)) * blurRadius;
        vec2 tap = screen + offsetOnScreen(i, radius);
        vec2 betweenFourPixels = round(tap * size) / size;
        vec4 heights = textureGather(uReflectionAndHeight, betweenFourPixels, 3);
        float cover = dot(vec4(greaterThan(heights, vec4(kNoArmHeight))), vec4(0.25));
        colorAndCover += vec4(textureLod(uReflectionAndHeight, betweenFourPixels, 0.0).rgb, cover);
    }
    colorAndCover /= float(kTaps);
    return reflected * (1.0 - colorAndCover.a) + colorAndCover.rgb;
}

void takeValues() {
    const float kOnTableMetres = 1e-5;
    bool middleIsOnTable = distanceOutsideTable(cOnTable.xy) < kOnTableMetres && cPosition.z < uTableTop + kOnTableMetres &&
                           cPosition.z > uTableTop - uTableThickness - kOnTableMetres;
    vPosition = middleIsOnTable ? cPosition : interpolateAtCentroid(cPosition);
    vNormal = middleIsOnTable ? cNormal : interpolateAtCentroid(cNormal);
    vLight = middleIsOnTable ? cLight : interpolateAtCentroid(cLight);
    vOnTable = middleIsOnTable ? cOnTable : interpolateAtCentroid(cOnTable);
    vNormalOnTable = middleIsOnTable ? cNormalOnTable : interpolateAtCentroid(cNormalOnTable);
}

vec3 withGrid(vec3 color, vec2 at) {
    bool isDark = dot(uTableColor, vec3(0.2126, 0.7152, 0.0722)) < 0.2;
    if (isDark) return mix(color, vec3(0.46, 0.47, 0.47), 0.42 * printedGrid(at, 0.0007));
    return mix(color, vec3(0.05), 0.85 * printedGrid(at, 0.0010));  // Stronger, as the grain of wood has lines too.
}

vec3 colorOfBoard() {
    vec3 place = inAxesOfPattern(vOnTable, uPatternAlong);
    float pixelMetres = length(fwidth(place.xy));
    if (uPattern == kOak) return oakColor(uTableColor, place, pixelMetres);
    if (uPattern == kWoodGrain) return woodColor(uTableColor, place, pixelMetres);
    return uTableColor;
}

void main() {
    takeValues();
    vec3 normal = normalize(vNormal);
    vec3 toEye = normalize(uEye - vPosition);
    bool isTop = normal.z > 0.99;
    vec3 light = mix(vLight, lightOnTop(), smoothstep(0.99, 0.9999, normal.z));
    vec3 reflected = environmentReflection(reflect(-toEye, normal), uRoughness);
    if (isTop) reflected = withArmReflection(reflected);
    vec2 at = vOnTable.xy + uPatternFromTableCentre;
    vec3 matte;
    float shiny;
    if (uPattern != kLinoleum) {
        matte = colorOfBoard();
        shiny = 1.0;
        if (uGrid && isTop) matte = withGrid(matte, at);
    } else if (uTableTop - vPosition.z < kLinoleumThicknessMetres) {
        matte = mottledLinoleumColor(at);
        shiny = linoleumShine(at);
        addLinoleumSpeck(at, matte);
        if (uGrid && isTop) matte = withGrid(matte, at);
    } else {
        matte = plywoodColor(at);
        shiny = 0.5;
    }
    vec3 shine = shiny * fresnel(vec3(0.04), max(dot(normal, toEye), 0.0), uRoughness);
    vec3 color = matte * (1.0 - shine) * light / PI + shine * reflected;
    fragColor = vec4(color, vSteady);
}
)";

}
