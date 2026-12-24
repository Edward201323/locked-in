#pragma once

namespace studio {

const char* const kVersion = "#version 410 core\n";

// What the scene is made of, for every program.
const char* const kCommon = R"(
const float PI = 3.14159265;

const vec3 kPaperColor = vec3(0.385, 0.385, 0.394);
const vec3 kTableColor = vec3(0.115, 0.118, 0.122);

uniform float uTableTop;
uniform float uPaperHeight;
uniform vec2 uTableCentre;
uniform vec2 uTableHalf;
const float kTableCorner = 0.03;

float square(float x) { return x * x; }

// How far a point is outside the table's outline, seen from above. Negative inside.
float outsideTable(vec2 fromCentre) {
    vec2 q = abs(fromCentre) - uTableHalf + kTableCorner;
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - kTableCorner;
}

// The paper: flat around the table, then a wide curve up into a wall, the same all the way round. Its light is kept in
// one texture that has the table in the middle and shrinks everything further out, along x and y separately so that the
// table's edges stay straight in it.
const float kPaperFlat = 0.9;
const float kPaperCurve = 2.8;
const float kPaperFine = 0.35;

vec2 paperToTexture(vec2 unrolled) {
    return 0.5 + 0.5 * unrolled / (kPaperFine + abs(unrolled));
}

vec2 textureToPaper(vec2 at) {
    vec2 u = at * 2.0 - 1.0;
    return u * kPaperFine / max(1.0 - abs(u), 0.02);
}

void paperSurface(vec2 unrolled, out vec3 position, out vec3 normal) {
    float along = length(unrolled);
    vec2 outward = along > 1e-5 ? unrolled / along : vec2(1.0, 0.0);
    float angle = clamp((along - kPaperFlat) / kPaperCurve, 0.0, 0.5 * PI);
    float radius = min(along, kPaperFlat) + kPaperCurve * sin(angle);
    float height = kPaperCurve * (1.0 - cos(angle)) + max(along - kPaperFlat - kPaperCurve * 0.5 * PI, 0.0);
    position = vec3(uTableCentre + outward * radius, uPaperHeight + height);
    normal = vec3(-outward * sin(angle), cos(angle));
}
)";

const char* const kFullScreenVertex = R"(
out vec2 vAt;

void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vAt = corner * 0.5 + 0.5;
    gl_Position = vec4(corner, 1.0, 1.0);
}
)";

// Every light point has its own small shadow map, a tile of one of two big textures. The first are on the
// softboxes, then come those for the light coming down from the room, then those for what comes up from the table and paper.
const char* const kLights = R"(
const int kSoftboxPoints = 48;
const int kBelowFrom = 144;
const int kLightPoints = 176;

layout(std140) uniform Lights {
    mat4 uToTile[kLightPoints];
    vec4 uLightPosition[kLightPoints];
    vec4 uLightPower[kLightPoints];
};
)";

const char* const kShadowVertex = R"(
layout(location = 0) in vec3 aPosition;
uniform mat4 uModel;
uniform int uFirst;
uniform ivec2 uTiles;

void main() {
    vec4 inTile = uToTile[uFirst + gl_InstanceID] * (uModel * vec4(aPosition, 1.0));
    vec2 tile = vec2(gl_InstanceID % uTiles.x, gl_InstanceID / uTiles.x);
    gl_Position = vec4((tile * inTile.w + inTile.xy) / vec2(uTiles) * 2.0 - inTile.w, inTile.z * 2.0 - inTile.w, inTile.w);
}
)";

const char* const kNothingFragment = R"(
void main() {}
)";

// What comes up along `direction`: light the table or the paper sends back, taken from their own light textures.
// `widens` is how much wider the cone one looks along gets with every metre.
const char* const kBelow = R"(
uniform sampler2D uTableLight;
uniform sampler2D uPaperLight;

vec3 fromBelow(vec3 from, vec3 direction, float widens) {
    float toPaper = (from.z - uPaperHeight) / -direction.z;
    vec2 onPaper = from.xy + direction.xy * toPaper - uTableCentre;
    vec3 paper = kPaperColor / PI * textureLod(uPaperLight, paperToTexture(onPaper), 5.0).rgb;
    float toTable = (from.z - uTableTop) / -direction.z;
    if (toTable < -0.001) return paper;
    vec2 onTable = from.xy + direction.xy * toTable - uTableCentre;
    float spread = widens * max(toTable, 0.0);
    float level = log2(max(spread * float(textureSize(uTableLight, 0).x) / (2.0 * uTableHalf.x), 2.0));
    vec3 table = kTableColor / PI * textureLod(uTableLight, 0.5 + 0.5 * onTable / uTableHalf, level).rgb;
    return mix(table, paper, smoothstep(-0.5 * spread - 1e-4, 0.5 * spread + 1e-4, outsideTable(onTable)));
}
)";

// The part of the light that objects standing on the paper let through to a point on it: see kContactFragment.
const char* const kContact = R"(
uniform bool uAnyContact;  // whether anything stands there
uniform sampler2D uContact;
uniform vec2 uPatchCentre;  // from the table's centre
uniform vec2 uPatchHalf;

float pastObjects(vec2 onPaper) {
    if (!uAnyContact) return 1.0;
    vec2 onPatch = (onPaper - uPatchCentre) / uPatchHalf;
    return max(abs(onPatch.x), abs(onPatch.y)) < 1.0 ? textureLod(uContact, 0.5 + 0.5 * onPatch, 0.0).r : 1.0;
}

// The same for the point of the paper one comes to from `from` along `direction`, which leads down.
float pastObjects(vec3 from, vec3 direction) {
    return pastObjects(from.xy + direction.xy * (from.z - uPaperHeight) / -direction.z - uTableCentre);
}
)";

// What a piece of metal shows of the things around it. Each of them stands in as the box around it, in one colour and with
// the light of the ground in front of it, which is enough for a blurred reflection.
const char* const kNeighbours = R"(
const int kMostNeighbours = 32;
uniform int uNeighbours, uSelf;  // how many, and which of them is being drawn
uniform mat4 uNeighbourPlace[kMostNeighbours];  // from the scene to the middle of its box
uniform vec4 uNeighbourHalf[kMostNeighbours];  // half the box's size; w: 1 for the table, of which only the edge counts here
uniform vec3 uNeighbourColor[kMostNeighbours];
uniform vec2 uNeighbourFoot[kMostNeighbours];  // the ground in front of it, on the side of the main light, from the table's centre

// What one sees of them from `from` along `direction`, in a cone that gets wider by `widens` with every metre. a is how
// much of the cone they fill.
vec4 neighboursSeen(vec3 from, vec3 direction, float widens, vec3 towardKey) {
    float ground = 1e6;
    if (direction.z < 0.0) {
        ground = (from.z - uTableTop) / -direction.z;
        if (ground < 0.0 || outsideTable(from.xy + direction.xy * ground - uTableCentre) > 0.0) ground = (from.z - uPaperHeight) / -direction.z;
    }
    vec4 all = vec4(0.0);
    float nearest = 1e6;
    for (int i = 0; i < uNeighbours; ++i) {
        if (i == uSelf) continue;
        vec3 start = (uNeighbourPlace[i] * vec4(from, 1.0)).xyz, along = mat3(uNeighbourPlace[i]) * direction, halfSize = uNeighbourHalf[i].xyz;
        // Back and forth between the line and the box, which ends where they are nearest to each other.
        float t = max(dot(-start, along), 0.0), wide = widens * t + 0.0004;
        vec3 core = max(halfSize - wide, 0.25 * halfSize), inBox = vec3(0.0);
        for (int k = 0; k < 8; ++k) {
            inBox = clamp(start + along * t, -core, core);
            t = max(dot(inBox - start, along), 0.0);
        }
        float covered = 1.0 - smoothstep(0.0, 2.0 * wide, distance(start + along * t, inBox));
        if (covered <= 0.0) continue;
        // Where the line comes in, if it does.
        vec3 slope = 1.0 / (abs(along) + 1e-6) * sign(along + 1e-9);
        vec3 enter = min((-halfSize - start) * slope, (halfSize - start) * slope), leave = max((-halfSize - start) * slope, (halfSize - start) * slope);
        float first = max(enter.x, max(enter.y, enter.z));
        if (first < min(leave.x, min(leave.y, leave.z))) t = max(first, 0.0);
        vec3 side = (start + along * t) / halfSize;
        side = normalize(pow(abs(side), vec3(12.0)) * sign(side) + 1e-6) * mat3(uNeighbourPlace[i]);
        covered *= smoothstep(-wide, wide, ground - t + 0.001);
        if (uNeighbourHalf[i].w > 0.5) covered *= from.z < uTableTop ? 1.0 - smoothstep(0.3, 0.7, abs(side.z)) : 0.0;
        // The light there: a side turned away from the main light gets a sixth of what the ground in front of it does.
        vec2 foot = uNeighbourFoot[i];
        vec3 light = outsideTable(foot) > 0.0 ? textureLod(uPaperLight, paperToTexture(foot), 5.0).rgb
                                              : textureLod(uTableLight, 0.5 + 0.5 * foot / uTableHalf, 3.0).rgb;
        light *= 0.16 + 0.84 * max(dot(side, towardKey), 0.0) / towardKey.z;
        vec3 color = uNeighbourColor[i] * light / PI;
        all.rgb = t < nearest ? mix(all.rgb, color, covered / max(covered + all.a * (1.0 - covered), 1e-4))
                              : mix(color, all.rgb, all.a / max(all.a + covered * (1.0 - all.a), 1e-4));
        all.a += covered * (1.0 - all.a);
        if (covered > 0.5) nearest = min(nearest, t);
    }
    return all;
}
)";

const char* const kGather = R"(
uniform sampler2DShadow uSoftboxShadows;
uniform sampler2DShadow uDomeShadows;

const float kBelowWidens = 0.3;

// The light a white part of the arm sends towards its neighbours. Whatever hides a piece of the studio is lit too.
const vec3 kArmGlow = vec3(0.120, 0.116, 0.108);

// How much of the light from `toLight` passes the table, for a point next to it that is `below` its top by so much. The
// table is in none of the shadow maps.
float pastTable(vec2 fromCentre, float below, vec3 toLight) {
    const int kSteps = 4;
    vec2 slope = toLight.xy / max(toLight.z, 1e-3) * below;
    float nearest = 1.0;
    for (int i = 0; i <= kSteps; ++i) nearest = min(nearest, outsideTable(fromCentre + slope * float(i) / float(kSteps)));
    return smoothstep(-0.003, 0.003, nearest);
}

float seen(int i, vec3 from) {
    vec4 inTile = uToTile[i] * vec4(from, 1.0);
    vec2 at = inTile.xy / inTile.w;
    if (any(lessThan(at, vec2(0.0))) || any(greaterThan(at, vec2(1.0)))) return 1.0;
    float depth = min(inTile.z / inTile.w, 1.0);
    if (i < kSoftboxPoints) return texture(uSoftboxShadows, vec3((vec2(i % 8, i / 8) + at) / vec2(8.0, 6.0), depth));
    int tile = i - kSoftboxPoints;
    return texture(uDomeShadows, vec3((vec2(tile % 16, tile / 16) + at) / vec2(16.0, 8.0), depth));
}

// The light a matte surface at a point collects from every `step`th of the light points [first, last).
// `soften` spreads what the shadow maps say over this distance, differently for each of 4 x 4 neighbouring pixels.
vec3 collect(vec3 position, vec3 normal, int first, int last, int step, float soften, ivec2 pixel) {
    vec3 light = vec3(0.0);
    for (int i = first; i < last; i += step) {
        vec3 toLight = uLightPosition[i].xyz - position;
        float distance2 = dot(toLight, toLight);
        toLight *= inversesqrt(distance2);
        float facing = dot(normal, toLight);
        if (facing <= 0.0) continue;
        float solidAngle = uLightPower[i].w;
        vec3 arriving = i < kBelowFrom ? uLightPower[i].rgb / distance2 : fromBelow(position, toLight, kBelowWidens) * solidAngle;
        float reached = 0.0;
        if (soften > 0.0) {
            ivec2 cell = pixel & 3;
            float spin = float(i) + 2.39996323 * float(cell.x + 4 * cell.y);
            for (int k = 0; k < 2; ++k) {
                float turn = spin + PI * float(k), reach = soften * sqrt((float(k) + 0.5) / 2.0);
                reached += 0.5 * seen(i, position + vec3(cos(turn), sin(turn), 0.0) * reach);
            }
        } else {
            reached = seen(i, position);
        }
        light += facing * mix(kArmGlow * solidAngle, arriving, reached);
    }
    return light;
}
)";

const char* const kInTheWay = R"(
uniform sampler2D uSoftboxDepths;

// How far apart the edges are that neighbouring points of a softbox draw, as a part of the height of what casts them.
uniform float uApart;

// How high above `from` the thing is that is in the way of a softbox point, or 0.
float heightInTheWay(int i, vec3 from) {
    mat4 rows = transpose(uToTile[i]);
    vec4 inTile = uToTile[i] * vec4(from, 1.0);
    vec2 at = inTile.xy / inTile.w;
    float depth = textureLod(uSoftboxDepths, (vec2(i % 8, i / 8) + at) / vec2(8.0, 6.0), 0.0).r;
    if (depth >= min(inTile.z / inTile.w, 1.0)) return 0.0;
    float scale = dot(rows[2].xyz, rows[3].xyz), shift = rows[2].w - scale * rows[3].w;
    float distance = shift / (depth - scale);
    return (1.0 - distance / inTile.w) * (uLightPosition[i].z - from.z);
}
)";

// The light on the table's top, in three stages, each in a texture of its own: what comes from the dome, what comes
// from the softboxes, and both together with the softboxes' shadows made smooth.
const char* const kTableLightFragment = R"(
in vec2 vAt;
uniform int uStage;
uniform sampler2D uDomeOnTable;
uniform sampler2D uSoftboxesOnTable;
out vec4 fragColor;

// The points of a softbox are apart, so each draws its own edge of a shadow. Spread over the distance between those
// edges, which grows with the height of what throws the shadow, they become the one soft edge a softbox gives.
vec3 smoothSoftboxes() {
    const int kLook = 8, kTaps = 12;
    const float kLookAround = 0.018;
    float height = 0.0, hits = 0.0;
    for (int i = 0; i < kLook; ++i) {
        float reach = kLookAround * sqrt((float(i) + 0.5) / float(kLook)), turn = 2.39996323 * float(i);
        float h = textureLod(uSoftboxesOnTable, vAt + reach * vec2(cos(turn), sin(turn)) / (2.0 * uTableHalf), 0.0).a;
        if (h > 0.0) height += h, hits += 1.0;
    }
    if (hits == 0.0) return textureLod(uSoftboxesOnTable, vAt, 0.0).rgb;
    float spread = uApart * height / hits;
    vec3 sum = vec3(0.0);
    for (int i = 0; i < kTaps; ++i) {
        float reach = spread * sqrt((float(i) + 0.5) / float(kTaps)), turn = 2.39996323 * float(i);
        sum += textureLod(uSoftboxesOnTable, vAt + reach * vec2(cos(turn), sin(turn)) / (2.0 * uTableHalf), 0.0).rgb;
    }
    return sum / float(kTaps);
}

void main() {
    vec3 position = vec3(uTableCentre + (vAt * 2.0 - 1.0) * uTableHalf, uTableTop), up = vec3(0.0, 0.0, 1.0);
    ivec2 here = ivec2(gl_FragCoord.xy);
    if (uStage == 0) {
        fragColor = vec4(collect(position, up, kSoftboxPoints, kBelowFrom, 1, 0.022, here), 1.0);
    } else if (uStage == 1) {
        // The points are shared out over 2 x 2 pixels, as on the arm.
        int share = (here.x & 1) + 2 * (here.y & 1);
        fragColor = vec4(0.0);
        for (int i = share; i < kSoftboxPoints; i += 4) {
            vec3 toLight = uLightPosition[i].xyz - position;
            float distance2 = dot(toLight, toLight), reached = seen(i, position);
            fragColor.rgb += 4.0 * reached * toLight.z * inversesqrt(distance2) * uLightPower[i].rgb / distance2;
            if (reached < 1.0) fragColor.a = max(fragColor.a, heightInTheWay(i, position));
        }
    } else {
        fragColor = vec4(smoothSoftboxes(), 1.0);
        // The average of 4 x 4 pixels, so of all the ways the dome's shadows were spread.
        vec2 pixel = 1.0 / vec2(textureSize(uDomeOnTable, 0));
        for (int i = 0; i < 4; ++i) {
            fragColor.rgb += 0.25 * textureLod(uDomeOnTable, vAt + (vec2(i & 1, i >> 1) * 2.0 - 1.0) * pixel, 0.0).rgb;
        }
    }
}
)";

// The light on the paper with nothing on the table, which holds for as long as the table stays where it is; or, with uArm
// set, how much of that light the arm lets through.
const char* const kPaperLightFragment = R"(
in vec2 vAt;
uniform bool uArm;
out vec4 fragColor;

const float kArmShadowSpread = 0.045;

void main() {
    vec3 position, normal;
    paperSurface(textureToPaper(vAt), position, normal);
    vec2 fromCentre = position.xy - uTableCentre;
    float outside = outsideTable(fromCentre);
    // Under the table there is no light, but the paper right next to it is read from between these points and those
    // outside, so near the edge they get the light of the edge.
    if (outside < -0.04) {
        fragColor = vec4(vec3(uArm ? 1.0 : 0.0), 1.0);
        return;
    }
    if (outside < 0.001) {
        vec2 step = vec2(1e-4, 0.0);
        vec2 outward = vec2(outsideTable(fromCentre + step) - outside, outsideTable(fromCentre + step.yx) - outside);
        fromCentre += normalize(outward) * (0.001 - outside);
        position.xy = uTableCentre + fromCentre;
    }
    bool nearTable = outside < 0.6;
    // The arm stands far from the paper, so its shadow there has no edges at all. Each of 4 x 4 pixels looks past the
    // arm from another place around it, to be read as their average.
    ivec2 cell = ivec2(gl_FragCoord.xy) & 3;
    int place = cell.x + 4 * cell.y;
    float reach = kArmShadowSpread * sqrt((float(place) + 0.5) / 16.0);
    float past = 0.0, all = 1e-6;
    vec3 tableGlow = kTableColor * 0.35;
    vec3 light = vec3(0.0);
    // Every other point of the dome does for the paper, which only gets its softest shadows.
    for (int i = 0; i < kBelowFrom; i += i < kSoftboxPoints ? 1 : 2) {
        vec3 toLight = uLightPosition[i].xyz - position;
        float distance2 = dot(toLight, toLight), share = 1.0;
        if (i >= kSoftboxPoints) {
            share = 2.0;
            // The dome is the room itself, equally far from everywhere.
            toLight = uLightPosition[i].xyz - vec3(uTableCentre, uTableTop);
            distance2 = dot(toLight, toLight);
        }
        toLight *= inversesqrt(distance2);
        float facing = dot(normal, toLight);
        if (facing <= 0.0) continue;
        float reached = 1.0;
        if (nearTable) reached = pastTable(fromCentre, uTableTop - uPaperHeight, toLight);
        vec3 arriving = uLightPower[i].rgb / distance2;
        float turn = float(i) + 2.39996323 * float(place);
        vec3 arrived = share * facing * reached * arriving;
        light += arrived + share * facing * (1.0 - reached) * tableGlow * uLightPower[i].w;
        if (uArm) past += arrived.g * seen(i, position + vec3(cos(turn), sin(turn), 0.0) * reach);
        all += arrived.g;
    }
    // The wall has lamps of its own, as in any studio, or it would go dark towards the top.
    light += vec3(0.98, 0.99, 1.02) * 0.95 * smoothstep(0.35, 3.2, length(textureToPaper(vAt)));
    fragColor = vec4(uArm ? vec3(past / all) : light, 1.0);
}
)";

// What stands on the paper needs a shadow that starts sharp at its foot, or it seems to float. This is the part of the
// light that such objects let through, on a patch of paper around them, from shadow maps with nothing else in them.
// First light by light, shared out over neighbouring pixels as on the table, then made smooth.
const char* const kContactFragment = R"(
in vec2 vAt;
uniform int uStage;
uniform sampler2D uPassed;
uniform sampler2D uHeight;
uniform vec2 uPatchCentre;  // from the table's centre
uniform vec2 uPatchHalf;
layout(location = 0) out vec4 outPassed;  // from the softboxes: what gets there, and what would; then from the dome
layout(location = 1) out float outHeight;

void main() {
    if (uStage == 0) {
        vec3 position = vec3(uTableCentre + uPatchCentre + (vAt * 2.0 - 1.0) * uPatchHalf, uPaperHeight);
        vec2 fromCentre = position.xy - uTableCentre;
        ivec2 cell = ivec2(gl_FragCoord.xy) & 3;
        int share = (cell.x & 1) + 2 * (cell.y & 1);
        outPassed = vec4(0.0, 1e-6, 0.0, 1e-6);
        outHeight = 0.0;
        for (int i = share; i < kSoftboxPoints; i += 4) {
            vec3 toLight = uLightPosition[i].xyz - position;
            float distance2 = dot(toLight, toLight), reached = seen(i, position);
            float arriving = toLight.z * inversesqrt(distance2) * uLightPower[i].g / distance2;
            arriving *= pastTable(fromCentre, uTableTop - uPaperHeight, toLight);
            outPassed.xy += vec2(reached, 1.0) * arriving;
            if (reached < 1.0) outHeight = max(outHeight, heightInTheWay(i, position));
        }
        for (int i = kSoftboxPoints; i < kBelowFrom; ++i) {
            vec3 toLight = uLightPosition[i].xyz - vec3(uTableCentre, uTableTop);
            float distance2 = dot(toLight, toLight);
            float arriving = toLight.z * inversesqrt(distance2) * uLightPower[i].g / distance2;
            arriving *= pastTable(fromCentre, uTableTop - uPaperHeight, toLight);
            float turn = float(i) + 2.39996323 * float(cell.x + 4 * cell.y), reach = 0.006 * sqrt((float(cell.x + 4 * cell.y) + 0.5) / 16.0);
            outPassed.zw += vec2(seen(i, position + vec3(cos(turn), sin(turn), 0.0) * reach), 1.0) * arriving * 0.25;
        }
        return;
    }
    const int kLook = 8, kTaps = 16;
    const float kLookAround = 0.018;
    float height = 0.0, hits = 0.0;
    for (int i = 0; i < kLook; ++i) {
        float reach = kLookAround * sqrt((float(i) + 0.5) / float(kLook)), turn = 2.39996323 * float(i);
        float h = textureLod(uHeight, vAt + reach * vec2(cos(turn), sin(turn)) / (2.0 * uPatchHalf), 0.0).r;
        if (h > 0.0) height += h, hits += 1.0;
    }
    vec2 pixel = 1.0 / vec2(textureSize(uPassed, 0)), fromSoftboxes = vec2(0.0), fromDome = vec2(0.0);
    vec2 spread = max(vec2(hits > 0.0 ? uApart * height / hits : 0.0) / (2.0 * uPatchHalf), 1.5 * pixel);
    for (int i = 0; i < kTaps; ++i) {
        float reach = sqrt((float(i) + 0.5) / float(kTaps)), turn = 2.39996323 * float(i);
        fromSoftboxes += textureLod(uPassed, vAt + reach * vec2(cos(turn), sin(turn)) * spread, 0.0).xy;
        fromDome += textureLod(uPassed, vAt + (vec2(i & 3, i >> 2) - 1.5) * pixel, 0.0).zw;
    }
    vec2 both = fromSoftboxes + fromDome;
    vec2 toEdge = 1.0 - abs(vAt * 2.0 - 1.0);
    outPassed = vec4(mix(1.0, both.x / both.y, smoothstep(0.0, 0.08, min(toEdge.x, toEdge.y))));
    outHeight = 0.0;
}
)";

// Reflections: what a surface of some roughness would see of the studio if the arm were not there, by direction.
const char* const kStudio = R"(
uniform sampler2D uStudio;
const float kStudioLevels = 6.0;

vec3 studioSeen(vec3 direction, float roughness) {
    vec2 at = vec2(atan(direction.y, direction.x) / (2.0 * PI), acos(clamp(direction.z, -1.0, 1.0)) / PI);
    return textureLod(uStudio, at, roughness * (kStudioLevels - 1.0)).rgb;
}
)";

const char* const kStudioFragment = R"(
in vec2 vAt;
out vec4 fragColor;

const int kBoxes = 2;
uniform vec3 uBoxCentre[kBoxes];
uniform vec3 uBoxAcross[kBoxes];
uniform vec3 uBoxUp[kBoxes];
uniform vec3 uBoxRadiance[kBoxes];
uniform float uRoughness;

const vec3 kFrom = vec3(0.08, 0.0, 0.12);

vec3 studio(vec3 direction) {
    vec3 seen = direction.z > 0.0 ? vec3(0.98, 0.99, 1.00) * (0.17 + 0.17 * direction.z) : vec3(0.27, 0.27, 0.275);
    for (int i = 0; i < kBoxes; ++i) {
        vec3 normal = normalize(cross(uBoxAcross[i], uBoxUp[i]));
        float along = dot(uBoxCentre[i] - kFrom, normal) / dot(direction, normal);
        if (along <= 0.0) continue;
        vec3 at = kFrom + direction * along - uBoxCentre[i];
        vec2 spot = vec2(dot(at, uBoxAcross[i]) / dot(uBoxAcross[i], uBoxAcross[i]),
                         dot(at, uBoxUp[i]) / dot(uBoxUp[i], uBoxUp[i]));
        // The cloth of a softbox is brightest in the middle, in front of the lamp.
        float inside = (1.0 - smoothstep(0.96, 1.0, abs(spot.x))) * (1.0 - smoothstep(0.96, 1.0, abs(spot.y)));
        seen += uBoxRadiance[i] * inside * (1.25 - 0.45 * dot(spot, spot));
    }
    return seen;
}

void main() {
    float turn = vAt.x * 2.0 * PI, tilt = vAt.y * PI;
    vec3 normal = vec3(sin(tilt) * cos(turn), sin(tilt) * sin(turn), cos(tilt));
    vec3 side = normalize(cross(abs(normal.z) < 0.9 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0), normal));
    vec3 over = cross(normal, side);
    float alpha = max(uRoughness * uRoughness, 1e-3);
    const int kRays = 1024;
    vec3 sum = vec3(0.0);
    float weights = 0.0;
    for (int i = 0; i < kRays; ++i) {
        float part = (float(i) + 0.5) / float(kRays), around = float(i) * 2.39996323;
        float cosine = sqrt((1.0 - part) / (1.0 + (alpha * alpha - 1.0) * part)), sine = sqrt(1.0 - cosine * cosine);
        vec3 halfway = side * (cos(around) * sine) + over * (sin(around) * sine) + normal * cosine;
        vec3 direction = 2.0 * dot(normal, halfway) * halfway - normal;
        float weight = dot(normal, direction);
        if (weight <= 0.0) continue;
        sum += studio(direction) * weight;
        weights += weight;
    }
    fragColor = vec4(sum / weights, 1.0);
}
)";

// For openness.h: the depth of a part along one direction, then for each corner whether it sees that direction. The
// corners are drawn as points, each into its own pixel.
const char* const kOpennessDepthVertex = R"(
layout(location = 0) in vec3 aPosition;
uniform mat4 uView;

void main() {
    gl_Position = uView * vec4(aPosition, 1.0);
}
)";

const char* const kOpennessGatherVertex = R"(
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
uniform mat4 uView;
uniform vec3 uToward;
uniform float uRadius;
uniform ivec2 uCells;
uniform sampler2D uDepth;
out vec2 vSeen;

void main() {
    const float kOffset = 0.0005;
    vec3 at = (uView * vec4(aPosition + aNormal * kOffset, 1.0)).xyz * 0.5 + 0.5;
    float facing = max(dot(aNormal, uToward), 0.0);
    bool reached = at.z <= textureLod(uDepth, at.xy, 0.0).r + 0.5 * kOffset / uRadius;
    vSeen = vec2(reached ? facing : 0.0, facing);
    vec2 cell = vec2(gl_VertexID % uCells.x, gl_VertexID / uCells.x) + 0.5;
    gl_Position = vec4(cell / vec2(uCells) * 2.0 - 1.0, 0.0, 1.0);
    gl_PointSize = 1.0;
}
)";

const char* const kOpennessGatherFragment = R"(
in vec2 vSeen;
out vec2 fragColor;

void main() {
    fragColor = vSeen;
}
)";

// First pass over the arm: where it is on the screen, which way it faces, and what it is made of.
const char* const kArmVertex = R"(
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aTag;  // on a screw's head: where, from -1 to 1, and a 1
layout(location = 3) in float aOpen;  // see openness.h
uniform mat4 uModel;
uniform mat4 uViewProjection;
out vec3 vPosition;
out vec3 vNormal;
out vec3 vLocal;
out vec3 vTag;
out float vOpen;

void main() {
    vec4 world = uModel * vec4(aPosition, 1.0);
    vPosition = world.xyz;
    vNormal = mat3(uModel) * aNormal;
    vLocal = aPosition;
    vTag = aTag;
    vOpen = aOpen;
    gl_Position = uViewProjection * world;
}
)";

const char* const kArmShapeFragment = R"(
in vec3 vPosition;
in vec3 vNormal;
in float vOpen;
uniform vec3 uEye;
uniform vec3 uColor;
uniform float uMetallic;
uniform bool uFacets;
layout(location = 0) out vec4 outNormal;  // a: how much room there is around the point
layout(location = 1) out vec4 outColor;

void main() {
    // Under the table nothing is seen, and what stands lower than the table does not show in it.
    if (vPosition.z < uTableTop - 0.001 && (uFacets || outsideTable(vPosition.xy - uTableCentre) < -0.001)) discard;
    vec3 facet = normalize(cross(dFdx(vPosition), dFdy(vPosition)));
    if (dot(facet, uEye - vPosition) < 0.0) facet = -facet;
    vec3 normal = uFacets ? facet : normalize(vNormal);
    if (dot(normal, facet) < 0.0) normal = -normal;
    outNormal = vec4(normal * 0.5 + 0.5, smoothstep(0.75, 0.98, vOpen));
    outColor = vec4(uColor, uMetallic);
}
)";

// Second pass: the light on each visible point of the arm. Each pixel looks at every fourth light point, and the four
// pixels of a 2 x 2 square share them out, so that their average has them all. rgb is what a matte surface collects;
// a is how much of the light that a highlight mirrors towards the eye really gets there.
// With uFinished set, as for the reflection in the table, it is turned into the colour one sees, and a is the height
// above the table.
const char* const kArmLightFragment = R"(
in vec2 vAt;
uniform sampler2D uShapeNormal;
uniform sampler2D uShapeColor;
uniform sampler2D uShapeDepth;
uniform mat4 uUnproject;
uniform vec3 uEye;
uniform bool uFinished;
out vec4 fragColor;

// The shadow maps draw a simplified arm that can stand out of the real one by this much.
const float kShadowOffset = 0.0025;
// All its plastics and metals are about this rough; for how much of a highlight is hidden that is near enough.
const float kRoughness = 0.42;
// Through a narrow gap in the arm every softbox point would draw a dot of its own on what is behind. Looking around by
// this much runs the dots together, as the light of a real softbox does. Not in small holes: there one would look out of
// the hole, into the light.
const float kLookBeside = 0.0025;

vec4 lightOn(vec3 position, vec3 normal, float open, vec3 toEye, int share) {
    vec3 from = position + normal * kShadowOffset;
    vec3 across = normalize(abs(normal.z) < 0.9 ? vec3(-normal.y, normal.x, 0.0) : vec3(0.0, -normal.z, normal.y));
    vec3 along = cross(normal, across);
    float alpha2 = square(square(kRoughness));
    vec3 light = vec3(0.0);
    float mirrored = 0.0, mirroredAll = 1e-6;
    for (int i = share; i < kLightPoints; i += 4) {
        vec3 toLight = uLightPosition[i].xyz - position;
        float distance2 = dot(toLight, toLight);
        toLight *= inversesqrt(distance2);
        float facing = dot(normal, toLight);
        if (facing <= 0.0) continue;
        float solidAngle = uLightPower[i].w;
        vec3 arriving = i < kBelowFrom ? uLightPower[i].rgb / distance2 : fromBelow(position, toLight, kBelowWidens) * solidAngle;
        float reached = 0.0;
        if (i < kSoftboxPoints) {
            float turn = 2.39996323 * float(i);
            vec3 one = kLookBeside * open * (across * cos(turn) + along * sin(turn));
            vec3 other = kLookBeside * open * (along * cos(turn) - across * sin(turn));
            reached = 0.25 * (seen(i, from + one) + seen(i, from - one) + seen(i, from + other) + seen(i, from - other));
        } else {
            reached = seen(i, from);
        }
        if (position.z < uTableTop - 0.001) {  // beside the table, on the paper
            if (i < kBelowFrom) reached *= pastTable(position.xy - uTableCentre, uTableTop - position.z, toLight);
            else arriving *= pastObjects(position, toLight);
        }
        light += facing * mix(kArmGlow * solidAngle, arriving, reached);
        if (i >= kBelowFrom) continue;  // hardly anything mirrors those
        float nh = dot(normal, normalize(toLight + toEye));
        float highlight = facing * arriving.g / square(nh * nh * (alpha2 - 1.0) + 1.0);
        mirrored += highlight * reached;
        mirroredAll += highlight;
    }
    return vec4(light * 4.0, mirrored / mirroredAll);
}

void main() {
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    float depth = texelFetch(uShapeDepth, pixel, 0).r;
    if (depth == 1.0) {
        fragColor = vec4(0.0);
        return;
    }
    vec4 world = uUnproject * vec4(vec3(vAt, depth) * 2.0 - 1.0, 1.0);
    vec3 position = world.xyz / world.w, toEye = normalize(uEye - position);
    vec4 shape = texelFetch(uShapeNormal, pixel, 0);
    vec3 normal = normalize(shape.xyz * 2.0 - 1.0);
    int share = (pixel.x & 1) + 2 * (pixel.y & 1);
    vec4 light = lightOn(position, normal, shape.a, toEye, share);
    if (uFinished) {
        vec4 own = texelFetch(uShapeColor, pixel, 0);  // a: how much of a metal it is
        vec3 color = own.rgb * (1.0 - own.a) * light.rgb / PI;
        color += mix(vec3(0.05), own.rgb, own.a) * studioSeen(reflect(-toEye, normal), kRoughness) * light.a;
        light = vec4(color, max(position.z - uTableTop, 0.0) + 0.001);
    }
    fragColor = light;
}
)";

const char* const kCamera = R"(
uniform vec3 uEye;
uniform vec3 uForward;
uniform float uFocus;

// Every surface writes its depth's blur next to its colour: the radius of the circle a point becomes on the sensor, as
// a part of the picture's height. Positive behind the plane of focus.
const float kAperture = 0.0085;

float blurAt(vec3 position) {
    float depth = max(dot(position - uEye, uForward), 0.02);
    return clamp(kAperture * (1.0 - uFocus / depth), -0.012, 0.012);
}

vec3 fresnel(vec3 mirror, float facing, float roughness) {
    return mirror + (max(vec3(1.0 - roughness), mirror) - mirror) * pow(1.0 - facing, 5.0);
}
)";

const char* const kArmFragment = R"(
in vec3 vPosition;
in vec3 vNormal;
in vec3 vLocal;
in vec3 vTag;
in float vOpen;
uniform vec3 uColor;
uniform float uRoughness;
uniform sampler2D uShapeNormal;
uniform sampler2D uShapeDepth;
uniform sampler2D uArmLight;
uniform vec2 uDepthRange;
uniform mat4 uModel;
uniform vec3 uPrintedAlong;  // the way the part was printed, in its own frame, or zero
uniform vec3 uTowardKey;
uniform bool uObject;  // not a part of the arm: only its own colour, roughness and metallic value count
uniform float uMetallic;
out vec4 fragColor;

float distanceOf(float depth) {
    return uDepthRange.x * uDepthRange.y / (uDepthRange.y - depth * (uDepthRange.y - uDepthRange.x));
}

// The light on this point: the average of the 2 x 2 pixels that share the light points, leaving out those that show some
// other surface. On the arm's edges that can be all four; then all neighbours count, the ones most like it the most.
vec4 lightHere(vec3 normal) {
    ivec2 here = ivec2(gl_FragCoord.xy), last = textureSize(uShapeDepth, 0) - 1;
    float distance = distanceOf(gl_FragCoord.z);
    vec4 sum = vec4(0.0), rough = vec4(0.0);
    float weights = 0.0, roughWeights = 1e-9;
    for (int i = 0; i < 9; ++i) {
        const ivec2 kOrder[9] = ivec2[9](ivec2(0, 0), ivec2(1, 0), ivec2(0, 1), ivec2(1, 1), ivec2(-1, 0), ivec2(0, -1),
                                         ivec2(-1, -1), ivec2(1, -1), ivec2(-1, 1));
        if (i == 4 && weights > 0.0) break;
        ivec2 at = clamp(here + kOrder[i], ivec2(0), last);
        float depth = texelFetch(uShapeDepth, at, 0).r;
        if (depth == 1.0) continue;
        float fit = dot(texelFetch(uShapeNormal, at, 0).xyz * 2.0 - 1.0, normal) - abs(distanceOf(depth) - distance) * 60.0;
        vec4 light = texelFetch(uArmLight, at, 0);
        float roughWeight = exp(6.0 * max(fit, -2.0));
        rough += light * roughWeight;
        roughWeights += roughWeight;
        float weight = smoothstep(0.80, 0.95, fit);
        sum += light * weight;
        weights += weight;
    }
    return weights > 0.0 ? sum / weights : rough / roughWeights;
}

// The servo's model is one piece, but its horns, their middle screws and the pins of its plugs are metal.
uniform bool uServo;

bool servoMetal() {
    vec3 p = vLocal * 1000.0;
    bool horn = length(p.xy - vec2(12.4, 0.0)) < 10.15 && abs(p.z) > 15.95;
    bool pin = abs(p.x + 1.6) < 1.1 && p.z < -15.95;
    return horn || pin;
}

// The rest of the servo: a black plastic case in three pieces with a groove between them, and on top a dark label with
// a red edge.
void servoCase(inout vec3 matte, inout float roughness) {
    vec3 p = vLocal * 1000.0;
    float pixel = max(fwidth(p.x), max(fwidth(p.y), fwidth(p.z)));
    float groove = min(abs(p.z - 10.6), abs(p.z + 10.2));
    if (abs(p.z) < 14.0) matte *= 1.0 - 0.85 * (1.0 - smoothstep(0.12, 0.22 + pixel, groove)) * min(0.4 / max(pixel, 0.4), 1.0);
    vec2 label = abs(p.xy - vec2(-9.6, 0.0)) - vec2(11.2, 6.2);
    float inside = -max(label.x, label.y);
    if (p.z > 16.9 && inside > 0.0) {
        roughness = 0.30;
        matte = mix(matte, vec3(0.42, 0.018, 0.016), 1.0 - smoothstep(0.7, 0.7 + pixel, inside));
    }
}

const float kDeepest = 0.10;

float hash(float n) {
    return fract(sin(n * 12.9898) * 43758.5453);
}

float smoothNoise(float x) {
    float whole = floor(x), part = x - whole;
    return mix(hash(whole), hash(whole + 1.0), part * part * (3.0 - 2.0 * part)) * 2.0 - 1.0;
}

// The printer's traces: rows of plastic, one for each layer on the sides and one for each stroke of the nozzle on flat
// tops. x is the slope across the rows, y how much lighter or darker this row came out. Both fade as a row gets
// narrower than a pixel.
vec2 printTraces(vec3 along, float row) {
    float rows = dot(vLocal, along) / row;
    float width = fwidth(rows);
    float slope = sin(2.0 * PI * rows) * (1.0 - smoothstep(0.25, 0.7, width));
    float shade = 0.0;
    for (int i = 0; i < 3; ++i) {
        float size = float[3](1.0, 5.0, 23.0)[i];
        shade += smoothNoise(rows / size + 7.0 * float(i)) * (1.0 - smoothstep(0.3, 0.9, width / size));
    }
    return vec2(slope, shade);
}

void main() {
    vec3 normal = normalize(vNormal), toEye = normalize(uEye - vPosition);
    if (!gl_FrontFacing) normal = -normal;
    vec4 light = lightHere(normal);
    float printGloss = 0.0;
    if (uPrintedAlong != vec3(0.0)) {
        vec3 facet = normalize(cross(dFdx(vLocal), dFdy(vLocal)));
        bool flatTop = abs(dot(facet, uPrintedAlong)) > 0.95;
        vec3 along = flatTop ? normalize(uPrintedAlong.yzx + uPrintedAlong.zxy) : uPrintedAlong;
        vec2 traces = printTraces(along, flatTop ? 0.00042 : 0.0002);
        vec3 across = mat3(uModel) * along;
        across -= normal * dot(across, normal);
        vec3 before = normal;
        normal = normalize(normal + across * traces.x * 0.16);
        // Light along a surface makes much of its unevenness, light straight onto it nothing.
        float grazing = 1.0 - abs(dot(before, uTowardKey));
        light.rgb *= 1.0 + (0.008 + 0.030 * grazing) * traces.y + 1.1 * dot(normal - before, uTowardKey);
        // The face that lay on the printer's bed is smoother than the sides.
        printGloss = flatTop ? -0.08 : 0.06 * traces.y;
    }
    float facing = max(dot(normal, toEye), 0.0), roughness = clamp(uRoughness + printGloss, 0.3, 0.7);
    vec3 matte = uColor, mirror = vec3(uServo ? 0.028 : 0.04);  // the servos' moulded grain swallows part of it
    bool screw = vTag.z > 0.5;
    if (screw || (uServo && servoMetal())) {
        matte = vec3(0.0);
        mirror = screw ? vec3(0.90, 0.88, 0.85) : vec3(0.62, 0.61, 0.59);
        roughness = screw ? 0.42 : 0.34;
    } else if (uServo) {
        servoCase(matte, roughness);
    } else if (uObject) {
        matte = uColor * (1.0 - uMetallic);
        mirror = mix(vec3(0.04), uColor, uMetallic);
        roughness = clamp(uRoughness, 0.1, 1.0);
    }
    if (screw) {
        // One sees into a screw's hole along the line that light comes in by, which the coarse shadow maps miss.
        light.a = 1.0;
        vec2 arms = abs(vTag.xy);
        if (min(arms.x, arms.y) < 0.15 && max(arms.x, arms.y) < 0.62) mirror *= 0.10;
    }
    // Into the bottom of holes and narrow gaps next to no light finds its way.
    float open = smoothstep(0.02, 0.42, vOpen);
    light.rgb *= mix(kDeepest, 1.0, open);
    light.a *= open;
    vec3 shine = fresnel(mirror, facing, roughness);
    vec3 color = matte * (1.0 - shine) * light.rgb / PI;
    vec3 toward = reflect(-toEye, normal);
    // What the arm hides of the studio is not black: it is the arm, as bright as the light on it here.
    vec3 around = mix(0.5 * light.rgb / PI, studioSeen(toward, roughness), light.a);
    if (uObject && uMetallic > 0.0) {
        // A screw is too small to show more than that, but a whole piece of metal gets its look from what lies around
        // it: the dark table near its foot, and the light paper past the table's edge.
        float blur = 2.0 * square(roughness);
        vec3 down = normalize(vec3(toward.xy, min(toward.z, -0.03 - 0.3 * blur)));
        vec3 below = fromBelow(vPosition, down, blur);
        float past = pastObjects(vPosition, down);
        // Darker than in any shadow: something stands there, on the table or the paper, and one sees that instead.
        below = mix(0.5 * light.rgb / PI, below * past, smoothstep(0.018, 0.045, below.g) * smoothstep(0.12, 0.40, past));
        around = mix(around, below, smoothstep(-blur, blur, -toward.z) * uMetallic);
        vec4 neighbours = neighboursSeen(vPosition, toward, 0.5 * blur, uTowardKey);
        around = mix(around, neighbours.rgb, neighbours.a * uMetallic);
    }
    color += shine * around;
    fragColor = vec4(color, blurAt(vPosition));
}
)";

const char* const kTableVertex = R"(
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
uniform mat4 uModel;
uniform mat4 uViewProjection;
uniform vec3 uEye;
out vec3 vPosition;
out vec3 vNormal;
out vec3 vLight;

void main() {
    vPosition = (uModel * vec4(aPosition, 1.0)).xyz;
    vNormal = aNormal;
    vLight = collect(vPosition, aNormal, 0, kLightPoints, 1, 0.0, ivec2(0));
    gl_Position = uViewProjection * vec4(vPosition, 1.0);
}
)";

const char* const kTableFragment = R"(
in vec3 vPosition;
in vec3 vNormal;
in vec3 vLight;
uniform sampler2D uTableTopLight;
uniform sampler2D uReflection;
uniform vec2 uPicture;
uniform bool uGrid;
out vec4 fragColor;

const float kRoughness = 0.27;

float hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

// Soft random blots of a size, from -1 to 1, that fade away before they get smaller than a pixel.
float blots(vec2 at, float size) {
    vec2 p = at / size, whole = floor(p), part = p - whole;
    part *= part * (3.0 - 2.0 * part);
    float value = mix(mix(hash(whole), hash(whole + vec2(1.0, 0.0)), part.x),
                      mix(hash(whole + vec2(0.0, 1.0)), hash(whole + vec2(1.0, 1.0)), part.x), part.y);
    vec2 pixel = max(abs(dFdx(p)), abs(dFdy(p)));
    return (value * 2.0 - 1.0) * (1.0 - smoothstep(0.35, 0.9, max(pixel.x, pixel.y)));
}

// The slab is a desk top: a sheet of dark grey linoleum glued onto birch plywood, whose layers show at the edge.
const float kSheet = 0.0021;
const vec3 kInkColor = vec3(0.46, 0.47, 0.47);
const float kInkOpacity = 0.42;

void linoleum(vec2 at, out vec3 matte, out float shiny) {
    float mottled = 0.045 * blots(at, 0.0009) + 0.035 * blots(at + 0.3, 0.0027) + 0.02 * blots(at + 0.7, 0.06);
    matte = kTableColor * (1.0 + mottled);
    // Used, but wiped: hands dull or polish it in places, and a little dust has settled since.
    shiny = 1.0 + 0.16 * blots(at + 1.7, 0.038) + 0.10 * blots(at * mat2(0.8, 0.6, -0.6, 0.8), 0.011);
    vec2 cell = floor(at / 0.012), inCell = at / 0.012 - cell;
    float chance = hash(cell), across = fwidth(at.x) + fwidth(at.y);
    if (chance > 0.62) {
        vec2 speck = 0.15 + 0.7 * vec2(hash(cell + 17.0), hash(cell + 31.0));
        float size = mix(0.00012, 0.00030, fract(chance * 37.0));
        // Smaller than a pixel it stays as wide as one and gets fainter instead.
        float shown = max(size, 0.5 * across), away = length(inCell - speck) * 0.012;
        matte += 0.30 * square(size / shown) * (1.0 - smoothstep(0.6 * shown, 1.2 * shown, away));
    }
}

// A grid printed on the sheet, as on a cutting mat: a line every 10 cm, counted from the origin of the arm's base. It is
// ink, so it only changes the colour, and shadows, shine and reflections fall over it as over the rest.
float printedGrid(vec2 at) {
    const float kCell = 0.1, kLine = 0.0007, kMargin = 0.012;
    // How much of the pixel the line covers. A pixel wider than the line gets a fainter one, never a broken one.
    vec2 pixel = 1.3 * vec2(length(vec2(dFdx(at.x), dFdy(at.x))), length(vec2(dFdx(at.y), dFdy(at.y)))) + 1e-7;
    vec2 away = abs(fract(at / kCell - 0.5) - 0.5) * kCell;
    vec2 covered = (clamp(away + 0.5 * pixel, -0.5 * kLine, 0.5 * kLine) - clamp(away - 0.5 * pixel, -0.5 * kLine, 0.5 * kLine)) / pixel;
    float inside = smoothstep(0.0, max(pixel.x, pixel.y), -outsideTable(at - uTableCentre) - kMargin);
    return max(covered.x, covered.y) * inside * (0.9 + 0.1 * blots(at + 2.3, 0.004));
}

void plywood(vec3 normal, out vec3 matte) {
    const float kLayer = 0.00139;
    bool alongX = abs(normal.y) > abs(normal.x);
    float along = alongX ? vPosition.x : vPosition.y;
    float height = vPosition.z - uPaperHeight + 0.00012 * blots(vec2(along, vPosition.z * 0.5), 0.02);
    float layer = height / kLayer, which = floor(layer), inLayer = layer - which, pixel = fwidth(layer);
    // Every second layer is turned, so one sees its fibres from their ends, which look darker.
    bool ends = (mod(which, 2.0) < 0.5) == alongX;
    vec3 fibres = vec3(0.620, 0.480, 0.325), cut = vec3(0.450, 0.325, 0.205);
    float grain = ends ? blots(vec2(along, vPosition.z), 0.00035) : blots(vec2(along * 0.08, vPosition.z), 0.0003);
    vec3 own = (ends ? cut : fibres) * (1.0 + 0.10 * grain + 0.14 * (hash(vec2(which, 3.0)) - 0.5) + 0.08 * blots(vec2(along, which), 0.045));
    float glue = 1.0 - smoothstep(0.05, 0.10 + pixel, min(inLayer, 1.0 - inLayer));
    own *= 1.0 - 0.45 * glue;
    // Too far away to tell the layers apart, there is only their average.
    matte = mix(own, 0.47 * (fibres + cut), smoothstep(0.45, 1.1, pixel));
}

void main() {
    vec3 normal = normalize(vNormal), toEye = normalize(uEye - vPosition);
    vec2 at = 0.5 + 0.5 * (vPosition.xy - uTableCentre) / uTableHalf;
    // Four taps, so that wherever this falls between pixels all four shares of the light points count the same.
    vec2 pixel = 1.0 / vec2(textureSize(uTableTopLight, 0));
    vec3 onTop = vec3(0.0);
    for (int i = 0; i < 4; ++i) onTop += 0.25 * textureLod(uTableTopLight, at + (vec2(i & 1, i >> 1) - 0.5) * pixel, 0.0).rgb;
    vec3 light = mix(vLight, onTop, smoothstep(0.99, 0.9999, normal.z));
    vec3 reflected = studioSeen(reflect(-toEye, normal), kRoughness);
    if (normal.z > 0.99) {
        // The arm in the table: the higher the part that is reflected, the more the finish blurs it.
        vec2 screen = gl_FragCoord.xy / uPicture;
        float perMetre = 0.55 / max(dot(vPosition - uEye, uForward), 0.05);
        const int kLook = 6, kTaps = 10;
        float height = 0.0, hits = 0.0;
        for (int i = 0; i < kLook; ++i) {
            float radius = sqrt((float(i) + 0.5) / float(kLook)) * 0.05 * perMetre, angle = float(i) * 2.39996323;
            float h = textureLod(uReflection, screen + vec2(cos(angle) * uPicture.y / uPicture.x, sin(angle) * 1.6) * radius, 0.0).a;
            if (h > 0.0) height += h, hits += 1.0;
        }
        if (hits > 0.0) {
            float spread = clamp(height / hits * 0.20, 0.0015, 0.05) * perMetre;
            vec4 sum = vec4(0.0);
            vec2 size = vec2(textureSize(uReflection, 0));
            for (int i = 0; i < kTaps; ++i) {
                float radius = sqrt((float(i) + 0.5) / float(kTaps)) * spread, angle = float(i) * 2.39996323;
                // Read between four pixels, which share the light points out: their average has them all.
                vec2 tap = screen + vec2(cos(angle) * uPicture.y / uPicture.x, sin(angle) * 1.6) * radius;
                tap = round(tap * size) / size;
                vec4 heights = textureGather(uReflection, tap, 3);
                sum += vec4(textureLod(uReflection, tap, 0.0).rgb, dot(vec4(greaterThan(heights, vec4(0.0))), vec4(0.25)));
            }
            sum /= float(kTaps);
            reflected = reflected * (1.0 - sum.a) + sum.rgb;
        }
    }
    vec3 matte;
    float shiny = 1.0;
    if (uTableTop - vPosition.z < kSheet) {
        linoleum(vPosition.xy, matte, shiny);
        if (uGrid && normal.z > 0.99) matte = mix(matte, kInkColor, kInkOpacity * printedGrid(vPosition.xy));
    } else {
        plywood(normal, matte);
        shiny = 0.5;
    }
    vec3 shine = shiny * fresnel(vec3(0.04), max(dot(normal, toEye), 0.0), kRoughness);
    vec3 color = matte * (1.0 - shine) * light / PI + shine * reflected;
    fragColor = vec4(color, blurAt(vPosition));
}
)";

const char* const kPaperFragment = R"(
in vec2 vAt;
uniform vec3 uRight;
uniform vec3 uUp;
uniform sampler2D uPaperLit;
uniform sampler2D uPastArm;
out vec4 fragColor;

void main() {
    vec3 ray = normalize(uForward + uRight * (vAt.x * 2.0 - 1.0) + uUp * (vAt.y * 2.0 - 1.0));
    vec3 from = uEye - vec3(uTableCentre, uPaperHeight);
    vec2 unrolled;
    float along = ray.z < 0.0 ? -from.z / ray.z : 1e6;
    if (length(from.xy + ray.xy * along) < kPaperFlat) {
        unrolled = from.xy + ray.xy * along;
    } else {
        // Walk to the curve and the wall behind it, by the distance to the nearest paper.
        const float kWall = kPaperFlat + kPaperCurve;
        along = 0.0;
        vec3 at = from;
        for (int i = 0; i < 48; ++i) {
            at = from + ray * along;
            vec2 intoCurve = max(vec2(length(at.xy) - kPaperFlat, kPaperCurve - at.z), 0.0);
            float room = min(intoCurve.x, intoCurve.y) > 0.0 ? kPaperCurve - length(intoCurve) : min(kWall - length(at.xy), at.z);
            along += max(room, 0.0);
            if (room < 0.002) break;
        }
        vec2 outward = normalize(at.xy);
        float angle = atan(max(length(at.xy) - kPaperFlat, 0.0), max(kPaperCurve - at.z, 0.0));
        unrolled = outward * (kPaperFlat + kPaperCurve * angle + max(at.z - kPaperCurve, 0.0));
    }
    vec2 at = paperToTexture(unrolled);
    float passed = textureLod(uPastArm, at, 2.0).r, blur = 0.0;  // no blur: there is nothing on the paper to blur
    float past = pastObjects(unrolled);
    if (past < 1.0) {
        passed = min(passed, past);
        blur = blurAt(uEye + ray * along);
    }
    vec3 light = textureLod(uPaperLit, at, 0.0).rgb * passed;
    fragColor = vec4(kPaperColor * light / PI, blur);
}
)";

// The lens, the sensor and the development of the picture.
const char* const kDevelopFragment = R"(
in vec2 vAt;
uniform sampler2D uPhoto;
uniform sampler2D uGlow;
uniform vec2 uPicture;
out vec4 fragColor;

const float kExposure = 1.12;

// Three independent random numbers, each the sum of two and so more often small than large.
vec3 noiseAt(ivec2 pixel) {
    uvec3 v = uvec3(pixel, 7) * uvec3(1664525u, 1013904223u, 2654435761u) + 1013904223u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    v ^= v >> 16u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    return vec3(v >> 16u) / 65536.0 + vec3(v & 65535u) / 65536.0 - 1.0;
}

// How far a point in the picture spreads, seen from a pixel whose own blur is `own`. What is behind the pixel may not
// spread over it further than the pixel itself does.
float spreadOf(float blur, float own) {
    return blur > own ? min(abs(blur), 2.0 * abs(own)) : abs(blur);
}

vec3 throughLens() {
    const float kWidest = 0.010;
    vec4 middle = textureLod(uPhoto, vAt, 0.0);
    // Nothing but paper around here.
    if (textureLod(uGlow, vAt, 2.0).a == 0.0) return middle.rgb;
    vec2 unit = vec2(uPicture.y / uPicture.x, 1.0);
    float reach = min(spreadOf(middle.a, middle.a), kWidest);
    for (int i = 0; i < 6; ++i) {
        float radius = (i & 1) == 0 ? kWidest : 0.45 * kWidest, angle = float(i) * 1.0472;
        float spread = spreadOf(textureLod(uPhoto, vAt + vec2(cos(angle), sin(angle)) * unit * radius, 0.0).a, middle.a);
        if (spread > radius * 0.8) reach = max(reach, min(spread, kWidest));
    }
    if (reach * uPicture.y < 0.5) return middle.rgb;
    const int kTaps = 18;
    vec3 sum = middle.rgb;
    float weights = 1.0;
    for (int i = 1; i <= kTaps; ++i) {
        float radius = sqrt(float(i) / float(kTaps)) * reach, angle = float(i) * 2.39996323;
        vec4 tap = textureLod(uPhoto, vAt + vec2(cos(angle), sin(angle)) * unit * radius, 0.0);
        float covers = smoothstep(radius - 0.0008, radius + 0.0008, spreadOf(tap.a, middle.a));
        sum += mix(sum / weights, tap.rgb, covers);
        weights += 1.0;
    }
    return sum / weights;
}

vec3 film(vec3 x) {
    vec3 bent = pow(x, vec3(1.45));
    return bent / (bent + 0.60);
}

void main() {
    vec3 light = throughLens();
    vec3 glow = 0.5 * textureLod(uGlow, vAt, 3.0).rgb + 0.5 * textureLod(uGlow, vAt, 5.0).rgb;
    light = mix(light, glow, 0.025);
    vec2 off = (vAt - 0.5) * vec2(uPicture.x / uPicture.y, 1.0);
    light *= 1.0 / square(1.0 + 0.16 * dot(off, off));
    vec3 print = film(light * kExposure);
    print = mix(12.92 * print, 1.055 * pow(print, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, print));
    vec3 noise = noiseAt(ivec2(gl_FragCoord.xy)), grain = vec3(noise.x) * 0.8 + noise.yzx * 0.45;
    fragColor = vec4(print + grain * 0.9 / 255.0, 1.0);
}
)";

}
