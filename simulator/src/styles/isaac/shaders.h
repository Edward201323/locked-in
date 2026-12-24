#pragma once

namespace isaac {

const char* kVersion = "#version 410 core\n";

const char* kCommon = R"(
const float PI = 3.14159265;

const vec3 kHorizon = vec3(0.56, 0.62, 0.70);
const vec3 kZenith = vec3(0.13, 0.19, 0.30);
const vec3 kGroundBounce = vec3(0.060, 0.066, 0.075);
const vec3 kSkyLight = vec3(0.40, 0.45, 0.52);
const vec3 kSoftboxA = normalize(vec3(-0.25, -0.45, 0.85));
const vec3 kSoftboxB = normalize(vec3(0.75, 0.50, 0.42));

vec3 skyColor(vec3 direction) {
    return mix(kHorizon, kZenith, pow(clamp(direction.z, 0.0, 1.0), 0.55));
}

vec3 ambientDiffuse(vec3 normal) {
    return mix(kGroundBounce, kSkyLight, 0.5 + 0.5 * normal.z);
}

vec3 ambientSpecular(vec3 direction, float roughness) {
    float blur = roughness * roughness;
    float aboveFloor = smoothstep(-0.03 - blur, 0.03 + blur, direction.z);
    float tightness = mix(90.0, 4.0, pow(roughness, 0.6));
    vec3 softboxes = vec3(1.00, 0.98, 0.95) * 5.0 * pow(max(dot(direction, kSoftboxA), 0.0), tightness)
                   + vec3(0.85, 0.92, 1.00) * 3.0 * pow(max(dot(direction, kSoftboxB), 0.0), tightness);
    vec3 sharp = mix(kGroundBounce, skyColor(direction) + softboxes * mix(1.0, 0.25, roughness), aboveFloor);
    return mix(sharp, ambientDiffuse(direction), blur);
}

float pixelNoise() {
    return fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
}

vec3 toScreen(vec3 light) {
    vec3 x = light * 1.15;
    x = clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
    return pow(x, vec3(1.0 / 2.2)) + (pixelNoise() - 0.5) / 255.0;
}
)";

const char* kSkyVertex = R"(
uniform vec3 uRight;
uniform vec3 uUp;
uniform vec3 uForward;
out vec3 vDirection;

void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vDirection = uForward + corner.x * uRight + corner.y * uUp;
    gl_Position = vec4(corner, 1.0, 1.0);
}
)";

const char* kSkyFragment = R"(
in vec3 vDirection;
out vec4 fragColor;

void main() {
    fragColor = vec4(toScreen(skyColor(normalize(vDirection))), 1.0);
}
)";

const char* kDepthVertex = R"(
layout(location = 0) in vec3 aPosition;
uniform mat4 uModel;
uniform mat4 uLightViewProjection;

void main() {
    gl_Position = uLightViewProjection * uModel * vec4(aPosition, 1.0);
}
)";

const char* kDepthFragment = R"(
void main() {}
)";

const char* kSurfaceVertex = R"(
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;

uniform mat4 uModel;
uniform mat4 uViewProjection;

out vec3 vPosition;
out vec3 vNormal;

void main() {
    vec4 world = uModel * vec4(aPosition, 1.0);
    vPosition = world.xyz;
    vNormal = mat3(uModel) * aNormal;
    gl_Position = uViewProjection * world;
}
)";

const char* kSurfaceFragment = R"(
in vec3 vPosition;
in vec3 vNormal;

uniform vec3 uColor;
uniform float uRoughness;
uniform float uMetallic;
uniform int uGrid;
uniform vec3 uEye;
uniform vec3 uTowardLight;
uniform mat4 uLightViewProjection;
uniform float uShadowTexel;
uniform float uShadowSoftness;
uniform sampler2DShadow uShadowMap;

out vec4 fragColor;

const vec3 kLightColor = vec3(1.00, 0.97, 0.92) * 3.2;

float lightReaching(vec3 normal) {
    float facing = max(dot(normal, uTowardLight), 0.0);
    vec3 from = vPosition + normal * uShadowTexel * (1.0 + 2.5 * (1.0 - facing));
    vec4 clip = uLightViewProjection * vec4(from, 1.0);
    vec3 spot = clip.xyz * 0.5 + 0.5;
    if (any(lessThan(spot, vec3(0.0))) || any(greaterThan(spot, vec3(1.0)))) return 1.0;

    const int kTaps = 32;
    float turn = pixelNoise() * 2.0 * PI;
    float sum = 0.0;
    for (int i = 0; i < kTaps; ++i) {
        float radius = sqrt((float(i) + 0.5) / float(kTaps));
        float angle = float(i) * 2.39996323 + turn;
        vec2 offset = vec2(cos(angle), sin(angle)) * radius * uShadowSoftness;
        sum += texture(uShadowMap, vec3(spot.xy + offset, spot.z));
    }
    return sum / float(kTaps);
}

float gridLine(vec2 position, float cell, float width) {
    vec2 pixel = fwidth(position);
    vec2 fromLine = abs(fract(position / cell - 0.5) - 0.5) * cell;
    vec2 covered = 1.0 - smoothstep(vec2(width * 0.5) - pixel, vec2(width * 0.5) + pixel, fromLine);
    float fade = 1.0 - clamp(max(pixel.x, pixel.y) / (cell * 0.35), 0.0, 1.0);
    return max(covered.x, covered.y) * fade;
}

void main() {
    vec3 normal = normalize(vNormal);
    if (!gl_FrontFacing) normal = -normal;
    vec3 toEye = normalize(uEye - vPosition);
    float distanceToEye = length(uEye - vPosition);

    vec3 base = pow(uColor, vec3(2.2));
    float roughness = uRoughness;
    if (uGrid == 1) {
        float fine = gridLine(vPosition.xy, 0.1, 0.0012);
        float coarse = gridLine(vPosition.xy, 0.5, 0.0035);
        base = mix(base, base * 2.1 + 0.035, max(0.55 * fine, coarse));
    }

    vec3 mirror = mix(vec3(0.04), base, uMetallic);
    vec3 matte = base * (1.0 - uMetallic);
    float alpha = max(roughness * roughness, 0.002);
    float alpha2 = alpha * alpha;
    float nv = max(dot(normal, toEye), 1e-4);

    vec3 light = vec3(0.0);
    float nl = dot(normal, uTowardLight);
    if (nl > 0.0) {
        vec3 halfway = normalize(uTowardLight + toEye);
        float nh = max(dot(normal, halfway), 0.0);
        float vh = max(dot(toEye, halfway), 0.0);
        float spread = nh * nh * (alpha2 - 1.0) + 1.0;
        float highlight = alpha2 / (PI * spread * spread);
        float visible = 0.5 / (nl * sqrt(nv * nv * (1.0 - alpha2) + alpha2) +
                               nv * sqrt(nl * nl * (1.0 - alpha2) + alpha2));
        vec3 fresnel = mirror + (1.0 - mirror) * pow(1.0 - vh, 5.0);
        vec3 reflected = highlight * visible * fresnel;
        vec3 scattered = matte * (1.0 - fresnel) / PI;
        light += (scattered + reflected) * kLightColor * nl * lightReaching(normal);
    }

    vec4 r = roughness * vec4(-1.0, -0.0275, -0.572, 0.022) + vec4(1.0, 0.0425, 1.04, -0.04);
    float a004 = min(r.x * r.x, exp2(-9.28 * nv)) * r.x + r.y;
    vec2 environment = vec2(-1.04, 1.04) * a004 + r.zw;
    light += matte * ambientDiffuse(normal);
    light += (mirror * environment.x + environment.y) * ambientSpecular(reflect(-toEye, normal), roughness);

    if (uGrid == 1) {
        float haze = 1.0 - exp(-pow(distanceToEye / 28.0, 2.0));
        light = mix(light, kHorizon, haze);
    }
    fragColor = vec4(toScreen(light), 1.0);
}
)";

}
