#pragma once

namespace studio {

const char* const kDevelopFragment = R"(
in vec2 vTexCoord;
uniform sampler2D uResolvedPicture;
uniform sampler2D uGlow;
uniform vec2 uPictureSize;
out vec4 fragColor;

const float kExposure = 1.12;
const float kGlowShare = 0.025;
const float kVignetting = 0.16;
const float kGrainLevels = 0.9;

uvec3 pcg3dHash(uvec3 v) {
    v = v * uvec3(1664525u, 1013904223u, 2654435761u) + 1013904223u;
    v.x += v.y * v.z;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    v ^= v >> 16u;
    v.x += v.y * v.z;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    return v;
}

vec3 triangularNoise(ivec2 pixel) {
    uvec3 random = pcg3dHash(uvec3(pixel, 7));
    return vec3(random >> 16u) / 65536.0 + vec3(random & 65535u) / 65536.0 - 1.0;
}

vec3 filmCurve(vec3 x) {
    vec3 bent = pow(x, vec3(1.45));
    return bent / (bent + 0.60);
}

vec3 linearToSrgb(vec3 x) {
    return mix(12.92 * x, 1.055 * pow(x, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, x));
}

void main() {
    vec3 light = textureLod(uResolvedPicture, vTexCoord, 0.0).rgb;
    vec3 glow = 0.5 * textureLod(uGlow, vTexCoord, 3.0).rgb + 0.5 * textureLod(uGlow, vTexCoord, 5.0).rgb;
    light = mix(light, glow, kGlowShare);
    vec2 fromMiddle = (vTexCoord - 0.5) * vec2(uPictureSize.x / uPictureSize.y, 1.0);
    light *= 1.0 / square(1.0 + kVignetting * dot(fromMiddle, fromMiddle));
    vec3 developed = linearToSrgb(filmCurve(light * kExposure));
    vec3 noise = triangularNoise(ivec2(gl_FragCoord.xy));
    vec3 grain = vec3(noise.x) * 0.8 + noise.yzx * 0.45;
    fragColor = vec4(developed + grain * kGrainLevels / 255.0, 1.0);
}
)";

}
