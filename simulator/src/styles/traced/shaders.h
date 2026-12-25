#pragma once

namespace traced {

const char* const kPictureVertex = R"(#version 410 core
out vec2 vAt;

void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vAt = corner * 0.5 + 0.5;
    gl_Position = vec4(corner, 0.0, 1.0);
}
)";

const char* const kPictureFragment = R"(#version 410 core
in vec2 vAt;
uniform sampler2D uPicture;  // the first row is the top one
uniform vec2 uSize;          // of the picture in it, in pixels; what lies beyond is left from others
uniform float uPart;         // how much of its width fills the view
out vec4 fragColor;

void main() {
    vec2 at = clamp(vec2(0.5 + (vAt.x - 0.5) * uPart, 1.0 - vAt.y) * uSize, vec2(0.5), uSize - 0.5);
    fragColor = vec4(textureLod(uPicture, at / vec2(textureSize(uPicture, 0)), 0.0).rgb, 1.0);
}
)";

const char* const kBallVertex = R"(#version 410 core
uniform vec4 uSquare;  // its middle, and how far it reaches
out vec2 vAt;

void main() {
    vAt = uSquare.xy + uSquare.zw * vec2((gl_VertexID & 1) * 2 - 1, (gl_VertexID >> 1) * 2 - 1);
    gl_Position = vec4(vAt, 0.0, 1.0);
}
)";

// A ball of the colour it was given, lit from where the arm is lit.
const char* const kBallFragment = R"(#version 410 core
in vec2 vAt;
uniform vec3 uRight, uUp, uForward;  // the first two reach to the edges of the view
uniform vec3 uToBall, uColor, uTowardLight;
uniform float uRadius;
out vec4 fragColor;

void main() {
    vec3 ray = normalize(uForward + uRight * vAt.x + uUp * vAt.y);
    vec3 beside = ray * dot(uToBall, ray) - uToBall;  // from the ball's middle to where the ray passes it
    float away = length(beside);
    float covered = clamp(0.5 + (uRadius - away) / fwidth(away), 0.0, 1.0);
    vec3 normal = normalize(beside - ray * sqrt(max(uRadius * uRadius - away * away, 0.0)));
    float lit = 0.5 + 0.5 * dot(normal, uTowardLight);
    float shine = pow(max(dot(reflect(ray, normal), uTowardLight), 0.0), 24.0);
    fragColor = vec4(uColor * mix(0.42, 1.05, lit) + 0.35 * shine, covered);
}
)";

}
