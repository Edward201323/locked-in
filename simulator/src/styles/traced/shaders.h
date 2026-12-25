#pragma once

namespace traced {

const char* const kPictureVertex = R"(#version 410 core
out vec2 vInWindow;

void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vInWindow = corner * 0.5 + 0.5;
    gl_Position = vec4(corner, 0.0, 1.0);
}
)";

const char* const kPictureFragment = R"(#version 410 core
in vec2 vInWindow;
uniform sampler2D uTextureWithTopRowFirst;
uniform vec2 uPictureSizePixels;
uniform float uVisibleShareOfWidth;
out vec4 fragColor;

void main() {
    vec2 inPicture = vec2(0.5 + (vInWindow.x - 0.5) * uVisibleShareOfWidth, 1.0 - vInWindow.y);
    vec2 pixel = clamp(inPicture * uPictureSizePixels, vec2(0.5), uPictureSizePixels - 0.5);
    vec2 inTexture = pixel / vec2(textureSize(uTextureWithTopRowFirst, 0));
    fragColor = vec4(textureLod(uTextureWithTopRowFirst, inTexture, 0.0).rgb, 1.0);
}
)";

const char* const kBallVertex = R"(#version 410 core
uniform vec2 uSquareCentre;
uniform vec2 uSquareHalfSize;
out vec2 vInView;

void main() {
    vec2 corner = vec2((gl_VertexID & 1) * 2 - 1, (gl_VertexID >> 1) * 2 - 1);
    vInView = uSquareCentre + uSquareHalfSize * corner;
    gl_Position = vec4(vInView, 0.0, 1.0);
}
)";

const char* const kBallFragment = R"(#version 410 core
in vec2 vInView;
uniform vec3 uRightToEdge, uUpToEdge, uForward;
uniform vec3 uToBall, uColor, uTowardLight;
uniform float uRadius;
out vec4 fragColor;

void main() {
    vec3 ray = normalize(uForward + uRightToEdge * vInView.x + uUpToEdge * vInView.y);
    vec3 fromCentre = ray * dot(uToBall, ray) - uToBall;
    float distanceFromCentre = length(fromCentre);
    float coverage = clamp(0.5 + (uRadius - distanceFromCentre) / fwidth(distanceFromCentre), 0.0, 1.0);
    float halfChord = sqrt(max(uRadius * uRadius - distanceFromCentre * distanceFromCentre, 0.0));
    vec3 normal = normalize(fromCentre - ray * halfChord);
    float diffuse = mix(0.42, 1.05, 0.5 + 0.5 * dot(normal, uTowardLight));
    float highlight = 0.35 * pow(max(dot(reflect(ray, normal), uTowardLight), 0.0), 24.0);
    fragColor = vec4(uColor * diffuse + highlight, coverage);
}
)";

}
