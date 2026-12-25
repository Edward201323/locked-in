#pragma once

namespace studio {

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
out vec2 vSeenAndTotal;

void main() {
    const float kOffset = 0.0005;
    vec3 at = (uView * vec4(aPosition + aNormal * kOffset, 1.0)).xyz * 0.5 + 0.5;
    float cosine = max(dot(aNormal, uToward), 0.0);
    bool isSeen = at.z <= textureLod(uDepth, at.xy, 0.0).r + 0.5 * kOffset / uRadius;
    vSeenAndTotal = vec2(isSeen ? cosine : 0.0, cosine);
    vec2 cell = vec2(gl_VertexID % uCells.x, gl_VertexID / uCells.x) + 0.5;
    gl_Position = vec4(cell / vec2(uCells) * 2.0 - 1.0, 0.0, 1.0);
    gl_PointSize = 1.0;
}
)";

const char* const kOpennessGatherFragment = R"(
in vec2 vSeenAndTotal;
out vec2 fragColor;

void main() {
    fragColor = vSeenAndTotal;
}
)";

}
