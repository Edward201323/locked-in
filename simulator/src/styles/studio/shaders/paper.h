#pragma once

namespace studio {

const char* const kPaperFragment = R"(
in vec2 vTexCoord;
uniform vec3 uRight;
uniform vec3 uUp;
uniform sampler2D uPaperLight;
uniform sampler2D uUnblockedByArmAndObjects;
uniform bool uPatchHoldsAllShadows;
out vec4 fragColor;

void main() {
    vec3 ray = normalize(uForward + uRight * (vTexCoord.x * 2.0 - 1.0) + uUp * (vTexCoord.y * 2.0 - 1.0));
    vec2 unrolled = unrolledMeetingWithPaper(uEye - vec3(uPaperCentre, uPaperHeight), ray);
    vec2 at = paperToTexture(unrolled);
    vec3 unblocked = unblockedByObjects(unrolled);
    if (!uPatchHoldsAllShadows) unblocked = min(textureLod(uUnblockedByArmAndObjects, at, 2.0).rrr, unblocked);
    vec3 light = textureLod(uPaperLight, at, 0.0).rgb * unblocked;
    fragColor = vec4(kPaperColor * light / PI, 1.0);
}
)";

}
