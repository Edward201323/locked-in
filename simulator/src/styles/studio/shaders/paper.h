#pragma once

namespace studio {

const char* const kPaperFragment = R"(
in vec2 vTexCoord;
uniform vec3 uRight;
uniform vec3 uUp;
uniform sampler2D uPaperLit;
uniform sampler2D uUnblockedByArm;
out vec4 fragColor;

float distanceToPaper(vec3 at) {
    const float kWallRadius = kPaperFlatRadius + kPaperCurveRadius;
    float radius = length(at.xy);
    vec2 intoCurve = max(vec2(radius - kPaperFlatRadius, kPaperCurveRadius - at.z), 0.0);
    if (min(intoCurve.x, intoCurve.y) > 0.0) return kPaperCurveRadius - length(intoCurve);
    return min(kWallRadius - radius, at.z);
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
    float angle = atan(max(length(at.xy) - kPaperFlatRadius, 0.0), max(kPaperCurveRadius - at.z, 0.0));
    float aboveCurve = max(at.z - kPaperCurveRadius, 0.0);
    return outward * (kPaperFlatRadius + kPaperCurveRadius * angle + aboveCurve);
}

vec2 unrolledMeetingWithPaper(vec3 from, vec3 ray) {
    float toFloor = ray.z < 0.0 ? -from.z / ray.z : 1e6;
    vec2 onFloor = from.xy + ray.xy * toFloor;
    if (length(onFloor) < kPaperFlatRadius) return onFloor;
    return unrolledMeetingWithCurveOrWall(from, ray);
}

void main() {
    vec3 ray = normalize(uForward + uRight * (vTexCoord.x * 2.0 - 1.0) + uUp * (vTexCoord.y * 2.0 - 1.0));
    vec2 unrolled = unrolledMeetingWithPaper(uEye - vec3(uTableCentre, uPaperHeight), ray);
    vec2 at = paperToTexture(unrolled);
    float unblocked = min(textureLod(uUnblockedByArm, at, 2.0).r, unblockedByObjects(unrolled));
    vec3 light = textureLod(uPaperLit, at, 0.0).rgb * unblocked;
    fragColor = vec4(kPaperColor * light / PI, 1.0);
}
)";

}
