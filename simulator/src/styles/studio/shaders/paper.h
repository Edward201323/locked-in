#pragma once

namespace studio {

const char* const kPaperFragment = R"(
in vec2 vTexCoord;
uniform vec3 uRight;
uniform vec3 uUp;
uniform sampler2D uPaperLight;
uniform sampler2D uUnblockedByArmAndObjects;
out vec4 fragColor;

float distanceToPaper(vec3 at) {
    const float kWallRadius = kPaperFlatRadiusMetres + kPaperCurveRadiusMetres;
    float radius = length(at.xy);
    vec2 intoCurve = max(vec2(radius - kPaperFlatRadiusMetres, kPaperCurveRadiusMetres - at.z), 0.0);
    if (min(intoCurve.x, intoCurve.y) > 0.0) return kPaperCurveRadiusMetres - length(intoCurve);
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
    float angle = atan(max(length(at.xy) - kPaperFlatRadiusMetres, 0.0), max(kPaperCurveRadiusMetres - at.z, 0.0));
    float aboveCurve = max(at.z - kPaperCurveRadiusMetres, 0.0);
    return outward * (kPaperFlatRadiusMetres + kPaperCurveRadiusMetres * angle + aboveCurve);
}

vec2 unrolledMeetingWithPaper(vec3 from, vec3 ray) {
    float toFloor = ray.z < 0.0 ? -from.z / ray.z : 1e6;
    vec2 onFloor = from.xy + ray.xy * toFloor;
    if (length(onFloor) < kPaperFlatRadiusMetres) return onFloor;
    return unrolledMeetingWithCurveOrWall(from, ray);
}

void main() {
    vec3 ray = normalize(uForward + uRight * (vTexCoord.x * 2.0 - 1.0) + uUp * (vTexCoord.y * 2.0 - 1.0));
    vec2 unrolled = unrolledMeetingWithPaper(uEye - vec3(uTableCentre, uPaperHeight), ray);
    vec2 at = paperToTexture(unrolled);
    float unblocked = min(textureLod(uUnblockedByArmAndObjects, at, 2.0).r, unblockedByObjects(unrolled));
    vec3 light = textureLod(uPaperLight, at, 0.0).rgb * unblocked;
    fragColor = vec4(kPaperColor * light / PI, 1.0);
}
)";

}
