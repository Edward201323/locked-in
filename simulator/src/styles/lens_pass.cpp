#include "lens_pass.h"

#include <algorithm>
#include <cmath>

#include "../pathtracer/exposure.h"
#include "gl_tools.h"

namespace {

const double kMostWidePixelsPerPixel = 3;
const int kMostAcross = 8192;

const char* const kVertex = R"(#version 410 core
out vec2 vInPicture;
void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vInPicture = vec2(0.5 + 0.5 * corner.x, 0.5 - 0.5 * corner.y);
    gl_Position = vec4(corner, 0.0, 1.0);
}
)";

const char* const kFragment = R"(#version 410 core
in vec2 vInPicture;
uniform sampler2D uWide;
uniform vec2 uMiddle, uHalfAtOneMetre, uEdge;
uniform float uCornerRadiusSquared;
uniform float uSinePerRadius[129];
out vec4 color;
void main() {
    vec2 unbent = (vInPicture - uMiddle) * vec2(2.0, -2.0) * uHalfAtOneMetre;
    float radiusSquared = dot(unbent, unbent);
    float place = clamp(radiusSquared / uCornerRadiusSquared, 0.0, 1.0) * 128.0;
    int before = min(int(place), 127);
    float sine = mix(uSinePerRadius[before], uSinePerRadius[before + 1], place - float(before));
    vec2 slopes = unbent * sine / sqrt(1.0 - sine * sine * radiusSquared);
    color = texture(uWide, 0.5 + 0.5 * slopes / uEdge);
}
)";

static_assert(pathtracer::kLensSteps == 128, "the shader above counts on it");

}

WidePicture LensPass::begin(const SceneView& throughLens, int width, int height) {
    const CameraLens& lens = *throughLens.lens;
    const Slopes widest = widestSlopes(lens);
    const double across = widest.right * 2 * lens.focalX / lens.width * width;
    const double down = widest.up * 2 * lens.focalY / lens.height * height;
    const double density = std::min({1.0, std::sqrt(kMostWidePixelsPerPixel * width * height / (across * down)), kMostAcross / across, kMostAcross / down});
    const double kMarginPixels = 2;
    const int wideHeight = static_cast<int>(std::ceil(down * density + kMarginPixels));
    edge_.up = widest.up * wideHeight / (down * density);
    const int wideWidth = static_cast<int>(std::ceil(widest.right / edge_.up * wideHeight + kMarginPixels));
    edge_.right = edge_.up * wideWidth / wideHeight;
    resize(wideWidth, wideHeight);

    WidePicture wide{throughLens, wideWidth, wideHeight, framebuffer_};
    wide.scene.lens.reset();
    wide.scene.verticalFovRadians = 2 * std::atan(edge_.up);
    return wide;
}

void LensPass::resize(int width, int height) {
    if (width == width_ && height == height_) return;
    width_ = width;
    height_ = height;
    if (framebuffer_) {
        glDeleteFramebuffers(1, &framebuffer_);
        glDeleteTextures(1, &color_);
        glDeleteRenderbuffers(1, &depth_);
    }
    glGenTextures(1, &color_);
    glBindTexture(GL_TEXTURE_2D, color_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glGenRenderbuffers(1, &depth_);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width, height);
    glGenFramebuffers(1, &framebuffer_);
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_);
}

bool LensPass::bendInto(const PixelRect& place, const SceneView& throughLens, std::string& error) {
    if (!program_) program_ = linkProgram(kVertex, kFragment, error);
    if (!program_) return false;
    if (!emptyVertexArray_) glGenVertexArrays(1, &emptyVertexArray_);
    const pathtracer::View view = pathtracer::viewOf(throughLens, place.width, place.height);
    glBindFramebuffer(GL_FRAMEBUFFER, kWindowFramebuffer);
    glViewport(place.left, place.bottom, place.width, place.height);
    glDisable(GL_DEPTH_TEST);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, color_);
    glGenerateMipmap(GL_TEXTURE_2D);
    glUseProgram(program_);
    setInteger(program_, "uWide", 0);
    setPair(program_, "uMiddle", view.middleOfLens.x, view.middleOfLens.y);
    setPair(program_, "uHalfAtOneMetre", simd::length(view.right), simd::length(view.up));
    setPair(program_, "uEdge", edge_.right, edge_.up);
    setNumber(program_, "uCornerRadiusSquared", view.cornerRadiusSquared);
    glUniform1fv(glGetUniformLocation(program_, "uSinePerRadius"), pathtracer::kLensSteps + 1, view.sinePerRadius);
    glBindVertexArray(emptyVertexArray_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    return true;
}
