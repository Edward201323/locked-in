#include "gl_tools.h"

#include <algorithm>
#include <cmath>

namespace {

unsigned int compile(GLenum type, const std::string& source, std::string& error) {
    unsigned int shader = glCreateShader(type);
    const char* text = source.c_str();
    glShaderSource(shader, 1, &text, nullptr);
    glCompileShader(shader);
    int ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(shader, sizeof log, nullptr, log);
        error = std::string("shader did not compile: ") + log;
        return 0;
    }
    return shader;
}

}

unsigned int linkProgram(const std::string& vertexSource, const std::string& fragmentSource, std::string& error) {
    unsigned int vertex = compile(GL_VERTEX_SHADER, vertexSource, error);
    unsigned int fragment = compile(GL_FRAGMENT_SHADER, fragmentSource, error);
    if (!vertex || !fragment) return 0;
    unsigned int program = glCreateProgram();
    glAttachShader(program, vertex);
    glAttachShader(program, fragment);
    glLinkProgram(program);
    glDeleteShader(vertex);
    glDeleteShader(fragment);
    int ok = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetProgramInfoLog(program, sizeof log, nullptr, log);
        error = std::string("shaders did not link: ") + log;
        return 0;
    }
    return program;
}

void setMatrix(unsigned int program, const char* name, const Mat4& matrix) {
    float values[16];
    std::copy(matrix.m, matrix.m + 16, values);
    glUniformMatrix4fv(glGetUniformLocation(program, name), 1, GL_FALSE, values);
}

void setVector(unsigned int program, const char* name, Vec3 v) {
    glUniform3f(glGetUniformLocation(program, name), static_cast<float>(v.x), static_cast<float>(v.y),
                static_cast<float>(v.z));
}

void setPair(unsigned int program, const char* name, double x, double y) {
    glUniform2f(glGetUniformLocation(program, name), static_cast<float>(x), static_cast<float>(y));
}

void setNumber(unsigned int program, const char* name, double value) {
    glUniform1f(glGetUniformLocation(program, name), static_cast<float>(value));
}

void setInteger(unsigned int program, const char* name, int value) {
    glUniform1i(glGetUniformLocation(program, name), value);
}

void resetState() {
    glBindFramebuffer(GL_FRAMEBUFFER, kWindowFramebuffer);
    glUseProgram(0);
    glBindVertexArray(0);
    for (int unit = 0; unit < 16; ++unit) glBindSampler(unit, 0);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glEnable(GL_MULTISAMPLE);
    for (GLenum off : {GL_BLEND, GL_CULL_FACE, GL_SCISSOR_TEST, GL_STENCIL_TEST, GL_POLYGON_OFFSET_FILL,
                       GL_FRAMEBUFFER_SRGB, GL_SAMPLE_ALPHA_TO_COVERAGE, GL_DEPTH_CLAMP, GL_CLIP_DISTANCE0}) {
        glDisable(off);
    }
    glBlendFunc(GL_ONE, GL_ZERO);
    glBlendEquation(GL_FUNC_ADD);
    glFrontFace(GL_CCW);
    glCullFace(GL_BACK);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glClearColor(0, 0, 0, 0);
    glClearDepth(1);
}

Camera cameraOf(const SceneView& scene, int width, int height, double near, double far) {
    const double aspect = static_cast<double>(width) / height;
    Camera camera;
    camera.view = lookAt(scene.eye, scene.target, {0, 0, 1});
    camera.projection = perspective(scene.verticalFovRadians, aspect, near, far);
    const Mat4& view = camera.view;
    camera.right = {view.at(0, 0), view.at(0, 1), view.at(0, 2)};
    camera.up = {view.at(1, 0), view.at(1, 1), view.at(1, 2)};
    camera.forward = {-view.at(2, 0), -view.at(2, 1), -view.at(2, 2)};
    camera.tanHalfHeight = std::tan(scene.verticalFovRadians / 2);
    camera.tanHalfWidth = camera.tanHalfHeight * aspect;
    return camera;
}
