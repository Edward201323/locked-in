#include "openness.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <OpenGL/gl3.h>

#include "../gl_tools.h"
#include "shaders.h"

namespace studio {

namespace {

const int kDepthSize = 768;
const int kDirections = 64;
const int kRowLength = 256;  // corners in one row of the texture they are gathered in

}

bool OpennessBaker::init(std::string& error) {
    depthProgram_ = linkProgram(std::string(kVersion) + kOpennessDepthVertex, std::string(kVersion) + kNothingFragment, error);
    if (!depthProgram_) return false;
    gatherProgram_ = linkProgram(std::string(kVersion) + kOpennessGatherVertex, std::string(kVersion) + kOpennessGatherFragment, error);
    if (!gatherProgram_) return false;
    glGenTextures(1, &depthTexture_);
    glBindTexture(GL_TEXTURE_2D, depthTexture_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, kDepthSize, kDepthSize, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glGenFramebuffers(1, &depthTarget_);
    glBindFramebuffer(GL_FRAMEBUFFER, depthTarget_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depthTexture_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    return true;
}

void OpennessBaker::bake(const IndexedMesh& mesh, Vec3 low, Vec3 high) {
    const int rows = (mesh.vertexCount + kRowLength - 1) / kRowLength;
    unsigned int sums, target;
    glGenTextures(1, &sums);
    glBindTexture(GL_TEXTURE_2D, sums);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, kRowLength, rows, 0, GL_RG, GL_FLOAT, nullptr);
    glGenFramebuffers(1, &target);
    glBindFramebuffer(GL_FRAMEBUFFER, target);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, sums, 0);
    glClearColor(0, 0, 0, 0);
    glClear(GL_COLOR_BUFFER_BIT);

    const Vec3 centre = (low + high) * 0.5;
    const double radius = length(high - low) * 0.5 + 0.001;
    glBindVertexArray(mesh.vertexArray);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, depthTexture_);
    for (int i = 0; i < kDirections; ++i) {
        const double z = 1 - (2.0 * i + 1) / kDirections, r = std::sqrt(1 - z * z), turn = i * 2.39996322972865332;
        const Vec3 toward{r * std::cos(turn), r * std::sin(turn), z};
        const Vec3 right = normalize(cross(std::fabs(toward.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0}, toward)), up = cross(toward, right);
        // Looking at the part along the direction, with all of it between -1 and 1.
        Mat4 view;
        const Vec3 axes[3] = {right, up, toward * -1};
        for (int row = 0; row < 3; ++row) {
            const Vec3 axis = axes[row] * (1 / radius);
            view.at(row, 0) = axis.x, view.at(row, 1) = axis.y, view.at(row, 2) = axis.z, view.at(row, 3) = -dot(axis, centre);
        }
        glBindFramebuffer(GL_FRAMEBUFFER, depthTarget_);
        glViewport(0, 0, kDepthSize, kDepthSize);
        glEnable(GL_DEPTH_TEST);
        glClear(GL_DEPTH_BUFFER_BIT);
        glUseProgram(depthProgram_);
        setMatrix(depthProgram_, "uView", view);
        glDrawElements(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, nullptr);

        glBindFramebuffer(GL_FRAMEBUFFER, target);
        glViewport(0, 0, kRowLength, rows);
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE);
        glUseProgram(gatherProgram_);
        setMatrix(gatherProgram_, "uView", view);
        setVector(gatherProgram_, "uToward", toward);
        setNumber(gatherProgram_, "uRadius", radius);
        setInteger(gatherProgram_, "uDepth", 0);
        glUniform2i(glGetUniformLocation(gatherProgram_, "uCells"), kRowLength, rows);
        glDrawArrays(GL_POINTS, 0, mesh.vertexCount);
        glDisable(GL_BLEND);
    }

    std::vector<float> pairs(static_cast<size_t>(kRowLength) * rows * 2), openness(mesh.vertexCount);
    glReadPixels(0, 0, kRowLength, rows, GL_RG, GL_FLOAT, pairs.data());
    for (int i = 0; i < mesh.vertexCount; ++i) openness[i] = pairs[i * 2] / std::max(pairs[i * 2 + 1], 1e-6f);
    unsigned int buffer;
    glGenBuffers(1, &buffer);
    glBindBuffer(GL_ARRAY_BUFFER, buffer);
    glBufferData(GL_ARRAY_BUFFER, openness.size() * sizeof(float), openness.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, 0, nullptr);
    glBindVertexArray(0);
    glDeleteFramebuffers(1, &target);
    glDeleteTextures(1, &sums);
    glEnable(GL_DEPTH_TEST);
}

}
