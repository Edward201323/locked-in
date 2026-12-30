#include "openness.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#include <OpenGL/gl3.h>

#include "../gl_tools.h"
#include "shaders/openness.h"
#include "shaders/shared.h"

namespace studio {

namespace {

const int kDepthSize = 768;
const int kDirections = 64;
const int kVerticesPerRow = 256;

int rowsFor(const IndexedMesh& mesh) {
    return (mesh.vertexCount + kVerticesPerRow - 1) / kVerticesPerRow;
}

Vec3 directionOnSphere(int i) {
    const double kGoldenAngle = 2.39996322972865332;
    const double z = 1 - (2.0 * i + 1) / kDirections;
    const double radius = std::sqrt(1 - z * z);
    const double turn = i * kGoldenAngle;
    return {radius * std::cos(turn), radius * std::sin(turn), z};
}

Mat4 viewFittingSphere(Vec3 toward, Vec3 centre, double radius) {
    const Vec3 notParallel = std::fabs(toward.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    const Vec3 right = normalize(cross(notParallel, toward));
    const Vec3 up = cross(toward, right);
    const Vec3 axes[3] = {right, up, toward * -1};
    Mat4 view;
    for (int row = 0; row < 3; ++row) {
        const Vec3 axis = axes[row] * (1 / radius);
        view.at(row, 0) = axis.x;
        view.at(row, 1) = axis.y;
        view.at(row, 2) = axis.z;
        view.at(row, 3) = -dot(axis, centre);
    }
    return view;
}

std::vector<float> readOpennessFromBoundTarget(const IndexedMesh& mesh) {
    const int rows = rowsFor(mesh);
    std::vector<float> seenAndTotal(static_cast<size_t>(kVerticesPerRow) * rows * 2);
    glReadPixels(0, 0, kVerticesPerRow, rows, GL_RG, GL_FLOAT, seenAndTotal.data());
    std::vector<float> openness(mesh.vertexCount);
    for (int i = 0; i < mesh.vertexCount; ++i) {
        const float seen = seenAndTotal[i * 2];
        const float total = seenAndTotal[i * 2 + 1];
        openness[i] = seen / std::max(total, 1e-6f);
    }
    return openness;
}

void addOpennessAttribute(IndexedMesh& mesh, const std::vector<float>& openness) {
    glBindVertexArray(mesh.vertexArray);
    glGenBuffers(1, &mesh.opennessBuffer);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.opennessBuffer);
    glBufferData(GL_ARRAY_BUFFER, openness.size() * sizeof(float), openness.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(kOpennessAttribute);
    glVertexAttribPointer(kOpennessAttribute, 1, GL_FLOAT, GL_FALSE, 0, nullptr);
    glBindVertexArray(0);
}

}

void deleteSums(OpennessSums& sums) {
    glDeleteFramebuffers(1, &sums.target);
    glDeleteTextures(1, &sums.texture);
    sums = {};
}

bool OpennessBaker::init(std::string& error) {
    const std::string version = kVersion;
    depthProgram_ = linkProgram(version + kOpennessDepthVertex, version + kNothingFragment, error);
    if (!depthProgram_) return false;
    gatherProgram_ = linkProgram(version + kOpennessGatherVertex, version + kOpennessGatherFragment, error);
    if (!gatherProgram_) return false;
    glUseProgram(gatherProgram_);
    setInteger(gatherProgram_, "uDepth", 0);
    glGenTextures(1, &depthTexture_);
    glBindTexture(GL_TEXTURE_2D, depthTexture_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, kDepthSize, kDepthSize, 0, GL_DEPTH_COMPONENT, GL_FLOAT,
                 nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glGenFramebuffers(1, &depthTarget_);
    glBindFramebuffer(GL_FRAMEBUFFER, depthTarget_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depthTexture_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    return true;
}

void OpennessBaker::drawDepth(const IndexedMesh& mesh, const Mat4& view) const {
    glBindFramebuffer(GL_FRAMEBUFFER, depthTarget_);
    glViewport(0, 0, kDepthSize, kDepthSize);
    glEnable(GL_DEPTH_TEST);
    glClear(GL_DEPTH_BUFFER_BIT);
    glUseProgram(depthProgram_);
    setMatrix(depthProgram_, "uView", view);
    glBindVertexArray(mesh.vertexArray);
    glDrawElements(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, nullptr);
}

void OpennessBaker::addVisibleFrom(Vec3 toward, const IndexedMesh& mesh, const Mat4& view, double radius,
                                   unsigned int sumsTarget) const {
    const int rows = rowsFor(mesh);
    glBindFramebuffer(GL_FRAMEBUFFER, sumsTarget);
    glViewport(0, 0, kVerticesPerRow, rows);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glUseProgram(gatherProgram_);
    setMatrix(gatherProgram_, "uView", view);
    setVector(gatherProgram_, "uToward", toward);
    setNumber(gatherProgram_, "uRadius", radius);
    glUniform2i(glGetUniformLocation(gatherProgram_, "uCells"), kVerticesPerRow, rows);
    glBindVertexArray(mesh.vertexArray);
    glDrawArrays(GL_POINTS, 0, mesh.vertexCount);
    glDisable(GL_BLEND);
}

OpennessSums OpennessBaker::beginOverSeveralFrames(const IndexedMesh& mesh, Vec3 low, Vec3 high) const {
    OpennessSums sums;
    glGenTextures(1, &sums.texture);
    glBindTexture(GL_TEXTURE_2D, sums.texture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, kVerticesPerRow, rowsFor(mesh), 0, GL_RG, GL_FLOAT, nullptr);
    glGenFramebuffers(1, &sums.target);
    glBindFramebuffer(GL_FRAMEBUFFER, sums.target);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, sums.texture, 0);
    glClearColor(0, 0, 0, 0);
    glClear(GL_COLOR_BUFFER_BIT);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    const double kMarginMetres = 0.001;
    sums.centre = (low + high) * 0.5;
    sums.radius = length(high - low) * 0.5 + kMarginMetres;
    return sums;
}

void OpennessBaker::addDirection(const IndexedMesh& mesh, OpennessSums& sums) const {
    const Vec3 toward = directionOnSphere(sums.directionsDone++);
    const Mat4 view = viewFittingSphere(toward, sums.centre, sums.radius);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, depthTexture_);
    drawDepth(mesh, view);
    addVisibleFrom(toward, mesh, view, sums.radius, sums.target);
}

void OpennessBaker::finish(IndexedMesh& mesh, OpennessSums& sums) const {
    glBindFramebuffer(GL_FRAMEBUFFER, sums.target);
    addOpennessAttribute(mesh, readOpennessFromBoundTarget(mesh));
    deleteSums(sums);
}

void OpennessBaker::bakeIntoAttribute(IndexedMesh& mesh, Vec3 low, Vec3 high) const {
    OpennessSums sums = beginOverSeveralFrames(mesh, low, high);
    while (sums.directionsDone < kDirections) addDirection(mesh, sums);
    finish(mesh, sums);
    glEnable(GL_DEPTH_TEST);
}

bool OpennessBaker::isDoneWithin(double milliseconds, IndexedMesh& mesh, OpennessSums& sums) const {
    using Clock = std::chrono::steady_clock;
    const Clock::time_point stopAt = Clock::now() + std::chrono::microseconds(static_cast<int>(milliseconds * 1000));
    while (sums.directionsDone < kDirections && Clock::now() < stopAt) {
        addDirection(mesh, sums);
        // Without it the work only queues up, and the window hangs on all of it later.
        glFinish();
    }
    const bool isDone = sums.directionsDone == kDirections;
    if (isDone) finish(mesh, sums);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glEnable(GL_DEPTH_TEST);
    return isDone;
}

}
