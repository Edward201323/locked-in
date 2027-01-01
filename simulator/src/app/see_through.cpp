#include "see_through.h"

#include <cstdio>
#include <string>
#include <utility>

#include "../styles/gl_tools.h"

namespace {

const Color kFits{0.16f, 0.80f, 0.33f, 0.62f};
const Color kMayFit{0.16f, 0.80f, 0.33f, 0.30f};
const Color kDoesNotFit{0.95f, 0.22f, 0.17f, 0.62f};
const double kBallSize = 0.6;
const float kBallCovers = 0.75f;

const char* const kVertex = R"(#version 410 core
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;
uniform mat4 uModel, uView, uProjection;
out vec3 vPosition, vNormal;
void main() {
    vec4 inRoom = uModel * vec4(aPosition, 1);
    vPosition = inRoom.xyz;
    vNormal = mat3(uModel) * aNormal;
    gl_Position = uProjection * uView * inRoom;
}
)";

const char* const kFragment = R"(#version 410 core
in vec3 vPosition, vNormal;
uniform vec3 uEye, uColor;
uniform float uAlpha;
out vec4 color;
void main() {
    vec3 normal = normalize(vNormal);
    vec3 toEye = normalize(uEye - vPosition);
    float facing = abs(dot(normal, toEye));
    float light = 0.62 + 0.38 * abs(dot(normal, normalize(vec3(0.35, -0.5, 0.8))));
    float edge = pow(1 - facing, 3);
    color = vec4(uColor * light * (1 - 0.35 * edge), mix(uAlpha, 0.92, edge));
}
)";

}

void SeeThrough::show(std::vector<Part> parts, Looks looks, const SceneItems& scene, const std::vector<double>& followerJoints, MeshList& meshes) {
    static const ScenePhysics kNoPhysics;
    for (Part& part : parts) {
        if (part.followsArm) part.joints = followerJoints;
        part.followsArm = false;
    }
    SceneLayout alone;
    alone.parts = std::move(parts);
    alone.floorZ = scene.shown.floorZ;
    if (shown_.armParts.empty()) shown_.armParts = scene.armParts;
    shown_.cables = scene.cables;
    followLayout(alone, kNoPhysics, meshes, shown_);
    listDrawItems(shown_, false, {}, items_);
    items_.pop_back();
    color_ = looks == Looks::Fits ? kFits : looks == Looks::MayFit ? kMayFit : kDoesNotFit;
}

void SeeThrough::showBall(const DrawItem& marker) {
    items_ = {marker};
    items_[0].model = marker.model * scaling({kBallSize, kBallSize, kBallSize});
    const Vec3 color = marker.material.color;
    color_ = {static_cast<float>(color.x), static_cast<float>(color.y), static_cast<float>(color.z), kBallCovers};
}

const SeeThrough::Uploaded& SeeThrough::uploaded(int meshIndex, const MeshList& meshes) {
    Uploaded& mesh = uploaded_[meshIndex];
    mesh.isInUse = true;
    if (mesh.vertexArray) return mesh;
    const std::vector<float>& vertices = meshes[meshIndex].vertices;
    mesh.vertexCount = static_cast<int>(vertices.size() / kFloatsPerVertex);
    glGenVertexArrays(1, &mesh.vertexArray);
    glGenBuffers(1, &mesh.buffer);
    glBindVertexArray(mesh.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.buffer);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_STATIC_DRAW);
    const int stride = static_cast<int>(kFloatsPerVertex * sizeof(float));
    for (const int attribute : {0, 1}) {
        glEnableVertexAttribArray(attribute);
        glVertexAttribPointer(attribute, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(attribute * kFloatsBeforeNormal * sizeof(float)));
    }
    return mesh;
}

void SeeThrough::forgetUnused() {
    for (auto known = uploaded_.begin(); known != uploaded_.end();) {
        Uploaded& mesh = known->second;
        if (std::exchange(mesh.isInUse, false)) {
            ++known;
            continue;
        }
        glDeleteVertexArrays(1, &mesh.vertexArray);
        glDeleteBuffers(1, &mesh.buffer);
        known = uploaded_.erase(known);
    }
}

void SeeThrough::drawAll(const std::vector<DrawItem>& items, const MeshList& meshes) {
    for (const DrawItem& item : items) {
        const Uploaded& mesh = uploaded(item.meshIndex, meshes);
        if (!mesh.vertexCount) continue;
        setMatrix(program_, "uModel", item.model);
        glBindVertexArray(mesh.vertexArray);
        glDrawArrays(GL_TRIANGLES, 0, mesh.vertexCount);
    }
}

void SeeThrough::draw(const PixelRect& place, const SceneView& from, const std::vector<DrawItem>& scene, const MeshList& meshes) {
    if (items_.empty()) {
        forgetUnused();
        return;
    }
    std::string error;
    if (!program_) program_ = linkProgram(kVertex, kFragment, error);
    if (!program_) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return;
    }
    if (!from.lens) {
        drawSharp(place, kWindowFramebuffer, from, scene, meshes);
    } else {
        const WidePicture wide = lensPass_.begin(from, place.width, place.height);
        glBindFramebuffer(GL_FRAMEBUFFER, wide.framebuffer);
        glClear(GL_COLOR_BUFFER_BIT);
        drawSharp({0, 0, wide.width, wide.height}, wide.framebuffer, wide.scene, scene, meshes);
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        if (!lensPass_.bendInto(place, from, error)) std::fprintf(stderr, "%s\n", error.c_str());
    }
    resetState();
    forgetUnused();
}

void SeeThrough::drawSharp(const PixelRect& place, unsigned int framebuffer, const SceneView& from, const std::vector<DrawItem>& scene, const MeshList& meshes) {
    const double kNear = 0.01, kFar = 30;
    const Camera camera = cameraOf(from, place.width, place.height, kNear, kFar);
    resetState();
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
    glViewport(place.left, place.bottom, place.width, place.height);
    glClear(GL_DEPTH_BUFFER_BIT);
    glUseProgram(program_);
    setMatrix(program_, "uView", camera.view);
    setMatrix(program_, "uProjection", camera.projection);
    setVector(program_, "uEye", from.eye);
    setVector(program_, "uColor", {color_.r, color_.g, color_.b});
    setNumber(program_, "uAlpha", color_.a);

    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1, 2);
    drawAll(scene, meshes);
    glDisable(GL_POLYGON_OFFSET_FILL);
    drawAll(items_, meshes);

    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    drawAll(items_, meshes);
    resetState();
}
