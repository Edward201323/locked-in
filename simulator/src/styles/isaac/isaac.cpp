// The default look, after NVIDIA Isaac Sim's viewport: a robot on a grid floor under soft studio light.
// Two passes: a shadow map, then the sky and every surface straight into the output.

#include "../gl_tools.h"
#include "../style.h"
#include "shaders.h"

namespace {

const int kShadowMapSize = 4096;
const Vec3 kTowardLight = normalize(Vec3{-0.45, -0.60, 0.70});

class IsaacStyle : public Style {
public:
    bool init(std::string& error) override;
    void render(const Frame& frame) override;

private:
    unsigned int surfaceProgram_ = 0, depthProgram_ = 0, skyProgram_ = 0;
    unsigned int shadowFramebuffer_ = 0, shadowTexture_ = 0, skyVertexArray_ = 0;
};

bool IsaacStyle::init(std::string& error) {
    using namespace isaac;
    const std::string version = kVersion, common = version + kCommon;
    surfaceProgram_ = linkProgram(version + kSurfaceVertex, common + kSurfaceFragment, error);
    skyProgram_ = linkProgram(version + kSkyVertex, common + kSkyFragment, error);
    depthProgram_ = linkProgram(version + kDepthVertex, version + kDepthFragment, error);
    if (!surfaceProgram_ || !skyProgram_ || !depthProgram_) return false;

    glGenTextures(1, &shadowTexture_);
    glBindTexture(GL_TEXTURE_2D, shadowTexture_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadowMapSize, kShadowMapSize, 0, GL_DEPTH_COMPONENT,
                 GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    const float lit[4] = {1, 1, 1, 1};
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, lit);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glGenFramebuffers(1, &shadowFramebuffer_);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowFramebuffer_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTexture_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        error = "could not create the shadow map";
        return false;
    }

    glGenVertexArrays(1, &skyVertexArray_);
    return true;
}

void IsaacStyle::render(const Frame& frame) {
    const Scene& scene = frame.scene;
    const double r = scene.shadowRadius;
    const Mat4 lightView = lookAt(scene.shadowCenter + kTowardLight * (2 * r), scene.shadowCenter, {0, 0, 1});
    const Mat4 lightViewProjection = orthographic(-r, r, -r, r, r, 3 * r) * lightView;

    glBindFramebuffer(GL_FRAMEBUFFER, shadowFramebuffer_);
    glViewport(0, 0, kShadowMapSize, kShadowMapSize);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 2.0f);
    glUseProgram(depthProgram_);
    setMatrix(depthProgram_, "uLightViewProjection", lightViewProjection);
    for (const DrawItem& item : frame.items) {
        if (item.role == Role::Ground) continue;
        setMatrix(depthProgram_, "uModel", item.model);
        drawMesh(frame.meshes[item.mesh]);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);

    glBindFramebuffer(GL_FRAMEBUFFER, frame.output);
    glViewport(0, 0, frame.width, frame.height);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    const Camera camera = cameraOf(scene, frame.width, frame.height, 0.03, 400);

    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glUseProgram(skyProgram_);
    setVector(skyProgram_, "uRight", camera.right * camera.reachX);
    setVector(skyProgram_, "uUp", camera.up * camera.reachY);
    setVector(skyProgram_, "uForward", camera.forward);
    glBindVertexArray(skyVertexArray_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);

    glUseProgram(surfaceProgram_);
    setMatrix(surfaceProgram_, "uViewProjection", camera.projection * camera.view);
    setMatrix(surfaceProgram_, "uLightViewProjection", lightViewProjection);
    setVector(surfaceProgram_, "uEye", scene.eye);
    setVector(surfaceProgram_, "uTowardLight", kTowardLight);
    setNumber(surfaceProgram_, "uShadowTexel", 2 * r / kShadowMapSize);
    setNumber(surfaceProgram_, "uShadowSoftness", 0.006 / (2 * r));
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, shadowTexture_);
    setInteger(surfaceProgram_, "uShadowMap", 0);
    for (const DrawItem& item : frame.items) {
        setMatrix(surfaceProgram_, "uModel", item.model);
        setVector(surfaceProgram_, "uColor", item.material.color);
        setNumber(surfaceProgram_, "uRoughness", item.material.roughness);
        setNumber(surfaceProgram_, "uMetallic", item.material.metallic);
        setInteger(surfaceProgram_, "uGrid", item.role == Role::Ground ? 1 : 0);
        drawMesh(frame.meshes[item.mesh]);
    }
}

const RegisterStyle registered({"isaac", "Isaac", 0, [] { return std::unique_ptr<Style>(new IsaacStyle); }, false});

}
