#include <algorithm>
#include <cmath>
#include <vector>

#include "../gl_tools.h"
#include "../style.h"
#include "geometry.h"
#include "light_rig.h"
#include "materials.h"
#include "openness.h"
#include "screws.h"
#include "shaders/arm.h"
#include "shaders/develop.h"
#include "shaders/light_passes.h"
#include "shaders/paper.h"
#include "shaders/shared.h"
#include "shaders/table.h"
#include "shadow_maps.h"
#include "targets.h"
#include "upload.h"

namespace {

using namespace studio;

const int kSoftboxTileSize = 320;
const int kDomeTileSize = 112;
const int kPatchSoftboxTileSize = 192;
const int kPatchDomeTileSize = 80;
const int kTableLightWidth = 520;
const int kTableLightHeight = 400;
const int kTableDomeDivisor = 4;
const int kPaperLightSize = 1152;
const int kArmAndObjectsShadowSize = 288;
const int kPatchLightSize = 512;
const int kEnvironmentWidth = 256;
const int kEnvironmentHeight = 128;
const int kEnvironmentLevels = 6;
const int kSamplesPerPixel = 4;
const int kReflectionDivisor = 3;
const int kGlowDivisor = 4;
const long kMostPixelsDrawnAtTwiceTheSize = 1500000;
const int kMostReflectionBoxes = 32;
const int kNoReflectionBox = -1;
const double kNearMetres = 0.03;
const double kFarMetres = 30;
const double kShadowEdgeSpacingPerHeightOfWholeSoftbox = 0.075;
const double kShadowEdgeSpacingPerHeight = kShadowEdgeSpacingPerHeightOfWholeSoftbox * kShadowCastingShareOfMainSoftbox;
const Vec3 kMeanPlywoodColor{0.535, 0.40, 0.265};

enum TextureUnit {
    kSoftboxShadowUnit,
    kDomeShadowUnit,
    kTableLightUnit,
    kPaperLightUnit,
    kEnvironmentUnit,
    kFirstScratchUnit,
    kSecondScratchUnit,
    kThirdScratchUnit,
    kPatchUnit,
};

struct Programs {
    unsigned int shadow = 0;
    unsigned int tableLight = 0;
    unsigned int paperLight = 0;
    unsigned int patchLight = 0;
    unsigned int environment = 0;
    unsigned int armShape = 0;
    unsigned int armLight = 0;
    unsigned int arm = 0;
    unsigned int table = 0;
    unsigned int paper = 0;
    unsigned int develop = 0;
};

struct ArmBuffers {
    bool isReflection;
    Target shapeTarget{};
    unsigned int normalAndSpreadShare = 0;
    unsigned int colorAndMetallic = 0;
    unsigned int depth = 0;
    TextureTarget litArm{};
};

struct ViewPoint {
    Mat4 viewProjection;
    Vec3 eye;
};

struct Box {
    Vec3 low{1e9, 1e9, 1e9};
    Vec3 high{-1e9, -1e9, -1e9};

    Vec3 middle() const { return (low + high) * 0.5; }
    Vec3 half() const { return (high - low) * 0.5; }
    bool operator==(const Box& other) const { return equal(low, other.low) && equal(high, other.high); }

private:
    static bool equal(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
};

struct PaperPatch {
    bool anyObjects = false;
    std::vector<DrawItem> objectsWhenLit;
    Vec3 fromTableCentre;
    Vec3 half;
    ShadowMaps shadows;
    Target measured;
    unsigned int lightTexture = 0;
    unsigned int blockerHeightTexture = 0;
    TextureTarget unblocked;
};

class StudioStyle : public Style {
public:
    bool init(std::string& error) override;
    void render(const Frame& frame) override;

private:
    bool makePrograms(std::string& error);
    void makeRawDepthSampler();
    void drawEnvironment();
    void prepareNewMeshes(const Frame& frame);
    void placeTable(const Frame& frame);

    void resize(int width, int height);
    void deleteSizedBuffers();
    void makeArmBuffers(ArmBuffers& buffers, int width, int height);
    void makeMultisampledPicture(int width, int height);

    void useScene(unsigned int program);
    void drawFullScreen();
    void drawStage(unsigned int program, int stage, const Target& into);
    void drawPart(const DrawItem& item);

    void updateLight(const Frame& frame);
    void castShadows(const Frame& frame, const ShadowMaps& maps, const std::vector<DrawItem>& casters);
    void drawCasters(const Target& tiles, int firstLight, int lightCount, const std::vector<DrawItem>& casters,
                     const std::vector<IndexedMesh>& meshes);
    void lightTable();
    void lightPaper();
    void updatePatch(const Frame& frame);
    void makePatchTargets();
    void lightPatch();

    void drawArmShape(const Frame& frame, const ArmBuffers& buffers, const ViewPoint& from);
    void lightArm(const ArmBuffers& buffers, const ViewPoint& from);

    void useCamera(unsigned int program, const Camera& camera, const ViewPoint& from);
    void drawArm(const Frame& frame, const Camera& camera, const ViewPoint& from);
    void drawTable(const Frame& frame, const Camera& camera, const ViewPoint& from);
    void drawPaper(const Camera& camera, const ViewPoint& from);
    std::vector<int> setReflectionBoxes(const Frame& frame);
    void setReflectionBox(const Frame& frame, const DrawItem& item, const Box& box, Vec3 towardLight, int index);
    void developPicture(const Frame& frame);

    Vec3 towardMainLight() const { return normalize(softboxes()[0].centre - table_.middle()); }
    double tableTop() const { return table_.high.z; }
    double paperHeight() const { return table_.low.z; }
    unsigned int textureNeverDrawnInto() const { return environmentTexture_; }

    Programs programs_;
    unsigned int noVertices_ = 0;
    unsigned int rawDepthSampler_ = 0;
    std::vector<LightPoint> lightPoints_;
    OpennessBaker openness_;

    std::vector<IndexedMesh> weldedMeshes_;
    std::vector<IndexedMesh> fineSimplifiedMeshes_;
    std::vector<IndexedMesh> coarseSimplifiedMeshes_;
    std::vector<IndexedMesh> screwMeshes_;
    std::vector<Vec3> printDirections_;
    IndexedMesh tableMesh_;

    Box table_{{0, 0, 0}, {0, 0, 0}};
    Box tableWhenPaperWasLit_;
    std::vector<DrawItem> itemsWhenLit_;
    ShadowMaps shadows_;
    TextureTarget tableDome_;
    TextureTarget tableSoftboxLightAndBlockerHeight_;
    TextureTarget tableLight_;
    TextureTarget paperLight_;
    TextureTarget unblockedByArmAndObjects_;
    PaperPatch patch_;
    unsigned int environmentTexture_ = 0;

    int width_ = 0;
    int height_ = 0;
    ArmBuffers direct_{false}, reflected_{true};
    Target multisampledPicture_;
    unsigned int pictureColorBuffer_ = 0;
    unsigned int pictureDepthBuffer_ = 0;
    TextureTarget resolvedPicture_, glow_;
};

Mat4 inverse(const Mat4& m) {
    double rows[4][8];
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            rows[row][column] = m.at(row, column);
            rows[row][column + 4] = row == column;
        }
    }
    for (int column = 0; column < 4; ++column) {
        int pivot = column;
        for (int row = column + 1; row < 4; ++row) {
            if (std::fabs(rows[row][column]) > std::fabs(rows[pivot][column])) pivot = row;
        }
        std::swap(rows[column], rows[pivot]);
        const double scale = 1 / rows[column][column];
        for (double& value : rows[column]) value *= scale;
        for (int row = 0; row < 4; ++row) {
            if (row == column) continue;
            const double factor = rows[row][column];
            for (int k = 0; k < 8; ++k) rows[row][k] -= factor * rows[column][k];
        }
    }
    Mat4 out;
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) out.at(row, column) = rows[row][column + 4];
    }
    return out;
}

void setDefaultsOfMissingAttributes() {
    const int kHeadPositionAndIsScrewAttribute = 2;
    const float kFullyOpen = 1;
    glVertexAttrib3f(kHeadPositionAndIsScrewAttribute, 0, 0, 0);
    glVertexAttrib1f(kOpennessAttribute, kFullyOpen);
}

void drawIndexed(const IndexedMesh& mesh) {
    glBindVertexArray(mesh.vertexArray);
    glDrawElements(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, nullptr);
}

bool isTable(const DrawItem& item) {
    return item.role == Role::Platform;
}

bool isObject(const DrawItem& item) {
    return item.role == Role::Object;
}

bool isMetalObject(const DrawItem& item) {
    return isObject(item) && item.material.metallic > 0;
}

bool areInSamePlaces(const std::vector<DrawItem>& a, const std::vector<DrawItem>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const DrawItem& itemA, const DrawItem& itemB) {
        return itemA.mesh == itemB.mesh && itemA.role == itemB.role &&
               std::equal(itemA.model.m, itemA.model.m + 16, itemB.model.m);
    });
}

std::vector<Vec3> boxCorners(const Frame& frame, const std::vector<DrawItem>& items) {
    std::vector<Vec3> corners;
    corners.reserve(8 * items.size());
    for (const DrawItem& item : items) {
        const Mesh& shape = frame.meshes[item.mesh].shape;
        for (double x : {shape.low.x, shape.high.x}) {
            for (double y : {shape.low.y, shape.high.y}) {
                for (double z : {shape.low.z, shape.high.z}) corners.push_back(transformPoint(item.model, {x, y, z}));
            }
        }
    }
    return corners;
}

Box boxAround(const std::vector<Vec3>& points) {
    Box box;
    for (const Vec3& point : points) {
        box.low = minPerAxis(box.low, point);
        box.high = maxPerAxis(box.high, point);
    }
    return box;
}

std::string glslConstant(const std::string& name, int value) {
    return "const int " + name + " = " + std::to_string(value) + ";\n";
}

std::string constantsSharedWithShaders() {
    return glslConstant("kSoftboxPoints", kSoftboxPoints) + glslConstant("kFirstPointBelow", kFirstPointBelow) +
           glslConstant("kLightPoints", kLightPoints) + glslConstant("kSoftboxTilesX", kSoftboxTilesX) +
           glslConstant("kSoftboxTilesY", kSoftboxTilesY) + glslConstant("kDomeTilesX", kDomeTilesX) +
           glslConstant("kDomeTilesY", kDomeTilesY) + glslConstant("kEnvironmentLevels", kEnvironmentLevels) +
           glslConstant("kMostReflectionBoxes", kMostReflectionBoxes);
}

bool StudioStyle::makePrograms(std::string& error) {
    struct ProgramSource {
        unsigned int& program;
        std::string vertex;
        std::string fragment;
    };
    const std::string version = kVersion + constantsSharedWithShaders();
    const std::string start = version + kCommon;
    const std::string lit = start + kLights + kLightFromBelow + kCollectLight;
    const std::string surroundings =
        std::string(kEnvironmentReflection) + kLightFromBelow + kObjectsOnPaper + kReflectionBoxes;
    const std::string screen = version + kFullScreenVertex;
    const std::string armVertex = version + kArmVertex;
    const ProgramSource sources[] = {
        {programs_.shadow, version + kLights + kShadowVertex, version + kNothingFragment},
        {programs_.tableLight, screen, lit + kBlockers + kTableLightFragment},
        {programs_.paperLight, screen, lit + kPaperLightFragment},
        {programs_.patchLight, screen, lit + kBlockers + kPatchLightFragment},
        {programs_.environment, screen, start + kEnvironmentFragment},
        {programs_.armShape, armVertex, start + kArmShapeFragment},
        {programs_.armLight, screen, lit + kObjectsOnPaper + kEnvironmentReflection + kArmLightFragment},
        {programs_.arm, armVertex, start + surroundings + kCamera + kArmFragment},
        {programs_.table, lit + kTableVertex, start + kEnvironmentReflection + kCamera + kTableFragment},
        {programs_.paper, screen, start + kObjectsOnPaper + kCamera + kPaperFragment},
        {programs_.develop, screen, start + kDevelopFragment},
    };
    for (const ProgramSource& source : sources) {
        source.program = linkProgram(source.vertex, source.fragment, error);
        if (!source.program) return false;
        const unsigned int lights = glGetUniformBlockIndex(source.program, "Lights");
        if (lights != GL_INVALID_INDEX) glUniformBlockBinding(source.program, lights, 0);
    }
    return true;
}

void StudioStyle::makeRawDepthSampler() {
    glGenSamplers(1, &rawDepthSampler_);
    glSamplerParameteri(rawDepthSampler_, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glSamplerParameteri(rawDepthSampler_, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glSamplerParameteri(rawDepthSampler_, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
}

bool StudioStyle::init(std::string& error) {
    if (!makePrograms(error) || !openness_.init(error)) return false;
    glGenVertexArrays(1, &noVertices_);
    lightPoints_ = lightPoints();
    shadows_ = makeShadowMaps(kSoftboxTileSize, kDomeTileSize);
    makeRawDepthSampler();
    tableDome_ = makeColorTarget(kTableLightWidth / kTableDomeDivisor, kTableLightHeight / kTableDomeDivisor,
                                 kHdrColor, GL_LINEAR);
    tableSoftboxLightAndBlockerHeight_ = makeColorTarget(kTableLightWidth, kTableLightHeight, kHdrColor, GL_LINEAR);
    tableLight_ = makeColorTarget(kTableLightWidth, kTableLightHeight, kHdrColor, GL_LINEAR_MIPMAP_LINEAR);
    paperLight_ = makeColorTarget(kPaperLightSize, kPaperLightSize, kHdrColor, GL_LINEAR_MIPMAP_LINEAR);
    unblockedByArmAndObjects_ = makeColorTarget(kArmAndObjectsShadowSize, kArmAndObjectsShadowSize, kHdrGray,
                                                GL_LINEAR_MIPMAP_LINEAR);
    generateMipmaps(tableLight_.texture);
    generateMipmaps(paperLight_.texture);
    generateMipmaps(unblockedByArmAndObjects_.texture);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        error = "could not create the light textures";
        return false;
    }
    drawEnvironment();
    return true;
}

void StudioStyle::drawEnvironment() {
    environmentTexture_ = makeTexture(kEnvironmentWidth, kEnvironmentHeight, kHdrColor, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, kEnvironmentLevels - 1);
    generateMipmaps(environmentTexture_);
    glUseProgram(programs_.environment);
    const std::vector<Softbox> boxes = softboxes();
    for (size_t i = 0; i < boxes.size(); ++i) {
        const std::string index = "[" + std::to_string(i) + "]";
        setVector(programs_.environment, ("uBoxCentre" + index).c_str(), boxes[i].centre);
        setVector(programs_.environment, ("uBoxHalfAcross" + index).c_str(), boxes[i].across);
        setVector(programs_.environment, ("uBoxHalfUp" + index).c_str(), boxes[i].up);
        setVector(programs_.environment, ("uBoxRadiance" + index).c_str(), boxes[i].radiance);
    }
    unsigned int framebuffer;
    glGenFramebuffers(1, &framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
    glDisable(GL_DEPTH_TEST);
    for (int level = 0; level < kEnvironmentLevels; ++level) {
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, environmentTexture_, level);
        glViewport(0, 0, kEnvironmentWidth >> level, kEnvironmentHeight >> level);
        setNumber(programs_.environment, "uRoughness", static_cast<double>(level) / (kEnvironmentLevels - 1));
        drawFullScreen();
    }
    glDeleteFramebuffers(1, &framebuffer);
}

void StudioStyle::prepareNewMeshes(const Frame& frame) {
    const double kFineCellMetres = 0.0025;
    const double kCoarseCellMetres = 0.009;
    for (size_t i = weldedMeshes_.size(); i < frame.meshes.size(); ++i) {
        const Mesh& shape = frame.meshes[i].shape;
        weldedMeshes_.push_back(uploadMesh(makeWelded(shape)));
        openness_.bakeIntoAttribute(weldedMeshes_.back(), shape.low, shape.high);
        fineSimplifiedMeshes_.push_back(uploadMesh(makeSimplified(shape, kFineCellMetres)));
        coarseSimplifiedMeshes_.push_back(uploadMesh(makeSimplified(shape, kCoarseCellMetres)));
        screwMeshes_.push_back(uploadMesh(makeScrews(shape)));
        printDirections_.push_back(printDirection(shape));
    }
}

void StudioStyle::placeTable(const Frame& frame) {
    const double kTableCornerRadiusMetres = 0.03;
    for (const DrawItem& item : frame.items) {
        if (!isTable(item)) continue;
        const Mesh& shape = frame.meshes[item.mesh].shape;
        if (!tableMesh_.vertexArray) tableMesh_ = uploadMesh(makePlinth(shape, kTableCornerRadiusMetres));
        table_.low = transformPoint(item.model, shape.low);
        table_.high = transformPoint(item.model, shape.high);
    }
}

void StudioStyle::deleteSizedBuffers() {
    for (ArmBuffers* buffers : {&direct_, &reflected_}) {
        glDeleteFramebuffers(1, &buffers->shapeTarget.framebuffer);
        for (unsigned int texture : {buffers->normalAndSpreadShare, buffers->colorAndMetallic, buffers->depth}) {
            glDeleteTextures(1, &texture);
        }
        deleteTextureTarget(buffers->litArm);
    }
    glDeleteFramebuffers(1, &multisampledPicture_.framebuffer);
    glDeleteRenderbuffers(1, &pictureColorBuffer_);
    glDeleteRenderbuffers(1, &pictureDepthBuffer_);
    deleteTextureTarget(resolvedPicture_);
    deleteTextureTarget(glow_);
}

void StudioStyle::makeArmBuffers(ArmBuffers& buffers, int width, int height) {
    buffers.normalAndSpreadShare = makeTexture(width, height, kPackedNormal, GL_NEAREST);
    buffers.depth = makeTexture(width, height, kExactDepth, GL_NEAREST);
    std::vector<unsigned int> colorTextures = {buffers.normalAndSpreadShare};
    if (buffers.isReflection) {
        buffers.colorAndMetallic = makeTexture(width, height, kByteColor, GL_NEAREST);
        colorTextures.push_back(buffers.colorAndMetallic);
    }
    buffers.shapeTarget = makeTarget(width, height, colorTextures, buffers.depth);
    buffers.litArm = makeColorTarget(width, height, kHdrColor, buffers.isReflection ? GL_LINEAR : GL_NEAREST);
}

void StudioStyle::makeMultisampledPicture(int width, int height) {
    glGenRenderbuffers(1, &pictureColorBuffer_);
    glBindRenderbuffer(GL_RENDERBUFFER, pictureColorBuffer_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, kSamplesPerPixel, GL_RGBA16F, width, height);
    glGenRenderbuffers(1, &pictureDepthBuffer_);
    glBindRenderbuffer(GL_RENDERBUFFER, pictureDepthBuffer_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, kSamplesPerPixel, GL_DEPTH_COMPONENT24, width, height);
    multisampledPicture_ = {0, width, height};
    glGenFramebuffers(1, &multisampledPicture_.framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, multisampledPicture_.framebuffer);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, pictureColorBuffer_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, pictureDepthBuffer_);
}

void StudioStyle::resize(int width, int height) {
    if (width == width_ && height == height_) return;
    width_ = width;
    height_ = height;
    deleteSizedBuffers();
    const int scale = static_cast<long>(width) * height <= kMostPixelsDrawnAtTwiceTheSize ? 2 : 1;
    const int drawnWidth = width * scale;
    const int drawnHeight = height * scale;
    makeArmBuffers(direct_, drawnWidth, drawnHeight);
    makeArmBuffers(reflected_, std::max(drawnWidth / kReflectionDivisor, 1),
                   std::max(drawnHeight / kReflectionDivisor, 1));
    makeMultisampledPicture(drawnWidth, drawnHeight);
    resolvedPicture_ = makeColorTarget(drawnWidth, drawnHeight, kHdrColor, GL_LINEAR);
    glow_ = makeColorTarget(std::max(drawnWidth / kGlowDivisor, 1), std::max(drawnHeight / kGlowDivisor, 1), kHdrColor,
                            GL_LINEAR_MIPMAP_LINEAR);
}

void StudioStyle::useScene(unsigned int program) {
    const Vec3 tableCentre = table_.middle();
    const Vec3 tableHalf = table_.half();
    glUseProgram(program);
    setNumber(program, "uTableTop", tableTop());
    setNumber(program, "uPaperHeight", paperHeight());
    setPair(program, "uTableCentre", tableCentre.x, tableCentre.y);
    setPair(program, "uTableHalf", tableHalf.x, tableHalf.y);
    useTexture(program, "uSoftboxShadows", kSoftboxShadowUnit, shadows_.softboxes.texture);
    useTexture(program, "uDomeShadows", kDomeShadowUnit, shadows_.dome.texture);
    useTexture(program, "uTableLight", kTableLightUnit, tableLight_.texture);
    useTexture(program, "uPaperLight", kPaperLightUnit, paperLight_.texture);
    useTexture(program, "uEnvironment", kEnvironmentUnit, environmentTexture_);
    setInteger(program, "uAnyObjectsOnPaper", patch_.anyObjects);
    useTexture(program, "uUnblockedOnPatch", kPatchUnit,
               patch_.anyObjects ? patch_.unblocked.texture : textureNeverDrawnInto());
    setPair(program, "uPatchFromTableCentre", patch_.fromTableCentre.x, patch_.fromTableCentre.y);
    setPair(program, "uPatchHalf", patch_.half.x, patch_.half.y);
}

void StudioStyle::drawFullScreen() {
    glBindVertexArray(noVertices_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void StudioStyle::drawStage(unsigned int program, int stage, const Target& into) {
    setInteger(program, "uStage", stage);
    drawInto(into);
    drawFullScreen();
}

void StudioStyle::drawPart(const DrawItem& item) {
    setDefaultsOfMissingAttributes();
    drawIndexed(weldedMeshes_[item.mesh]);
    const IndexedMesh& screws = screwMeshes_[item.mesh];
    if (item.role == Role::Printed && screws.indexCount) drawIndexed(screws);
}

void StudioStyle::drawCasters(const Target& tiles, int firstLight, int lightCount, const std::vector<DrawItem>& casters,
                              const std::vector<IndexedMesh>& meshes) {
    drawInto(tiles);
    glClear(GL_DEPTH_BUFFER_BIT);
    setInteger(programs_.shadow, "uFirst", firstLight);
    for (const DrawItem& item : casters) {
        const IndexedMesh& mesh = meshes[item.mesh];
        setMatrix(programs_.shadow, "uModel", item.model);
        glBindVertexArray(mesh.vertexArray);
        glDrawElementsInstanced(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, nullptr, lightCount);
    }
}

void StudioStyle::castShadows(const Frame& frame, const ShadowMaps& maps, const std::vector<DrawItem>& casters) {
    const std::vector<Vec3> corners = boxCorners(frame, casters);
    const Vec3 centre = boxAround(corners).middle();
    double radius = 0.01;
    for (const Vec3& corner : corners) radius = std::max(radius, length(corner - centre));
    aimAndBindLights(maps, lightPoints_, centre, radius);

    glUseProgram(programs_.shadow);
    const int tiles = glGetUniformLocation(programs_.shadow, "uTiles");
    glUniform2i(tiles, kSoftboxTilesX, kSoftboxTilesY);
    drawCasters(maps.softboxes.target, 0, kSoftboxPoints, casters, fineSimplifiedMeshes_);
    glUniform2i(tiles, kDomeTilesX, kDomeTilesY);
    drawCasters(maps.dome.target, kSoftboxPoints, kDomePoints + kBelowPoints, casters, coarseSimplifiedMeshes_);
}

void StudioStyle::lightTable() {
    const unsigned int program = programs_.tableLight;
    enum Stage { kDomeStage, kSoftboxStage, kSmoothStage };
    glDisable(GL_DEPTH_TEST);
    useScene(program);
    setNumber(program, "uShadowEdgeSpacingPerHeight", kShadowEdgeSpacingPerHeight);
    useTexture(program, "uTableLight", kTableLightUnit, textureNeverDrawnInto());
    useTexture(program, "uDomeOnTable", kFirstScratchUnit, textureNeverDrawnInto());
    useTexture(program, "uSoftboxLightAndBlockerHeight", kSecondScratchUnit, textureNeverDrawnInto());
    useTexture(program, "uSoftboxDepths", kThirdScratchUnit, shadows_.softboxes.texture);
    glBindSampler(kThirdScratchUnit, rawDepthSampler_);
    drawStage(program, kDomeStage, tableDome_.target);
    drawStage(program, kSoftboxStage, tableSoftboxLightAndBlockerHeight_.target);
    useTexture(program, "uDomeOnTable", kFirstScratchUnit, tableDome_.texture);
    useTexture(program, "uSoftboxLightAndBlockerHeight", kSecondScratchUnit,
               tableSoftboxLightAndBlockerHeight_.texture);
    drawStage(program, kSmoothStage, tableLight_.target);
    glBindSampler(kThirdScratchUnit, 0);
    generateMipmaps(tableLight_.texture);
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::lightPaper() {
    const unsigned int program = programs_.paperLight;
    enum Stage { kArmAndObjectsStage, kOnlyTableStage };
    const bool tableHasMoved = !(table_ == tableWhenPaperWasLit_);
    glDisable(GL_DEPTH_TEST);
    useScene(program);
    useTexture(program, "uPaperLight", kPaperLightUnit, textureNeverDrawnInto());
    drawStage(program, kArmAndObjectsStage, unblockedByArmAndObjects_.target);
    if (tableHasMoved) drawStage(program, kOnlyTableStage, paperLight_.target);
    generateMipmaps(unblockedByArmAndObjects_.texture);
    if (tableHasMoved) generateMipmaps(paperLight_.texture);
    tableWhenPaperWasLit_ = table_;
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::makePatchTargets() {
    patch_.shadows = makeShadowMaps(kPatchSoftboxTileSize, kPatchDomeTileSize);
    patch_.lightTexture = makeTexture(kPatchLightSize, kPatchLightSize, kHdrColor, GL_LINEAR);
    patch_.blockerHeightTexture = makeTexture(kPatchLightSize, kPatchLightSize, kHdrGray, GL_LINEAR);
    patch_.measured =
        makeTarget(kPatchLightSize, kPatchLightSize, {patch_.lightTexture, patch_.blockerHeightTexture}, 0);
    patch_.unblocked = makeColorTarget(kPatchLightSize, kPatchLightSize, kHdrGray, GL_LINEAR);
}

void StudioStyle::updatePatch(const Frame& frame) {
    const double kBelowTopMetres = 0.001;
    std::vector<DrawItem> objects;
    for (const DrawItem& item : frame.items) {
        if (!isObject(item)) continue;
        if (boxAround(boxCorners(frame, {item})).low.z < tableTop() - kBelowTopMetres) objects.push_back(item);
    }
    patch_.anyObjects = !objects.empty();
    if (!patch_.anyObjects || areInSamePlaces(objects, patch_.objectsWhenLit)) return;
    patch_.objectsWhenLit = objects;
    if (!patch_.unblocked.texture) makePatchTargets();
    castShadows(frame, patch_.shadows, objects);

    const double kLongestShadowPerHeight = 1.6;
    const double kMarginMetres = 0.03;
    const Box box = boxAround(boxCorners(frame, objects));
    const double margin = kMarginMetres + kLongestShadowPerHeight * std::max(box.high.z - paperHeight(), 0.0);
    patch_.fromTableCentre = box.middle() - table_.middle();
    patch_.half = box.half() + Vec3{margin, margin, 0};
    lightPatch();
    bindLightBuffer(shadows_);
}

void StudioStyle::lightPatch() {
    const unsigned int program = programs_.patchLight;
    enum Stage { kMeasureStage, kSmoothStage };
    glDisable(GL_DEPTH_TEST);
    useScene(program);
    setNumber(program, "uShadowEdgeSpacingPerHeight", kShadowEdgeSpacingPerHeight);
    useTexture(program, "uSoftboxShadows", kSoftboxShadowUnit, patch_.shadows.softboxes.texture);
    useTexture(program, "uDomeShadows", kDomeShadowUnit, patch_.shadows.dome.texture);
    useTexture(program, "uLightWithAndWithoutObjects", kFirstScratchUnit, textureNeverDrawnInto());
    useTexture(program, "uBlockerHeights", kSecondScratchUnit, textureNeverDrawnInto());
    useTexture(program, "uSoftboxDepths", kThirdScratchUnit, patch_.shadows.softboxes.texture);
    glBindSampler(kThirdScratchUnit, rawDepthSampler_);
    drawStage(program, kMeasureStage, patch_.measured);
    useTexture(program, "uLightWithAndWithoutObjects", kFirstScratchUnit, patch_.lightTexture);
    useTexture(program, "uBlockerHeights", kSecondScratchUnit, patch_.blockerHeightTexture);
    drawStage(program, kSmoothStage, patch_.unblocked.target);
    glBindSampler(kThirdScratchUnit, 0);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::updateLight(const Frame& frame) {
    if (areInSamePlaces(frame.items, itemsWhenLit_)) return;
    itemsWhenLit_ = frame.items;
    std::vector<DrawItem> casters;
    for (const DrawItem& item : frame.items) {
        if (!isTable(item)) casters.push_back(item);
    }
    castShadows(frame, shadows_, casters);
    lightTable();
    lightPaper();
    updatePatch(frame);
}

void StudioStyle::drawArmShape(const Frame& frame, const ArmBuffers& buffers, const ViewPoint& from) {
    const unsigned int program = programs_.armShape;
    drawInto(buffers.shapeTarget);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    useScene(program);
    setMatrix(program, "uViewProjection", from.viewProjection);
    setVector(program, "uEye", from.eye);
    setInteger(program, "uIsReflection", buffers.isReflection);
    for (const DrawItem& item : frame.items) {
        if (isTable(item)) continue;
        const Material material = photographed(item);
        setMatrix(program, "uModel", item.model);
        setVector(program, "uColor", material.color);
        setNumber(program, "uMetallic", material.metallic);
        if (buffers.isReflection) {
            drawIndexed(fineSimplifiedMeshes_[item.mesh]);
        } else {
            drawPart(item);
        }
    }
}

void StudioStyle::lightArm(const ArmBuffers& buffers, const ViewPoint& from) {
    const unsigned int program = programs_.armLight;
    glDisable(GL_DEPTH_TEST);
    drawInto(buffers.litArm.target);
    useScene(program);
    useTexture(program, "uShapeNormalAndSpreadShare", kFirstScratchUnit, buffers.normalAndSpreadShare);
    if (buffers.isReflection) {
        useTexture(program, "uShapeColorAndMetallic", kSecondScratchUnit, buffers.colorAndMetallic);
    }
    useTexture(program, "uShapeDepth", kThirdScratchUnit, buffers.depth);
    setMatrix(program, "uUnproject", inverse(from.viewProjection));
    setVector(program, "uEye", from.eye);
    setInteger(program, "uIsReflection", buffers.isReflection);
    drawFullScreen();
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::setReflectionBox(const Frame& frame, const DrawItem& item, const Box& box, Vec3 towardLight,
                                    int index) {
    const unsigned int program = programs_.arm;
    const Mesh& shape = frame.meshes[item.mesh].shape;
    const double diagonal = std::hypot(box.high.x - box.low.x, box.high.y - box.low.y);
    const double kGapMetres = 0.01;
    const double distanceInFront = kGapMetres + 0.5 * diagonal / std::hypot(towardLight.x, towardLight.y);
    const Vec3 groundLightingBox = box.middle() - table_.middle() + towardLight * distanceInFront;
    const Vec3 middle = (shape.low + shape.high) * 0.5;
    const Vec3 half = (shape.high - shape.low) * 0.5;
    const Vec3 color = isTable(item) ? kMeanPlywoodColor : photographed(item).color;

    const std::string at = "[" + std::to_string(index) + "]";
    setMatrix(program, ("uWorldToReflectionBox" + at).c_str(), inverse(item.model * translation(middle)));
    glUniform4f(glGetUniformLocation(program, ("uReflectionBoxHalfSizeAndIsTable" + at).c_str()),
                static_cast<float>(half.x), static_cast<float>(half.y), static_cast<float>(half.z), isTable(item));
    setVector(program, ("uReflectionBoxColor" + at).c_str(), color);
    setPair(program, ("uGroundLightingReflectionBox" + at).c_str(), groundLightingBox.x, groundLightingBox.y);
}

std::vector<int> StudioStyle::setReflectionBoxes(const Frame& frame) {
    const double kArmFootHeightMetres = 0.01;
    const Vec3 towardLight = towardMainLight();
    std::vector<int> boxOfItem(frame.items.size(), kNoReflectionBox);
    int count = 0;
    auto addBoxOfItem = [&](size_t i) {
        if (count == kMostReflectionBoxes) return;
        const DrawItem& item = frame.items[i];
        const Box box = boxAround(boxCorners(frame, {item}));
        const bool isArm = !isObject(item) && !isTable(item);
        if (isArm && box.low.z > tableTop() + kArmFootHeightMetres) return;
        setReflectionBox(frame, item, box, towardLight, count);
        boxOfItem[i] = count;
        ++count;
    };
    for (size_t i = 0; i < frame.items.size(); ++i) {
        if (isObject(frame.items[i])) addBoxOfItem(i);
    }
    for (size_t i = 0; i < frame.items.size(); ++i) {
        if (!isObject(frame.items[i])) addBoxOfItem(i);
    }
    setInteger(programs_.arm, "uReflectionBoxCount", count);
    return boxOfItem;
}

void StudioStyle::useCamera(unsigned int program, const Camera& camera, const ViewPoint& from) {
    useScene(program);
    setVector(program, "uEye", from.eye);
    setVector(program, "uForward", camera.forward);
    setMatrix(program, "uViewProjection", from.viewProjection);
    setPair(program, "uPictureSize", multisampledPicture_.width, multisampledPicture_.height);
}

void StudioStyle::drawArm(const Frame& frame, const Camera& camera, const ViewPoint& from) {
    const unsigned int program = programs_.arm;
    useCamera(program, camera, from);
    useTexture(program, "uShapeNormalAndSpreadShare", kFirstScratchUnit, direct_.normalAndSpreadShare);
    useTexture(program, "uArmLightAndUnblockedHighlight", kSecondScratchUnit, direct_.litArm.texture);
    useTexture(program, "uShapeDepth", kThirdScratchUnit, direct_.depth);
    setPair(program, "uDepthRange", kNearMetres, kFarMetres);
    setVector(program, "uTowardMainLight", towardMainLight());
    std::vector<int> reflectionBoxOfItem;
    if (std::any_of(frame.items.begin(), frame.items.end(), isMetalObject)) {
        reflectionBoxOfItem = setReflectionBoxes(frame);
    }

    for (size_t i = 0; i < frame.items.size(); ++i) {
        const DrawItem& item = frame.items[i];
        if (isTable(item)) continue;
        const Material material = photographed(item);
        if (isMetalObject(item)) setInteger(program, "uOwnReflectionBox", reflectionBoxOfItem[i]);
        setMatrix(program, "uModel", item.model);
        setVector(program, "uColor", material.color);
        setVector(program, "uPrintedAlong", item.role == Role::Printed ? printDirections_[item.mesh] : Vec3{0, 0, 0});
        setNumber(program, "uRoughness", material.roughness);
        setInteger(program, "uIsServo", item.role == Role::Servo);
        setInteger(program, "uIsObject", isObject(item));
        setNumber(program, "uMetallic", material.metallic);
        drawPart(item);
    }
}

void StudioStyle::drawTable(const Frame& frame, const Camera& camera, const ViewPoint& from) {
    const unsigned int program = programs_.table;
    useCamera(program, camera, from);
    useTexture(program, "uTableTopLight", kTableLightUnit, tableLight_.texture);
    useTexture(program, "uReflectionAndHeight", kFirstScratchUnit, reflected_.litArm.texture);
    setInteger(program, "uGrid", frame.scene.tableGrid);
    for (const DrawItem& item : frame.items) {
        if (!isTable(item)) continue;
        setMatrix(program, "uModel", item.model);
        drawIndexed(tableMesh_);
    }
}

void StudioStyle::drawPaper(const Camera& camera, const ViewPoint& from) {
    const unsigned int program = programs_.paper;
    useCamera(program, camera, from);
    useTexture(program, "uPaperLit", kPaperLightUnit, paperLight_.texture);
    useTexture(program, "uUnblockedByArmAndObjects", kFirstScratchUnit, unblockedByArmAndObjects_.texture);
    setVector(program, "uRight", camera.right * camera.reachX);
    setVector(program, "uUp", camera.up * camera.reachY);
    glDepthFunc(GL_LEQUAL);
    drawFullScreen();
    glDepthFunc(GL_LESS);
}

void copyPicture(const Target& from, const Target& to, GLenum filter) {
    glBindFramebuffer(GL_READ_FRAMEBUFFER, from.framebuffer);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, to.framebuffer);
    glBlitFramebuffer(0, 0, from.width, from.height, 0, 0, to.width, to.height, GL_COLOR_BUFFER_BIT, filter);
}

void StudioStyle::developPicture(const Frame& frame) {
    const unsigned int program = programs_.develop;
    const int kPictureUnit = 0;
    const int kGlowUnit = 1;
    copyPicture(multisampledPicture_, resolvedPicture_.target, GL_NEAREST);
    copyPicture(resolvedPicture_.target, glow_.target, GL_LINEAR);

    glBindFramebuffer(GL_FRAMEBUFFER, frame.output);
    glViewport(0, 0, frame.width, frame.height);
    glDisable(GL_DEPTH_TEST);
    generateMipmaps(glow_.texture);
    glUseProgram(program);
    useTexture(program, "uResolvedPicture", kPictureUnit, resolvedPicture_.texture);
    useTexture(program, "uGlow", kGlowUnit, glow_.texture);
    setPair(program, "uPictureSize", frame.width, frame.height);
    drawFullScreen();
}

void StudioStyle::render(const Frame& frame) {
    prepareNewMeshes(frame);
    placeTable(frame);
    resize(frame.width, frame.height);
    updateLight(frame);

    const Camera camera = cameraOf(frame.scene, frame.width, frame.height, kNearMetres, kFarMetres);
    const ViewPoint direct{camera.projection * camera.view, frame.scene.eye};
    const Mat4 mirror = translation({0, 0, 2 * tableTop()}) * scaling({1, 1, -1});
    const ViewPoint reflected{direct.viewProjection * mirror, transformPoint(mirror, direct.eye)};
    drawArmShape(frame, direct_, direct);
    lightArm(direct_, direct);
    drawArmShape(frame, reflected_, reflected);
    lightArm(reflected_, reflected);

    drawInto(multisampledPicture_);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    drawArm(frame, camera, direct);
    drawTable(frame, camera, direct);
    drawPaper(camera, direct);
    developPicture(frame);
}

const RegisterStyle registered({"studio", "Studio", 4, [] { return std::unique_ptr<Style>(new StudioStyle); }});

}
