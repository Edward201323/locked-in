#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <vector>

#include "../../table_form.h"
#include "../gl_tools.h"
#include "../lens_pass.h"
#include "../style.h"
#include "drawn_paper.h"
#include "geometry.h"
#include "light_rig.h"
#include "materials.h"
#include "openness.h"
#include "patterns_source.h"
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
const int kSlabLightWidth = 520;
const int kSlabLightHeight = 400;
const int kMostStandBlocks = 8;
const int kTableDomeDivisor = 4;
const int kPaperLightSize = 1152;
const int kCoarsePaperDivisor = 3;
const int kArmAndObjectsShadowSize = 288;
const int kPatchLightSize = 512;
const int kEnvironmentWidth = 256;
const int kEnvironmentHeight = 128;
const int kEnvironmentLevels = 6;
const int kEnvironmentRays = 1024;
const int kCoarseEnvironmentRays = 128;
const int kSamplesPerPixel = 4;
const int kReflectionDivisor = 3;
const int kGlowDivisor = 4;
const long kMostPixelsDrawnAtTwiceTheSize = 1500000;
const int kMostReflectionBoxes = 32;
const int kNoReflectionBox = -1;
const double kNearMetres = 0.03;
const double kFarMetres = 30;
const Vec3 kLinoleumColor{0.115, 0.118, 0.122};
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
    kDrawnPaperUnit,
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

struct PreparedMesh {
    IndexedMesh welded, fineSimplified, coarseSimplified, screws;
    Vec3 printDirection;
    bool canBeForgotten = false;
    std::optional<OpennessSums> unfinishedOpenness;
};

struct Ground {
    bool hasTable = false, isOpenBelow = false;
    Vec3 tableCentre, tableHalf, tableAcross{1, 0, 0};
    double tableTop = 0, tableThickness = 0;
    Vec3 tableColor;
    Box room{{0, 0, 0}, {0, 0, 0}};

    double paperHeight() const { return room.low.z; }
    bool operator==(const Ground& other) const {
        return hasTable == other.hasTable && isOpenBelow == other.isOpenBelow &&
               length(tableCentre - other.tableCentre) == 0 && length(tableHalf - other.tableHalf) == 0 &&
               length(tableAcross - other.tableAcross) == 0 && tableTop == other.tableTop &&
               tableThickness == other.tableThickness && length(tableColor - other.tableColor) == 0 && room == other.room;
    }
};

struct PaperPatch {
    bool anyObjects = false;
    std::vector<DrawItem> objectsWhenLit;
    Ground groundWhenLit;
    Vec3 fromPaperCentre;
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
    void makeTableLight(int width, int height);
    void makeEnvironment();
    void drawEnvironment();
    enum class LightDetail { Coarse, Full };
    void followLight(const Frame& frame);
    void switchLight(LightDetail detail);
    void forgetUnusedMeshes(const Frame& frame);
    void prepareNewMeshes(const Frame& frame);
    void goOnWithOpenness();
    void placeGround(const Frame& frame);
    void fitTableLight();
    void setStandBlocks(unsigned int program);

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
                     IndexedMesh PreparedMesh::* simplified);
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
    void renderWithoutLens(const Frame& frame);
    void developPicture(const Frame& frame);

    bool patchHoldsAllShadows() const { return rig_->softboxes[0].spot.shareOfPower == 1; }
    Vec3 towardMainLight() const {
        Vec3 from = ground_.room.middle();
        if (ground_.isOpenBelow) from.z = ground_.tableTop;
        return normalize(rig_->softboxes[0].centre - from);
    }
    unsigned int textureNeverDrawnInto() const { return environmentTexture_; }

    Programs programs_;
    unsigned int noVertices_ = 0;
    unsigned int rawDepthSampler_ = 0;
    std::optional<LightRig> rig_;
    int rigIndex_ = 0;
    std::optional<Vec3> lampOfRig_;
    double lampMovedAt_ = 0;
    bool isLightCoarse_ = false;
    std::vector<LightPoint> lightPoints_;
    OpennessBaker openness_;

    std::map<int, PreparedMesh> prepared_;
    std::map<int, IndexedMesh> tableMeshes_;
    DrawnPapers drawnPapers_;

    Ground ground_;
    std::optional<Ground> groundWhenPaperWasLit_;
    std::vector<DrawItem> itemsWhenLit_;
    ShadowMaps shadows_;
    TextureTarget tableDome_;
    TextureTarget tableSoftboxLightAndBlockerHeight_;
    TextureTarget tableLight_;
    TextureTarget paperLight_, coarsePaperLight_;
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
    LensPass lensPass_;
    unsigned int drawnInto_ = kWindowFramebuffer;
};

void setDefaultsOfMissingAttributes() {
    const float kFullyOpen = 1;
    glVertexAttrib3f(kHeadPositionAndIsScrewAttribute, 0, 0, 0);
    glVertexAttrib1f(kOpennessAttribute, kFullyOpen);
}

void drawIndexed(const IndexedMesh& mesh) {
    glBindVertexArray(mesh.vertexArray);
    glDrawElements(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, nullptr);
}

void copyPicture(const Target& from, const Target& to, GLenum filter) {
    glBindFramebuffer(GL_READ_FRAMEBUFFER, from.framebuffer);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, to.framebuffer);
    glBlitFramebuffer(0, 0, from.width, from.height, 0, 0, to.width, to.height, GL_COLOR_BUFFER_BIT, filter);
}

bool isPlatform(const DrawItem& item) {
    return item.role == Role::Platform;
}

bool hasTriangles(const Mesh& mesh) {
    return !mesh.vertices.empty();
}

bool isObject(const DrawItem& item) {
    return item.role == Role::Object || isTableStand(item);
}

bool isMetalObject(const DrawItem& item) {
    return isObject(item) && item.material.metallic > 0;
}

bool areInSamePlaces(const std::vector<DrawItem>& a, const std::vector<DrawItem>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const DrawItem& itemA, const DrawItem& itemB) {
        return itemA.meshIndex == itemB.meshIndex && itemA.role == itemB.role &&
               std::equal(itemA.model.m, itemA.model.m + 16, itemB.model.m);
    });
}

Mat4 normalModelOf(const DrawItem& item) {
    if (!isObject(item)) return item.model;
    const Mat4 inverted = inverse(item.model);
    Mat4 transposed;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) transposed.at(row, column) = inverted.at(column, row);
    }
    return transposed;
}

std::vector<Vec3> boxCorners(const Frame& frame, const std::vector<DrawItem>& items) {
    std::vector<Vec3> corners;
    corners.reserve(8 * items.size());
    for (const DrawItem& item : items) {
        const Mesh& shape = frame.meshes[item.meshIndex];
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

std::string glslConstant(const std::string& name, double value) {
    return "const float " + name + " = " + std::to_string(value) + ";\n";
}

std::string constantsSharedWithShaders() {
    return glslConstant("kMostSoftboxes", kMostSoftboxes) + glslConstant("kSoftboxPoints", kSoftboxPoints) +
           glslConstant("kFirstPointBelow", kFirstPointBelow) +
           glslConstant("kLightPoints", kLightPoints) + glslConstant("kSoftboxTilesX", kSoftboxTilesX) +
           glslConstant("kSoftboxTilesY", kSoftboxTilesY) + glslConstant("kDomeTilesX", kDomeTilesX) +
           glslConstant("kDomeTilesY", kDomeTilesY) + glslConstant("kEnvironmentLevels", kEnvironmentLevels) +
           glslConstant("kMostReflectionBoxes", kMostReflectionBoxes) +
           glslConstant("kTableCornerRadiusMetres", kTableCornerRadiusMetres) +
           glslConstant("kMostStandBlocks", kMostStandBlocks) +
           glslConstant("kWoodGrain", static_cast<int>(Pattern::WoodGrain)) +
           glslConstant("kSharpenedWood", static_cast<int>(Pattern::SharpenedWood)) +
           glslConstant("kOak", static_cast<int>(Pattern::Oak)) +
           glslConstant("kPrintLines", static_cast<int>(Pattern::PrintLines)) +
           glslConstant("kLinoleum", static_cast<int>(Pattern::Linoleum)) +
           glslConstant("kPaperSheets", static_cast<int>(Pattern::Paper)) +
           glslConstant("kCable", static_cast<int>(Pattern::Cable)) +
           glslConstant("kNoGrid", static_cast<int>(GridLines::On::Nothing)) +
           glslConstant("kGridOnTop", static_cast<int>(GridLines::On::Top)) +
           glslConstant("kBrushed", static_cast<int>(Pattern::Brushed)) +
           glslConstant("kPaperCurveRadiusMetres", kPaperCurveRadiusMetres);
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
        std::string(kEnvironmentReflection) + kLightFromBelow + kMeetingWithPaper + kObjectsOnPaper + kReflectionBoxes;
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
        {programs_.arm, armVertex, start + surroundings + kCamera + kPatterns + kArmFragment},
        {programs_.table, lit + kTableVertex, start + kEnvironmentReflection + kCamera + kPatterns + kTableFragment},
        {programs_.paper, screen, start + kMeetingWithPaper + kObjectsOnPaper + kCamera + kPaperFragment},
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
    shadows_ = makeShadowMaps(kSoftboxTileSize, kDomeTileSize);
    makeRawDepthSampler();
    makeTableLight(kSlabLightWidth, kSlabLightHeight);
    paperLight_ = makeColorTarget(kPaperLightSize, kPaperLightSize, kHdrColor, GL_LINEAR_MIPMAP_LINEAR);
    coarsePaperLight_ = makeColorTarget(kPaperLightSize / kCoarsePaperDivisor, kPaperLightSize / kCoarsePaperDivisor, kHdrColor, GL_LINEAR);
    unblockedByArmAndObjects_ = makeColorTarget(kArmAndObjectsShadowSize, kArmAndObjectsShadowSize, kHdrGray,
                                                GL_LINEAR_MIPMAP_LINEAR);
    generateMipmaps(paperLight_.texture);
    generateMipmaps(unblockedByArmAndObjects_.texture);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        error = "could not create the light textures";
        return false;
    }
    makeEnvironment();
    return true;
}

void StudioStyle::makeTableLight(int width, int height) {
    tableDome_ = makeColorTarget(width / kTableDomeDivisor, height / kTableDomeDivisor, kHdrColor, GL_LINEAR);
    tableSoftboxLightAndBlockerHeight_ = makeColorTarget(width, height, kHdrColor, GL_LINEAR);
    tableLight_ = makeColorTarget(width, height, kHdrColor, GL_LINEAR_MIPMAP_LINEAR);
    generateMipmaps(tableLight_.texture);
}

void StudioStyle::fitTableLight() {
    const double kFinestMetres = 0.0015, kMostPixelsAtFullFrameRate = 280000;
    int width = kSlabLightWidth, height = kSlabLightHeight;
    if (ground_.isOpenBelow) {
        const double wide = 2 * ground_.tableHalf.x, deep = 2 * ground_.tableHalf.y;
        const double pixelMetres = std::max(kFinestMetres, std::sqrt(wide * deep / kMostPixelsAtFullFrameRate));
        const auto pixelsAlong = [&](double metres) {
            return kTableDomeDivisor * std::max(static_cast<int>(std::ceil(metres / pixelMetres / kTableDomeDivisor)), 2);
        };
        width = pixelsAlong(wide);
        height = pixelsAlong(deep);
    }
    const Target& now = tableLight_.target;
    if (now.width == width && now.height == height) return;
    for (TextureTarget* const target : {&tableDome_, &tableSoftboxLightAndBlockerHeight_, &tableLight_}) deleteTextureTarget(*target);
    makeTableLight(width, height);
    itemsWhenLit_.clear();
}

void StudioStyle::makeEnvironment() {
    environmentTexture_ = makeTexture(kEnvironmentWidth, kEnvironmentHeight, kHdrColor, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, kEnvironmentLevels - 1);
    generateMipmaps(environmentTexture_);
}

void StudioStyle::followLight(const Frame& frame) {
    const double kLampRestsAfterSeconds = 0.25;
    const SceneView& scene = frame.scene;
    const bool isSameRig = rig_ && rigIndex_ == scene.lightRigIndex;
    const bool lampIsThere = scene.lampAt.has_value() == lampOfRig_.has_value() &&
                             (!scene.lampAt || length(*scene.lampAt - *lampOfRig_) == 0);
    if (isSameRig && lampIsThere) {
        const bool lampRests = std::fabs(frame.seconds - lampMovedAt_) > kLampRestsAfterSeconds;
        if (isLightCoarse_ && lampRests) switchLight(LightDetail::Full);
        return;
    }
    rig_ = lightRigWithLampAt(scene.lightRigIndex, scene.lampAt);
    rigIndex_ = scene.lightRigIndex;
    lampOfRig_ = scene.lampAt;
    lampMovedAt_ = frame.seconds;
    switchLight(isSameRig ? LightDetail::Coarse : LightDetail::Full);
}

void StudioStyle::switchLight(LightDetail detail) {
    isLightCoarse_ = detail == LightDetail::Coarse;
    lightPoints_ = lightPoints(*rig_);
    drawEnvironment();
    itemsWhenLit_.clear();
    groundWhenPaperWasLit_.reset();
    patch_.objectsWhenLit.clear();
}

void StudioStyle::drawEnvironment() {
    glUseProgram(programs_.environment);
    setVector(programs_.environment, "uSkyColor", rig_->skyColor);
    setNumber(programs_.environment, "uSkyAtHorizon", rig_->skyAtHorizon);
    setNumber(programs_.environment, "uSkyAddedOverhead", rig_->skyAddedOverhead);
    setVector(programs_.environment, "uLightOnMiddleOverUsual", lightOnMiddle(*rig_));
    setInteger(programs_.environment, "uRays", isLightCoarse_ ? kCoarseEnvironmentRays : kEnvironmentRays);
    const std::vector<Softbox>& boxes = rig_->softboxes;
    setInteger(programs_.environment, "uBoxCount", static_cast<int>(boxes.size()));
    for (size_t i = 0; i < boxes.size(); ++i) {
        const std::string index = "[" + std::to_string(i) + "]";
        setVector(programs_.environment, ("uBoxCentre" + index).c_str(), boxes[i].centre);
        setVector(programs_.environment, ("uBoxHalfAcross" + index).c_str(), boxes[i].halfAcross);
        setVector(programs_.environment, ("uBoxHalfUp" + index).c_str(), boxes[i].halfUp);
        setVector(programs_.environment, ("uBoxRadiance" + index).c_str(), boxes[i].radiance);
        setInteger(programs_.environment, ("uBoxIsAllSpot" + index).c_str(), boxes[i].spot.shareOfPower == 1);
        setInteger(programs_.environment, ("uBoxIsRound" + index).c_str(), boxes[i].isRound);
        setNumber(programs_.environment, ("uSpotSigma" + index).c_str(), boxes[i].spot.sigmaOverHalfSize);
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
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::forgetUnusedMeshes(const Frame& frame) {
    const auto isUsed = [&](int meshIndex) {
        return std::any_of(frame.items.begin(), frame.items.end(),
                           [&](const DrawItem& item) { return item.meshIndex == meshIndex; });
    };
    for (auto prepared = prepared_.begin(); prepared != prepared_.end();) {
        if (!prepared->second.canBeForgotten || isUsed(prepared->first)) {
            ++prepared;
            continue;
        }
        PreparedMesh& mesh = prepared->second;
        for (IndexedMesh* const uploaded : {&mesh.welded, &mesh.fineSimplified, &mesh.coarseSimplified}) {
            deleteMesh(*uploaded);
        }
        if (mesh.unfinishedOpenness) deleteSums(*mesh.unfinishedOpenness);
        prepared = prepared_.erase(prepared);
    }
    for (auto table = tableMeshes_.begin(); table != tableMeshes_.end();) {
        if (isUsed(table->first)) {
            ++table;
            continue;
        }
        deleteMesh(table->second);
        table = tableMeshes_.erase(table);
    }
}

void StudioStyle::prepareNewMeshes(const Frame& frame) {
    const double kFineCellMetres = 0.0025;
    const double kCoarseCellMetres = 0.009;
    for (const DrawItem& item : frame.items) {
        if (isPlatform(item) || prepared_.count(item.meshIndex) != 0) continue;
        const Mesh& shape = frame.meshes[item.meshIndex];
        PreparedMesh& prepared = prepared_[item.meshIndex];
        if (const std::shared_ptr<const ReadyMesh> ready = frame.meshes.readyIfAny(item.meshIndex)) {
            prepared.welded = uploadMesh(ready->welded);
            prepared.unfinishedOpenness = openness_.beginOverSeveralFrames(prepared.welded, shape.low, shape.high);
            prepared.fineSimplified = uploadMesh(ready->fineSimplified);
            prepared.coarseSimplified = uploadMesh(ready->coarseSimplified);
            prepared.canBeForgotten = true;
            continue;
        }
        prepared.welded = uploadMesh(makeWelded(shape));
        openness_.bakeIntoAttribute(prepared.welded, shape.low, shape.high);
        prepared.fineSimplified = uploadMesh(makeSimplified(shape, kFineCellMetres));
        prepared.coarseSimplified = uploadMesh(makeSimplified(shape, kCoarseCellMetres));
        if (item.role != Role::Printed) continue;
        prepared.screws = uploadMesh(makeScrews(shape));
        prepared.printDirection = axisAcrossLargestFlatFace(shape);
    }
}

void StudioStyle::goOnWithOpenness() {
    const double kMillisecondsAFrame = 5;
    for (auto& [meshIndex, prepared] : prepared_) {
        if (!prepared.unfinishedOpenness) continue;
        if (openness_.isDoneWithin(kMillisecondsAFrame, prepared.welded, *prepared.unfinishedOpenness)) {
            prepared.unfinishedOpenness.reset();
        }
        return;
    }
}

void StudioStyle::placeGround(const Frame& frame) {
    const Vec3 kHalfWithEveryPlaceOutside{-1, -1, 0};
    const double kTopAboveEveryPlace = 1000;
    ground_ = {};
    ground_.tableHalf = kHalfWithEveryPlaceOutside;
    ground_.tableTop = kTopAboveEveryPlace;
    ground_.tableThickness = 2 * kTopAboveEveryPlace;
    ground_.tableColor = kLinoleumColor;
    for (const DrawItem& item : frame.items) {
        if (!isPlatform(item)) continue;
        const Mesh& shape = frame.meshes[item.meshIndex];
        ground_.room.low = transformPoint(item.model, shape.low);
        ground_.room.high = transformPoint(item.model, shape.high);
        if (!hasTriangles(shape)) continue;
        IndexedMesh& tableMesh = tableMeshes_[item.meshIndex];
        if (!tableMesh.vertexArray) {
            tableMesh = uploadMesh(makeTableMesh(shape, kTableCornerRadiusMetres, edgesOf(item, shape, frame.items)));
        }
        ground_.hasTable = true;
        ground_.isOpenBelow = isTableOpenBelow(frame.items);
        ground_.tableThickness = shape.high.z - shape.low.z;
        if (item.material.pattern != Pattern::Linoleum) ground_.tableColor = studioMaterial(item).color;
        ground_.tableCentre = transformPoint(item.model, (shape.low + shape.high) * 0.5);
        ground_.tableHalf = (shape.high - shape.low) * 0.5;
        ground_.tableAcross = {item.model.at(0, 0), item.model.at(1, 0), 0};
        ground_.tableTop = ground_.room.high.z;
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
    const Vec3 roomCentre = ground_.room.middle();
    glUseProgram(program);
    setNumber(program, "uTableTop", ground_.tableTop);
    setNumber(program, "uTableThickness", ground_.tableThickness);
    setVector(program, "uTableColor", ground_.tableColor);
    setVector(program, "uPaperColor", rig_->paperColor);
    setNumber(program, "uPaperHeight", ground_.paperHeight());
    setPair(program, "uPaperCentre", roomCentre.x, roomCentre.y);
    setPair(program, "uTableCentre", ground_.tableCentre.x, ground_.tableCentre.y);
    setPair(program, "uTableHalf", ground_.tableHalf.x, ground_.tableHalf.y);
    setPair(program, "uTableAcross", ground_.tableAcross.x, ground_.tableAcross.y);
    setNumber(program, "uPaperFlatRadiusMetres", paperFlatRadiusMetresAround(ground_.room.half()));
    setVector(program, "uOriginOfDomeDirections", {roomCentre.x, roomCentre.y, ground_.room.high.z});
    setVector(program, "uLightOnMiddleOverUsual", lightOnMiddle(*rig_));
    useTexture(program, "uSoftboxShadows", kSoftboxShadowUnit, shadows_.softboxes.texture);
    useTexture(program, "uDomeShadows", kDomeShadowUnit, shadows_.dome.texture);
    useTexture(program, "uTableLight", kTableLightUnit, tableLight_.texture);
    useTexture(program, "uPaperLight", kPaperLightUnit, paperLight_.texture);
    useTexture(program, "uEnvironment", kEnvironmentUnit, environmentTexture_);
    setInteger(program, "uAnyObjectsOnPaper", patch_.anyObjects);
    useTexture(program, "uUnblockedOnPatch", kPatchUnit,
               patch_.anyObjects ? patch_.unblocked.texture : textureNeverDrawnInto());
    setPair(program, "uPatchFromPaperCentre", patch_.fromPaperCentre.x, patch_.fromPaperCentre.y);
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
    const PreparedMesh& prepared = prepared_.at(item.meshIndex);
    drawIndexed(prepared.welded);
    if (prepared.screws.indexCount) drawIndexed(prepared.screws);
}

void StudioStyle::drawCasters(const Target& tiles, int firstLight, int lightCount, const std::vector<DrawItem>& casters,
                              IndexedMesh PreparedMesh::* simplified) {
    drawInto(tiles);
    glClear(GL_DEPTH_BUFFER_BIT);
    setInteger(programs_.shadow, "uFirst", firstLight);
    for (const DrawItem& item : casters) {
        const IndexedMesh& mesh = prepared_.at(item.meshIndex).*simplified;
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
    drawCasters(maps.softboxes.target, 0, kSoftboxPoints, casters, &PreparedMesh::fineSimplified);
    glUniform2i(tiles, kDomeTilesX, kDomeTilesY);
    drawCasters(maps.dome.target, kSoftboxPoints, kDomePoints + kBelowPoints, casters, &PreparedMesh::coarseSimplified);
}

void StudioStyle::lightTable() {
    const unsigned int program = programs_.tableLight;
    enum Stage { kDomeStage, kSoftboxStage, kSmoothStage };
    glDisable(GL_DEPTH_TEST);
    useScene(program);
    setNumber(program, "uShadowEdgeSpacingPerHeight", shadowEdgeSpacingPerHeight(*rig_));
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

void StudioStyle::setStandBlocks(unsigned int program) {
    const Vec3 half = ground_.tableHalf;
    const double height = std::max(ground_.tableTop - ground_.paperHeight(), kLowestOpenTableMetres);
    const std::vector<TableForm::Block> stand =
        ground_.isOpenBelow ? tableFormOf({2 * half.x, 2 * half.y, height}).stand : std::vector<TableForm::Block>{};
    setInteger(program, "uStandBlockCount", static_cast<int>(stand.size()));
    for (size_t i = 0; i < stand.size(); ++i) {
        const std::string at = "[" + std::to_string(i) + "]";
        setVector(program, ("uStandAbovePaper" + at).c_str(), stand[i].middle + Vec3{0, 0, height / 2});
        setVector(program, ("uStandHalf" + at).c_str(), stand[i].size * 0.5);
    }
}

void StudioStyle::lightPaper() {
    const unsigned int program = programs_.paperLight;
    enum Stage { kArmAndObjectsStage, kOnlyTableStage };
    glDisable(GL_DEPTH_TEST);
    useScene(program);
    setVector(program, "uWallLight", rig_->wallLight);
    setStandBlocks(program);
    useTexture(program, "uPaperLight", kPaperLightUnit, textureNeverDrawnInto());
    if (!patchHoldsAllShadows()) drawStage(program, kArmAndObjectsStage, unblockedByArmAndObjects_.target);
    if (!groundWhenPaperWasLit_ || !(ground_ == *groundWhenPaperWasLit_)) {
        drawStage(program, kOnlyTableStage, isLightCoarse_ ? coarsePaperLight_.target : paperLight_.target);
        if (isLightCoarse_) copyPicture(coarsePaperLight_.target, paperLight_.target, GL_LINEAR);
        generateMipmaps(paperLight_.texture);
        groundWhenPaperWasLit_ = ground_;
    }
    generateMipmaps(unblockedByArmAndObjects_.texture);
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::makePatchTargets() {
    patch_.shadows = makeShadowMaps(kPatchSoftboxTileSize, kPatchDomeTileSize);
    patch_.lightTexture = makeTexture(kPatchLightSize, kPatchLightSize, kHdrColor, GL_LINEAR);
    patch_.blockerHeightTexture = makeTexture(kPatchLightSize, kPatchLightSize, kHdrGray, GL_LINEAR);
    patch_.measured =
        makeTarget(kPatchLightSize, kPatchLightSize, {patch_.lightTexture, patch_.blockerHeightTexture}, 0);
    patch_.unblocked = makeColorTarget(kPatchLightSize, kPatchLightSize, kHdrColor, GL_LINEAR);
}

void StudioStyle::updatePatch(const Frame& frame) {
    const double kBelowTopMetres = 0.001;
    const double kOnPaperMetres = 0.002;
    std::vector<DrawItem> objects;
    for (const DrawItem& item : frame.items) {
        if (isPlatform(item) || isTableStand(item)) continue;
        const double lowest = boxAround(boxCorners(frame, {item})).low.z;
        const bool standsBesideTable = isObject(item) ? lowest < ground_.tableTop - kBelowTopMetres
                                                      : lowest < ground_.paperHeight() + kOnPaperMetres;
        if (standsBesideTable || patchHoldsAllShadows()) objects.push_back(item);
    }
    patch_.anyObjects = !objects.empty();
    if (!patch_.anyObjects) return;
    if (ground_ == patch_.groundWhenLit && areInSamePlaces(objects, patch_.objectsWhenLit)) return;
    patch_.objectsWhenLit = objects;
    patch_.groundWhenLit = ground_;
    if (!patch_.unblocked.texture) makePatchTargets();
    castShadows(frame, patch_.shadows, objects);

    const double kLongestShadowPerHeight = 1.6;
    const double kMarginMetres = 0.03;
    const Box box = boxAround(boxCorners(frame, objects));
    const double margin = kMarginMetres + kLongestShadowPerHeight * std::max(box.high.z - ground_.paperHeight(), 0.0);
    patch_.fromPaperCentre = box.middle() - ground_.room.middle();
    patch_.half = box.half() + Vec3{margin, margin, 0};
    lightPatch();
    bindLightBuffer(shadows_);
}

void StudioStyle::lightPatch() {
    const unsigned int program = programs_.patchLight;
    enum Stage { kMeasureStage, kSmoothStage };
    glDisable(GL_DEPTH_TEST);
    useScene(program);
    setNumber(program, "uShadowEdgeSpacingPerHeight", shadowEdgeSpacingPerHeight(*rig_));
    useTexture(program, "uSoftboxShadows", kSoftboxShadowUnit, patch_.shadows.softboxes.texture);
    useTexture(program, "uDomeShadows", kDomeShadowUnit, patch_.shadows.dome.texture);
    useTexture(program, "uLightWithAndWithoutObjects", kFirstScratchUnit, textureNeverDrawnInto());
    useTexture(program, "uBlockerHeights", kSecondScratchUnit, textureNeverDrawnInto());
    useTexture(program, "uSoftboxDepths", kThirdScratchUnit, patch_.shadows.softboxes.texture);
    glBindSampler(kThirdScratchUnit, rawDepthSampler_);
    drawStage(program, kMeasureStage, patch_.measured);
    const auto tintOverGreen = [&](Vec3 color) { return patchHoldsAllShadows() ? color * (1 / color.y) : Vec3{1, 1, 1}; };
    setVector(program, "uSoftboxTint", tintOverGreen(rig_->softboxes[0].radiance));
    setVector(program, "uSkyTint", tintOverGreen(rig_->skyColor));
    useTexture(program, "uLightWithAndWithoutObjects", kFirstScratchUnit, patch_.lightTexture);
    useTexture(program, "uBlockerHeights", kSecondScratchUnit, patch_.blockerHeightTexture);
    drawStage(program, kSmoothStage, patch_.unblocked.target);
    glBindSampler(kThirdScratchUnit, 0);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::updateLight(const Frame& frame) {
    const bool isOnSameGround = groundWhenPaperWasLit_ && ground_ == *groundWhenPaperWasLit_;
    if (isOnSameGround && areInSamePlaces(frame.items, itemsWhenLit_)) return;
    itemsWhenLit_ = frame.items;
    std::vector<DrawItem> castersWithoutStand;
    for (const DrawItem& item : frame.items) {
        if (!isPlatform(item) && !isTableStand(item)) castersWithoutStand.push_back(item);
    }
    castShadows(frame, shadows_, castersWithoutStand);
    if (ground_.hasTable) lightTable();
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
        if (isPlatform(item) || (buffers.isReflection && isTableStand(item))) continue;
        const Material material = studioMaterial(item);
        setMatrix(program, "uModel", item.model);
        setMatrix(program, "uNormalModel", normalModelOf(item));
        setVector(program, "uColor", material.color);
        setNumber(program, "uMetallic", material.metallic);
        if (buffers.isReflection) {
            drawIndexed(prepared_.at(item.meshIndex).fineSimplified);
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
    const Mesh& shape = frame.meshes[item.meshIndex];
    const double diagonal = std::hypot(box.high.x - box.low.x, box.high.y - box.low.y);
    const double kGapMetres = 0.01;
    const double distanceInFront = kGapMetres + 0.5 * diagonal / std::hypot(towardLight.x, towardLight.y);
    const Vec3 groundLightingBox = box.middle() + towardLight * distanceInFront;
    const Vec3 middle = (shape.low + shape.high) * 0.5;
    const Mat4& model = item.model;
    const auto stretch = [&](int axis) { return length(Vec3{model.at(0, axis), model.at(1, axis), model.at(2, axis)}); };
    const Mat4 metresFromMesh = scaling({stretch(0), stretch(1), stretch(2)});
    const Vec3 half = transformPoint(metresFromMesh, (shape.high - shape.low) * 0.5);
    const Vec3 colorOfTableSides = item.material.pattern == Pattern::Linoleum ? kMeanPlywoodColor : ground_.tableColor;
    const Vec3 color = isPlatform(item) ? colorOfTableSides : studioMaterial(item).color;

    const std::string at = "[" + std::to_string(index) + "]";
    setMatrix(program, ("uWorldToReflectionBox" + at).c_str(), metresFromMesh * inverse(model * translation(middle)));
    glUniform4f(glGetUniformLocation(program, ("uReflectionBoxHalfSizeAndIsTable" + at).c_str()),
                static_cast<float>(half.x), static_cast<float>(half.y), static_cast<float>(half.z), isPlatform(item));
    setVector(program, ("uReflectionBoxColor" + at).c_str(), color);
    const double kShareFilledByArmPiece = 0.35;
    const bool isArmPiece = !isObject(item) && !isPlatform(item);
    setNumber(program, ("uShareFilledOfReflectionBox" + at).c_str(), isArmPiece ? kShareFilledByArmPiece : 1);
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
        const bool isArm = !isObject(item) && !isPlatform(item);
        if (isArm && box.low.z > ground_.tableTop + kArmFootHeightMetres) return;
        setReflectionBox(frame, item, box, towardLight, count);
        boxOfItem[i] = count;
        ++count;
    };
    for (size_t i = 0; i < frame.items.size(); ++i) {
        if (isObject(frame.items[i]) && !isTableStand(frame.items[i])) addBoxOfItem(i);
    }
    for (size_t i = 0; i < frame.items.size(); ++i) {
        const DrawItem& item = frame.items[i];
        const bool isRoom = isPlatform(item) && !hasTriangles(frame.meshes[item.meshIndex]);
        if (!isObject(item) && !isRoom) addBoxOfItem(i);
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
    drawnPapers_.update(frame.items);
    std::vector<int> reflectionBoxOfItem;
    if (std::any_of(frame.items.begin(), frame.items.end(), isMetalObject)) {
        reflectionBoxOfItem = setReflectionBoxes(frame);
    }

    setInteger(program, "uIsDrawnOn", 0);
    useTexture(program, "uDrawnPaper", kDrawnPaperUnit, textureNeverDrawnInto());
    for (size_t i = 0; i < frame.items.size(); ++i) {
        const DrawItem& item = frame.items[i];
        if (isPlatform(item)) continue;
        const Material material = studioMaterial(item);
        if (isMetalObject(item)) setInteger(program, "uOwnReflectionBox", reflectionBoxOfItem[i]);
        setMatrix(program, "uModel", item.model);
        setMatrix(program, "uNormalModel", normalModelOf(item));
        setVector(program, "uColor", material.color);
        setVector(program, "uPrintedAlong", prepared_.at(item.meshIndex).printDirection);
        setNumber(program, "uRoughness", material.roughness);
        setInteger(program, "uIsServo", item.role == Role::Servo);
        setInteger(program, "uIsObject", isObject(item));
        setNumber(program, "uMetallic", material.metallic);
        setInteger(program, "uPattern", static_cast<int>(material.pattern));
        setVector(program, "uPatternAlong", material.patternAlong);
        const unsigned int drawnPaper = drawnPapers_.textureIfAny(item);
        if (drawnPaper) {
            setInteger(program, "uIsDrawnOn", 1);
            useTexture(program, "uDrawnPaper", kDrawnPaperUnit, drawnPaper);
        }
        setInteger(program, "uGridOn", static_cast<int>(material.grid.on));
        setVector(program, "uGridCrossing", material.grid.crossing);
        setPair(program, "uGridHalf", material.grid.half.x, material.grid.half.y);
        drawPart(item);
        if (drawnPaper) setInteger(program, "uIsDrawnOn", 0);
    }
}

void StudioStyle::drawTable(const Frame& frame, const Camera& camera, const ViewPoint& from) {
    const unsigned int program = programs_.table;
    useCamera(program, camera, from);
    useTexture(program, "uReflectionAndHeight", kFirstScratchUnit, reflected_.litArm.texture);
    for (const DrawItem& item : frame.items) {
        if (!isPlatform(item) || !hasTriangles(frame.meshes[item.meshIndex])) continue;
        const bool isLinoleum = item.material.pattern == Pattern::Linoleum;
        setPair(program, "uPatternFromTableCentre", isLinoleum && !ground_.isOpenBelow ? 0.09 : 0, 0);
        setInteger(program, "uGrid", item.material.grid.on != GridLines::On::Nothing);
        setVector(program, "uGridCrossing", item.material.grid.crossing);
        setInteger(program, "uPattern", static_cast<int>(item.material.pattern));
        setVector(program, "uPatternAlong", item.material.patternAlong);
        setNumber(program, "uRoughness", item.material.roughness);
        setMatrix(program, "uModel", item.model);
        drawIndexed(tableMeshes_.at(item.meshIndex));
    }
}

void StudioStyle::drawPaper(const Camera& camera, const ViewPoint& from) {
    const unsigned int program = programs_.paper;
    useCamera(program, camera, from);
    useTexture(program, "uUnblockedByArmAndObjects", kFirstScratchUnit, unblockedByArmAndObjects_.texture);
    setInteger(program, "uPatchHoldsAllShadows", patchHoldsAllShadows());
    setVector(program, "uRight", camera.right * camera.tanHalfWidth);
    setVector(program, "uUp", camera.up * camera.tanHalfHeight);
    glDepthFunc(GL_LEQUAL);
    drawFullScreen();
    glDepthFunc(GL_LESS);
}

void StudioStyle::developPicture(const Frame& frame) {
    const unsigned int program = programs_.develop;
    const int kPictureUnit = 0;
    const int kGlowUnit = 1;
    copyPicture(multisampledPicture_, resolvedPicture_.target, GL_NEAREST);
    copyPicture(resolvedPicture_.target, glow_.target, GL_LINEAR);

    glBindFramebuffer(GL_FRAMEBUFFER, drawnInto_);
    glViewport(frame.left, frame.bottom, frame.width, frame.height);
    glDisable(GL_DEPTH_TEST);
    generateMipmaps(glow_.texture);
    glUseProgram(program);
    useTexture(program, "uResolvedPicture", kPictureUnit, resolvedPicture_.texture);
    useTexture(program, "uGlow", kGlowUnit, glow_.texture);
    setPair(program, "uPictureSize", frame.width, frame.height);
    drawFullScreen();
}

void StudioStyle::render(const Frame& frame) {
    if (!frame.scene.lens) {
        drawnInto_ = kWindowFramebuffer;
        renderWithoutLens(frame);
        return;
    }
    const WidePicture wide = lensPass_.begin(frame.scene, frame.width, frame.height);
    resetState();
    drawnInto_ = wide.framebuffer;
    renderWithoutLens({wide.width, wide.height, frame.seconds, frame.number, wide.scene, frame.items, frame.meshes, frame.tracing});
    resetState();
    glClear(GL_COLOR_BUFFER_BIT);
    std::string error;
    if (!lensPass_.bendInto(frame.place(), frame.scene, error)) std::fprintf(stderr, "%s\n", error.c_str());
}

void StudioStyle::renderWithoutLens(const Frame& frame) {
    forgetUnusedMeshes(frame);
    prepareNewMeshes(frame);
    goOnWithOpenness();
    placeGround(frame);
    fitTableLight();
    resize(frame.width, frame.height);
    followLight(frame);
    updateLight(frame);

    const Camera camera = cameraOf(frame.scene, frame.width, frame.height, kNearMetres, kFarMetres);
    const ViewPoint direct{camera.projection * camera.view, frame.scene.eye};
    const Mat4 mirror = translation({0, 0, 2 * ground_.tableTop}) * scaling({1, 1, -1});
    const ViewPoint reflected{direct.viewProjection * mirror, transformPoint(mirror, direct.eye)};
    drawArmShape(frame, direct_, direct);
    lightArm(direct_, direct);
    if (ground_.hasTable) {
        drawArmShape(frame, reflected_, reflected);
        lightArm(reflected_, reflected);
    }

    drawInto(multisampledPicture_);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    drawArm(frame, camera, direct);
    drawTable(frame, camera, direct);
    drawPaper(camera, direct);
    developPicture(frame);
}

const RegisterStyle registered({"studio", "Studio", 4, [] { return std::unique_ptr<Style>(new StudioStyle); }});

}
