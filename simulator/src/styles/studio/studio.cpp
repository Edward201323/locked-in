// The Studio look: a product photograph of the arm, on a desk board in front of seamless paper, lit by softboxes.
// How it works is in the comments of shaders.h; this file sets up the passes and runs them.

#include <algorithm>
#include <cmath>
#include <vector>

#include "../gl_tools.h"
#include "../style.h"
#include "geometry.h"
#include "light_rig.h"
#include "openness.h"
#include "screws.h"
#include "shaders.h"

namespace {

using namespace studio;

const int kSoftboxTile = 320, kSoftboxTilesX = 8, kSoftboxTilesY = 6;
const int kDomeTile = 112, kDomeTilesX = 16, kDomeTilesY = 8;
const int kTableLightWidth = 520, kTableLightHeight = 400, kTableDomeDivisor = 4;
const int kPaperLightSize = 1152, kPastArmSize = 288;  // the table's shadow has an edge to show, the arm's has none
const int kContactSoftboxTile = 192, kContactDomeTile = 80, kContactSize = 512;
const int kStudioWidth = 256, kStudioHeight = 128, kStudioLevels = 6;
const int kSamples = 4;
const int kMostNeighbours = 32;
const double kNear = 0.03, kFar = 30;
const double kPointsApart = 0.075 * kLampPart;  // see uApart in shaders.h

struct Target {
    unsigned int framebuffer = 0;
    int width = 0, height = 0;
};

// The arm as one camera sees it: its shape, and the light on it.
struct ArmView {
    Target shape, light;
    unsigned int normal = 0, color = 0, depth = 0, lit = 0;
};

struct LightBlock {
    float toTile[kLightPoints][16];
    float position[kLightPoints][4];
    float power[kLightPoints][4];
};

// A small shadow map for each light point, of some of the things in the scene.
struct ShadowMaps {
    Target softboxes, dome;
    unsigned int softboxTexture = 0, domeTexture = 0, lights = 0;
};

class StudioStyle : public Style {
public:
    bool init(std::string& error) override;
    void render(const Frame& frame) override;

private:
    bool makePrograms(std::string& error);
    void drawStudio();
    void prepareMeshes(const Frame& frame);
    void resize(int width, int height);
    void placeTable(const Frame& frame);
    bool moved(const Frame& frame);
    void useScene(unsigned int program);
    void castShadows(const Frame& frame, const ShadowMaps& maps, const std::vector<DrawItem>& casters);
    void castContacts(const Frame& frame);
    void lightTableAndPaper();
    void lightArm(const Frame& frame, const ArmView& view, const Mat4& viewProjection, Vec3 eye, bool finished);
    void showNeighbours(const Frame& frame);
    void drawPart(const DrawItem& item);
    void fullScreen();

    unsigned int shadow_ = 0, tableLight_ = 0, paperLight_ = 0, contactLight_ = 0, studio_ = 0, armShape_ = 0, armLight_ = 0, arm_ = 0,
                 table_ = 0, paper_ = 0, develop_ = 0;
    unsigned int noVertices_ = 0;
    std::vector<LightPoint> points_;

    unsigned int plainDepths_ = 0;
    ShadowMaps shadows_, contactShadows_;  // of everything; of what stands on the paper only
    Target tableDome_, tableSoftboxes_, tableLit_, paperLit_, pastArm_;
    unsigned int tableDomeTexture_ = 0, tableSoftboxesTexture_ = 0;
    unsigned int tableLitTexture_ = 0, paperLitTexture_ = 0, pastArmTexture_ = 0, studioTexture_ = 0;
    std::vector<double> paperLitFor_;  // where the table was

    std::vector<IndexedMesh> welded_, fineShadow_, coarseShadow_, screws_;
    std::vector<Vec3> printedAlong_;
    IndexedMesh plinth_;
    OpennessBaker openness_;

    int width_ = 0, height_ = 0;
    ArmView direct_, mirrored_;
    Target picture_, photo_, glow_;
    unsigned int pictureColor_ = 0, pictureDepth_ = 0, photoTexture_ = 0, glowTexture_ = 0;

    std::vector<DrawItem> last_, standing_;
    double tableTop_ = 0, paperHeight_ = 0;
    bool anyContact_ = false;
    Target contactRaw_, contact_;
    unsigned int contactPassedTexture_ = 0, contactHeightTexture_ = 0, contactTexture_ = 0;
    Vec3 patchCentre_, patchHalf_;
    Vec3 tableCentre_, tableHalf_;
};

unsigned int makeTexture(int width, int height, GLenum internal, GLenum format, GLenum type, GLenum filter) {
    unsigned int texture;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexImage2D(GL_TEXTURE_2D, 0, static_cast<int>(internal), width, height, 0, format, type, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, static_cast<int>(filter));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter == GL_NEAREST ? GL_NEAREST : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return texture;
}

Target makeTarget(int width, int height, const std::vector<unsigned int>& colors, unsigned int depth) {
    Target target{0, width, height};
    glGenFramebuffers(1, &target.framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, target.framebuffer);
    std::vector<GLenum> buffers;
    for (size_t i = 0; i < colors.size(); ++i) {
        buffers.push_back(GL_COLOR_ATTACHMENT0 + static_cast<GLenum>(i));
        glFramebufferTexture2D(GL_FRAMEBUFFER, buffers.back(), GL_TEXTURE_2D, colors[i], 0);
    }
    if (depth) glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth, 0);
    if (buffers.empty()) {
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
    } else {
        glDrawBuffers(static_cast<int>(buffers.size()), buffers.data());
    }
    return target;
}

unsigned int makeShadowTexture(int width, int height) {
    const unsigned int texture = makeTexture(width, height, GL_DEPTH_COMPONENT16, GL_DEPTH_COMPONENT, GL_FLOAT, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    return texture;
}

ShadowMaps makeShadowMaps(int softboxTile, int domeTile) {
    ShadowMaps maps;
    const int softboxWidth = softboxTile * kSoftboxTilesX, softboxHeight = softboxTile * kSoftboxTilesY;
    maps.softboxTexture = makeShadowTexture(softboxWidth, softboxHeight);
    maps.softboxes = makeTarget(softboxWidth, softboxHeight, {}, maps.softboxTexture);
    const int domeWidth = domeTile * kDomeTilesX, domeHeight = domeTile * kDomeTilesY;
    maps.domeTexture = makeShadowTexture(domeWidth, domeHeight);
    maps.dome = makeTarget(domeWidth, domeHeight, {}, maps.domeTexture);
    glGenBuffers(1, &maps.lights);
    return maps;
}

void useTarget(const Target& target) {
    glBindFramebuffer(GL_FRAMEBUFFER, target.framebuffer);
    glViewport(0, 0, target.width, target.height);
}

void useTexture(unsigned int program, const char* name, int unit, unsigned int texture) {
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, texture);
    setInteger(program, name, unit);
}

void setPair(unsigned int program, const char* name, double x, double y) {
    glUniform2f(glGetUniformLocation(program, name), static_cast<float>(x), static_cast<float>(y));
}

Mat4 inverse(const Mat4& m) {
    double a[4][8];
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) a[row][column] = m.at(row, column), a[row][column + 4] = row == column;
    }
    for (int column = 0; column < 4; ++column) {
        int pivot = column;
        for (int row = column + 1; row < 4; ++row) if (std::fabs(a[row][column]) > std::fabs(a[pivot][column])) pivot = row;
        std::swap_ranges(a[column], a[column] + 8, a[pivot]);
        const double scale = 1 / a[column][column];
        for (double& value : a[column]) value *= scale;
        for (int row = 0; row < 4; ++row) {
            if (row == column) continue;
            const double factor = a[row][column];
            for (int k = 0; k < 8; ++k) a[row][k] -= factor * a[column][k];
        }
    }
    Mat4 out;
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) out.at(row, column) = a[row][column + 4];
    }
    return out;
}

// The arm, the marker and all objects, also those beside the table: whatever Studio lights and lets cast shadows.
bool isLit(const DrawItem& item) {
    return item.role != Role::Ground && item.role != Role::Platform;
}

// What things are made of in a photograph. The arm model's own white and black are too pure for real plastic; objects
// keep the material they were given.
Material photographed(const DrawItem& item) {
    if (item.role == Role::Printed) return {{0.80, 0.788, 0.755}, 0.50, 0};
    if (item.role == Role::Servo) return {{0.017, 0.0185, 0.022}, 0.54, 0};
    const Vec3 c = item.material.color;
    if (item.role == Role::Object) {
        const double kOnScreen = 2.2;  // as in the Isaac style, so that one colour suits both
        return {{std::pow(c.x, kOnScreen), std::pow(c.y, kOnScreen), std::pow(c.z, kOnScreen)}, item.material.roughness, item.material.metallic};
    }
    // The marker's colour means something, so it has to come out of the camera as it was given.
    const double kOnFilm = 2.7;
    return {{std::pow(c.x, kOnFilm), std::pow(c.y, kOnFilm), std::pow(c.z, kOnFilm)}, item.material.roughness, 0};
}

void copyMatrix(const Mat4& from, float* to) {
    std::copy(from.m, from.m + 16, to);
}

bool StudioStyle::makePrograms(std::string& error) {
    const std::string start = std::string(kVersion) + kCommon, lit = start + kLights + kBelow + kGather;
    const std::string screen = std::string(kVersion) + kFullScreenVertex;
    const std::string armVertex = std::string(kVersion) + kArmVertex;
    struct {
        unsigned int* program;
        std::string vertex, fragment;
    } const programs[] = {
        {&shadow_, std::string(kVersion) + kLights + kShadowVertex, std::string(kVersion) + kNothingFragment},
        {&tableLight_, screen, lit + kInTheWay + kTableLightFragment},
        {&paperLight_, screen, lit + kPaperLightFragment},
        {&contactLight_, screen, lit + kInTheWay + kContactFragment},
        {&studio_, screen, start + kStudioFragment},
        {&armShape_, armVertex, start + kArmShapeFragment},
        {&armLight_, screen, lit + kContact + kStudio + kArmLightFragment},
        {&arm_, armVertex, start + kStudio + kBelow + kContact + kNeighbours + kCamera + kArmFragment},
        {&table_, lit + kTableVertex, start + kStudio + kCamera + kTableFragment},
        {&paper_, screen, start + kContact + kCamera + kPaperFragment},
        {&develop_, screen, start + kDevelopFragment},
    };
    for (const auto& p : programs) {
        *p.program = linkProgram(p.vertex, p.fragment, error);
        if (!*p.program) return false;
        const unsigned int block = glGetUniformBlockIndex(*p.program, "Lights");
        if (block != GL_INVALID_INDEX) glUniformBlockBinding(*p.program, block, 0);
    }
    return true;
}

bool StudioStyle::init(std::string& error) {
    if (!makePrograms(error) || !openness_.init(error)) return false;
    glGenVertexArrays(1, &noVertices_);
    points_ = lightPoints();
    shadows_ = makeShadowMaps(kSoftboxTile, kDomeTile);
    const int domeLitWidth = kTableLightWidth / kTableDomeDivisor, domeLitHeight = kTableLightHeight / kTableDomeDivisor;
    tableDomeTexture_ = makeTexture(domeLitWidth, domeLitHeight, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR);
    tableDome_ = makeTarget(domeLitWidth, domeLitHeight, {tableDomeTexture_}, 0);
    tableSoftboxesTexture_ = makeTexture(kTableLightWidth, kTableLightHeight, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR);
    tableSoftboxes_ = makeTarget(kTableLightWidth, kTableLightHeight, {tableSoftboxesTexture_}, 0);
    // The shadow maps read as plain depths instead of being compared with one.
    glGenSamplers(1, &plainDepths_);
    glSamplerParameteri(plainDepths_, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glSamplerParameteri(plainDepths_, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glSamplerParameteri(plainDepths_, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    tableLitTexture_ = makeTexture(kTableLightWidth, kTableLightHeight, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR_MIPMAP_LINEAR);
    glGenerateMipmap(GL_TEXTURE_2D);
    tableLit_ = makeTarget(kTableLightWidth, kTableLightHeight, {tableLitTexture_}, 0);
    paperLitTexture_ = makeTexture(kPaperLightSize, kPaperLightSize, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR_MIPMAP_LINEAR);
    glGenerateMipmap(GL_TEXTURE_2D);
    paperLit_ = makeTarget(kPaperLightSize, kPaperLightSize, {paperLitTexture_}, 0);
    pastArmTexture_ = makeTexture(kPastArmSize, kPastArmSize, GL_R16F, GL_RED, GL_FLOAT, GL_LINEAR_MIPMAP_LINEAR);
    glGenerateMipmap(GL_TEXTURE_2D);
    pastArm_ = makeTarget(kPastArmSize, kPastArmSize, {pastArmTexture_}, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        error = "could not create the light textures";
        return false;
    }
    drawStudio();
    return true;
}

void drawIndexed(const IndexedMesh& mesh) {
    glBindVertexArray(mesh.vertexArray);
    glDrawElements(GL_TRIANGLES, mesh.indexCount, GL_UNSIGNED_INT, nullptr);
}

void StudioStyle::drawPart(const DrawItem& item) {
    // What a mesh does not say about itself: it is no screw, and it is in the open.
    glVertexAttrib3f(2, 0, 0, 0);
    glVertexAttrib1f(3, 1);
    drawIndexed(welded_[item.mesh]);
    if (item.role == Role::Printed && screws_[item.mesh].indexCount) drawIndexed(screws_[item.mesh]);
}

void StudioStyle::fullScreen() {
    glBindVertexArray(noVertices_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

// The studio as reflections see it, once for every roughness: each level of the texture is a rougher surface.
void StudioStyle::drawStudio() {
    studioTexture_ = makeTexture(kStudioWidth, kStudioHeight, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, kStudioLevels - 1);
    glGenerateMipmap(GL_TEXTURE_2D);
    glUseProgram(studio_);
    const std::vector<Softbox> boxes = softboxes();
    for (size_t i = 0; i < boxes.size(); ++i) {
        const std::string index = "[" + std::to_string(i) + "]";
        setVector(studio_, ("uBoxCentre" + index).c_str(), boxes[i].centre);
        setVector(studio_, ("uBoxAcross" + index).c_str(), boxes[i].across);
        setVector(studio_, ("uBoxUp" + index).c_str(), boxes[i].up);
        setVector(studio_, ("uBoxRadiance" + index).c_str(), boxes[i].radiance);
    }
    unsigned int framebuffer;
    glGenFramebuffers(1, &framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
    glDisable(GL_DEPTH_TEST);
    for (int level = 0; level < kStudioLevels; ++level) {
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, studioTexture_, level);
        glViewport(0, 0, kStudioWidth >> level, kStudioHeight >> level);
        setNumber(studio_, "uRoughness", static_cast<double>(level) / (kStudioLevels - 1));
        fullScreen();
    }
    glDeleteFramebuffers(1, &framebuffer);
}

void StudioStyle::prepareMeshes(const Frame& frame) {
    for (size_t i = fineShadow_.size(); i < frame.meshes.size(); ++i) {
        const Mesh& shape = frame.meshes[i].shape;
        welded_.push_back(makeWelded(shape));
        openness_.bake(welded_.back(), shape.low, shape.high);
        fineShadow_.push_back(makeShadowMesh(shape, 0.0025));
        coarseShadow_.push_back(makeShadowMesh(shape, 0.009));
        screws_.push_back(makeScrews(shape));
        printedAlong_.push_back(printDirection(shape));
    }
}

void StudioStyle::placeTable(const Frame& frame) {
    for (const DrawItem& item : frame.items) {
        if (item.role != Role::Platform) continue;
        const Mesh& shape = frame.meshes[item.mesh].shape;
        if (!plinth_.vertexArray) plinth_ = makePlinth(shape, 0.03);
        const Vec3 low = transformPoint(item.model, shape.low), high = transformPoint(item.model, shape.high);
        tableTop_ = high.z, paperHeight_ = low.z;
        tableCentre_ = (low + high) * 0.5, tableHalf_ = (high - low) * 0.5;
    }
}

bool samePlaces(const std::vector<DrawItem>& now, const std::vector<DrawItem>& before) {
    return std::equal(now.begin(), now.end(), before.begin(), before.end(), [](const DrawItem& a, const DrawItem& b) {
        return a.mesh == b.mesh && a.role == b.role && std::equal(a.model.m, a.model.m + 16, b.model.m);
    });
}

// Whether anything but the camera moved since the last frame. If not, the shadows and the light on the table still hold.
bool StudioStyle::moved(const Frame& frame) {
    if (samePlaces(frame.items, last_)) return false;
    last_ = frame.items;
    return true;
}

void StudioStyle::resize(int width, int height) {
    if (width == width_ && height == height_) return;
    width_ = width, height_ = height;
    for (Target* target : {&direct_.shape, &direct_.light, &mirrored_.shape, &mirrored_.light, &picture_, &photo_, &glow_}) {
        glDeleteFramebuffers(1, &target->framebuffer);
    }
    for (ArmView* view : {&direct_, &mirrored_}) {
        const unsigned int old[4] = {view->normal, view->color, view->depth, view->lit};
        glDeleteTextures(4, old);
    }
    glDeleteTextures(1, &photoTexture_);
    glDeleteTextures(1, &glowTexture_);
    const unsigned int buffers[2] = {pictureColor_, pictureDepth_};
    glDeleteRenderbuffers(2, buffers);

    // Small windows are drawn at twice their size, which a big one's pixels do not need.
    const int scale = static_cast<long>(width) * height <= 1500000 ? 2 : 1;
    const int w = width * scale, h = height * scale;
    auto makeView = [](ArmView& view, int viewWidth, int viewHeight, bool finished) {
        view.normal = makeTexture(viewWidth, viewHeight, GL_RGB10_A2, GL_RGBA, GL_UNSIGNED_INT_2_10_10_10_REV, GL_NEAREST);
        view.color = finished ? makeTexture(viewWidth, viewHeight, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, GL_NEAREST) : 0;
        view.depth = makeTexture(viewWidth, viewHeight, GL_DEPTH_COMPONENT32F, GL_DEPTH_COMPONENT, GL_FLOAT, GL_NEAREST);
        view.lit = makeTexture(viewWidth, viewHeight, GL_RGBA16F, GL_RGBA, GL_FLOAT, finished ? GL_LINEAR : GL_NEAREST);
        std::vector<unsigned int> shape = {view.normal};
        if (finished) shape.push_back(view.color);
        view.shape = makeTarget(viewWidth, viewHeight, shape, view.depth);
        view.light = makeTarget(viewWidth, viewHeight, {view.lit}, 0);
    };
    makeView(direct_, w, h, false);
    makeView(mirrored_, std::max(w / 3, 1), std::max(h / 3, 1), true);

    glGenRenderbuffers(1, &pictureColor_);
    glBindRenderbuffer(GL_RENDERBUFFER, pictureColor_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, kSamples, GL_RGBA16F, w, h);
    glGenRenderbuffers(1, &pictureDepth_);
    glBindRenderbuffer(GL_RENDERBUFFER, pictureDepth_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, kSamples, GL_DEPTH_COMPONENT24, w, h);
    picture_ = {0, w, h};
    glGenFramebuffers(1, &picture_.framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, picture_.framebuffer);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, pictureColor_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, pictureDepth_);

    photoTexture_ = makeTexture(w, h, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR);
    photo_ = makeTarget(w, h, {photoTexture_}, 0);
    const int glowWidth = std::max(w / 4, 1), glowHeight = std::max(h / 4, 1);
    glowTexture_ = makeTexture(glowWidth, glowHeight, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR_MIPMAP_LINEAR);
    glow_ = makeTarget(glowWidth, glowHeight, {glowTexture_}, 0);
}

void StudioStyle::useScene(unsigned int program) {
    glUseProgram(program);
    setNumber(program, "uTableTop", tableTop_);
    setNumber(program, "uPaperHeight", paperHeight_);
    setPair(program, "uTableCentre", tableCentre_.x, tableCentre_.y);
    setPair(program, "uTableHalf", tableHalf_.x, tableHalf_.y);
    useTexture(program, "uSoftboxShadows", 0, shadows_.softboxTexture);
    useTexture(program, "uDomeShadows", 1, shadows_.domeTexture);
    useTexture(program, "uTableLight", 2, tableLitTexture_);
    useTexture(program, "uPaperLight", 3, paperLitTexture_);
    useTexture(program, "uStudio", 4, studioTexture_);
    setInteger(program, "uAnyContact", anyContact_);
    useTexture(program, "uContact", 8, anyContact_ ? contactTexture_ : studioTexture_);
    setPair(program, "uPatchCentre", patchCentre_.x, patchCentre_.y);
    setPair(program, "uPatchHalf", patchHalf_.x, patchHalf_.y);
}

// The corners of the boxes around `items`, in the scene.
std::vector<Vec3> cornersOf(const Frame& frame, const std::vector<DrawItem>& items, Vec3& low, Vec3& high) {
    std::vector<Vec3> corners;
    low = {1e9, 1e9, 1e9}, high = {-1e9, -1e9, -1e9};
    for (const DrawItem& item : items) {
        const Mesh& shape = frame.meshes[item.mesh].shape;
        for (int i = 0; i < 8; ++i) {
            const Vec3 p = transformPoint(item.model, {i & 1 ? shape.high.x : shape.low.x, i & 2 ? shape.high.y : shape.low.y,
                                                       i & 4 ? shape.high.z : shape.low.z});
            corners.push_back(p);
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
        }
    }
    return corners;
}

void StudioStyle::castShadows(const Frame& frame, const ShadowMaps& maps, const std::vector<DrawItem>& casters) {
    Vec3 low, high;
    const std::vector<Vec3> corners = cornersOf(frame, casters, low, high);
    const Vec3 centre = (low + high) * 0.5;
    double radius = 0.01;
    for (const Vec3& p : corners) radius = std::max(radius, length(p - centre));

    LightBlock block;
    Mat4 halve;
    for (int i = 0; i < 3; ++i) halve.at(i, i) = halve.at(i, 3) = 0.5;
    for (int i = 0; i < kLightPoints; ++i) {
        const LightPoint& point = points_[i];
        const Vec3 toArm = centre - point.position;
        const double distance = length(toArm), half = std::asin(std::min(1.03 * radius / distance, 0.95));
        const Vec3 up = std::fabs(toArm.z) > 0.9 * distance ? Vec3{1, 0, 0} : Vec3{0, 0, 1};
        const Mat4 projection = perspective(2 * half, 1, std::max(distance - radius, 0.05), distance + radius);
        copyMatrix(halve * projection * lookAt(point.position, centre, up), block.toTile[i]);
        const double position[4] = {point.position.x, point.position.y, point.position.z, 1};
        const double power[4] = {point.power.x, point.power.y, point.power.z, point.solidAngle};
        std::copy(position, position + 4, block.position[i]);
        std::copy(power, power + 4, block.power[i]);
    }
    glBindBuffer(GL_UNIFORM_BUFFER, maps.lights);
    glBufferData(GL_UNIFORM_BUFFER, sizeof block, &block, GL_STREAM_DRAW);
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, maps.lights);

    glUseProgram(shadow_);
    auto drawAll = [&](const Target& target, int first, int count, int tilesX, int tilesY, const std::vector<IndexedMesh>& meshes) {
        useTarget(target);
        glClear(GL_DEPTH_BUFFER_BIT);
        setInteger(shadow_, "uFirst", first);
        glUniform2i(glGetUniformLocation(shadow_, "uTiles"), tilesX, tilesY);
        for (const DrawItem& item : casters) {
            setMatrix(shadow_, "uModel", item.model);
            glBindVertexArray(meshes[item.mesh].vertexArray);
            glDrawElementsInstanced(GL_TRIANGLES, meshes[item.mesh].indexCount, GL_UNSIGNED_INT, nullptr, count);
        }
    };
    drawAll(maps.softboxes, 0, kSoftboxPoints, kSoftboxTilesX, kSoftboxTilesY, fineShadow_);
    drawAll(maps.dome, kSoftboxPoints, kDomePoints + kBelowPoints, kDomeTilesX, kDomeTilesY, coarseShadow_);
}

// The shadows that objects standing on the paper, beside the table, cast around their feet. The arm does not come into
// it, so they hold until one of those objects moves.
void StudioStyle::castContacts(const Frame& frame) {
    std::vector<DrawItem> standing;
    for (const DrawItem& item : frame.items) {
        Vec3 low, high;
        if (item.role != Role::Object) continue;
        cornersOf(frame, {item}, low, high);
        if (low.z < tableTop_ - 0.001) standing.push_back(item);
    }
    anyContact_ = !standing.empty();
    if (!anyContact_ || samePlaces(standing, standing_)) return;
    standing_ = standing;
    if (!contact_.framebuffer) {
        contactShadows_ = makeShadowMaps(kContactSoftboxTile, kContactDomeTile);
        contactPassedTexture_ = makeTexture(kContactSize, kContactSize, GL_RGBA16F, GL_RGBA, GL_FLOAT, GL_LINEAR);
        contactHeightTexture_ = makeTexture(kContactSize, kContactSize, GL_R16F, GL_RED, GL_FLOAT, GL_LINEAR);
        contactRaw_ = makeTarget(kContactSize, kContactSize, {contactPassedTexture_, contactHeightTexture_}, 0);
        contactTexture_ = makeTexture(kContactSize, kContactSize, GL_R16F, GL_RED, GL_FLOAT, GL_LINEAR);
        contact_ = makeTarget(kContactSize, kContactSize, {contactTexture_}, 0);
    }
    castShadows(frame, contactShadows_, standing);

    // As far as a shadow of theirs can be seen: the lowest light stands 38 degrees high.
    Vec3 low, high;
    cornersOf(frame, standing, low, high);
    const double reach = 0.03 + 1.6 * std::max(high.z - paperHeight_, 0.0);
    patchCentre_ = (low + high) * 0.5 - tableCentre_;
    patchHalf_ = (high - low) * 0.5 + Vec3{reach, reach, 0};

    glDisable(GL_DEPTH_TEST);
    useScene(contactLight_);
    setNumber(contactLight_, "uApart", kPointsApart);
    useTexture(contactLight_, "uSoftboxShadows", 0, contactShadows_.softboxTexture);
    useTexture(contactLight_, "uDomeShadows", 1, contactShadows_.domeTexture);
    useTexture(contactLight_, "uPassed", 5, studioTexture_);
    useTexture(contactLight_, "uHeight", 6, studioTexture_);
    useTexture(contactLight_, "uSoftboxDepths", 7, contactShadows_.softboxTexture);
    glBindSampler(7, plainDepths_);
    setInteger(contactLight_, "uStage", 0);
    useTarget(contactRaw_);
    fullScreen();
    useTexture(contactLight_, "uPassed", 5, contactPassedTexture_);
    useTexture(contactLight_, "uHeight", 6, contactHeightTexture_);
    setInteger(contactLight_, "uStage", 1);
    useTarget(contact_);
    fullScreen();
    glBindSampler(7, 0);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_DEPTH_TEST);
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, shadows_.lights);
}

void StudioStyle::lightTableAndPaper() {
    glDisable(GL_DEPTH_TEST);
    // Neither of these reads the texture it writes, but the shaders they share could, so something else is bound there.
    useScene(tableLight_);
    setNumber(tableLight_, "uApart", kPointsApart);
    useTexture(tableLight_, "uTableLight", 2, studioTexture_);
    useTexture(tableLight_, "uDomeOnTable", 5, studioTexture_);
    useTexture(tableLight_, "uSoftboxesOnTable", 6, studioTexture_);
    useTexture(tableLight_, "uSoftboxDepths", 7, shadows_.softboxTexture);
    glBindSampler(7, plainDepths_);
    const Target* const stages[] = {&tableDome_, &tableSoftboxes_, &tableLit_};
    for (int stage = 0; stage < 3; ++stage) {
        if (stage == 2) {
            useTexture(tableLight_, "uDomeOnTable", 5, tableDomeTexture_);
            useTexture(tableLight_, "uSoftboxesOnTable", 6, tableSoftboxesTexture_);
        }
        useTarget(*stages[stage]);
        setInteger(tableLight_, "uStage", stage);
        fullScreen();
    }
    glBindSampler(7, 0);
    useScene(paperLight_);
    useTexture(paperLight_, "uPaperLight", 3, studioTexture_);
    std::vector<unsigned int> changed{tableLitTexture_, pastArmTexture_};
    useTarget(pastArm_);
    setInteger(paperLight_, "uArm", true);
    fullScreen();
    const std::vector<double> table{tableCentre_.x, tableCentre_.y, tableHalf_.x, tableHalf_.y, tableTop_, paperHeight_};
    if (table != paperLitFor_) {
        paperLitFor_ = table;
        useTarget(paperLit_);
        setInteger(paperLight_, "uArm", false);
        fullScreen();
        changed.push_back(paperLitTexture_);
    }
    glActiveTexture(GL_TEXTURE0);
    for (unsigned int texture : changed) {
        glBindTexture(GL_TEXTURE_2D, texture);
        glGenerateMipmap(GL_TEXTURE_2D);
    }
    glEnable(GL_DEPTH_TEST);
}

void StudioStyle::lightArm(const Frame& frame, const ArmView& view, const Mat4& viewProjection, Vec3 eye, bool finished) {
    useTarget(view.shape);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    useScene(armShape_);
    setMatrix(armShape_, "uViewProjection", viewProjection);
    setVector(armShape_, "uEye", eye);
    setInteger(armShape_, "uFacets", finished);
    for (const DrawItem& item : frame.items) {
        if (!isLit(item)) continue;
        const Material material = photographed(item);
        setMatrix(armShape_, "uModel", item.model);
        setVector(armShape_, "uColor", material.color);
        setNumber(armShape_, "uMetallic", material.metallic);
        if (finished) {
            drawIndexed(fineShadow_[item.mesh]);
        } else {
            drawPart(item);
        }
    }

    glDisable(GL_DEPTH_TEST);
    useTarget(view.light);
    useScene(armLight_);
    useTexture(armLight_, "uShapeNormal", 5, view.normal);
    if (finished) useTexture(armLight_, "uShapeColor", 6, view.color);
    useTexture(armLight_, "uShapeDepth", 7, view.depth);
    setMatrix(armLight_, "uUnproject", inverse(viewProjection));
    setVector(armLight_, "uEye", eye);
    setInteger(armLight_, "uFinished", finished);
    fullScreen();
    glEnable(GL_DEPTH_TEST);
}

// Tells the metal objects what stands around them: other objects first, then the table and the arm's foot. The rest of the
// arm is far from filling the boxes around its parts, and would look like a pile of slabs.
void StudioStyle::showNeighbours(const Frame& frame) {
    int count = 0;
    const Vec3 towardKey = normalize(softboxes()[0].centre - tableCentre_);
    auto add = [&](const DrawItem& item, Vec3 color) {
        if (count == kMostNeighbours) return;
        Vec3 low, high;
        cornersOf(frame, {item}, low, high);
        if (item.role != Role::Object && item.role != Role::Platform && low.z > tableTop_ + 0.01) return;
        const double reach = 0.01 + 0.5 * std::hypot(high.x - low.x, high.y - low.y) / std::hypot(towardKey.x, towardKey.y);
        const Vec3 foot = (low + high) * 0.5 - tableCentre_ + towardKey * reach;
        const Mesh& shape = frame.meshes[item.mesh].shape;
        const std::string at = "[" + std::to_string(count++) + "]";
        const Vec3 middle = (shape.low + shape.high) * 0.5, half = (shape.high - shape.low) * 0.5;
        setMatrix(arm_, ("uNeighbourPlace" + at).c_str(), inverse(item.model * translation(middle)));
        glUniform4f(glGetUniformLocation(arm_, ("uNeighbourHalf" + at).c_str()), static_cast<float>(half.x), static_cast<float>(half.y),
                    static_cast<float>(half.z), item.role == Role::Platform);
        setVector(arm_, ("uNeighbourColor" + at).c_str(), color);
        setPair(arm_, ("uNeighbourFoot" + at).c_str(), foot.x, foot.y);
    };
    for (const DrawItem& item : frame.items) if (item.role == Role::Object) add(item, photographed(item).color);
    for (const DrawItem& item : frame.items) {
        if (item.role == Role::Platform) add(item, {0.535, 0.40, 0.265});  // the middle of plywood()'s two
        else if (isLit(item) && item.role != Role::Object) add(item, photographed(item).color);
    }
    setInteger(arm_, "uNeighbours", count);
}

void StudioStyle::render(const Frame& frame) {
    const Scene& scene = frame.scene;
    prepareMeshes(frame);
    placeTable(frame);
    resize(frame.width, frame.height);
    if (moved(frame)) {
        std::vector<DrawItem> casters;
        for (const DrawItem& item : frame.items) if (isLit(item)) casters.push_back(item);
        castShadows(frame, shadows_, casters);
        lightTableAndPaper();
        castContacts(frame);
    }

    const Camera camera = cameraOf(scene, frame.width, frame.height, kNear, kFar);
    const Mat4 viewProjection = camera.projection * camera.view;
    lightArm(frame, direct_, viewProjection, scene.eye, false);
    const Mat4 mirror = translation({0, 0, 2 * tableTop_}) * scaling({1, 1, -1});
    lightArm(frame, mirrored_, viewProjection * mirror, transformPoint(mirror, scene.eye), true);

    // In focus: the middle of the arm, as far away as it is along the view.
    // The near parts count for more, as they do for the eye.
    double nearness = 0, parts = 0;
    for (const DrawItem& item : frame.items) {
        if (item.role != Role::Printed) continue;
        const Mesh& shape = frame.meshes[item.mesh].shape;
        const Vec3 middle = transformPoint(item.model, (shape.low + shape.high) * 0.5);
        nearness += 1 / std::max(dot(middle - scene.eye, camera.forward), 0.05), parts += 1;
    }
    const double focus = parts > 0 ? parts / nearness : 1.0;
    auto useCamera = [&](unsigned int program) {
        useScene(program);
        setVector(program, "uEye", scene.eye);
        setVector(program, "uForward", camera.forward);
        setNumber(program, "uFocus", focus);
        setMatrix(program, "uViewProjection", viewProjection);
        setPair(program, "uPicture", picture_.width, picture_.height);
    };

    useTarget(picture_);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    useCamera(arm_);
    useTexture(arm_, "uShapeNormal", 5, direct_.normal);
    useTexture(arm_, "uArmLight", 6, direct_.lit);
    useTexture(arm_, "uShapeDepth", 7, direct_.depth);
    setPair(arm_, "uDepthRange", kNear, kFar);
    setVector(arm_, "uTowardKey", normalize(softboxes()[0].centre - tableCentre_));
    const bool anyMetal = std::any_of(frame.items.begin(), frame.items.end(), [](const DrawItem& item) {
        return item.role == Role::Object && item.material.metallic > 0;
    });
    if (anyMetal) showNeighbours(frame);
    int objects = 0;
    for (const DrawItem& item : frame.items) {
        if (!isLit(item)) continue;
        const Material material = photographed(item);
        if (item.role == Role::Object) setInteger(arm_, "uSelf", objects++);
        setMatrix(arm_, "uModel", item.model);
        setVector(arm_, "uColor", material.color);
        setVector(arm_, "uPrintedAlong", item.role == Role::Printed ? printedAlong_[item.mesh] : Vec3{0, 0, 0});
        setNumber(arm_, "uRoughness", material.roughness);
        setInteger(arm_, "uServo", item.role == Role::Servo);
        setInteger(arm_, "uObject", item.role == Role::Object);
        setNumber(arm_, "uMetallic", material.metallic);
        drawPart(item);
    }
    useCamera(table_);
    useTexture(table_, "uTableTopLight", 2, tableLitTexture_);
    useTexture(table_, "uReflection", 5, mirrored_.lit);
    setInteger(table_, "uGrid", scene.tableGrid);
    for (const DrawItem& item : frame.items) {
        if (item.role != Role::Platform) continue;
        setMatrix(table_, "uModel", item.model);
        drawIndexed(plinth_);
    }
    useCamera(paper_);
    useTexture(paper_, "uPaperLit", 3, paperLitTexture_);
    useTexture(paper_, "uPastArm", 5, pastArmTexture_);
    setVector(paper_, "uRight", camera.right * camera.reachX);
    setVector(paper_, "uUp", camera.up * camera.reachY);
    glDepthFunc(GL_LEQUAL);
    fullScreen();
    glDepthFunc(GL_LESS);

    glBindFramebuffer(GL_READ_FRAMEBUFFER, picture_.framebuffer);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, photo_.framebuffer);
    glBlitFramebuffer(0, 0, photo_.width, photo_.height, 0, 0, photo_.width, photo_.height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, photo_.framebuffer);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, glow_.framebuffer);
    glBlitFramebuffer(0, 0, photo_.width, photo_.height, 0, 0, glow_.width, glow_.height, GL_COLOR_BUFFER_BIT, GL_LINEAR);

    glBindFramebuffer(GL_FRAMEBUFFER, frame.output);
    glViewport(0, 0, frame.width, frame.height);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(develop_);
    useTexture(develop_, "uPhoto", 0, photoTexture_);
    useTexture(develop_, "uGlow", 1, glowTexture_);
    glGenerateMipmap(GL_TEXTURE_2D);
    setPair(develop_, "uPicture", frame.width, frame.height);
    fullScreen();
}

const RegisterStyle registered({"studio", "Studio", 4, [] { return std::unique_ptr<Style>(new StudioStyle); }, true});

}
