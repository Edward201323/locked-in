#include "compare.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include <pthread/qos.h>

#include "pathtracer/parallel.h"
#include "styles/gl_tools.h"

namespace {

const char* const kVertex = R"(#version 410 core
out vec2 vAt;

void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vAt = corner * 0.5 + 0.5;
    gl_Position = vec4(corner, 0.0, 1.0);
}
)";

const char* const kFragment = R"(#version 410 core
in vec2 vAt;
uniform sampler2D uStudio;
uniform sampler2D uTraced;  // its first row is the top one
uniform float uLine;
uniform float uZoom;
uniform vec2 uCentre;
out vec4 fragColor;

void main() {
    vec2 at = uCentre + (vAt - 0.5) / uZoom;
    vec3 studio = textureLod(uStudio, at, 0.0).rgb, traced = textureLod(uTraced, vec2(at.x, 1.0 - at.y), 0.0).rgb;
    fragColor = vec4(vAt.x < uLine ? studio : traced, 1.0);
}
)";

const double kMoved = 0.0006;       // metres. A real arm that stands still still trembles by a tick of its encoders
const double kStillFor = 0.10;      // seconds without a change before the real picture is begun
const double kPatience = 0.06;      // seconds the window waits for a preview, at most
const double kSlide = 0.45;         // seconds the line takes to come in
const double kTap = 0.3;            // seconds; a key held longer is let go to go back
const double kGrab = 12;            // points to either side of the line
const double kMostZoom = 32;

double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool same(Vec3 a, Vec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

unsigned int plainTexture() {
    unsigned int texture;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    for (GLenum side : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T}) glTexParameteri(GL_TEXTURE_2D, side, GL_CLAMP_TO_EDGE);
    for (GLenum filter : {GL_TEXTURE_MIN_FILTER, GL_TEXTURE_MAG_FILTER}) glTexParameteri(GL_TEXTURE_2D, filter, GL_LINEAR);
    return texture;
}

template <class Do>
void eachCorner(const Mesh& mesh, Do work) {
    for (int i = 0; i < 8; ++i) {
        work(Vec3{i & 1 ? mesh.high.x : mesh.low.x, i & 2 ? mesh.high.y : mesh.low.y, i & 4 ? mesh.high.z : mesh.low.z});
    }
}

}

bool Comparison::makeProgram(std::string& error) {
    if (program_) return true;
    program_ = linkProgram(kVertex, kFragment, error);
    if (!program_) return false;
    glGenVertexArrays(1, &noVertices_);
    tracedTexture_ = plainTexture();
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, 1, 1, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);
    for (Picture3D* picture : {&studio_, &nextStudio_}) {
        picture->texture = plainTexture();
        glGenFramebuffers(1, &picture->buffer);
    }
    return true;
}

Comparison::~Comparison() {
    job_.stop();
    if (gettingReady_.joinable()) gettingReady_.join();
}

void Comparison::getReady(const Renderer& renderer, const std::vector<DrawItem>& items) {
    if (gettingReady_.joinable()) return;
    std::string error;  // start() will come across it again
    makeProgram(error);
    gettingReady_ = std::thread([this, &meshes = renderer.meshes(), items] {
        pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
        pathtracer::glossTable();
        set_.arrange(items, meshes, false);
    });
}

bool Comparison::start(Renderer& renderer, std::string& error) {
    if (!renderer.prepare("studio", error) || !makeProgram(error)) return false;
    if (!on_) {
        on_ = fresh_ = true;
        pending_ = tracedThere_ = false;
        side_ = Side::Both;
        wasHeld_ = flipDown_ = false;
        wholePicture();
    }
    stale_ = true;
    return true;
}

void Comparison::stop() {
    if (!on_) return;
    job_.stop();
    if (!clean_) ++cancelled_;
    clean_ = true;
    on_ = nearLine_ = pending_ = false;
    items_.clear();
}

// Whether the moment last begun has passed.
bool Comparison::changed(const Renderer& renderer, const Scene& scene, const std::vector<DrawItem>& items, int width, int height) const {
    if (stale_ || width != width_ || height != height_ || items.size() != items_.size()) return true;
    if (!same(scene.eye, scene_.eye) || !same(scene.target, scene_.target) || scene.verticalFov != scene_.verticalFov) return true;
    if (scene.tableGrid != scene_.tableGrid) return true;
    for (size_t i = 0; i < items.size(); ++i) {
        const DrawItem &a = items[i], &b = items_[i];
        if (a.mesh != b.mesh || a.role != b.role || !same(a.material.color, b.material.color)) return true;
        if (std::equal(a.model.m, a.model.m + 16, b.model.m)) continue;
        double furthest = 0;
        eachCorner(renderer.meshes()[a.mesh].shape, [&](Vec3 p) {
            furthest = std::max(furthest, length(transformPoint(a.model, p) - transformPoint(b.model, p)));
        });
        if (furthest > kMoved) return true;
    }
    return false;
}

void Comparison::showNewStudio() {
    std::swap(studio_, nextStudio_);
}

void Comparison::show(const pathtracer::Job::Print& print) {
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, tracedTexture_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, print.width, print.height, 0, GL_RGB, GL_UNSIGNED_BYTE, print.pixels.data());
}

void Comparison::takeAnew(Renderer& renderer, const Scene& scene, const std::vector<DrawItem>& items, int width, int height) {
    takenAt_ = now();
    job_.stop();
    if (!clean_) ++cancelled_;
    ++started_;
    clean_ = false;
    pending_ = true;
    if (width != nextStudio_.width || height != nextStudio_.height) {
        glBindTexture(GL_TEXTURE_2D, nextStudio_.texture);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glBindFramebuffer(GL_FRAMEBUFFER, nextStudio_.buffer);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, nextStudio_.texture, 0);
        nextStudio_.width = width, nextStudio_.height = height;
    }
    scene_ = scene, items_ = items, width_ = width, height_ = height;
    renderer.renderInto(nextStudio_.buffer, "studio", width, height, 0, scene, items);
    // Pictures of another shape than the window cannot stay on until the new ones are there, so Studio is there first.
    if (!tracedThere_ || width != studio_.width || height != studio_.height) {
        showNewStudio();
        tracedThere_ = false;
    }

    view_ = pathtracer::viewOf(scene.eye, scene.target, scene.verticalFov, width, height);
    pathtracer::Settings settings;
    settings.threads = std::max(1, pathtracer::threadsFor(0) - 1);  // one is left for the window
    jobAt_ = now();
    auto setup = [this, &meshes = renderer.meshes(), items, grid = scene.tableGrid] {
        if (gettingReady_.joinable()) gettingReady_.join();
        return set_.arrange(items, meshes, grid);
    };
    job_.start(setup, view_, settings, stale_ ? 0 : kStillFor);
    stale_ = false;
}

// Where the arm's middle is across the picture, for the line to start at.
double Comparison::middleOfArm(const Renderer& renderer) const {
    double left = 1, right = 0;
    for (const DrawItem& item : items_) {
        if (item.role != Role::Printed && item.role != Role::Servo) continue;
        eachCorner(renderer.meshes()[item.mesh].shape, [&](Vec3 p) {
            const pathtracer::float3 from = pathtracer::toFloat(transformPoint(item.model, p)) - view_.eye;
            const double ahead = pathtracer::dot(from, view_.forward);
            if (ahead < 0.01) return;
            const double across = pathtracer::dot(from, view_.right) / pathtracer::dot(view_.right, view_.right) / ahead * 0.5 + 0.5;
            left = std::min(left, across), right = std::max(right, across);
        });
    }
    return left < right ? std::max(0.2, std::min(0.8, (std::max(left, 0.0) + std::min(right, 1.0)) / 2)) : 0.5;
}

Comparison::Drawn Comparison::draw(Renderer& renderer, const Scene& scene, const std::vector<DrawItem>& items, int width, int height) {
    Drawn drawn;
    // One moment after the other: a preview that is slow to come is waited for, however much moves meanwhile, or none would ever come.
    if ((!pending_ || width != width_ || height != height_) && changed(renderer, scene, items, width, height)) {
        takeAnew(renderer, scene, items, width, height);
        drawn.begun = true;
        drawn.shown = !tracedThere_;
    }
    pathtracer::Job::Print print;
    if (job_.take(print, drawn.begun ? std::max(0.001, kPatience - (now() - takenAt_)) : 0)) {
        show(print);
        if (pending_ && tracedThere_) showNewStudio();
        if (pending_) drawn.shown = true;
        pending_ = false;
        tracedThere_ = true;
        preview_ = print.preview;
        samples_ = print.samples;
        seconds_ = jobAt_ - takenAt_ + print.doneAt;
        if (preview_) traced_.clear();
        else traced_ = std::move(print.pixels);
        if (print.clean) clean_ = true, ++finished_;
        if (fresh_) {
            fresh_ = false;
            line_ = middleOfArm(renderer);
            slidFrom_ = now();
        }
    }

    const double slid = std::min(std::max((now() - slidFrom_) / kSlide, 0.0), 1.0), eased = 1 - std::pow(1 - slid, 3);
    const double line = !tracedThere_ || side_ == Side::Studio ? 2 : side_ == Side::Traced ? -1 : 1 + (line_ - 1) * eased;
    resetState();
    glDisable(GL_DEPTH_TEST);
    glViewport(0, 0, width, height);
    glUseProgram(program_);
    // Single pixels are what one looks for from close by, so from there on they are not blurred into each other.
    const int magnified = zoom_ >= 3 ? GL_NEAREST : GL_LINEAR;
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, tracedTexture_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, preview_ ? GL_LINEAR : magnified);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, studio_.texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, magnified);
    setInteger(program_, "uStudio", 0);
    setInteger(program_, "uTraced", 1);
    setNumber(program_, "uLine", line);
    setNumber(program_, "uZoom", zoom_);
    glUniform2f(glGetUniformLocation(program_, "uCentre"), static_cast<float>(centreX_), static_cast<float>(1 - centreY_));
    glBindVertexArray(noVertices_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    resetState();
    return drawn;
}

void Comparison::keepInside() {
    const double half = 0.5 / zoom_;
    centreX_ = std::max(half, std::min(1 - half, centreX_));
    centreY_ = std::max(half, std::min(1 - half, centreY_));
}

void Comparison::wholePicture() {
    zoom_ = 1, centreX_ = centreY_ = 0.5;
}

void Comparison::mouse(double x, double y, bool held, double width, double height) {
    const bool both = side_ == Side::Both, onView = x >= 0 && y >= 0 && x < width && y < height;
    if (held && !wasHeld_) {
        const bool again = now() - pressedAt_ < 0.35 && std::fabs(x - lastX_) + std::fabs(y - lastY_) < 6;
        pressedAt_ = now();
        if (again && zoom_ > 1) wholePicture();
        movesLine_ = both && (zoom_ == 1 || std::fabs(x - line_ * width) <= kGrab);
        lastX_ = x, lastY_ = y;
    }
    if (held && movesLine_) {
        line_ = std::max(0.0, std::min(1.0, x / width));
        slidFrom_ = -10;
    } else if (held && zoom_ > 1) {
        centreX_ -= (x - lastX_) / width / zoom_, centreY_ -= (y - lastY_) / height / zoom_;
        keepInside();
    }
    if (held) lastX_ = x, lastY_ = y;
    wasHeld_ = held;
    nearLine_ = both && ((held && movesLine_) || (!held && onView && std::fabs(x - line_ * width) <= kGrab));
}

void Comparison::wheel(double x, double y, double notches, double width, double height) {
    if (notches == 0) return;
    // What is under the pointer stays there.
    const double fromMiddleX = x / width - 0.5, fromMiddleY = y / height - 0.5;
    const double atX = centreX_ + fromMiddleX / zoom_, atY = centreY_ + fromMiddleY / zoom_;
    zoom_ = std::max(1.0, std::min(kMostZoom, zoom_ * std::pow(1.12, notches)));
    centreX_ = atX - fromMiddleX / zoom_, centreY_ = atY - fromMiddleY / zoom_;
    keepInside();
}

void Comparison::flip(bool down) {
    if (down == flipDown_) return;
    flipDown_ = down;
    if (down) {
        sideBefore_ = side_;
        side_ = side_ == Side::Traced ? Side::Studio : Side::Traced;
        flippedAt_ = now();
    } else if (now() - flippedAt_ > kTap) {
        side_ = sideBefore_;
    }
}

Comparison::State Comparison::state() const {
    return !on_ ? State::Off : clean_ ? State::Done : preview_ || pending_ ? State::Tracing : State::Refining;
}

bool Comparison::pictures(std::vector<unsigned char>& studio, std::vector<unsigned char>& traced, int& width, int& height) const {
    if (preview_ || pending_) return false;
    width = width_, height = height_, traced = traced_;
    std::vector<unsigned char> bottomUp(static_cast<size_t>(width) * height * 3);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, studio_.texture);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGB, GL_UNSIGNED_BYTE, bottomUp.data());
    studio.resize(bottomUp.size());
    const size_t row = static_cast<size_t>(width) * 3;
    for (int y = 0; y < height; ++y) std::copy_n(&bottomUp[(height - 1 - y) * row], row, &studio[y * row]);
    return true;
}

bool Comparison::drawOver(Ui& ui, double width, double height, bool forSaving) {
    const double at = line_ * width;
    const bool both = side_ == Side::Both;
    if (both && tracedThere_ && now() - slidFrom_ >= kSlide) {
        ui.rect(at - 1.5, 0, 3, height, {0, 0, 0, 0.25f});
        ui.rect(at - 0.75, 0, 1.5, height, theme::strong);
        if (!forSaving) {
            const double middle = height / 2, radius = 15;
            ui.rect(at - radius - 1, middle - radius - 1, 2 * radius + 2, 2 * radius + 2, {0, 0, 0, 0.25f}, radius + 1);
            ui.rect(at - radius, middle - radius, 2 * radius, 2 * radius, nearLine_ ? theme::accent : theme::strong, radius);
            const Color ink = nearLine_ ? theme::onAccent : theme::rail;
            ui.triangle(at - 9, middle, at - 4, middle - 4.5, at - 4, middle + 4.5, ink);
            ui.triangle(at + 9, middle, at + 4, middle - 4.5, at + 4, middle + 4.5, ink);
        }
    }

    char words[96];
    if (!tracedThere_) std::snprintf(words, sizeof words, "Path tracing...");
    else if (behind()) std::snprintf(words, sizeof words, "Path traced, catching up");
    else if (preview_) std::snprintf(words, sizeof words, "Path traced, preview");
    else if (clean_) std::snprintf(words, sizeof words, "Path traced in %.1f s", seconds_);
    else std::snprintf(words, sizeof words, "Path traced, %.1f s so far", seconds_);
    // Each stays in the corner of its own side, and goes when the line gets to it.
    const double size = 13, top = 10, high = 28;
    auto chip = [&](double left, double wide, const std::string& label) {
        ui.rect(left, top, wide, high, theme::overlay, 4);
        ui.textIn(left + 12, top, high, label, size, theme::strong);
    };
    const double studioWide = ui.textWidth("Studio", size) + 24, tracedWide = ui.textWidth(words, size) + 24;
    if (side_ == Side::Studio || (both && at > 10 + studioWide + 6)) chip(10, studioWide, "Studio");
    if (side_ == Side::Traced || (both && at < width - 10 - tracedWide - 6)) chip(width - 10 - tracedWide, tracedWide, words);
    if (forSaving) return false;

    const std::string hint = zoom_ > 1 ? "Drag to move    Scroll to zoom    Z  whole picture    F  flip    P  save" : "Drag the line    Scroll to zoom    F  flip    P  save";
    const double hintWide = ui.textWidth(hint, 12), closeWide = 92, bar = 36;
    const bool room = width > hintWide + closeWide + 60;
    const double wide = room ? hintWide + closeWide + 34 : closeWide + 8, left = (width - wide) / 2, y = height - bar - 12;
    ui.panel(left, y, wide, bar, theme::overlay, 6);
    if (room) ui.textIn(left + 16, y, bar, hint, 12, theme::text);
    return ui.button(left + wide - closeWide - 4, y + 4, closeWide, bar - 8, "Close (Esc)", false);
}
