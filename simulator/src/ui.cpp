#include "ui.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <sstream>
#include <utility>

#include <OpenGL/gl3.h>

namespace {

const char* kVertexShader = R"(#version 410 core
layout(location = 0) in vec2 aPosition;
layout(location = 1) in vec2 aTexture;
layout(location = 2) in vec4 aColor;
layout(location = 3) in vec2 aLocal;
layout(location = 4) in vec3 aShape;
uniform vec2 uSize;
out vec2 vTexture;
out vec4 vColor;
out vec2 vLocal;
out vec3 vShape;

void main() {
    vTexture = aTexture;
    vColor = aColor;
    vLocal = aLocal;
    vShape = aShape;
    gl_Position = vec4(aPosition.x / uSize.x * 2.0 - 1.0, 1.0 - aPosition.y / uSize.y * 2.0, 0.0, 1.0);
}
)";

const char* kFragmentShader = R"(#version 410 core
in vec2 vTexture;
in vec4 vColor;
in vec2 vLocal;
in vec3 vShape;
uniform sampler2D uFont;
out vec4 fragColor;

void main() {
    float ink = vTexture.x < -0.5 ? 1.0 : texture(uFont, vTexture).r;
    if (vShape.z >= 0.0) {
        vec2 beyond = abs(vLocal) - vShape.xy + vShape.z;
        float outside = length(max(beyond, 0.0)) + min(max(beyond.x, beyond.y), 0.0) - vShape.z;
        ink *= clamp(0.5 - outside, 0.0, 1.0);
    }
    fragColor = vec4(vColor.rgb, vColor.a * ink);
}
)";

unsigned int compile(GLenum type, const char* source, std::string& error) {
    unsigned int shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    int ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(shader, sizeof log, nullptr, log);
        error = std::string("menu shader did not compile: ") + log;
        return 0;
    }
    return shader;
}

Color faded(Color color, float by) {
    color.a *= by;
    return color;
}

const size_t kFloats = 13;  // in each vertex

}

bool Ui::init(const std::string& fontFile, std::string& error) {
    std::ifstream file(fontFile, std::ios::binary);
    std::string magic;
    int maximum = 0;
    if (!(file >> magic >> atlasWidth_ >> atlasHeight_ >> maximum) || magic != "P5" || maximum != 255) {
        error = "cannot read the menu font " + fontFile + " (make it with simulator/tools/make_font.py)";
        return false;
    }
    file.get();
    std::string pixels((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    if (pixels.size() != static_cast<size_t>(atlasWidth_) * atlasHeight_ || atlasWidth_ < 100) {
        error = fontFile + " is not a font made by simulator/tools/make_font.py";
        return false;
    }
    auto number = [&](int index) { return static_cast<unsigned char>(pixels[index]); };
    for (int i = 0; i < 95; ++i) advance_[i] = number(i) / 4.0;
    cellWidth_ = number(95), cellHeight_ = number(96), padding_ = number(97), fontSize_ = number(98);
    for (int i = 0; i < 100; ++i) pixels[i] = 0;

    glGenTextures(1, &texture_);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, atlasWidth_, atlasHeight_, 0, GL_RED, GL_UNSIGNED_BYTE, pixels.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    unsigned int vertex = compile(GL_VERTEX_SHADER, kVertexShader, error);
    unsigned int fragment = compile(GL_FRAGMENT_SHADER, kFragmentShader, error);
    if (!vertex || !fragment) return false;
    program_ = glCreateProgram();
    glAttachShader(program_, vertex);
    glAttachShader(program_, fragment);
    glLinkProgram(program_);
    glDeleteShader(vertex);
    glDeleteShader(fragment);
    int ok = 0;
    glGetProgramiv(program_, GL_LINK_STATUS, &ok);
    if (!ok) {
        error = "menu shaders did not link";
        return false;
    }

    glGenVertexArrays(1, &vertexArray_);
    glGenBuffers(1, &buffer_);
    glBindVertexArray(vertexArray_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    const int stride = kFloats * sizeof(float);
    const int sizes[5] = {2, 2, 4, 2, 3};
    size_t offset = 0;
    for (int i = 0; i < 5; ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, sizes[i], GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offset * sizeof(float)));
        offset += sizes[i];
    }
    glBindVertexArray(0);
    return true;
}

void Ui::keys(const std::vector<KeyPress>& presses, bool enter, bool escape) {
    presses_ = presses, enter_ = enter, escape_ = escape;
}

std::string Ui::takeCopied() {
    std::string copied;
    copied.swap(copied_);
    return copied;
}

void Ui::begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held) {
    width_ = width, height_ = height, scale_ = scale;
    mouseX_ = mouseX, mouseY_ = mouseY, clicked_ = clicked, held_ = held;
    if (!held && !clicked) draggedSlider_ = -1;
    fieldClicked_ = false;
    ++frame_;
    vertices_.clear();
    batches_.assign(1, {0, false, {}});
    panels_.clear();
    drawn_.clear();
}

std::string Ui::takeUnanswered() {
    std::string label;
    label.swap(unanswered_);
    return label;
}

void Ui::vertex(double x, double y, double u, double v, Color color, double localX, double localY, double halfW,
                double halfH, double radius) {
    vertices_.insert(vertices_.end(),
                     {static_cast<float>(x), static_cast<float>(y), static_cast<float>(u), static_cast<float>(v), color.r,
                      color.g, color.b, color.a, static_cast<float>(localX), static_cast<float>(localY),
                      static_cast<float>(halfW), static_cast<float>(halfH), static_cast<float>(radius)});
}

void Ui::glyphQuad(double x, double y, double w, double h, double u0, double v0, double u1, double v1, Color color) {
    const double left = x * scale_, top = y * scale_, right = (x + w) * scale_, bottom = (y + h) * scale_;
    const double corners[6][4] = {{left, top, u0, v0},  {right, top, u1, v0},    {right, bottom, u1, v1},
                                  {left, top, u0, v0},  {right, bottom, u1, v1}, {left, bottom, u0, v1}};
    for (const auto& c : corners) vertex(c[0], c[1], c[2] / atlasWidth_, c[3] / atlasHeight_, color);
}

void Ui::rect(double x, double y, double w, double h, Color color, double radius) {
    const double left = std::round(x * scale_), top = std::round(y * scale_);
    const double right = std::round((x + w) * scale_), bottom = std::round((y + h) * scale_);
    const double halfW = (right - left) / 2, halfH = (bottom - top) / 2;
    const double r = radius > 0 ? std::min(radius * scale_, std::min(halfW, halfH)) : -1;
    const double corners[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    for (const auto& c : corners) {
        vertex(left + halfW + c[0] * halfW, top + halfH + c[1] * halfH, -1, 0, color, c[0] * halfW, c[1] * halfH, halfW, halfH, r);
    }
}

void Ui::panel(double x, double y, double w, double h, Color color, double radius) {
    rect(x, y, w, h, color, radius);
    panels_.push_back({x, y, w, h});
}

bool Ui::over(double x, double y) const {
    return std::any_of(panelsLast_.begin(), panelsLast_.end(), [&](const Box& box) { return box.holds(x, y); });
}

void Ui::clip(double x, double y, double w, double h) {
    batches_.push_back({vertices_.size() / kFloats, true, {x, y, std::max(w, 0.0), std::max(h, 0.0)}});
}

void Ui::unclip() {
    batches_.push_back({vertices_.size() / kFloats, false, {}});
}

double Ui::beginScroll(int id, double x, double y, double w, double h) {
    clip(x, y, w, h);
    scrolling_ = id;
    Scroll& scroll = scrolls_[id];
    scroll.at = std::max(0.0, std::min(scroll.at, scroll.content - h));
    return scroll.at;
}

void Ui::endScroll(double contentHeight, double wheel) {
    const Box box = batches_.back().box;
    Scroll& scroll = scrolls_[scrolling_];
    scroll.content = contentHeight;
    const double most = contentHeight - box.h;
    if (most > 0) {
        if (hovering(box.x, box.y, box.w, box.h)) scroll.at -= wheel * 24;
        scroll.at = std::max(0.0, std::min(scroll.at, most));
        const double thumb = std::max(24.0, box.h * box.h / contentHeight);
        rect(box.x + box.w - 6, box.y + (box.h - thumb) * scroll.at / most, 3, thumb, theme::faint, 1.5);
    }
    scrolling_ = -1;
    unclip();
}

void Ui::ring(double centreX, double centreY, double radius, double width, Color color) {
    const int kSides = 28;
    for (int i = 0; i < kSides; ++i) {
        const double a = i * 2 * 3.14159265358979 / kSides, b = (i + 1.15) * 2 * 3.14159265358979 / kSides;
        line(centreX + radius * std::cos(a), centreY + radius * std::sin(a), centreX + radius * std::cos(b), centreY + radius * std::sin(b),
             width, color);
    }
}

void Ui::line(double x0, double y0, double x1, double y1, double width, Color color) {
    const double dx = x1 - x0, dy = y1 - y0, length = std::sqrt(dx * dx + dy * dy);
    if (length <= 0) return;
    const double sx = -dy / length * width / 2, sy = dx / length * width / 2;
    const double corners[6][2] = {{x0 + sx, y0 + sy}, {x1 + sx, y1 + sy}, {x1 - sx, y1 - sy},
                                  {x0 + sx, y0 + sy}, {x1 - sx, y1 - sy}, {x0 - sx, y0 - sy}};
    for (const auto& c : corners) vertex(c[0] * scale_, c[1] * scale_, -1, 0, color);
}

void Ui::triangle(double x0, double y0, double x1, double y1, double x2, double y2, Color color) {
    vertex(x0 * scale_, y0 * scale_, -1, 0, color);
    vertex(x1 * scale_, y1 * scale_, -1, 0, color);
    vertex(x2 * scale_, y2 * scale_, -1, 0, color);
}

double Ui::textWidth(const std::string& words, double size) const {
    double width = 0;
    for (unsigned char c : words) width += advance_[c >= 32 && c <= 126 ? c - 32 : '?' - 32];
    return width * size / fontSize_;
}

void Ui::text(double x, double y, const std::string& words, double size, Color color) {
    const double k = size / fontSize_;
    double pen = std::round(x * scale_) / scale_;
    const double top = std::round(y * scale_) / scale_;
    for (unsigned char c : words) {
        const int index = c >= 32 && c <= 126 ? c - 32 : '?' - 32;
        const int column = index % 16, line = index / 16;
        const double u = column * cellWidth_, v = 1 + line * cellHeight_;
        glyphQuad(pen - padding_ * k, top, cellWidth_ * k, cellHeight_ * k, u, v, u + cellWidth_, v + cellHeight_, color);
        pen += advance_[index] * k;
    }
}

void Ui::textIn(double x, double y, double h, const std::string& words, double size, Color color) {
    text(x, y + (h - size * 1.36) / 2, words, size, color);
}

// Drawn on a square 16 units across, with its middle at (0, 0).
void Ui::icon(Icon kind, double centreX, double centreY, double size, Color color) {
    const double u = size / 16, stroke = 1.5 * u;
    auto stretch = [&](std::initializer_list<std::pair<double, double>> points) {
        const std::pair<double, double>* before = nullptr;
        for (const auto& point : points) {
            if (before) line(centreX + before->first * u, centreY + before->second * u, centreX + point.first * u, centreY + point.second * u, stroke, color);
            if (before) rect(centreX + point.first * u - stroke / 2, centreY + point.second * u - stroke / 2, stroke, stroke, color, stroke / 2);
            before = &point;
        }
    };
    auto dot = [&](double x, double y, double radius) {
        rect(centreX + (x - radius) * u, centreY + (y - radius) * u, 2 * radius * u, 2 * radius * u, color, radius * u);
    };
    switch (kind) {
        case Icon::Arm:
            stretch({{-7, 7}, {1, 7}});
            stretch({{-3, 6}, {-4.5, -3}, {3, -5}});
            stretch({{7.5, -6.5}, {3, -5}, {6, -1.5}});
            dot(-4.5, -3, 2), dot(3, -5, 1.8), dot(-3, 5.4, 2);
            break;
        case Icon::Recordings:
            ring(centreX, centreY, 6.6 * u, stroke, color);
            dot(0, 0, 3.2);
            break;
        case Icon::View:
            stretch({{-7, -3.5}, {-3.5, -3.5}, {-2, -6}, {2, -6}, {3.5, -3.5}, {7, -3.5}, {7, 6}, {-7, 6}, {-7, -3.5}});
            ring(centreX, centreY + 1 * u, 2.7 * u, stroke, color);
            break;
        case Icon::Compare:
            stretch({{-7, -5.5}, {7, -5.5}, {7, 5.5}, {-7, 5.5}, {-7, -5.5}});
            rect(centreX, centreY - 5.5 * u, 7 * u, 11 * u, color);
            stretch({{0, -7.5}, {0, 7.5}});
            break;
        case Icon::Keys:
            stretch({{-7.5, -5}, {7.5, -5}, {7.5, 5}, {-7.5, 5}, {-7.5, -5}});
            for (double x : {-4.5, -1.5, 1.5, 4.5}) dot(x, -1.6, 0.95);
            stretch({{-3.5, 2}, {3.5, 2}});
            break;
        case Icon::Hide:
            stretch({{-5, -4.5}, {-0.5, 0}, {-5, 4.5}});
            stretch({{0.5, -4.5}, {5, 0}, {0.5, 4.5}});
            break;
        case Icon::Show:
            stretch({{5, -4.5}, {0.5, 0}, {5, 4.5}});
            stretch({{-0.5, -4.5}, {-5, 0}, {-0.5, 4.5}});
            break;
        case Icon::Right:
            stretch({{-2, -4.5}, {2.5, 0}, {-2, 4.5}});
            break;
    }
}

double Ui::paragraph(double x, double y, double width, const std::string& words, double size, Color color) {
    const double lineHeight = size * 1.35;
    std::istringstream in(words);
    std::string word, line;
    double used = 0;
    auto flush = [&]() {
        if (line.empty()) return;
        text(x, y + used, line, size, color);
        used += lineHeight;
        line.clear();
    };
    while (in >> word) {
        if (!line.empty() && textWidth(line + " " + word, size) > width) flush();
        while (textWidth(word, size) > width) {
            size_t fits = 1;
            while (fits < word.size() && textWidth(word.substr(0, fits + 1), size) <= width) ++fits;
            line = word.substr(0, fits);
            flush();
            word.erase(0, fits);
        }
        line += (line.empty() ? "" : " ") + word;
    }
    flush();
    return used;
}

double Ui::paragraphHeight(double width, const std::string& words, double size) {
    const size_t before = vertices_.size();
    const double height = paragraph(0, 0, width, words, size, {0, 0, 0, 0});
    vertices_.resize(before);
    return height;
}

bool Ui::hovering(double x, double y, double w, double h) const {
    const bool reachable = batches_.empty() || !batches_.back().clipped || batches_.back().box.holds(mouseX_, mouseY_);
    return reachable && Box{x, y, w, h}.holds(mouseX_, mouseY_);
}

// Notes that something with this label is on screen, and says whether --do asked for it to be clicked.
bool Ui::answersTo(const std::string& label) {
    drawn_.push_back(label);
    if (pretendLabel_.empty() || pretendLabel_ != label) return false;
    pretendLabel_.clear(), pretendAnswered_ = true;
    return true;
}

void Ui::labelIn(double x, double y, double w, double h, const std::string& label, double size, Color ink, Color keyInk, bool centred) {
    const size_t bracket = label.rfind(" (");
    const bool hasKey = bracket != std::string::npos && label.back() == ')';
    const std::string words = hasKey ? label.substr(0, bracket) : label;
    const std::string key = hasKey ? label.substr(bracket + 2, label.size() - bracket - 3) : "";
    const double keySize = size - 1.5, gap = 6;
    const double whole = textWidth(words, size) + (hasKey ? gap + textWidth(key, keySize) : 0);
    const double from = centred ? x + (w - whole) / 2 : x;
    textIn(from, y, h, words, size, ink);
    if (hasKey) textIn(from + textWidth(words, size) + gap, y + 0.4, h, key, keySize, keyInk);
}

bool Ui::button(double x, double y, double w, double h, const std::string& label, bool active) {
    const bool hovered = hovering(x, y, w, h), pretended = answersTo(label);
    rect(x, y, w, h, active ? theme::accent : hovered ? theme::hover : theme::button, 4);
    if (active && hovered) rect(x, y, w, h, {1, 1, 1, 0.10f}, 4);
    labelIn(x, y, w, h, label, 12.5, active ? theme::onAccent : hovered ? theme::strong : theme::text, active ? faded(theme::onAccent, 0.7f) : theme::faint, true);
    return (hovered && clicked_) || pretended;
}

bool Ui::iconButton(double x, double y, double size, Icon kind, const std::string& label) {
    const bool hovered = hovering(x, y, size, size), pretended = answersTo(label);
    if (hovered) rect(x, y, size, size, theme::hover, 4);
    icon(kind, x + size / 2, y + size / 2, 13, hovered ? theme::strong : theme::label);
    return (hovered && clicked_) || pretended;
}

int Ui::choice(double x, double y, double w, double h, const std::vector<std::string>& labels, int current) {
    rect(x, y, w, h, theme::field, 4);
    const double each = (w - 4) / labels.size();
    int picked = -1;
    for (int i = 0; i < static_cast<int>(labels.size()); ++i) {
        const double from = x + 2 + i * each;
        const bool hovered = hovering(from, y, each, h), pretended = answersTo(labels[i]);
        if (i == current) rect(from, y + 2, each, h - 4, theme::accent, 3);
        else if (hovered) rect(from, y + 2, each, h - 4, theme::hover, 3);
        labelIn(from, y, each, h, labels[i], 12, i == current ? theme::onAccent : hovered ? theme::strong : theme::text, theme::faint, true);
        if ((hovered && clicked_) || pretended) picked = i;
    }
    return picked;
}

bool Ui::tab(double x, double y, double w, double h, const Tab& tab) {
    const bool hovered = tab.enabled && hovering(x, y, w, h), pretended = answersTo(tab.label) && tab.enabled;
    if (tab.current) rect(x, y, w, h, theme::accent, 5);
    else if (hovered) rect(x, y, w, h, theme::hover, 5);
    const Color ink = faded(tab.current ? theme::onAccent : hovered ? theme::strong : theme::text, tab.enabled ? 1.0f : 0.35f);
    const double size = 10.5;
    icon(tab.icon, x + w / 2, y + h / 2 - 8, 18, ink);
    text(x + (w - textWidth(tab.label, size)) / 2, y + h / 2 + 4, tab.label, size, ink);
    if (tab.running) rect(x + w - 13, y + 7, 6, 6, tab.current ? theme::onAccent : theme::accent, 3);
    return (hovered && clicked_) || pretended;
}

bool Ui::row(double x, double y, double w, double h, const std::string& label, bool selected) {
    const bool hovered = hovering(x, y, w, h), pretended = answersTo(label);
    if (selected || hovered) rect(x, y, w, h, selected ? theme::accent : theme::hover, 3);
    textIn(x + 10, y, h, label, 12.5, selected ? theme::onAccent : hovered ? theme::strong : theme::text);
    return (hovered && clicked_) || pretended;
}

void Ui::heading(double x, double y, double h, const std::string& label) {
    drawn_.push_back(label);
    textIn(x, y, h, label, 13, theme::strong);
}

void Ui::caption(double x, double y, const std::string& label) {
    labelIn(x, y, 0, 16, label, 11.5, theme::label, theme::faint, false);
}

bool Ui::slider(int id, double x, double y, double w, const std::string& label, const std::string& value, double& fraction) {
    const double height = 22, size = 12;
    const double boxLeft = x + w * 0.40, boxWidth = w * 0.60;
    textIn(x, y, height, label, size, theme::text);

    const bool onBox = hovering(boxLeft, y, boxWidth, height);
    if (clicked_ && onBox) draggedSlider_ = id;
    bool changed = false;
    drawn_.push_back(label);
    if (!pretendSlider_.empty() && pretendSlider_ == label) {
        pretendSlider_.clear();
        const double wanted = pretendFraction_ < 0 ? 0 : pretendFraction_ > 1 ? 1 : pretendFraction_;
        changed = wanted != fraction;
        fraction = wanted;
    }
    if (draggedSlider_ == id && (held_ || clicked_)) {
        double wanted = (mouseX_ - boxLeft) / boxWidth;
        wanted = wanted < 0 ? 0 : wanted > 1 ? 1 : wanted;
        changed = wanted != fraction;
        fraction = wanted;
    }
    const bool lit = draggedSlider_ == id || onBox;
    rect(boxLeft, y, boxWidth, height, theme::field, 3);
    if (fraction > 0) rect(boxLeft, y, std::max(6.0, boxWidth * fraction), height, lit ? theme::accent : theme::fill, 3);
    textIn(boxLeft + (boxWidth - textWidth(value, size)) / 2, y, height, value, size, theme::strong);
    return changed;
}

bool Ui::progress(int id, double x, double y, double w, double& fraction, bool seekable) {
    const double height = 16, bar = 6;
    const bool over = seekable && hovering(x, y, w, height);
    if (clicked_ && over) draggedSlider_ = id;
    bool changed = false;
    if (seekable && draggedSlider_ == id && (held_ || clicked_)) {
        double wanted = (mouseX_ - x) / w;
        wanted = wanted < 0 ? 0 : wanted > 1 ? 1 : wanted;
        changed = wanted != fraction;
        fraction = wanted;
    }
    if (seekable && pretendSeek_ >= 0) {
        changed = pretendSeek_ != fraction;
        fraction = pretendSeek_ > 1 ? 1 : pretendSeek_;
        pretendSeek_ = -1;
    }
    const bool lit = seekable && (draggedSlider_ == id || over);
    const double top = y + (height - bar) / 2;
    rect(x, top, w, bar, theme::field, bar / 2);
    if (fraction > 0) rect(x, top, std::max(bar, w * fraction), bar, theme::accent, bar / 2);
    if (lit) rect(x + w * fraction - 5, y + height / 2 - 5, 10, 10, theme::strong, 5);
    return changed;
}

bool Ui::toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled) {
    const double height = 24, box = 15, size = 12.5;
    const bool hovered = enabled && hovering(x, y, w, height), pretended = answersTo(label);
    const bool flipped = (hovered && clicked_) || (pretended && enabled);
    if (flipped) on = !on;
    const float fade = enabled ? 1.0f : 0.4f;
    labelIn(x, y, w, height, label, size, faded(hovered ? theme::strong : theme::text, fade), faded(theme::faint, fade), false);
    const double left = x + w - box, top = y + (height - box) / 2;
    rect(left, top, box, box, faded(hovered ? theme::accent : theme::faint, fade), 3);
    rect(left + 1, top + 1, box - 2, box - 2, faded(on ? theme::accent : theme::field, fade), 2);
    if (on) {
        const Color tick = faded(theme::onAccent, fade);
        line(left + 3.6, top + 7.7, left + 6.4, top + 10.6, 1.6, tick);
        line(left + 6.4, top + 10.6, left + 11.4, top + 4.6, 1.6, tick);
    }
    return flipped;
}

int Ui::textField(int id, double x, double y, double w, std::string& text, size_t longest) {
    const double height = 28, size = 13, textLeft = x + 8;
    auto indexAt = [&](double px) {
        size_t best = 0;
        double nearest = 1e9;
        for (size_t i = 0; i <= text.size(); ++i) {
            const double away = std::abs(textLeft + textWidth(text.substr(0, i), size) - px);
            if (away < nearest) nearest = away, best = i;
        }
        return best;
    };
    auto wordStart = [&](size_t index) {
        while (index > 0 && (text[index - 1] == ' ') == (text[std::min(index, text.size() - 1)] == ' ')) --index;
        return index;
    };
    auto wordEnd = [&](size_t index) {
        while (index < text.size() && (text[index] == ' ') == (text[index > 0 ? index - 1 : 0] == ' ')) ++index;
        return index;
    };

    const bool inside = hovering(x, y, w, height);
    if (clicked_ && inside) {
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        const bool again = focused_ == id && now - lastClickAt_ < 0.4;
        lastClickAt_ = now;
        focused_ = id;
        fieldClicked_ = true;
        selectAll_ = false;
        cursor_ = anchor_ = indexAt(mouseX_);
        if (again && !text.empty()) {
            const size_t on = std::min(cursor_, text.size() - 1);
            anchor_ = on, cursor_ = on + 1;
            while (anchor_ > 0 && (text[anchor_ - 1] == ' ') == (text[on] == ' ')) --anchor_;
            while (cursor_ < text.size() && (text[cursor_] == ' ') == (text[on] == ' ')) ++cursor_;
        } else {
            selecting_ = true;
        }
    }
    const bool mine = focused_ == id;
    int result = 0;
    if (mine) {
        if (selectAll_) anchor_ = 0, cursor_ = text.size(), selectAll_ = false;
        cursor_ = std::min(cursor_, text.size());
        anchor_ = std::min(anchor_, text.size());
        if (!held_) selecting_ = false;
        if (selecting_ && !clicked_) cursor_ = indexAt(mouseX_);

        auto removeSelection = [&]() {
            const size_t from = std::min(cursor_, anchor_), to = std::max(cursor_, anchor_);
            if (from == to) return false;
            text.erase(from, to - from);
            cursor_ = anchor_ = from;
            return true;
        };
        for (const KeyPress& press : presses_) {
            const size_t from = std::min(cursor_, anchor_), to = std::max(cursor_, anchor_);
            switch (press.key) {
                case Key::Left:
                    if (!press.shift && from != to) cursor_ = from;
                    else if (press.word) cursor_ = cursor_ > 0 ? wordStart(cursor_ - 1) : 0;
                    else if (cursor_ > 0) --cursor_;
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::Right:
                    if (!press.shift && from != to) cursor_ = to;
                    else if (press.word) cursor_ = cursor_ < text.size() ? wordEnd(cursor_ + 1) : text.size();
                    else if (cursor_ < text.size()) ++cursor_;
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::Home:
                    cursor_ = 0;
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::End:
                    cursor_ = text.size();
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::Backspace:
                    if (!removeSelection() && cursor_ > 0) {
                        const size_t start = press.word ? wordStart(cursor_ - 1) : cursor_ - 1;
                        text.erase(start, cursor_ - start);
                        cursor_ = anchor_ = start;
                    }
                    break;
                case Key::Delete:
                    if (!removeSelection() && cursor_ < text.size()) {
                        const size_t stop = press.word ? wordEnd(cursor_ + 1) : cursor_ + 1;
                        text.erase(cursor_, stop - cursor_);
                    }
                    break;
                case Key::SelectAll:
                    anchor_ = 0, cursor_ = text.size();
                    break;
                case Key::Copy:
                case Key::Cut:
                    if (from != to) copied_ = text.substr(from, to - from);
                    if (press.key == Key::Cut) removeSelection();
                    break;
                case Key::Type: {
                    const char c = press.character;
                    const bool allowed = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' ||
                                         c == '_' || c == ' ';
                    if (!allowed) break;
                    removeSelection();
                    if (text.size() >= longest) break;
                    text.insert(text.begin() + static_cast<long>(cursor_), c);
                    anchor_ = ++cursor_;
                    break;
                }
            }
        }
        if (enter_) result = 1;
        if (escape_) result = -1;
        if (result) focused_ = -1;
    }
    rect(x, y, w, height, mine ? theme::accent : inside ? theme::faint : theme::field, 3);
    rect(x + 1, y + 1, w - 2, height - 2, theme::field, 2);
    if (mine && cursor_ != anchor_) {
        const double from = textLeft + textWidth(text.substr(0, std::min(cursor_, anchor_)), size);
        const double to = textLeft + textWidth(text.substr(0, std::max(cursor_, anchor_)), size);
        rect(from, y + 4, to - from, height - 8, theme::accent, 1);
    }
    textIn(textLeft, y, height, text, size, theme::strong);
    if (mine && (frame_ / 30 % 2 == 0 || selecting_)) {
        rect(textLeft + textWidth(text.substr(0, cursor_), size), y + 5, 1.5, height - 10, theme::strong);
    }
    return result;
}

void Ui::end() {
    if (!pretendLabel_.empty()) unanswered_ = pretendLabel_;
    if (!pretendSlider_.empty()) unanswered_ = pretendSlider_;
    pretendLabel_.clear();
    pretendSlider_.clear();
    pretendSeek_ = -1;
    drawnLast_ = drawn_;
    panelsLast_ = panels_;
    if ((clicked_ || pretendAnswered_) && !fieldClicked_) focused_ = -1;
    pretendAnswered_ = false;
    presses_.clear();
    enter_ = escape_ = false;
    if (vertices_.empty()) return;
    glViewport(0, 0, width_, height_);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(program_);
    glUniform2f(glGetUniformLocation(program_, "uSize"), static_cast<float>(width_), static_cast<float>(height_));
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glUniform1i(glGetUniformLocation(program_, "uFont"), 1);
    glBindVertexArray(vertexArray_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glBufferData(GL_ARRAY_BUFFER, vertices_.size() * sizeof(float), vertices_.data(), GL_STREAM_DRAW);
    for (size_t i = 0; i < batches_.size(); ++i) {
        const Batch& batch = batches_[i];
        const size_t stop = i + 1 < batches_.size() ? batches_[i + 1].firstVertex : vertices_.size() / kFloats;
        if (stop == batch.firstVertex) continue;
        if (batch.clipped) {
            const int left = static_cast<int>(std::round(batch.box.x * scale_)), top = static_cast<int>(std::round(batch.box.y * scale_));
            const int right = static_cast<int>(std::round((batch.box.x + batch.box.w) * scale_));
            const int bottom = static_cast<int>(std::round((batch.box.y + batch.box.h) * scale_));
            glEnable(GL_SCISSOR_TEST);
            glScissor(left, height_ - bottom, right - left, bottom - top);
        }
        glDrawArrays(GL_TRIANGLES, static_cast<int>(batch.firstVertex), static_cast<int>(stop - batch.firstVertex));
        glDisable(GL_SCISSOR_TEST);
    }
    glBindVertexArray(0);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}
