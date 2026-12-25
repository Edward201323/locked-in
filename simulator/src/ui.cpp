#include "ui.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iterator>
#include <sstream>
#include <utility>

#include <OpenGL/gl3.h>

#include "styles/gl_tools.h"

namespace {

const char* kVertexShader = R"(#version 410 core
layout(location = 0) in vec2 aPosition;
layout(location = 1) in vec2 aTexture;
layout(location = 2) in vec4 aColor;
layout(location = 3) in vec2 aFromMiddle;
layout(location = 4) in vec3 aHalfSizeAndCornerRadius;
uniform vec2 uSize;
out vec2 vTexture;
out vec4 vColor;
out vec2 vFromMiddle;
out vec3 vHalfSizeAndCornerRadius;

void main() {
    vTexture = aTexture;
    vColor = aColor;
    vFromMiddle = aFromMiddle;
    vHalfSizeAndCornerRadius = aHalfSizeAndCornerRadius;
    gl_Position = vec4(aPosition.x / uSize.x * 2.0 - 1.0, 1.0 - aPosition.y / uSize.y * 2.0, 0.0, 1.0);
}
)";

const char* kFragmentShader = R"(#version 410 core
in vec2 vTexture;
in vec4 vColor;
in vec2 vFromMiddle;
in vec3 vHalfSizeAndCornerRadius;
uniform sampler2D uFont;
out vec4 fragColor;

void main() {
    bool isGlyph = vTexture.x > -0.5;
    float ink = isGlyph ? texture(uFont, vTexture).r : 1.0;
    float cornerRadius = vHalfSizeAndCornerRadius.z;
    if (cornerRadius >= 0.0) {
        vec2 beyond = abs(vFromMiddle) - vHalfSizeAndCornerRadius.xy + cornerRadius;
        float outside = length(max(beyond, 0.0)) + min(max(beyond.x, beyond.y), 0.0) - cornerRadius;
        ink *= clamp(0.5 - outside, 0.0, 1.0);
    }
    fragColor = vec4(vColor.rgb, vColor.a * ink);
}
)";

const float kNoGlyph = -1;
const float kSharpCorners = -1;
const int kFirstCharacter = 32;
const double kLineHeightPerSize = 1.36;

Color faded(Color color, float by) {
    color.a *= by;
    return color;
}

Color inkOn(bool isAccented, bool hovered) {
    if (isAccented) return theme::onAccent;
    return hovered ? theme::strong : theme::text;
}

double clampedToUnit(double x) {
    return std::min(std::max(x, 0.0), 1.0);
}

int characterIndex(unsigned char character) {
    const bool isInFont = character >= kFirstCharacter && character <= 126;
    return (isInFont ? character : '?') - kFirstCharacter;
}

}

bool Ui::init(const std::string& fontFile, std::string& error) {
    if (!loadFont(fontFile, error)) return false;
    program_ = linkProgram(kVertexShader, kFragmentShader, error);
    if (!program_) {
        error = "menu " + error;
        return false;
    }
    makeVertexArray();
    return true;
}

bool Ui::loadFont(const std::string& fontFile, std::string& error) {
    std::ifstream file(fontFile, std::ios::binary);
    std::string magic;
    int maximum = 0;
    if (!(file >> magic >> atlasWidth_ >> atlasHeight_ >> maximum) || magic != "P5" || maximum != 255) {
        error = "cannot read the menu font " + fontFile + " (make it with simulator/tools/make_font.py)";
        return false;
    }
    file.get();
    std::string pixels((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    const size_t kMeasurementPixels = 100;
    const bool hasMeasurements = static_cast<size_t>(atlasWidth_) >= kMeasurementPixels;
    if (pixels.size() != static_cast<size_t>(atlasWidth_) * atlasHeight_ || !hasMeasurements) {
        error = fontFile + " is not a font made by simulator/tools/make_font.py";
        return false;
    }
    auto measurement = [&](int index) { return static_cast<unsigned char>(pixels[index]); };
    for (int i = 0; i < kCharacters; ++i) advance_[i] = measurement(i) / 4.0;
    cellWidth_ = measurement(kCharacters);
    cellHeight_ = measurement(kCharacters + 1);
    padding_ = measurement(kCharacters + 2);
    fontSize_ = measurement(kCharacters + 3);
    std::fill_n(pixels.begin(), kMeasurementPixels, 0);

    glGenTextures(1, &fontTexture_);
    glBindTexture(GL_TEXTURE_2D, fontTexture_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, atlasWidth_, atlasHeight_, 0, GL_RED, GL_UNSIGNED_BYTE, pixels.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return true;
}

void Ui::makeVertexArray() {
    glGenVertexArrays(1, &vertexArray_);
    glGenBuffers(1, &buffer_);
    glBindVertexArray(vertexArray_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    auto addAttribute = [](int location, int floats, size_t offset) {
        glEnableVertexAttribArray(location);
        glVertexAttribPointer(location, floats, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offset));
    };
    addAttribute(0, 2, offsetof(Vertex, x));
    addAttribute(1, 2, offsetof(Vertex, u));
    addAttribute(2, 4, offsetof(Vertex, color));
    addAttribute(3, 2, offsetof(Vertex, fromMiddleX));
    addAttribute(4, 3, offsetof(Vertex, halfWidth));
    glBindVertexArray(0);
}

void Ui::keys(const std::vector<KeyPress>& presses, bool enter, bool escape) {
    presses_ = presses;
    enter_ = enter;
    escape_ = escape;
}

std::string Ui::takeCopied() {
    std::string copied;
    copied.swap(copied_);
    return copied;
}

void Ui::begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held) {
    width_ = width;
    height_ = height;
    scale_ = scale;
    mouseX_ = mouseX;
    mouseY_ = mouseY;
    clicked_ = clicked;
    held_ = held;
    if (!held && !clicked) draggedSlider_ = -1;
    fieldClicked_ = false;
    ++frame_;
    vertices_.clear();
    batches_.assign(1, {0, false, {}});
    panels_.clear();
    drawn_.clear();
}

void Ui::focus(int id) {
    focused_ = id;
    fieldClicked_ = true;
    selectsAllWhenFocused_ = true;
}

void Ui::pretendSlide(const std::string& label, double fraction) {
    pretendSlider_ = label;
    pretendFraction_ = fraction;
}

std::string Ui::takeUnanswered() {
    std::string label;
    label.swap(unanswered_);
    return label;
}

void Ui::rect(double x, double y, double w, double h, Color color, double radius) {
    const double left = std::round(x * scale_);
    const double top = std::round(y * scale_);
    const double right = std::round((x + w) * scale_);
    const double bottom = std::round((y + h) * scale_);
    const double halfWidth = (right - left) / 2;
    const double halfHeight = (bottom - top) / 2;
    const double cornerRadius =
        radius > 0 ? std::min(radius * scale_, std::min(halfWidth, halfHeight)) : kSharpCorners;
    const double corners[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    for (const auto& corner : corners) {
        Vertex vertex{};
        vertex.x = static_cast<float>(left + halfWidth + corner[0] * halfWidth);
        vertex.y = static_cast<float>(top + halfHeight + corner[1] * halfHeight);
        vertex.u = kNoGlyph;
        vertex.color = color;
        vertex.fromMiddleX = static_cast<float>(corner[0] * halfWidth);
        vertex.fromMiddleY = static_cast<float>(corner[1] * halfHeight);
        vertex.halfWidth = static_cast<float>(halfWidth);
        vertex.halfHeight = static_cast<float>(halfHeight);
        vertex.cornerRadius = static_cast<float>(cornerRadius);
        vertices_.push_back(vertex);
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
    batches_.push_back({vertices_.size(), true, {x, y, std::max(w, 0.0), std::max(h, 0.0)}});
}

void Ui::unclip() {
    batches_.push_back({vertices_.size(), false, {}});
}

double Ui::beginScroll(int id, double x, double y, double w, double h) {
    clip(x, y, w, h);
    scrolling_ = id;
    Scroll& scroll = scrolls_[id];
    scroll.at = std::max(0.0, std::min(scroll.at, scroll.contentHeight - h));
    return scroll.at;
}

void Ui::endScroll(double contentHeight, double wheel) {
    const double kPointsPerWheelStep = 24;
    const double kLeastThumbHeight = 24;
    const Box box = batches_.back().box;
    Scroll& scroll = scrolls_[scrolling_];
    scroll.contentHeight = contentHeight;
    const double farthest = contentHeight - box.h;
    if (farthest > 0) {
        if (hovering(box.x, box.y, box.w, box.h)) scroll.at -= wheel * kPointsPerWheelStep;
        scroll.at = std::max(0.0, std::min(scroll.at, farthest));
        const double thumb = std::max(kLeastThumbHeight, box.h * box.h / contentHeight);
        rect(box.x + box.w - 6, box.y + (box.h - thumb) * scroll.at / farthest, 3, thumb, theme::faint, 1.5);
    }
    scrolling_ = -1;
    unclip();
}

void Ui::ring(double centreX, double centreY, double radius, double width, Color color) {
    const int kSides = 28;
    const double kSideLengthWithOverlap = 1.15;
    for (int i = 0; i < kSides; ++i) {
        const double from = i * 2 * M_PI / kSides;
        const double to = (i + kSideLengthWithOverlap) * 2 * M_PI / kSides;
        line(centreX + radius * std::cos(from), centreY + radius * std::sin(from), centreX + radius * std::cos(to),
             centreY + radius * std::sin(to), width, color);
    }
}

void Ui::line(double x0, double y0, double x1, double y1, double width, Color color) {
    const double dx = x1 - x0;
    const double dy = y1 - y0;
    const double length = std::sqrt(dx * dx + dy * dy);
    if (length <= 0) return;
    const double sideX = -dy / length * width / 2;
    const double sideY = dx / length * width / 2;
    const double corners[6][2] = {{x0 + sideX, y0 + sideY}, {x1 + sideX, y1 + sideY}, {x1 - sideX, y1 - sideY},
                                  {x0 + sideX, y0 + sideY}, {x1 - sideX, y1 - sideY}, {x0 - sideX, y0 - sideY}};
    for (const auto& corner : corners) {
        Vertex vertex{};
        vertex.x = static_cast<float>(corner[0] * scale_);
        vertex.y = static_cast<float>(corner[1] * scale_);
        vertex.u = kNoGlyph;
        vertex.color = color;
        vertex.cornerRadius = kSharpCorners;
        vertices_.push_back(vertex);
    }
}

double Ui::textWidth(const std::string& words, double size) const {
    double width = 0;
    for (unsigned char character : words) width += advance_[characterIndex(character)];
    return width * size / fontSize_;
}

void Ui::text(double x, double y, const std::string& words, double size, Color color) {
    double pen = std::round(x * scale_) / scale_;
    const double top = std::round(y * scale_) / scale_;
    for (unsigned char character : words) {
        glyph(pen, top, character, size, color);
        pen += advance_[characterIndex(character)] * (size / fontSize_);
    }
}

void Ui::glyph(double x, double y, unsigned char character, double size, Color color) {
    const int kCellsPerRow = 16;
    const int kMeasurementRows = 1;
    const double pointsPerPixel = size / fontSize_;
    const double cellLeft = x - padding_ * pointsPerPixel;
    const double width = cellWidth_ * pointsPerPixel;
    const double height = cellHeight_ * pointsPerPixel;
    const double left = cellLeft * scale_;
    const double top = y * scale_;
    const double right = (cellLeft + width) * scale_;
    const double bottom = (y + height) * scale_;
    const int index = characterIndex(character);
    const double atlasLeft = index % kCellsPerRow * cellWidth_;
    const double atlasTop = kMeasurementRows + index / kCellsPerRow * cellHeight_;
    const double atlasRight = atlasLeft + cellWidth_;
    const double atlasBottom = atlasTop + cellHeight_;
    const double corners[6][4] = {{left, top, atlasLeft, atlasTop},         {right, top, atlasRight, atlasTop},
                                  {right, bottom, atlasRight, atlasBottom}, {left, top, atlasLeft, atlasTop},
                                  {right, bottom, atlasRight, atlasBottom}, {left, bottom, atlasLeft, atlasBottom}};
    for (const auto& corner : corners) {
        Vertex vertex{};
        vertex.x = static_cast<float>(corner[0]);
        vertex.y = static_cast<float>(corner[1]);
        vertex.u = static_cast<float>(corner[2] / atlasWidth_);
        vertex.v = static_cast<float>(corner[3] / atlasHeight_);
        vertex.color = color;
        vertex.cornerRadius = kSharpCorners;
        vertices_.push_back(vertex);
    }
}

void Ui::textIn(double x, double y, double h, const std::string& words, double size, Color color) {
    text(x, y + (h - size * kLineHeightPerSize) / 2, words, size, color);
}

void Ui::icon(Icon kind, double centreX, double centreY, double size, Color color) {
    const double kUnitsAcross = 16;
    const double unit = size / kUnitsAcross;
    const double stroke = 1.5 * unit;
    auto dot = [&](double x, double y, double radius) {
        rect(centreX + (x - radius) * unit, centreY + (y - radius) * unit, 2 * radius * unit, 2 * radius * unit, color,
             radius * unit);
    };
    auto lines = [&](const std::vector<std::pair<double, double>>& points) {
        for (size_t i = 1; i < points.size(); ++i) {
            const double fromX = centreX + points[i - 1].first * unit;
            const double fromY = centreY + points[i - 1].second * unit;
            const double toX = centreX + points[i].first * unit;
            const double toY = centreY + points[i].second * unit;
            line(fromX, fromY, toX, toY, stroke, color);
            rect(toX - stroke / 2, toY - stroke / 2, stroke, stroke, color, stroke / 2);
        }
    };
    switch (kind) {
    case Icon::Arm:
        lines({{-7, 7}, {1, 7}});
        lines({{-3, 6}, {-4.5, -3}, {3, -5}});
        lines({{7.5, -6.5}, {3, -5}, {6, -1.5}});
        dot(-4.5, -3, 2);
        dot(3, -5, 1.8);
        dot(-3, 5.4, 2);
        break;
    case Icon::Recordings:
        ring(centreX, centreY, 6.6 * unit, stroke, color);
        dot(0, 0, 3.2);
        break;
    case Icon::View:
        lines({{-7, -3.5}, {-3.5, -3.5}, {-2, -6}, {2, -6}, {3.5, -3.5}, {7, -3.5}, {7, 6}, {-7, 6}, {-7, -3.5}});
        ring(centreX, centreY + 1 * unit, 2.7 * unit, stroke, color);
        break;
    case Icon::Keys:
        lines({{-7.5, -5}, {7.5, -5}, {7.5, 5}, {-7.5, 5}, {-7.5, -5}});
        for (double x : {-4.5, -1.5, 1.5, 4.5}) dot(x, -1.6, 0.95);
        lines({{-3.5, 2}, {3.5, 2}});
        break;
    case Icon::Hide:
        lines({{-5, -4.5}, {-0.5, 0}, {-5, 4.5}});
        lines({{0.5, -4.5}, {5, 0}, {0.5, 4.5}});
        break;
    case Icon::Show:
        lines({{5, -4.5}, {0.5, 0}, {5, 4.5}});
        lines({{-0.5, -4.5}, {-5, 0}, {-0.5, 4.5}});
        break;
    case Icon::Right:
        lines({{-2, -4.5}, {2.5, 0}, {-2, 4.5}});
        break;
    }
}

double Ui::paragraph(double x, double y, double width, const std::string& words, double size, Color color) {
    const double lineHeight = size * 1.35;
    std::istringstream in(words);
    std::string word, line;
    double used = 0;
    auto finishLine = [&]() {
        if (line.empty()) return;
        text(x, y + used, line, size, color);
        used += lineHeight;
        line.clear();
    };
    while (in >> word) {
        if (!line.empty() && textWidth(line + " " + word, size) > width) finishLine();
        while (textWidth(word, size) > width) {
            size_t fits = 1;
            while (fits < word.size() && textWidth(word.substr(0, fits + 1), size) <= width) ++fits;
            line = word.substr(0, fits);
            finishLine();
            word.erase(0, fits);
        }
        if (!line.empty()) line += " ";
        line += word;
    }
    finishLine();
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

bool Ui::isPretendClicked(const std::string& label) {
    drawn_.push_back(label);
    if (pretendLabel_.empty() || pretendLabel_ != label) return false;
    pretendLabel_.clear();
    pretendAnswered_ = true;
    return true;
}

void Ui::labelWithKey(const Box& box, const std::string& label, double size, Color ink, Color keyInk, bool centred) {
    const double kGap = 6;
    const double keySize = size - 1.5;
    const size_t bracket = label.rfind(" (");
    const bool hasKey = bracket != std::string::npos && label.back() == ')';
    const std::string words = hasKey ? label.substr(0, bracket) : label;
    const std::string key = hasKey ? label.substr(bracket + 2, label.size() - bracket - 3) : "";
    const double wordsWidth = textWidth(words, size);
    const double wholeWidth = wordsWidth + (hasKey ? kGap + textWidth(key, keySize) : 0);
    const double left = centred ? box.x + (box.w - wholeWidth) / 2 : box.x;
    textIn(left, box.y, box.h, words, size, ink);
    if (hasKey) textIn(left + wordsWidth + kGap, box.y + 0.4, box.h, key, keySize, keyInk);
}

bool Ui::button(double x, double y, double w, double h, const std::string& label, bool active) {
    const bool hovered = hovering(x, y, w, h);
    const bool pretended = isPretendClicked(label);
    if (active) {
        rect(x, y, w, h, theme::accent, 4);
        if (hovered) rect(x, y, w, h, {1, 1, 1, 0.10f}, 4);
    } else {
        rect(x, y, w, h, hovered ? theme::hover : theme::button, 4);
    }
    const Color keyInk = active ? faded(theme::onAccent, 0.7f) : theme::faint;
    labelWithKey({x, y, w, h}, label, 12.5, inkOn(active, hovered), keyInk, true);
    return (hovered && clicked_) || pretended;
}

bool Ui::iconButton(double x, double y, double size, Icon kind, const std::string& label) {
    const bool hovered = hovering(x, y, size, size);
    const bool pretended = isPretendClicked(label);
    if (hovered) rect(x, y, size, size, theme::hover, 4);
    icon(kind, x + size / 2, y + size / 2, 13, hovered ? theme::strong : theme::label);
    return (hovered && clicked_) || pretended;
}

int Ui::choice(double x, double y, double w, double h, const std::vector<std::string>& labels, int current) {
    rect(x, y, w, h, theme::field, 4);
    const double each = (w - 4) / labels.size();
    int picked = -1;
    for (int i = 0; i < static_cast<int>(labels.size()); ++i) {
        const double left = x + 2 + i * each;
        const bool hovered = hovering(left, y, each, h);
        const bool pretended = isPretendClicked(labels[i]);
        const bool isCurrent = i == current;
        if (isCurrent || hovered) rect(left, y + 2, each, h - 4, isCurrent ? theme::accent : theme::hover, 3);
        labelWithKey({left, y, each, h}, labels[i], 12, inkOn(isCurrent, hovered), theme::faint, true);
        if ((hovered && clicked_) || pretended) picked = i;
    }
    return picked;
}

bool Ui::tab(double x, double y, double w, double h, const Tab& tab) {
    const double kLabelSize = 10.5;
    const bool hovered = tab.enabled && hovering(x, y, w, h);
    const bool pretended = isPretendClicked(tab.label) && tab.enabled;
    if (tab.current || hovered) rect(x, y, w, h, tab.current ? theme::accent : theme::hover, 5);
    const Color ink = faded(inkOn(tab.current, hovered), tab.enabled ? 1.0f : 0.35f);
    icon(tab.icon, x + w / 2, y + h / 2 - 8, 18, ink);
    text(x + (w - textWidth(tab.label, kLabelSize)) / 2, y + h / 2 + 4, tab.label, kLabelSize, ink);
    if (tab.running) rect(x + w - 13, y + 7, 6, 6, tab.current ? theme::onAccent : theme::accent, 3);
    return (hovered && clicked_) || pretended;
}

bool Ui::row(double x, double y, double w, double h, const std::string& label, bool selected) {
    const bool hovered = hovering(x, y, w, h);
    const bool pretended = isPretendClicked(label);
    if (selected || hovered) rect(x, y, w, h, selected ? theme::accent : theme::hover, 3);
    textIn(x + 10, y, h, label, 12.5, inkOn(selected, hovered));
    return (hovered && clicked_) || pretended;
}

void Ui::heading(double x, double y, double h, const std::string& label) {
    drawn_.push_back(label);
    textIn(x, y, h, label, 13, theme::strong);
}

void Ui::caption(double x, double y, const std::string& label) {
    labelWithKey({x, y, 0, 16}, label, 11.5, theme::label, theme::faint, false);
}

bool Ui::slider(int id, double x, double y, double w, const std::string& label, const std::string& value,
                double& fraction) {
    const double kHeight = 22;
    const double kTextSize = 12;
    const double kLeastFill = 6;
    const double boxLeft = x + w * 0.40;
    const double boxWidth = w * 0.60;
    textIn(x, y, kHeight, label, kTextSize, theme::text);

    const bool hovered = hovering(boxLeft, y, boxWidth, kHeight);
    if (clicked_ && hovered) draggedSlider_ = id;
    drawn_.push_back(label);
    bool changed = false;
    auto moveTo = [&](double wanted) {
        changed = clampedToUnit(wanted) != fraction;
        fraction = clampedToUnit(wanted);
    };
    if (!pretendSlider_.empty() && pretendSlider_ == label) {
        pretendSlider_.clear();
        moveTo(pretendFraction_);
    }
    if (isDragging(id)) moveTo((mouseX_ - boxLeft) / boxWidth);

    const bool lit = draggedSlider_ == id || hovered;
    rect(boxLeft, y, boxWidth, kHeight, theme::field, 3);
    if (fraction > 0) {
        const double fillWidth = std::max(kLeastFill, boxWidth * fraction);
        rect(boxLeft, y, fillWidth, kHeight, lit ? theme::accent : theme::sliderFill, 3);
    }
    const double valueLeft = boxLeft + (boxWidth - textWidth(value, kTextSize)) / 2;
    textIn(valueLeft, y, kHeight, value, kTextSize, theme::strong);
    return changed;
}

bool Ui::progress(int id, double x, double y, double w, double& fraction, bool seekable) {
    const double kHeight = 16;
    const double kBarHeight = 6;
    const double kKnobSize = 10;
    const bool hovered = seekable && hovering(x, y, w, kHeight);
    if (clicked_ && hovered) draggedSlider_ = id;
    bool changed = false;
    if (seekable && isDragging(id)) {
        const double wanted = clampedToUnit((mouseX_ - x) / w);
        changed = wanted != fraction;
        fraction = wanted;
    }
    if (seekable && pretendSeek_ >= 0) {
        changed = pretendSeek_ != fraction;
        fraction = clampedToUnit(pretendSeek_);
        pretendSeek_ = -1;
    }

    const double barTop = y + (kHeight - kBarHeight) / 2;
    rect(x, barTop, w, kBarHeight, theme::field, kBarHeight / 2);
    if (fraction > 0) {
        rect(x, barTop, std::max(kBarHeight, w * fraction), kBarHeight, theme::accent, kBarHeight / 2);
    }
    const bool showsKnob = seekable && (draggedSlider_ == id || hovered);
    if (showsKnob) {
        rect(x + w * fraction - kKnobSize / 2, y + kHeight / 2 - kKnobSize / 2, kKnobSize, kKnobSize, theme::strong,
             kKnobSize / 2);
    }
    return changed;
}

bool Ui::toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled) {
    const double kHeight = 24;
    const double kBoxSize = 15;
    const bool hovered = enabled && hovering(x, y, w, kHeight);
    const bool pretended = isPretendClicked(label) && enabled;
    const bool flipped = (hovered && clicked_) || pretended;
    if (flipped) on = !on;

    const float fade = enabled ? 1.0f : 0.4f;
    labelWithKey({x, y, w, kHeight}, label, 12.5, faded(inkOn(false, hovered), fade), faded(theme::faint, fade), false);
    const double left = x + w - kBoxSize;
    const double top = y + (kHeight - kBoxSize) / 2;
    rect(left, top, kBoxSize, kBoxSize, faded(hovered ? theme::accent : theme::faint, fade), 3);
    rect(left + 1, top + 1, kBoxSize - 2, kBoxSize - 2, faded(on ? theme::accent : theme::field, fade), 2);
    if (on) {
        const Color tick = faded(theme::onAccent, fade);
        line(left + 3.6, top + 7.7, left + 6.4, top + 10.6, 1.6, tick);
        line(left + 6.4, top + 10.6, left + 11.4, top + 4.6, 1.6, tick);
    }
    return flipped;
}

namespace {

const double kFieldTextSize = 13;

double secondsNow() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}

size_t Ui::cursorPositionAt(double mouseX, double textLeft, const std::string& text) const {
    size_t nearest = 0;
    double nearestDistance = 1e9;
    for (size_t i = 0; i <= text.size(); ++i) {
        const double distance = std::fabs(textLeft + textWidth(text.substr(0, i), kFieldTextSize) - mouseX);
        if (distance < nearestDistance) {
            nearestDistance = distance;
            nearest = i;
        }
    }
    return nearest;
}

void Ui::clickTextField(int id, double textLeft, const std::string& text) {
    const double kDoubleClickSeconds = 0.4;
    const double now = secondsNow();
    const bool isDoubleClick = focused_ == id && now - lastClickSeconds_ < kDoubleClickSeconds;
    lastClickSeconds_ = now;
    focused_ = id;
    fieldClicked_ = true;
    selectsAllWhenFocused_ = false;
    const size_t position = cursorPositionAt(mouseX_, textLeft, text);
    edit_.placeCursor(position);
    if (isDoubleClick && !text.empty()) {
        edit_.selectWordAt(position, text);
    } else {
        selecting_ = true;
    }
}

int Ui::editTextField(double textLeft, std::string& text, size_t longest) {
    if (selectsAllWhenFocused_) edit_.selectAll(text);
    selectsAllWhenFocused_ = false;
    edit_.keepWithin(text);
    if (!held_) selecting_ = false;
    if (selecting_ && !clicked_) edit_.selectTo(cursorPositionAt(mouseX_, textLeft, text));
    for (const KeyPress& press : presses_) edit_.press(press, text, longest, copied_);
    if (!enter_ && !escape_) return 0;
    focused_ = -1;
    return escape_ ? -1 : 1;
}

void Ui::drawTextField(const Box& box, double textLeft, const std::string& text, bool isFocused, bool hovered) {
    const int kFramesPerBlink = 30;
    auto positionOf = [&](size_t index) { return textLeft + textWidth(text.substr(0, index), kFieldTextSize); };
    Color border = hovered ? theme::faint : theme::field;
    if (isFocused) border = theme::accent;
    rect(box.x, box.y, box.w, box.h, border, 3);
    rect(box.x + 1, box.y + 1, box.w - 2, box.h - 2, theme::field, 2);
    if (isFocused && edit_.hasSelection()) {
        const double left = positionOf(edit_.selectionBegin());
        rect(left, box.y + 4, positionOf(edit_.selectionEnd()) - left, box.h - 8, theme::accent, 1);
    }
    textIn(textLeft, box.y, box.h, text, kFieldTextSize, theme::strong);
    const bool showsCursor = selecting_ || frame_ / kFramesPerBlink % 2 == 0;
    if (isFocused && showsCursor) rect(positionOf(edit_.cursor()), box.y + 5, 1.5, box.h - 10, theme::strong);
}

int Ui::textField(int id, double x, double y, double w, std::string& text, size_t longest) {
    const Box box{x, y, w, 28};
    const double textLeft = x + 8;
    const bool hovered = hovering(box.x, box.y, box.w, box.h);
    if (clicked_ && hovered) clickTextField(id, textLeft, text);
    const bool isFocused = focused_ == id;
    const int result = isFocused ? editTextField(textLeft, text, longest) : 0;
    drawTextField(box, textLeft, text, isFocused, hovered);
    return result;
}

void Ui::drawBatch(const Batch& batch, size_t endVertex) {
    if (endVertex == batch.firstVertex) return;
    if (batch.clipped) {
        const int left = static_cast<int>(std::round(batch.box.x * scale_));
        const int top = static_cast<int>(std::round(batch.box.y * scale_));
        const int right = static_cast<int>(std::round((batch.box.x + batch.box.w) * scale_));
        const int bottom = static_cast<int>(std::round((batch.box.y + batch.box.h) * scale_));
        glEnable(GL_SCISSOR_TEST);
        glScissor(left, height_ - bottom, right - left, bottom - top);
    }
    glDrawArrays(GL_TRIANGLES, static_cast<int>(batch.firstVertex), static_cast<int>(endVertex - batch.firstVertex));
    glDisable(GL_SCISSOR_TEST);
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
    enter_ = false;
    escape_ = false;
    if (vertices_.empty()) return;
    glViewport(0, 0, width_, height_);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(program_);
    glUniform2f(glGetUniformLocation(program_, "uSize"), static_cast<float>(width_), static_cast<float>(height_));
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, fontTexture_);
    glUniform1i(glGetUniformLocation(program_, "uFont"), 1);
    glBindVertexArray(vertexArray_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glBufferData(GL_ARRAY_BUFFER, vertices_.size() * sizeof(Vertex), vertices_.data(), GL_STREAM_DRAW);
    for (size_t i = 0; i < batches_.size(); ++i) {
        const bool isLast = i + 1 == batches_.size();
        drawBatch(batches_[i], isLast ? vertices_.size() : batches_[i + 1].firstVertex);
    }
    glBindVertexArray(0);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}
