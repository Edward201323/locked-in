#include "ui.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <sstream>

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
const int kLastCharacter = 126;
const double kTextHeightPerSize = 1.36;
const double kParagraphSpacingPerSize = 1.35;
const double kFieldTextSize = 13;
const double kNumberNameSize = 12;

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

int indexInFont(unsigned char character) {
    const bool isInFont = character >= kFirstCharacter && character <= kLastCharacter;
    return (isInFont ? character : '?') - kFirstCharacter;
}

double secondsNow() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string shortNumber(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.2f", value);
    std::string number = text;
    number.erase(number.find_last_not_of('0') + 1);
    if (number.back() == '.') number.pop_back();
    return number == "-0" ? "0" : number;
}

std::optional<double> numberIn(const std::string& text) {
    if (text.empty()) return std::nullopt;
    char* end = nullptr;
    const double number = std::strtod(text.c_str(), &end);
    if (*end != '\0') return std::nullopt;
    return number;
}

struct LabelWithKey {
    std::string words;
    std::string key;
};

LabelWithKey splitKeyInBrackets(const std::string& label) {
    const size_t bracket = label.rfind(" (");
    if (bracket == std::string::npos || label.back() != ')') return {label, ""};
    return {label.substr(0, bracket), label.substr(bracket + 2, label.size() - bracket - 3)};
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
    const int kMeasurementPixels = 100;
    if (pixels.size() != static_cast<size_t>(atlasWidth_) * atlasHeight_ || atlasWidth_ < kMeasurementPixels) {
        error = fontFile + " is not a font made by simulator/tools/make_font.py";
        return false;
    }
    enum MeasurementPixel { kFirstAdvance = 0, kCellWidth = kCharacters, kCellHeight, kPadding, kFontSize };
    const double kStoredUnitsPerPixel = 4;
    auto measurement = [&](int pixel) { return static_cast<unsigned char>(pixels[pixel]); };
    for (int i = 0; i < kCharacters; ++i) advance_[i] = measurement(kFirstAdvance + i) / kStoredUnitsPerPixel;
    cellWidth_ = measurement(kCellWidth);
    cellHeight_ = measurement(kCellHeight);
    padding_ = measurement(kPadding);
    fontSize_ = measurement(kFontSize);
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

std::string Ui::takeCopied() {
    std::string copied;
    copied.swap(copied_);
    return copied;
}

void Ui::begin(int widthPixels, int heightPixels, double pixelsPerPoint, double mouseX, double mouseY, bool clicked,
               bool held) {
    widthPixels_ = widthPixels;
    heightPixels_ = heightPixels;
    pixelsPerPoint_ = pixelsPerPoint;
    mouseX_ = mouseX;
    mouseY_ = mouseY;
    clicked_ = clicked;
    held_ = held;
    if (!isHeld()) draggedSlider_ = -1;
    keepsFocusThisFrame_ = false;
    typedNumberProblem_.clear();
    ++frame_;
    vertices_.clear();
    batches_.assign(1, {0, false, {}});
    panels_.clear();
    labelsThisFrame_.clear();
}

void Ui::focus(int id) {
    focused_ = id;
    keepsFocusThisFrame_ = true;
    selectsAllWhenFocused_ = true;
}

void Ui::scriptedSlide(const std::string& label, double fraction) {
    scriptedSliderLabel_ = label;
    scriptedSliderFraction_ = fraction;
}

std::string Ui::takeUnmatchedScriptLabel() {
    std::string label;
    label.swap(unmatchedScriptLabel_);
    return label;
}

void Ui::rect(double x, double y, double w, double h, Color color, double radius) {
    const double left = std::round(x * pixelsPerPoint_);
    const double top = std::round(y * pixelsPerPoint_);
    const double right = std::round((x + w) * pixelsPerPoint_);
    const double bottom = std::round((y + h) * pixelsPerPoint_);
    const double halfWidth = (right - left) / 2;
    const double halfHeight = (bottom - top) / 2;
    const double cornerRadius =
        radius > 0 ? std::min(radius * pixelsPerPoint_, std::min(halfWidth, halfHeight)) : kSharpCorners;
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

bool Ui::isOnPanel(double x, double y) const {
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
    const Box visible = clippedTo();
    Scroll& scroll = scrolls_[scrolling_];
    scroll.contentHeight = contentHeight;
    const double farthest = contentHeight - visible.h;
    if (farthest > 0) {
        if (hovering(visible.x, visible.y, visible.w, visible.h)) scroll.at -= wheel * kPointsPerWheelStep;
        scroll.at = std::max(0.0, std::min(scroll.at, farthest));
        const double thumb = std::max(kLeastThumbHeight, visible.h * visible.h / contentHeight);
        const double thumbTop = visible.y + (visible.h - thumb) * scroll.at / farthest;
        rect(visible.x + visible.w - 6, thumbTop, 3, thumb, theme::faint, 1.5);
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
        vertex.x = static_cast<float>(corner[0] * pixelsPerPoint_);
        vertex.y = static_cast<float>(corner[1] * pixelsPerPoint_);
        vertex.u = kNoGlyph;
        vertex.color = color;
        vertex.cornerRadius = kSharpCorners;
        vertices_.push_back(vertex);
    }
}

double Ui::textWidth(const std::string& words, double size) const {
    double width = 0;
    for (unsigned char character : words) width += advance_[indexInFont(character)];
    return width * size / fontSize_;
}

void Ui::text(double x, double y, const std::string& words, double size, Color color) {
    double pen = std::round(x * pixelsPerPoint_) / pixelsPerPoint_;
    const double top = std::round(y * pixelsPerPoint_) / pixelsPerPoint_;
    const double pointsPerAtlasPixel = size / fontSize_;
    for (unsigned char character : words) {
        const int index = indexInFont(character);
        glyph(pen, top, index, pointsPerAtlasPixel, color);
        pen += advance_[index] * pointsPerAtlasPixel;
    }
}

void Ui::glyph(double x, double y, int characterIndex, double pointsPerAtlasPixel, Color color) {
    const int kCellsPerRow = 16;
    const int kMeasurementRows = 1;
    const double cellLeft = x - padding_ * pointsPerAtlasPixel;
    const double width = cellWidth_ * pointsPerAtlasPixel;
    const double height = cellHeight_ * pointsPerAtlasPixel;
    const double left = cellLeft * pixelsPerPoint_;
    const double top = y * pixelsPerPoint_;
    const double right = (cellLeft + width) * pixelsPerPoint_;
    const double bottom = (y + height) * pixelsPerPoint_;
    const double atlasLeft = characterIndex % kCellsPerRow * cellWidth_;
    const double atlasTop = kMeasurementRows + characterIndex / kCellsPerRow * cellHeight_;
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

void Ui::textInRow(double x, double y, double rowHeight, const std::string& words, double size, Color color) {
    text(x, y + (rowHeight - size * kTextHeightPerSize) / 2, words, size, color);
}

void Ui::icon(Icon kind, double centreX, double centreY, double size, Color color) {
    const double kUnitsAcross = 16;
    const double unit = size / kUnitsAcross;
    const double stroke = 1.5 * unit;
    auto dot = [&](double x, double y, double radius) {
        rect(centreX + (x - radius) * unit, centreY + (y - radius) * unit, 2 * radius * unit, 2 * radius * unit, color,
             radius * unit);
    };
    struct Point {
        double x, y;
    };
    auto lines = [&](std::initializer_list<Point> points) {
        const Point* from = points.begin();
        for (const Point* to = from + 1; to != points.end(); ++to) {
            const double toX = centreX + to->x * unit;
            const double toY = centreY + to->y * unit;
            line(centreX + from->x * unit, centreY + from->y * unit, toX, toY, stroke, color);
            rect(toX - stroke / 2, toY - stroke / 2, stroke, stroke, color, stroke / 2);
            from = to;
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
    case Icon::Build:
        lines({{0, -7}, {6.5, -3.5}, {6.5, 3.5}, {0, 7}, {-6.5, 3.5}, {-6.5, -3.5}, {0, -7}});
        lines({{-6.5, -3.5}, {0, 0}, {6.5, -3.5}});
        lines({{0, 0}, {0, 7}});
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

std::vector<std::string> Ui::wrapLines(const std::string& words, double width, double size) const {
    std::vector<std::string> lines;
    std::string word, line;
    auto finishLine = [&]() {
        if (!line.empty()) lines.push_back(line);
        line.clear();
    };
    std::istringstream in(words);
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
    return lines;
}

double Ui::drawParagraph(double x, double y, double width, const std::string& words, double size, Color color) {
    const double lineSpacing = size * kParagraphSpacingPerSize;
    double height = 0;
    for (const std::string& line : wrapLines(words, width, size)) {
        text(x, y + height, line, size, color);
        height += lineSpacing;
    }
    return height;
}

double Ui::paragraphHeight(double width, const std::string& words, double size) {
    const double lineSpacing = size * kParagraphSpacingPerSize;
    const size_t lineCount = wrapLines(words, width, size).size();
    double height = 0;
    for (size_t i = 0; i < lineCount; ++i) height += lineSpacing;
    return height;
}

bool Ui::hovering(double x, double y, double w, double h) const {
    const bool reachable = batches_.empty() || !batches_.back().clipped || batches_.back().box.holds(mouseX_, mouseY_);
    return reachable && Box{x, y, w, h}.holds(mouseX_, mouseY_);
}

bool Ui::addClickable(const std::string& label, bool hovered) {
    labelsThisFrame_.push_back(label);
    const bool isScriptedClick = !scriptedClickLabel_.empty() && scriptedClickLabel_ == label;
    if (isScriptedClick) {
        scriptedClickLabel_.clear();
        scriptedClickMatched_ = true;
    }
    return isScriptedClick || (hovered && clicked_);
}

void Ui::labelWithKey(const Box& box, const std::string& label, double size, Color ink, Color keyInk, bool centred) {
    const double kGap = 6;
    const double keySize = size - 1.5;
    const auto [words, key] = splitKeyInBrackets(label);
    const double wordsWidth = textWidth(words, size);
    const double wholeWidth = wordsWidth + (key.empty() ? 0 : kGap + textWidth(key, keySize));
    const double left = centred ? box.x + (box.w - wholeWidth) / 2 : box.x;
    textInRow(left, box.y, box.h, words, size, ink);
    if (!key.empty()) textInRow(left + wordsWidth + kGap, box.y + 0.4, box.h, key, keySize, keyInk);
}

bool Ui::button(double x, double y, double w, double h, const std::string& label, bool active, bool enabled) {
    const bool hovered = enabled && hovering(x, y, w, h);
    const bool clicked = addClickable(label, hovered) && enabled;
    if (!enabled) {
        const float kFade = 0.4f;
        rect(x, y, w, h, faded(theme::button, kFade), 4);
        labelWithKey({x, y, w, h}, label, 12.5, faded(theme::text, kFade), faded(theme::faint, kFade), true);
        return false;
    }
    if (active) {
        rect(x, y, w, h, theme::accent, 4);
        if (hovered) rect(x, y, w, h, {1, 1, 1, 0.10f}, 4);
    } else {
        rect(x, y, w, h, hovered ? theme::hover : theme::button, 4);
    }
    const Color keyInk = active ? faded(theme::onAccent, 0.7f) : theme::faint;
    labelWithKey({x, y, w, h}, label, 12.5, inkOn(active, hovered), keyInk, true);
    return clicked;
}

bool Ui::iconButton(double x, double y, double size, Icon kind, const std::string& label) {
    const bool hovered = hovering(x, y, size, size);
    const bool clicked = addClickable(label, hovered);
    if (hovered) rect(x, y, size, size, theme::hover, 4);
    icon(kind, x + size / 2, y + size / 2, 13, hovered ? theme::strong : theme::label);
    return clicked;
}

int Ui::segmentedChoice(double x, double y, double w, double h, const std::vector<std::string>& labels, int current) {
    rect(x, y, w, h, theme::field, 4);
    const double each = (w - 4) / labels.size();
    int picked = -1;
    for (int i = 0; i < static_cast<int>(labels.size()); ++i) {
        const double left = x + 2 + i * each;
        const bool hovered = hovering(left, y, each, h);
        const bool clicked = addClickable(labels[i], hovered);
        const bool isCurrent = i == current;
        if (isCurrent || hovered) rect(left, y + 2, each, h - 4, isCurrent ? theme::accent : theme::hover, 3);
        labelWithKey({left, y, each, h}, labels[i], 12, inkOn(isCurrent, hovered), theme::faint, true);
        if (clicked) picked = i;
    }
    return picked;
}

bool Ui::tab(double x, double y, double w, double h, const Tab& tab) {
    const double kLabelSize = 10.5;
    const bool hovered = tab.enabled && hovering(x, y, w, h);
    const bool clicked = addClickable(tab.label, hovered) && tab.enabled;
    if (tab.current || hovered) rect(x, y, w, h, tab.current ? theme::accent : theme::hover, 5);
    const Color ink = faded(inkOn(tab.current, hovered), tab.enabled ? 1.0f : 0.35f);
    icon(tab.icon, x + w / 2, y + h / 2 - 8, 18, ink);
    text(x + (w - textWidth(tab.label, kLabelSize)) / 2, y + h / 2 + 4, tab.label, kLabelSize, ink);
    if (tab.running) rect(x + w - 13, y + 7, 6, 6, tab.current ? theme::onAccent : theme::accent, 3);
    return clicked;
}

bool Ui::row(double x, double y, double w, double h, const std::string& label, bool selected) {
    const bool hovered = hovering(x, y, w, h);
    const bool clicked = addClickable(label, hovered);
    if (selected || hovered) rect(x, y, w, h, selected ? theme::accent : theme::hover, 3);
    textInRow(x + 10, y, h, label, 12.5, inkOn(selected, hovered));
    return clicked;
}

void Ui::heading(double x, double y, double h, const std::string& label) {
    labelsThisFrame_.push_back(label);
    textInRow(x, y, h, label, 13, theme::strong);
}

void Ui::caption(double x, double y, const std::string& label) {
    labelWithKey({x, y, 0, 16}, label, 11.5, theme::label, theme::faint, false);
}

bool Ui::slider(int id, double x, double y, double w, const std::string& label, const std::string& valueText,
                double& fraction) {
    const double kHeight = 22;
    const double kTextSize = 12;
    const double kLeastFill = 6;
    const double boxLeft = x + w * 0.40;
    const double boxWidth = w * 0.60;
    textInRow(x, y, kHeight, label, kTextSize, theme::text);

    const bool hovered = hovering(boxLeft, y, boxWidth, kHeight);
    if (clicked_ && hovered) draggedSlider_ = id;
    labelsThisFrame_.push_back(label);
    bool changed = false;
    auto moveTo = [&](double newFraction) {
        changed = clampedToUnit(newFraction) != fraction;
        fraction = clampedToUnit(newFraction);
    };
    if (!scriptedSliderLabel_.empty() && scriptedSliderLabel_ == label) {
        scriptedSliderLabel_.clear();
        moveTo(scriptedSliderFraction_);
    }
    if (isDragging(id)) moveTo((mouseX_ - boxLeft) / boxWidth);

    const bool lit = draggedSlider_ == id || hovered;
    rect(boxLeft, y, boxWidth, kHeight, theme::field, 3);
    if (fraction > 0) {
        const double fillWidth = std::max(kLeastFill, boxWidth * fraction);
        rect(boxLeft, y, fillWidth, kHeight, lit ? theme::accent : theme::sliderFill, 3);
    }
    const double valueLeft = boxLeft + (boxWidth - textWidth(valueText, kTextSize)) / 2;
    textInRow(valueLeft, y, kHeight, valueText, kTextSize, theme::strong);
    return changed;
}

bool Ui::progressBar(int id, double x, double y, double w, double& fraction, bool seekable) {
    const double kHeight = 16;
    const double kBarHeight = 6;
    const double kKnobSize = 10;
    const bool hovered = seekable && hovering(x, y, w, kHeight);
    if (clicked_ && hovered) draggedSlider_ = id;
    bool changed = false;
    if (seekable && isDragging(id)) {
        const double newFraction = clampedToUnit((mouseX_ - x) / w);
        changed = newFraction != fraction;
        fraction = newFraction;
    }
    if (seekable && scriptedSeekFraction_ >= 0) {
        changed = scriptedSeekFraction_ != fraction;
        fraction = clampedToUnit(scriptedSeekFraction_);
        scriptedSeekFraction_ = -1;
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
    const bool flipped = addClickable(label, hovered) && enabled;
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
    keepsFocusThisFrame_ = true;
    selectsAllWhenFocused_ = false;
    const size_t position = cursorPositionAt(mouseX_, textLeft, text);
    edit_.placeCursor(position);
    if (isDoubleClick && !text.empty()) {
        edit_.selectWordAt(position, text);
    } else {
        selecting_ = true;
    }
}

FieldResult Ui::editTextField(double textLeft, TypedText kind, std::string& text, size_t maxLength) {
    if (selectsAllWhenFocused_) edit_.selectAll(text);
    selectsAllWhenFocused_ = false;
    edit_.keepWithin(text);
    if (!held_) selecting_ = false;
    if (selecting_ && !clicked_) edit_.selectTo(cursorPositionAt(mouseX_, textLeft, text));
    for (const KeyPress& press : keys_.presses) edit_.apply(press, kind, text, maxLength, copied_);
    if (!keys_.enter && !keys_.escape) return FieldResult::Editing;
    focused_ = -1;
    return keys_.escape ? FieldResult::Cancelled : FieldResult::Accepted;
}

void Ui::drawTextField(const Box& box, double textLeft, const std::string& text, bool isFocused, bool hovered,
                       bool enabled) {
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
    textInRow(textLeft, box.y, box.h, text, kFieldTextSize, faded(theme::strong, enabled ? 1.0f : 0.4f));
    const bool showsCursor = selecting_ || frame_ / kFramesPerBlink % 2 == 0;
    if (isFocused && showsCursor) rect(positionOf(edit_.cursor()), box.y + 5, 1.5, box.h - 10, theme::strong);
}

FieldResult Ui::textField(int id, double x, double y, double w, std::string& text, size_t maxLength) {
    const Box box{x, y, w, 28};
    const double textLeft = x + 8;
    const bool hovered = hovering(box.x, box.y, box.w, box.h);
    if (clicked_ && hovered) clickTextField(id, textLeft, text);
    const bool isFocused = focused_ == id;
    FieldResult result = FieldResult::Editing;
    if (isFocused) result = editTextField(textLeft, TypedText::Name, text, maxLength);
    drawTextField(box, textLeft, text, isFocused, hovered);
    return result;
}

bool Ui::editNumber(const NumberField& field, double textLeft, double& value) {
    const size_t kLongestNumber = 8;
    if (editedNumber_ != field.id) {
        editedNumber_ = field.id;
        numberText_ = shortNumber(value);
        numberBeforeEditing_ = value;
    }
    const std::string textBefore = numberText_;
    const double valueBefore = value;
    const FieldResult result = editTextField(textLeft, TypedText::Number, numberText_, kLongestNumber);
    if (result == FieldResult::Cancelled) {
        value = numberBeforeEditing_;
        return value != valueBefore;
    }
    if (keys_.tab) {
        focused_ = -1;
        focusesNextNumber_ = true;
    }
    const std::optional<double> typed = numberIn(numberText_);
    const bool fits = typed && *typed >= field.low && *typed <= field.high;
    if (!fits) {
        typedNumberProblem_ =
            std::string(field.name) + " can be " + shortNumber(field.low) + " to " + shortNumber(field.high) + ".";
        return false;
    }
    if (numberText_ == textBefore) return false;
    value = *typed;
    return value != valueBefore;
}

bool Ui::dragNumber(const NumberField& field, bool pressed, double& value) {
    const double kDragBeginsAfterPoints = 3;
    if (pressed) numberPress_ = NumberPress{field.id, mouseX_, value, false};
    if (!numberPress_ || numberPress_->id != field.id) return false;
    const double pointsDragged = mouseX_ - numberPress_->mouseX;
    if (isHeld() && std::fabs(pointsDragged) > kDragBeginsAfterPoints) numberPress_->isDrag = true;
    if (!isHeld()) {
        if (!numberPress_->isDrag) focus(field.id);
        numberPress_.reset();
        return false;
    }
    if (!numberPress_->isDrag) return false;
    const double steps = std::round(pointsDragged);
    const double wanted = numberPress_->value + steps * field.perPointDragged;
    const double before = value;
    value = std::min(std::max(wanted, field.low), field.high);
    return value != before;
}

bool Ui::numberField(const NumberField& field, double x, double y, double w, double& value, bool enabled) {
    const double kHeight = 26;
    const Box box{x, y, w, kHeight};
    const double textLeft = x + 8 + textWidth(field.shortName, kNumberNameSize) + 6;
    const bool hovered = enabled && hovering(box.x, box.y, box.w, box.h);
    const bool clicked = addClickable(field.name, hovered) && enabled;
    const bool clickedByMouse = clicked && hovered && clicked_;
    const bool reachedWithTab = enabled && focusesNextNumber_;
    if (reachedWithTab) focusesNextNumber_ = false;
    if (clicked && focused_ == field.id) {
        clickTextField(field.id, textLeft, numberText_);
    } else if ((clicked && !clickedByMouse) || reachedWithTab) {
        focus(field.id);
    }
    if (reachedWithTab) keys_ = {};

    const bool startsPress = clickedByMouse && focused_ != field.id;
    const bool dragged = enabled && dragNumber(field, startsPress, value);
    const bool wasFocused = focused_ == field.id;
    const bool typed = wasFocused && editNumber(field, textLeft, value);
    const bool isFocused = focused_ == field.id;
    const std::string text = isFocused ? numberText_ : shortNumber(value);
    const bool isBeingDragged = numberPress_ && numberPress_->id == field.id;
    drawTextField(box, textLeft, text, isFocused, hovered || isBeingDragged, enabled);
    const float fade = enabled ? 1.0f : 0.4f;
    textInRow(x + 8, y, kHeight, field.shortName, kNumberNameSize, faded(theme::label, fade));
    return dragged || typed;
}

bool Ui::swatch(double x, double y, double size, const std::string& label, Color color, bool selected) {
    const bool hovered = hovering(x, y, size, size);
    const bool clicked = addClickable(label, hovered);
    if (selected || hovered) rect(x - 2, y - 2, size + 4, size + 4, selected ? theme::strong : theme::faint, 5);
    if (selected) rect(x - 0.5, y - 0.5, size + 1, size + 1, theme::panel, 4);
    rect(x, y, size, size, color, 3);
    return clicked;
}

void Ui::drawBatch(const Batch& batch, size_t endVertex) {
    if (endVertex == batch.firstVertex) return;
    if (batch.clipped) {
        const int left = static_cast<int>(std::round(batch.box.x * pixelsPerPoint_));
        const int top = static_cast<int>(std::round(batch.box.y * pixelsPerPoint_));
        const int right = static_cast<int>(std::round((batch.box.x + batch.box.w) * pixelsPerPoint_));
        const int bottom = static_cast<int>(std::round((batch.box.y + batch.box.h) * pixelsPerPoint_));
        glEnable(GL_SCISSOR_TEST);
        glScissor(left, heightPixels_ - bottom, right - left, bottom - top);
    }
    glDrawArrays(GL_TRIANGLES, static_cast<int>(batch.firstVertex), static_cast<int>(endVertex - batch.firstVertex));
    glDisable(GL_SCISSOR_TEST);
}

void Ui::end() {
    if (!scriptedClickLabel_.empty()) unmatchedScriptLabel_ = scriptedClickLabel_;
    if (!scriptedSliderLabel_.empty()) unmatchedScriptLabel_ = scriptedSliderLabel_;
    scriptedClickLabel_.clear();
    scriptedSliderLabel_.clear();
    scriptedSeekFraction_ = -1;
    labelsLastFrame_ = labelsThisFrame_;
    panelsLast_ = panels_;
    if ((clicked_ || scriptedClickMatched_) && !keepsFocusThisFrame_) focused_ = -1;
    scriptedClickMatched_ = false;
    if (focused_ != editedNumber_) editedNumber_ = -1;
    focusesNextNumber_ = false;
    if (!isHeld()) numberPress_.reset();
    keys_ = {};
    if (vertices_.empty()) return;
    glViewport(0, 0, widthPixels_, heightPixels_);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(program_);
    glUniform2f(glGetUniformLocation(program_, "uSize"), static_cast<float>(widthPixels_),
                static_cast<float>(heightPixels_));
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
