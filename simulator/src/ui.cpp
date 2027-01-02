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
#include <numeric>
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
const int kLastCharacter = 126;
const char32_t kExtraCharacters[] = {U'°', U'²', U'³', U'×', U'¼', U'½', U'−'};
const double kTextHeightPerSize = 1.36;
const double kParagraphSpacingPerSize = 1.35;
const double kCornerRadius = 5;
const float kDisabled = 0.45f;

Color faded(Color color, float by) {
    color.a *= by;
    return color;
}

Color lighter(Color color) {
    const float kBy = 1.12f;
    const auto lit = [&](float part) { return std::min(part * kBy, 1.0f); };
    return {lit(color.r), lit(color.g), lit(color.b), color.a};
}

double clampedToUnit(double x) {
    return std::min(std::max(x, 0.0), 1.0);
}

int indexInFont(char32_t character) {
    if (character >= kFirstCharacter && character <= kLastCharacter) return static_cast<int>(character) - kFirstCharacter;
    const char32_t* const extra = std::find(std::begin(kExtraCharacters), std::end(kExtraCharacters), character);
    if (extra == std::end(kExtraCharacters)) return '?' - kFirstCharacter;
    return kLastCharacter + 1 - kFirstCharacter + static_cast<int>(extra - kExtraCharacters);
}

bool continuesCharacter(char byte) {
    return (static_cast<unsigned char>(byte) & 0xC0) == 0x80;
}

size_t endOfCharacterAt(const std::string& words, size_t start) {
    size_t end = start + 1;
    while (end < words.size() && continuesCharacter(words[end])) ++end;
    return end;
}

// Calls for each character with its place in the font. The words are UTF-8.
template <typename Call>
void forEachFontIndexInUtf8(const std::string& words, Call call) {
    for (size_t at = 0; at < words.size();) {
        const size_t end = endOfCharacterAt(words, at);
        const unsigned char first = static_cast<unsigned char>(words[at]);
        char32_t character = end - at == 1 ? first : first & (0xFF >> (end - at + 1));
        for (++at; at < end; ++at) character = character << 6 | (static_cast<unsigned char>(words[at]) & 0x3F);
        call(indexInFont(character));
    }
}

IconStroke moved(IconStroke points, IconPoint corner, double unit) {
    for (IconPoint& point : points) point = {corner.x + point.x * unit, corner.y + point.y * unit};
    return points;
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

const double kGapBeforeKey = 5;
double keySizeBeside(double wordsSize) { return wordsSize - 1.5; }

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
    const int kMeasurementPixels = kCharacters + 5;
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
               bool held, double seconds) {
    const double kSecondsBetweenTwoClicks = 0.4, kPointsBetweenTwoClicks = 4;
    const long kFramesUntilSeen = 2;
    widthPixels_ = widthPixels;
    heightPixels_ = heightPixels;
    pixelsPerPoint_ = pixelsPerPoint;
    mouseX_ = mouseX;
    mouseY_ = mouseY;
    clicked_ = clicked;
    ++frame_;
    if (clicked) {
        const bool isAtSamePlace = std::hypot(mouseX - clickedAtX_, mouseY - clickedAtY_) < kPointsBetweenTwoClicks;
        isSecondOfTwoClicks_ = isAtSamePlace && seconds - clickWasSeenAt_ < kSecondsBetweenTwoClicks;
        if (!isSecondOfTwoClicks_) labelOfClick_.clear();
        clickedAtX_ = mouseX;
        clickedAtY_ = mouseY;
        clickedInFrame_ = frame_;
    }
    if (clickedInFrame_ >= 0 && frame_ - clickedInFrame_ <= kFramesUntilSeen) clickWasSeenAt_ = seconds;
    held_ = held;
    if (!isHeld()) draggedSlider_ = -1;
    keepsFocusThisFrame_ = false;
    typedNumberProblem_.clear();
    vertices_.clear();
    batches_.assign(1, {0, false, {}});
    clips_.clear();
    scrolling_.clear();
    panels_.clear();
    labelsThisFrame_.clear();
    textsThisFrame_.clear();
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
    quadInPixels(std::round(x * pixelsPerPoint_), std::round(y * pixelsPerPoint_),
                 std::round((x + w) * pixelsPerPoint_), std::round((y + h) * pixelsPerPoint_), color,
                 radius * pixelsPerPoint_);
}

void Ui::dot(double centreX, double centreY, double radius, Color color) {
    quadInPixels((centreX - radius) * pixelsPerPoint_, (centreY - radius) * pixelsPerPoint_,
                 (centreX + radius) * pixelsPerPoint_, (centreY + radius) * pixelsPerPoint_, color,
                 radius * pixelsPerPoint_);
}

void Ui::quadInPixels(double left, double top, double right, double bottom, Color color, double radius) {
    const double halfWidth = (right - left) / 2;
    const double halfHeight = (bottom - top) / 2;
    const double cornerRadius = radius > 0 ? std::min(radius, std::min(halfWidth, halfHeight)) : kSharpCorners;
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
    double left = x, top = y, right = x + std::max(w, 0.0), bottom = y + std::max(h, 0.0);
    if (!clips_.empty()) {
        const Box& around = clips_.back();
        left = std::max(left, around.x);
        top = std::max(top, around.y);
        right = std::min(right, around.x + around.w);
        bottom = std::min(bottom, around.y + around.h);
    }
    clips_.push_back({left, top, std::max(right - left, 0.0), std::max(bottom - top, 0.0)});
    batches_.push_back({vertices_.size(), true, clips_.back()});
}

void Ui::unclip() {
    clips_.pop_back();
    batches_.push_back({vertices_.size(), !clips_.empty(), clips_.empty() ? Box{} : clips_.back()});
}

double Ui::beginScroll(int id, double x, double y, double w, double h) {
    clip(x, y, w, h);
    scrolling_.push_back(id);
    Scroll& scroll = scrolls_[id];
    scroll.area = {x, y, w, h};
    scroll.at = std::max(0.0, std::min(scroll.at, scroll.contentHeight - h));
    return scroll.at;
}

void Ui::scrollIntoView(int id, double visibleHeight, double contentHeight, double top, double bottom) {
    Scroll& scroll = scrolls_[id];
    scroll.at = std::max(std::min(scroll.at, top), bottom - visibleHeight);
    scroll.contentHeight = contentHeight;
}

void Ui::scrollUpTo(double y) {
    Scroll& scroll = scrolls_[scrolling_.back()];
    scroll.at += y - scroll.area.y;
}

double Ui::roomBelow(double y) const {
    const Box& area = scrolls_.at(scrolling_.back()).area;
    return area.y + area.h - y;
}

void Ui::endScroll(double contentHeight, double& wheel) {
    const double kPointsPerWheelStep = 24;
    const double kLeastThumbHeight = 24;
    Scroll& scroll = scrolls_[scrolling_.back()];
    const Box area = scroll.area;
    scroll.contentHeight = contentHeight;
    const double farthest = contentHeight - area.h;
    if (farthest > 0) {
        if (hovering(area.x, area.y, area.w, area.h)) scroll.at -= std::exchange(wheel, 0) * kPointsPerWheelStep;
        scroll.at = std::max(0.0, std::min(scroll.at, farthest));
        const double thumb = std::max(kLeastThumbHeight, area.h * area.h / contentHeight);
        const double thumbTop = area.y + (area.h - thumb) * scroll.at / farthest;
        rect(area.x + area.w - 6, thumbTop, 4, thumb, theme::faint, 2);
    }
    scrolling_.pop_back();
    unclip();
}

void Ui::line(double x0, double y0, double x1, double y1, double width, Color color) {
    const double dx = x1 - x0;
    const double dy = y1 - y0;
    const double length = std::sqrt(dx * dx + dy * dy);
    if (length <= 0) return;
    const double sideX = -dy / length * width / 2;
    const double sideY = dx / length * width / 2;
    triangle({x0 + sideX, y0 + sideY}, {x1 + sideX, y1 + sideY}, {x1 - sideX, y1 - sideY}, color);
    triangle({x0 + sideX, y0 + sideY}, {x1 - sideX, y1 - sideY}, {x0 - sideX, y0 - sideY}, color);
}

void Ui::arrow(double tailX, double tailY, double tipX, double tipY, double width, double headLength, Color color) {
    const double kHeadWidthPerLength = 0.42;
    const double length = std::hypot(tipX - tailX, tipY - tailY);
    if (length <= 0) return;
    const double alongX = (tipX - tailX) / length, alongY = (tipY - tailY) / length;
    const double head = std::min(headLength, length);
    const double neckX = tipX - alongX * head, neckY = tipY - alongY * head;
    const double side = headLength * kHeadWidthPerLength;
    line(tailX, tailY, neckX, neckY, width, color);
    triangle({tipX, tipY}, {neckX - alongY * side, neckY + alongX * side}, {neckX + alongY * side, neckY - alongX * side}, color);
}

void Ui::triangle(IconPoint a, IconPoint b, IconPoint c, Color color) {
    for (const IconPoint& corner : {a, b, c}) {
        Vertex vertex{};
        vertex.x = static_cast<float>(corner.x * pixelsPerPoint_);
        vertex.y = static_cast<float>(corner.y * pixelsPerPoint_);
        vertex.u = kNoGlyph;
        vertex.color = color;
        vertex.cornerRadius = kSharpCorners;
        vertices_.push_back(vertex);
    }
}

double Ui::textWidth(const std::string& words, double size) const {
    double width = 0;
    forEachFontIndexInUtf8(words, [&](int index) { width += advance_[index]; });
    return width * size / fontSize_;
}

void Ui::text(double x, double y, const std::string& words, double size, Color color) {
    double pen = std::round(x * pixelsPerPoint_) / pixelsPerPoint_;
    const double top = std::round(y * pixelsPerPoint_) / pixelsPerPoint_;
    const double pointsPerAtlasPixel = size / fontSize_;
    forEachFontIndexInUtf8(words, [&](int index) {
        glyph(pen, top, index, pointsPerAtlasPixel, color);
        pen += advance_[index] * pointsPerAtlasPixel;
    });
    noteText(x, y, words, size);
}

void Ui::noteText(double x, double y, const std::string& words, double size) {
    WrittenText text{words, x, y, x + textWidth(words, size), y + size * kTextHeightPerSize};
    if (!clips_.empty()) {
        const Box& around = clips_.back();
        text.left = std::max(text.left, around.x);
        text.top = std::max(text.top, around.y);
        text.right = std::min(text.right, around.x + around.w);
        text.bottom = std::min(text.bottom, around.y + around.h);
    }
    if (text.left < text.right && text.top < text.bottom) textsThisFrame_.push_back(std::move(text));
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

void Ui::textEndingAt(double right, double y, double rowHeight, const std::string& words, double size, Color color) {
    textInRow(right - textWidth(words, size), y, rowHeight, words, size, color);
}

std::string Ui::shortenedTo(double width, const std::string& words, double size) const {
    const char* const kDots = "...";
    if (textWidth(words, size) <= width) return words;
    const double room = width - textWidth(kDots, size);
    size_t fits = 0;
    for (size_t end = 0; end < words.size();) {
        end = endOfCharacterAt(words, end);
        if (textWidth(words.substr(0, end), size) > room) break;
        fits = end;
    }
    while (fits > 0 && words[fits - 1] == ' ') --fits;
    return words.substr(0, fits) + kDots;
}

void Ui::icon(Icon kind, double centreX, double centreY, double size, Color color) {
    const double unit = size / kIconUnitsAcross;
    const IconPoint corner{centreX - size / 2, centreY - size / 2};
    const double width = kIconStrokeUnits * unit;
    for (const IconStroke& stroke : strokesOf(kind)) strokes(moved(stroke, corner, unit), width, color);
}

void Ui::strokes(const IconStroke& points, double width, Color color) {
    for (size_t i = 0; i < points.size(); ++i) {
        dot(points[i].x, points[i].y, width / 2, color);
        if (i > 0) line(points[i - 1].x, points[i - 1].y, points[i].x, points[i].y, width, color);
    }
}

void Ui::picture(Picture kind, double x, double y, double w, double h) {
    const double unit = std::min(w / kPictureUnitsAcross, h / kPictureUnitsDown);
    const IconPoint corner{x + (w - kPictureUnitsAcross * unit) / 2, y + (h - kPictureUnitsDown * unit) / 2};
    for (const PaintedShape& shape : shapesBackToFront(kind)) {
        const IconStroke outline = moved(shape.convexOutlineOrLine, corner, unit);
        const Color color = theme::hex(shape.rgb);
        if (shape.lineWidth > 0) {
            strokes(outline, shape.lineWidth * unit, color);
            continue;
        }
        for (size_t i = 2; i < outline.size(); ++i) triangle(outline[0], outline[i - 1], outline[i], color);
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
            size_t fits = endOfCharacterAt(word, 0);
            while (fits < word.size() && textWidth(word.substr(0, endOfCharacterAt(word, fits)), size) <= width) {
                fits = endOfCharacterAt(word, fits);
            }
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
    const bool isScriptedClick = !scriptedClickLabel_.empty() && (scriptedClickLabel_ == label ||
                                                                  scriptedClickLabel_ == captionAbove_ + ": " + label);
    if (isScriptedClick) {
        scriptedClickLabel_.clear();
        scriptedClickMatched_ = true;
    }
    const bool isClickedByMouse = hovered && clicked_ && (!isSecondOfTwoClicks_ || labelOfClick_ == label);
    if (isClickedByMouse) labelOfClick_ = label;
    return isScriptedClick || isClickedByMouse;
}

double Ui::widthWithKey(const std::string& label, double size) const {
    const auto [words, key] = splitKeyInBrackets(label);
    return textWidth(words, size) + (key.empty() ? 0 : kGapBeforeKey + textWidth(key, keySizeBeside(size)));
}

void Ui::labelWithKey(const Box& box, const std::string& label, double size, Color ink, Color keyInk, bool centred) {
    const double keySize = keySizeBeside(size);
    const auto [allWords, key] = splitKeyInBrackets(label);
    const double keyWidth = key.empty() ? 0 : kGapBeforeKey + textWidth(key, keySize);
    const std::string words = shortenedTo(box.w - keyWidth, allWords, size);
    const double wordsWidth = textWidth(words, size);
    const double left = centred ? box.x + (box.w - wordsWidth - keyWidth) / 2 : box.x;
    textInRow(left, box.y, box.h, words, size, ink);
    if (!key.empty()) textInRow(left + wordsWidth + kGapBeforeKey, box.y + 0.4, box.h, key, keySize, keyInk);
}

bool Ui::button(double x, double y, double w, double h, const std::string& label, const ButtonLook& look) {
    const double kRoomAtSides = 4;
    const bool canBeClicked = look.enabled || look.saysWhyNot;
    const bool isHovered = hovering(x, y, w, h);
    const bool clicked = addClickable(label, isHovered && canBeClicked) && canBeClicked;
    const bool hovered = look.enabled && isHovered;
    const float shown = look.enabled ? 1 : kDisabled;
    Color back = hovered ? theme::buttonHover : theme::button;
    Color ink = theme::ink;
    Color keyInk = theme::faint;
    if (look.kind != ButtonKind::Plain) {
        const bool stops = look.kind == ButtonKind::Stop;
        back = stops ? theme::stop : theme::accent;
        ink = stops ? theme::onStop : theme::onAccent;
        keyInk = faded(ink, 0.7f);
        if (hovered) back = lighter(back);
    }
    rect(x, y, w, h, faded(back, shown), kCornerRadius);
    labelWithKey({x + kRoomAtSides, y, w - 2 * kRoomAtSides, h}, look.shownInsteadOfLabel ? look.shownInsteadOfLabel : label, look.textSize,
                 faded(ink, shown), faded(keyInk, shown), true);
    return clicked;
}

bool Ui::iconButton(double x, double y, double size, Icon kind, const std::string& label) {
    const bool hovered = hovering(x, y, size, size);
    const bool clicked = addClickable(label, hovered);
    if (hovered) rect(x, y, size, size, theme::rowHover, kCornerRadius);
    icon(kind, x + size / 2, y + size / 2, 20, hovered ? theme::ink : theme::dim);
    return clicked;
}

bool Ui::signButton(double x, double y, double w, double h, const std::string& label, const std::string& sign, bool isCurrent) {
    const double kSignSize = 19;
    const bool hovered = hovering(x, y, w, h);
    const bool clicked = addClickable(label, hovered);
    if (isCurrent || hovered) rect(x, y, w, h, isCurrent ? theme::accent : theme::rowHover, 6);
    textInRow(x + (w - textWidth(sign, kSignSize)) / 2, y, h, sign, kSignSize, isCurrent ? theme::onAccent : theme::ink);
    return clicked;
}

int Ui::segmentedChoice(double x, double y, double w, double h, const std::vector<std::string>& labels, int current,
                        bool enabled, int faintButClickable) {
    const double kEdge = 3;
    const float shown = enabled ? 1 : kDisabled;
    rect(x, y, w, h, faded(theme::field, shown), 7);
    const double kRoomAtSides = 2;
    std::vector<double> widths(labels.size(), (w - 2 * kEdge) / labels.size());
    std::vector<double> neededWidths;
    for (const std::string& label : labels) neededWidths.push_back(widthWithKey(label, theme::textSize) + 2 * kRoomAtSides);
    const bool longestWouldBeCut = *std::max_element(neededWidths.begin(), neededWidths.end()) > widths[0];
    if (longestWouldBeCut) {
        const double spare = w - 2 * kEdge - std::accumulate(neededWidths.begin(), neededWidths.end(), 0.0);
        for (size_t i = 0; i < labels.size() && spare > 0; ++i) widths[i] = neededWidths[i] + spare / labels.size();
    }
    int picked = -1;
    double left = x + kEdge;
    for (int i = 0; i < static_cast<int>(labels.size()); left += widths[i++]) {
        const double each = widths[i];
        const bool hovered = enabled && hovering(left, y, each, h);
        const bool clicked = addClickable(labels[i], hovered) && enabled;
        const bool isCurrent = i == current;
        if (isCurrent) rect(left, y + kEdge, each, h - 2 * kEdge, faded(theme::button, shown), kCornerRadius);
        const Color ink = isCurrent || (hovered && i != faintButClickable) ? theme::ink : theme::dim;
        const float inkShown = i == faintButClickable ? kDisabled : shown;
        labelWithKey({left + kRoomAtSides, y, each - 2 * kRoomAtSides, h}, labels[i], theme::textSize,
                     faded(ink, inkShown), faded(theme::faint, inkShown), true);
        if (clicked) picked = i;
    }
    return picked;
}

void Ui::iconOverWords(const Box& box, Icon kind, const std::string& words, Color ink) {
    const double kWordsHeight = 17;
    const double kBetween = 3;
    const double kRoomAtSides = 1;
    const double iconSize = std::min(23.0, box.h - kWordsHeight - kBetween);
    const double wholeHeight = iconSize + kBetween + kWordsHeight;
    const double top = box.y + (box.h - wholeHeight) / 2;
    icon(kind, box.x + box.w / 2, top + iconSize / 2, iconSize, ink);
    const double fits = (box.w - 2 * kRoomAtSides) / textWidth(words, theme::smallTextSize);
    const double size = theme::smallTextSize * std::min(1.0, fits);
    const double left = box.x + (box.w - textWidth(words, size)) / 2;
    textInRow(left, top + wholeHeight - kWordsHeight, kWordsHeight, words, size, ink);
}

bool Ui::tab(double x, double y, double w, double h, const Tab& tab) {
    const bool hovered = tab.enabled && hovering(x, y, w, h);
    const bool clicked = addClickable(tab.label, hovered) && tab.enabled;
    if (tab.current || hovered) rect(x, y, w, h, tab.current ? theme::accent : theme::rowHover, 6);
    const Color ink = tab.current ? theme::onAccent : theme::ink;
    iconOverWords({x, y, w, h}, tab.icon, tab.label, faded(ink, tab.enabled ? 1 : kDisabled));
    if (tab.running) rect(x + w - 13, y + 7, 7, 7, tab.current ? theme::onAccent : theme::stop, 3.5);
    return clicked;
}

int Ui::linesOnTile(const std::string& label, double w) const {
    const double kRoomAtSides = 3;
    return textWidth(label, theme::smallTextSize) <= w - 2 * kRoomAtSides || label.find(' ') == std::string::npos ? 1 : 2;
}

bool Ui::tile(double x, double y, double w, double h, const std::string& label, Picture kind, bool enabled, bool selected) {
    const double kRoomAbove = 6, kRoomBelow = 8, kRoomAtSides = 3;
    const double kWordsHeight = 17;
    std::vector<std::string> lines = {label};
    if (linesOnTile(label, w) == 2) lines = {label.substr(0, label.rfind(' ')), label.substr(label.rfind(' ') + 1)};
    const bool hovered = enabled && hovering(x, y, w, h);
    const bool clicked = addClickable(label, hovered) && enabled;
    rect(x, y, w, h, selected ? theme::accent : hovered ? theme::buttonHover : theme::field, 8);
    const double wordsTop = y + h - kRoomBelow - kWordsHeight - (lines.size() - 1) * theme::tileLineSpacing;
    picture(kind, x + kRoomAtSides, y + kRoomAbove, w - 2 * kRoomAtSides, wordsTop - y - kRoomAbove);
    for (size_t i = 0; i < lines.size(); ++i) {
        const double left = x + (w - textWidth(lines[i], theme::smallTextSize)) / 2;
        textInRow(left, wordsTop + i * theme::tileLineSpacing, kWordsHeight, lines[i], theme::smallTextSize, theme::ink);
    }
    if (!enabled) rect(x, y, w, h, faded(theme::panel, 1 - kDisabled), 8);
    return clicked;
}

bool Ui::toolButton(double x, double y, double w, double h, const std::string& label, Icon kind, bool active) {
    const bool hovered = hovering(x, y, w, h);
    const bool clicked = addClickable(label, hovered);
    rect(x, y, w, h, active ? theme::accent : hovered ? theme::buttonHover : theme::button, 6);
    iconOverWords({x, y, w, h}, kind, label, active ? theme::onAccent : theme::ink);
    return clicked;
}

bool Ui::row(double x, double y, double w, double h, const std::string& label, bool selected, bool enabled,
             double labelEndsAt) {
    const double kRoomAtSides = 10;
    const bool hovered = enabled && hovering(x, y, w, h);
    const bool clicked = addClickable(label, hovered) && enabled;
    const float shown = enabled ? 1 : kDisabled;
    if (selected || hovered) rect(x, y, w, h, faded(selected ? theme::accent : theme::rowHover, shown), 4);
    const double end = std::min(w - kRoomAtSides, labelEndsAt);
    const std::string words = shortenedTo(end - kRoomAtSides, label, theme::textSize);
    textInRow(x + kRoomAtSides, y, h, words, theme::textSize, faded(selected ? theme::onAccent : theme::ink, shown));
    return clicked;
}

RowClick Ui::treeRow(double x, double y, double w, double h, const TreeRow& row) {
    const double kFirstIconLeft = 24, kIndent = 17;
    const double kIconSize = 18, kGap = 7, kSignLeft = 17;
    const double kRoomAtRight = 10;
    const bool hovered = hovering(x, y, w, h);
    const bool clicked = addClickable(row.label, hovered);
    if (row.selected || hovered) rect(x, y, w, h, row.selected ? theme::accent : theme::rowHover, 4);
    const Color ink = row.selected ? theme::onAccent : theme::ink;
    const double iconLeft = x + kFirstIconLeft + row.depth * kIndent;
    const bool isOnSign = row.isOpen && hovering(x, y, iconLeft - x, h);
    if (row.isOpen) textInRow(iconLeft - kSignLeft, y, h, *row.isOpen ? "−" : "+", theme::textSize, ink);
    icon(row.icon, iconLeft + kIconSize / 2, y + h / 2, kIconSize, ink);

    const double nameLeft = iconLeft + kIconSize + kGap;
    const double right = x + w - kRoomAtRight;
    const std::string kind = shortenedTo((right - nameLeft) / 2, row.wordsAtRight, theme::smallTextSize);
    const double nameRoom = right - nameLeft - kGap - textWidth(kind, theme::smallTextSize);
    const Color kindInk = row.warns ? theme::warning : row.isAtWork && !row.selected ? theme::atWork : faded(ink, 0.85f);
    textInRow(nameLeft, y, h, shortenedTo(nameRoom, row.shownName, theme::textSize), theme::textSize, ink);
    textEndingAt(right, y, h, kind, theme::smallTextSize, kindInk);
    if (!clicked) return RowClick::None;
    return isOnSign ? RowClick::FoldSign : RowClick::Row;
}

bool Ui::foldingHead(double x, double y, double w, double h, const std::string& label, bool isOpen,
                     const std::string& nameInTests) {
    const bool hovered = hovering(x, y, w, h);
    const bool clicked = addClickable(nameInTests.empty() ? label : nameInTests, hovered);
    rect(x, y, w, h, hovered ? theme::buttonHover : theme::button, kCornerRadius);
    icon(isOpen ? Icon::Down : Icon::Right, x + 14.5, y + h / 2, 20, theme::ink);
    textInRow(x + 29, y, h, label, theme::textSize, theme::ink);
    return clicked;
}

bool Ui::foldingLine(double x, double y, double w, double h, const std::string& label, bool isOpen, const std::string& nameInTests) {
    const bool hovered = hovering(x, y, w, h);
    const bool clicked = addClickable(nameInTests, hovered);
    const Color ink = hovered ? theme::ink : theme::dim;
    icon(isOpen ? Icon::Down : Icon::Right, x + 10, y + h / 2, 18, ink);
    textInRow(x + 25, y, h, label, theme::textSize, ink);
    return clicked;
}

bool Ui::dropDown(double x, double y, double w, const std::string& label, const std::string& currentChoice, bool isOpen,
                  bool enabled) {
    const double kHeight = 34, kEdge = 9, kSmallestWords = 0.8, kNarrow = 120;
    const double kArrowRoom = w < kNarrow ? 20 : 24;
    const bool hovered = enabled && hovering(x, y, w, kHeight);
    const bool clicked = addClickable(label, hovered) && enabled;
    const Color ink = faded(theme::ink, enabled ? 1 : kDisabled);
    drawFieldBack({x, y, w, kHeight}, isOpen, hovered, enabled);
    const double room = w - kEdge - kArrowRoom;
    const double size = theme::textSize * std::clamp(room / textWidth(currentChoice, theme::textSize), kSmallestWords, 1.0);
    textInRow(x + kEdge, y, kHeight, shortenedTo(room, currentChoice, size), size, ink);
    icon(Icon::Down, x + w - kArrowRoom / 2, y + kHeight / 2, 16, ink);
    return clicked;
}

void Ui::labelWithUnit(double x, double y, double w, double h, const std::string& words) {
    labelWithKey({x, y, w, h}, words, theme::textSize, theme::ink, theme::faint, false);
}

void Ui::title(double x, double y, double w, double h, const std::string& label) {
    labelsThisFrame_.push_back(label);
    textInRow(x, y, h, shortenedTo(w, label, theme::bigTextSize), theme::bigTextSize, theme::ink);
}

void Ui::caption(double x, double y, double h, const std::string& label) {
    labelsThisFrame_.push_back(label);
    captionAbove_ = label;
    textInRow(x, y, h, label, theme::textSize, theme::dim);
}

bool Ui::slider(int id, double x, double y, double w, const std::string& label, const std::string& valueText,
                double& fraction, bool enabled, const SliderNote& afterValue) {
    const double kHeight = 34;
    const double kLabelWidth = 92, kGap = 8;
    const double noteWidth = afterValue.words.empty() ? 0 : 46, valueWidth = afterValue.words.empty() ? 70 : 42;
    const double longestValue = valueWidth + kGap - 2;
    const double kTrackHeight = 6, kKnobSize = 16;
    const double trackLeft = x + kLabelWidth + kGap;
    const double trackWidth = std::max(w - kLabelWidth - valueWidth - noteWidth - 2 * kGap, kKnobSize + 1);
    const double knobTravel = trackWidth - kKnobSize;
    const float shown = enabled ? 1 : kDisabled;

    const bool hovered = enabled && hovering(trackLeft, y, trackWidth, kHeight);
    if (clicked_ && hovered) draggedSlider_ = id;
    labelsThisFrame_.push_back(label);
    bool changed = false;
    const auto moveTo = [&](double newFraction) {
        changed = clampedToUnit(newFraction) != fraction;
        fraction = clampedToUnit(newFraction);
    };
    if (enabled && !scriptedSliderLabel_.empty() && scriptedSliderLabel_ == label) {
        scriptedSliderLabel_.clear();
        moveTo(scriptedSliderFraction_);
    }
    if (enabled && isDragging(id)) moveTo((mouseX_ - trackLeft - kKnobSize / 2) / knobTravel);

    const double trackTop = y + (kHeight - kTrackHeight) / 2;
    const double knobMiddle = trackLeft + kKnobSize / 2 + clampedToUnit(fraction) * knobTravel;
    const bool lit = afterValue.isLit || (enabled && (draggedSlider_ == id || hovered));
    textInRow(x, y, kHeight, shortenedTo(kLabelWidth, label, theme::textSize), theme::textSize, faded(theme::ink, shown));
    rect(trackLeft, trackTop, trackWidth, kTrackHeight, faded(theme::field, shown), kTrackHeight / 2);
    rect(trackLeft, trackTop, knobMiddle - trackLeft, kTrackHeight,
         faded(lit ? lighter(theme::accent) : theme::accent, shown), kTrackHeight / 2);
    dot(knobMiddle, y + kHeight / 2, kKnobSize / 2, enabled ? theme::ink : theme::faint);
    const double valueSize = theme::textSize * std::min(1.0, longestValue / textWidth(valueText, theme::textSize));
    textEndingAt(x + w - noteWidth, y, kHeight, valueText, valueSize, faded(theme::ink, shown));
    if (noteWidth > 0) textEndingAt(x + w, y, kHeight, afterValue.words, theme::textSize, afterValue.isAlarm ? theme::alarm : theme::dim);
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
        dot(x + w * fraction, y + kHeight / 2, kKnobSize / 2, theme::ink);
    }
    return changed;
}

bool Ui::toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled) {
    const double kHeight = 30;
    const double kBoxSize = 18;
    const double kGap = 5;
    const bool hovered = enabled && hovering(x, y, w, kHeight);
    bool flipped = addClickable(label, hovered) && enabled;
    if (scriptedBox_ && scriptedBox_->label == label && (enabled || on == scriptedBox_->on)) {
        flipped = on != scriptedBox_->on;
        scriptedBox_.reset();
        scriptedClickMatched_ = true;
    }
    if (flipped) on = !on;

    const float shown = enabled ? 1 : kDisabled;
    labelWithKey({x, y, w - kBoxSize - kGap, kHeight}, label, theme::textSize, faded(theme::ink, shown),
                 faded(theme::faint, shown), false);
    const double left = x + w - kBoxSize;
    const double top = y + (kHeight - kBoxSize) / 2;
    const Color edge = on ? theme::accent : hovered ? theme::ink : theme::dim;
    rect(left, top, kBoxSize, kBoxSize, faded(edge, shown), 4);
    rect(left + 1.5, top + 1.5, kBoxSize - 3, kBoxSize - 3, on ? faded(theme::accent, shown) : theme::field, 2.5);
    if (on) {
        const Color tick = faded(theme::onAccent, shown);
        line(left + 4.4, top + 9.2, left + 7.6, top + 12.6, 2, tick);
        line(left + 7.6, top + 12.6, left + 13.4, top + 5.4, 2, tick);
    }
    return flipped;
}

size_t Ui::cursorPositionAt(double mouseX, double textLeft, const std::string& text) const {
    size_t nearest = 0;
    double nearestDistance = 1e9;
    for (size_t i = 0; i <= text.size(); ++i) {
        const double distance = std::fabs(textLeft + textWidth(text.substr(0, i), theme::textSize) - mouseX);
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

bool Ui::isFocusedField(int id) {
    if (focused_ != id) return false;
    focusedFieldIsShown_ = true;
    return true;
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

void Ui::drawFieldBack(const Box& box, bool isFocused, bool hovered, bool enabled) {
    if (!isFocused && !hovered) {
        rect(box.x, box.y, box.w, box.h, faded(theme::field, enabled ? 1 : kDisabled), kCornerRadius);
        return;
    }
    rect(box.x, box.y, box.w, box.h, isFocused ? theme::accent : theme::buttonHover, kCornerRadius);
    rect(box.x + 1, box.y + 1, box.w - 2, box.h - 2, theme::field, kCornerRadius - 1);
}

void Ui::drawTypedText(const Box& box, double textLeft, const std::string& text) {
    const int kFramesPerBlink = 30;
    const auto positionOf = [&](size_t index) { return textLeft + textWidth(text.substr(0, index), theme::textSize); };
    clip(box.x + 1, box.y, box.w - 2, box.h);
    if (edit_.hasSelection()) {
        const double left = positionOf(edit_.selectionBegin());
        rect(left, box.y + 5, positionOf(edit_.selectionEnd()) - left, box.h - 10, theme::accent, 1);
    }
    textInRow(textLeft, box.y, box.h, text, theme::textSize, theme::ink);
    const bool showsCursor = selecting_ || frame_ / kFramesPerBlink % 2 == 0;
    if (showsCursor) rect(positionOf(edit_.cursor()), box.y + 6, 1.5, box.h - 12, theme::ink);
    unclip();
}

void Ui::drawTextField(const Box& box, double textLeft, const std::string& text, bool isFocused, bool hovered) {
    drawFieldBack(box, isFocused, hovered, true);
    if (isFocused) {
        drawTypedText(box, textLeft, text);
        return;
    }
    const double kRoomAtRight = 6;
    const std::string shown = shortenedTo(box.x + box.w - kRoomAtRight - textLeft, text, theme::textSize);
    textInRow(textLeft, box.y, box.h, shown, theme::textSize, theme::ink);
}

FieldResult Ui::textField(int id, double x, double y, double w, std::string& text, size_t maxLength,
                          const std::string& whenEmpty, double height) {
    const Box box{x, y, w, height};
    const double textLeft = x + 9;
    const bool hovered = hovering(box.x, box.y, box.w, box.h);
    if (clicked_ && hovered) clickTextField(id, textLeft, text);
    const bool isFocused = isFocusedField(id);
    FieldResult result = FieldResult::Editing;
    if (isFocused) result = editTextField(textLeft, TypedText::Name, text, maxLength);
    drawTextField(box, textLeft, text, isFocused, hovered);
    if (text.empty()) textInRow(textLeft, box.y, box.h, whenEmpty, theme::textSize, theme::dim);
    return result;
}

FieldResult Ui::inlineEditableText(int id, double right, double y, double h, double widest, std::string& text,
                               size_t maxLength) {
    const double kEdge = 6;
    const double kLeastWidth = 40;
    const auto leftOf = [&](const std::string& words) { return right - textWidth(words, theme::textSize); };
    const std::string shown = shortenedTo(widest, text, theme::textSize);
    const bool wasFocused = focused_ == id;
    const double hoverLeft = std::min(leftOf(wasFocused ? text : shown), right - kLeastWidth) - kEdge;
    const bool hovered = hovering(hoverLeft, y, right + kEdge - hoverLeft, h);
    if (clicked_ && hovered) clickTextField(id, leftOf(wasFocused ? text : shown), text);
    const bool isFocused = isFocusedField(id);
    if (!isFocused) {
        if (hovered) drawFieldBack({hoverLeft, y, right + kEdge - hoverLeft, h}, false, true, true);
        textEndingAt(right, y, h, shown, theme::textSize, theme::ink);
        return FieldResult::Editing;
    }
    const FieldResult result = editTextField(leftOf(text), TypedText::Name, text, maxLength);
    const double left = std::max(std::min(leftOf(text), right - kLeastWidth), right - widest) - kEdge;
    const Box box{left, y, right + kEdge - left, h};
    drawFieldBack(box, true, hovered, true);
    drawTypedText(box, leftOf(text), text);
    return result;
}

bool Ui::editNumber(const NumberField& field, double textLeft, double& value) {
    const size_t kLongestNumber = 8;
    if (editedNumber_ != field.id) {
        editedNumber_ = field.id;
        numberText_ = shortNumber(value * field.shownPerUnit);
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
    const bool fits = typed && *typed >= field.lowShown && *typed <= field.highShown;
    if (!fits) {
        typedNumberProblem_ =
            std::string(field.name) + " can be " + shortNumber(field.lowShown) + " to " + shortNumber(field.highShown) + ".";
        return false;
    }
    if (numberText_ == textBefore) return false;
    value = *typed / field.shownPerUnit;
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
    const double wanted = numberPress_->value * field.shownPerUnit + steps * field.shownPerPointDragged;
    const double before = value;
    value = std::min(std::max(wanted, field.lowShown), field.highShown) / field.shownPerUnit;
    return value != before;
}

bool Ui::numberField(const NumberField& field, double x, double y, double w, double& value, bool enabled) {
    const double kHeight = 30;
    const Box box{x, y, w, kHeight};
    const double nameLeft = x + 9;
    const double textLeft = nameLeft + textWidth(field.shortName, theme::textSize) + 4;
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
    const bool wasFocused = isFocusedField(field.id);
    const bool typed = wasFocused && editNumber(field, textLeft, value);
    const bool isFocused = focused_ == field.id;
    const bool isBeingDragged = numberPress_ && numberPress_->id == field.id;
    const float shown = enabled ? 1 : kDisabled;
    drawFieldBack(box, isFocused, hovered || isBeingDragged, enabled);
    if (isFocused) {
        drawTypedText(box, textLeft, numberText_);
    } else {
        const std::string number = shortNumber(value * field.shownPerUnit);
        const std::string text = *field.unit ? number + " " + field.unit : number;
        const double room = x + w - 3 - textLeft;
        const double size = theme::textSize * std::min(1.0, room / textWidth(text, theme::textSize));
        textInRow(textLeft, y, kHeight, text, size, faded(theme::ink, shown));
    }
    textInRow(nameLeft, y, kHeight, field.shortName, theme::textSize, faded(theme::dim, shown));
    drawColoredLeftEdge(box, faded(field.edge, shown));
    return dragged || typed;
}

void Ui::drawColoredLeftEdge(const Box& box, Color color) {
    const double kWidth = 3;
    clip(box.x, box.y, kWidth, box.h);
    rect(box.x, box.y, box.w, box.h, color, kCornerRadius);
    unclip();
}

bool Ui::swatch(double x, double y, double size, const std::string& label, Color color, Color behind, bool selected,
                bool enabled) {
    const double kGap = 2, kRing = 3;
    const double kRadius = 6;
    const bool hovered = enabled && hovering(x, y, size, size);
    const bool clicked = addClickable(label, hovered) && enabled;
    const float shown = enabled ? 1 : kDisabled;
    const auto square = [&](double beyond, Color inColor) {
        rect(x - beyond, y - beyond, size + 2 * beyond, size + 2 * beyond, inColor, kRadius + beyond);
    };
    if (selected || hovered) {
        square(kGap + (selected ? kRing : 1), selected ? faded(theme::ink, shown) : theme::dim);
        square(kGap, behind);
    }
    square(0, faded(color, shown));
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
    if (scriptedBox_) unmatchedScriptLabel_ = scriptedBox_->label;
    scriptedClickLabel_.clear();
    scriptedSliderLabel_.clear();
    scriptedBox_.reset();
    scriptedSeekFraction_ = -1;
    labelsLastFrame_ = labelsThisFrame_;
    textsLastFrame_ = std::move(textsThisFrame_);
    panelsLast_ = panels_;
    const bool losesFocus = clicked_ || scriptedClickMatched_ || !focusedFieldIsShown_;
    if (losesFocus && !keepsFocusThisFrame_) focused_ = -1;
    focusedFieldIsShown_ = false;
    scriptedClickMatched_ = false;
    if (focused_ != editedNumber_) editedNumber_ = -1;
    focusesNextNumber_ = false;
    if (!isHeld()) numberPress_.reset();
    keys_ = {};
    if (!vertices_.empty()) drawVertices();
}

void Ui::drawVertices() {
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
