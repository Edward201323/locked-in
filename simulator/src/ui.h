#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "textedit.h"

struct Color {
    float r, g, b, a;
};

namespace theme {
constexpr Color hex(unsigned int rgb, float alpha = 1) {
    return {((rgb >> 16) & 255) / 255.0f, ((rgb >> 8) & 255) / 255.0f, (rgb & 255) / 255.0f, alpha};
}
constexpr Color panel = hex(0x25282D);
constexpr Color rail = hex(0x1C1E22);
constexpr Color field = hex(0x17191C);
constexpr Color button = hex(0x383C43);
constexpr Color hover = hex(0x474C55);
constexpr Color accent = hex(0x1A7FAE);
constexpr Color onAccent = hex(0xFFFFFF);
constexpr Color sliderFill = hex(0x24566F);
constexpr Color strong = hex(0xFFFFFF);
constexpr Color text = hex(0xD5D8DC);
constexpr Color label = hex(0xA3A9B2);
constexpr Color faint = hex(0x8B929C);
constexpr Color warning = hex(0xFFBD4D);
constexpr Color edge = hex(0x000000, 0.45f);
constexpr Color overlay = hex(0x1C1E22, 0.86f);
}

enum class FieldResult { Editing, Accepted, Cancelled };

enum class Icon { Arm, Recordings, Build, View, Keys, Hide, Show, Right };

struct Tab {
    std::string label;
    Icon icon;
    bool current = false;
    bool running = false;
    bool enabled = true;
};

struct TypedKeys {
    std::vector<KeyPress> presses;
    bool enter = false;
    bool escape = false;
    bool tab = false;
};

struct NumberField {
    int id;
    const char* name;
    const char* shortName;
    double low;
    double high;
    double perPointDragged;
};

class Ui {
public:
    bool init(const std::string& fontFile, std::string& error);

    void setKeyPresses(const TypedKeys& keys) { keys_ = keys; }

    std::string takeCopied();

    void begin(int widthPixels, int heightPixels, double pixelsPerPoint, double mouseX, double mouseY, bool clicked,
               bool held);

    void rect(double x, double y, double w, double h, Color color, double radius = 0);

    void panel(double x, double y, double w, double h, Color color, double radius = 0);
    bool isOnPanel(double x, double y) const;

    double beginScroll(int id, double x, double y, double w, double h);
    void endScroll(double contentHeight, double wheel);

    void line(double x0, double y0, double x1, double y1, double width, Color color);

    void text(double x, double y, const std::string& words, double size, Color color);
    void textInRow(double x, double y, double rowHeight, const std::string& words, double size, Color color);
    double textWidth(const std::string& words, double size) const;
    void icon(Icon kind, double centreX, double centreY, double size, Color color);

    double drawParagraph(double x, double y, double width, const std::string& words, double size, Color color);
    double paragraphHeight(double width, const std::string& words, double size);

    bool button(double x, double y, double w, double h, const std::string& label, bool active, bool enabled = true);
    bool iconButton(double x, double y, double size, Icon kind, const std::string& label);

    int segmentedChoice(double x, double y, double w, double h, const std::vector<std::string>& labels, int current);

    bool tab(double x, double y, double w, double h, const Tab& tab);

    bool row(double x, double y, double w, double h, const std::string& label, bool selected);

    void heading(double x, double y, double h, const std::string& label);
    void caption(double x, double y, const std::string& label);

    bool slider(int id, double x, double y, double w, const std::string& label, const std::string& valueText,
                double& fraction);

    bool progressBar(int id, double x, double y, double w, double& fraction, bool seekable);

    bool toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled = true);

    FieldResult textField(int id, double x, double y, double w, std::string& text, size_t maxLength);

    // Typed in after a click, or changed by dragging sideways.
    bool numberField(const NumberField& field, double x, double y, double w, double& value, bool enabled = true);
    const std::string& typedNumberProblem() const { return typedNumberProblem_; }

    bool swatch(double x, double y, double size, const std::string& label, Color color, bool selected);

    void focus(int id);
    void stopEditing() { focused_ = -1; }

    bool editing() const { return focused_ >= 0; }
    bool isHeld() const { return held_ || clicked_; }

    bool typingIn(int id) const { return focused_ == id; }

    void scriptedClick(const std::string& label) { scriptedClickLabel_ = label; }
    void scriptedSlide(const std::string& label, double fraction);
    void scriptedSeek(double fraction) { scriptedSeekFraction_ = fraction; }
    std::string takeUnmatchedScriptLabel();
    const std::vector<std::string>& labelsOnScreen() const { return labelsLastFrame_; }

    bool hovering(double x, double y, double w, double h) const;

    void end();

private:
    struct Box {
        double x, y, w, h;
        bool holds(double px, double py) const { return px >= x && px < x + w && py >= y && py < y + h; }
    };
    struct Batch {
        size_t firstVertex;
        bool clipped;
        Box box;
    };
    struct Scroll {
        double at = 0;
        double contentHeight = 0;
    };
    struct Vertex {
        float x, y;
        float u, v;
        Color color;
        float fromMiddleX, fromMiddleY;
        float halfWidth, halfHeight, cornerRadius;
    };

    bool loadFont(const std::string& fontFile, std::string& error);
    void makeVertexArray();

    void clip(double x, double y, double w, double h);
    void unclip();
    const Box& clippedTo() const { return batches_.back().box; }

    void glyph(double x, double y, int characterIndex, double pointsPerAtlasPixel, Color color);
    std::vector<std::string> wrapLines(const std::string& words, double width, double size) const;
    void ring(double centreX, double centreY, double radius, double width, Color color);
    void labelWithKey(const Box& box, const std::string& label, double size, Color ink, Color keyInk, bool centred);
    void drawBatch(const Batch& batch, size_t endVertex);

    bool addClickable(const std::string& label, bool hovered);
    bool isDragging(int id) const { return draggedSlider_ == id && (held_ || clicked_); }

    size_t cursorPositionAt(double mouseX, double textLeft, const std::string& text) const;
    void clickTextField(int id, double textLeft, const std::string& text);
    FieldResult editTextField(double textLeft, TypedText kind, std::string& text, size_t maxLength);
    void drawTextField(const Box& box, double textLeft, const std::string& text, bool isFocused, bool hovered,
                       bool enabled = true);
    bool editNumber(const NumberField& field, double textLeft, double& value);
    bool dragNumber(const NumberField& field, bool pressed, double& value);

    std::vector<Vertex> vertices_;
    std::vector<Batch> batches_;
    std::vector<Box> panels_, panelsLast_;
    std::map<int, Scroll> scrolls_;
    int scrolling_ = -1;
    unsigned int program_ = 0;
    unsigned int vertexArray_ = 0;
    unsigned int buffer_ = 0;
    unsigned int fontTexture_ = 0;
    int widthPixels_ = 1;
    int heightPixels_ = 1;
    double pixelsPerPoint_ = 1;
    double mouseX_ = 0;
    double mouseY_ = 0;
    bool clicked_ = false;
    bool held_ = false;
    int draggedSlider_ = -1;
    long frame_ = 0;

    int focused_ = -1;
    bool keepsFocusThisFrame_ = false;
    bool selectsAllWhenFocused_ = false;
    bool selecting_ = false;
    double lastClickSeconds_ = -10;
    TextEdit edit_;
    std::string copied_;
    TypedKeys keys_;

    struct NumberPress {
        int id;
        double mouseX;
        double value;
        bool isDrag;
    };
    std::optional<NumberPress> numberPress_;
    int editedNumber_ = -1;
    std::string numberText_;
    double numberBeforeEditing_ = 0;
    bool focusesNextNumber_ = false;
    std::string typedNumberProblem_;

    std::string scriptedClickLabel_, scriptedSliderLabel_, unmatchedScriptLabel_;
    double scriptedSliderFraction_ = 0;
    double scriptedSeekFraction_ = -1;
    bool scriptedClickMatched_ = false;
    std::vector<std::string> labelsThisFrame_, labelsLastFrame_;

    static const int kCharacters = 95;
    int atlasWidth_ = 1;
    int atlasHeight_ = 1;
    int cellWidth_ = 1;
    int cellHeight_ = 1;
    int padding_ = 0;
    int fontSize_ = 1;
    double advance_[kCharacters] = {};
};
