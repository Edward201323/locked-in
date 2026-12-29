#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "icons.h"
#include "textedit.h"

struct Color {
    float r, g, b, a;
};

namespace theme {
constexpr Color hex(unsigned int rgb, float alpha = 1) {
    return {((rgb >> 16) & 255) / 255.0f, ((rgb >> 8) & 255) / 255.0f, (rgb & 255) / 255.0f, alpha};
}
constexpr Color panel = hex(0x24272C);
constexpr Color rail = hex(0x1B1D21);
constexpr Color field = hex(0x17191C);
constexpr Color button = hex(0x383D45);
constexpr Color buttonHover = hex(0x454B55);
constexpr Color rowHover = hex(0x2B2F35);
constexpr Color ink = hex(0xF2F4F6);
constexpr Color dim = hex(0xAEB5BE);
constexpr Color faint = hex(0x8B929C);
constexpr Color line = hex(0x3A3F47);
constexpr Color accent = hex(0x1878A8);
constexpr Color onAccent = hex(0xFFFFFF);
constexpr Color stop = hex(0xF28C28);
constexpr Color onStop = hex(0x2A1500);
constexpr Color warning = hex(0xFFBD4D);
constexpr Color alarm = hex(0xFF6F61);
constexpr Color good = hex(0x6FCF8B);
constexpr Color record = hex(0xE5483F);
constexpr Color atWork = hex(0x5DB7E0);
constexpr Color overlay = hex(0x1B1D21, 0.86f);
constexpr Color axes[3] = {hex(0xD8433B), hex(0x58A83E), hex(0x3F80D8)};

constexpr double textSize = 14;
constexpr double smallTextSize = 13;
constexpr double tileLineHeight = 18;  // From one line of a tile's words to the next.
constexpr double bigTextSize = 16;
}

enum class FieldResult { Editing, Accepted, Cancelled };

struct Tab {
    std::string label;
    Icon icon;
    bool current = false;
    bool running = false;
    bool enabled = true;
};

enum class ButtonKind { Plain, Main, Stop };

struct ButtonLook {
    ButtonKind kind = ButtonKind::Plain;
    bool enabled = true;
    double textSize = theme::textSize;
    const char* words = nullptr;  // What it says, if that is not its label.
    bool saysWhyNot = false;
};

struct SliderNote {
    std::string words;
    bool isAlarm = false;
    bool isLit = false;
};

struct TypedKeys {
    std::vector<KeyPress> presses;
    bool enter = false;
    bool escape = false;
    bool tab = false;
};

// In points of the window. What is cut off at the edge of a list does not count.
struct WrittenText {
    std::string words;
    double left, top, right, bottom;
};

enum class RowClick { None, Row, FoldSign };

struct TreeRow {
    std::string label;
    std::string words;
    std::string kind;
    Icon icon;
    int depth = 0;
    std::optional<bool> isOpen = std::nullopt;  // Only of a row that has others below it.
    bool selected = false;
    bool warns = false;
    bool isAtWork = false;
};

struct NumberField {
    int id;
    const char* name;
    const char* shortName;
    double low;
    double high;
    double perPointDragged;
    Color edge = theme::field;
    double shownPerUnit = 1;  // What is shown, typed and given above is this many times the value.
    const char* unit = "";
};

class Ui {
public:
    bool init(const std::string& fontFile, std::string& error);

    void setKeyPresses(const TypedKeys& keys) { keys_ = keys; }

    std::string takeCopied();

    void begin(int widthPixels, int heightPixels, double pixelsPerPoint, double mouseX, double mouseY, bool clicked,
               bool held, double seconds);

    void rect(double x, double y, double w, double h, Color color, double radius = 0);

    void panel(double x, double y, double w, double h, Color color, double radius = 0);
    bool isOnPanel(double x, double y) const;

    // Areas can be inside each other. The innermost one that the mouse is on takes the wheel, if it has more to show.
    double beginScroll(int id, double x, double y, double w, double h);
    void endScroll(double contentHeight, double& wheel);
    // Before beginScroll: moves what is in sight just as far as it takes to have what is from `top` to `bottom` in it.
    void scrollTo(int id, double visibleHeight, double contentHeight, double top, double bottom);

    void scrollUpTo(double y);
    void clip(double x, double y, double w, double h);
    void unclip();

    void line(double x0, double y0, double x1, double y1, double width, Color color);
    void arrow(double tailX, double tailY, double tipX, double tipY, double width, double headLength, Color color);
    void dot(double centreX, double centreY, double radius, Color color);

    void text(double x, double y, const std::string& words, double size, Color color);
    void textInRow(double x, double y, double rowHeight, const std::string& words, double size, Color color);
    void textEndingAt(double right, double y, double rowHeight, const std::string& words, double size, Color color);
    std::string shortenedTo(double width, const std::string& words, double size) const;
    double textWidth(const std::string& words, double size) const;
    double widthWithKey(const std::string& label, double size) const;
    void icon(Icon kind, double centreX, double centreY, double size, Color color);
    // As big as it fits, in the middle.
    void picture(Picture kind, double x, double y, double w, double h);

    double drawParagraph(double x, double y, double width, const std::string& words, double size, Color color);
    double paragraphHeight(double width, const std::string& words, double size);

    bool button(double x, double y, double w, double h, const std::string& label, const ButtonLook& look = {});
    // A picture over its name.
    bool tile(double x, double y, double w, double h, const std::string& label, Picture kind, bool enabled = true, bool selected = false);

    // An icon over its name.
    bool toolButton(double x, double y, double w, double h, const std::string& label, Icon kind, bool active);
    bool iconButton(double x, double y, double size, Icon kind, const std::string& label);
    bool signButton(double x, double y, double w, double h, const std::string& label, const std::string& sign, bool isCurrent);

    // How many lines the words of a tile take that is so wide: one or two.
    int linesOnTile(const std::string& label, double w) const;

    // The faint one looks as if it could not be picked. A click on it counts all the same, for the caller to say why.
    int segmentedChoice(double x, double y, double w, double h, const std::vector<std::string>& labels, int current,
                        bool enabled = true, int faint = -1);

    bool tab(double x, double y, double w, double h, const Tab& tab);

    // `wordsEndAt` leaves room at the right for what the caller draws there.
    bool row(double x, double y, double w, double h, const std::string& label, bool selected, bool enabled = true,
             double wordsEndAt = 1e9);

    RowClick treeRow(double x, double y, double w, double h, const TreeRow& row);
    // Tests click on it by `nameInTests`, if something else on screen has the same label.
    bool foldingHead(double x, double y, double w, double h, const std::string& label, bool isOpen,
                     const std::string& nameInTests = "");
    bool foldingLine(double x, double y, double w, double h, const std::string& label, bool isOpen, const std::string& nameInTests);
    // Shows `words`, and a click on it opens the list that the caller draws.
    bool dropDown(double x, double y, double w, const std::string& label, const std::string& words, bool isOpen,
                  bool enabled = true);

    void title(double x, double y, double w, double h, const std::string& label);
    void caption(double x, double y, double h, const std::string& label);
    // What is in brackets at its end, such as a unit, is smaller and fainter.
    void label(double x, double y, double w, double h, const std::string& words);

    // `atEnd` stands behind the value.
    bool slider(int id, double x, double y, double w, const std::string& label, const std::string& valueText,
                double& fraction, bool enabled = true, const SliderNote& atEnd = {});

    bool progressBar(int id, double x, double y, double w, double& fraction, bool seekable);

    bool toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled = true);

    FieldResult textField(int id, double x, double y, double w, std::string& text, size_t maxLength,
                          const std::string& whenEmpty = "", double height = 34);

    // Looks like text that ends at `right`, and becomes a field under the mouse.
    FieldResult quietTextField(int id, double right, double y, double h, double widest, std::string& text,
                               size_t maxLength);

    // Typed in after a click, or changed by dragging sideways.
    bool numberField(const NumberField& field, double x, double y, double w, double& value, bool enabled = true);
    const std::string& typedNumberProblem() const { return typedNumberProblem_; }
    bool draggingNumber(int id) const { return numberPress_ && numberPress_->id == id; }

    bool swatch(double x, double y, double size, const std::string& label, Color color, Color behind, bool selected,
                bool enabled = true);

    void focus(int id);
    void stopEditing() { focused_ = -1; }

    bool editing() const { return focused_ >= 0; }
    bool isHeld() const { return held_ || clicked_; }

    bool typingIn(int id) const { return focused_ == id; }

    void scriptedClick(const std::string& label) { scriptedClickLabel_ = label; }
    bool scriptClicks(const std::string& label) const { return !scriptedClickLabel_.empty() && scriptedClickLabel_ == label; }
    void scriptedTick(const std::string& label, bool on) { scriptedBox_ = ScriptedBox{label, on}; }
    void scriptedSlide(const std::string& label, double fraction);
    void scriptedSeek(double fraction) { scriptedSeekFraction_ = fraction; }
    std::string takeUnmatchedScriptLabel();
    const std::vector<std::string>& labelsOnScreen() const { return labelsLastFrame_; }
    const std::vector<WrittenText>& textsOnScreen() const { return textsLastFrame_; }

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
        Box area{};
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

    void quadInPixels(double left, double top, double right, double bottom, Color color, double cornerRadius);
    void strokes(const std::vector<IconPoint>& points, double width, Color color);
    void triangle(IconPoint a, IconPoint b, IconPoint c, Color color);
    void glyph(double x, double y, int characterIndex, double pointsPerAtlasPixel, Color color);
    std::vector<std::string> wrapLines(const std::string& words, double width, double size) const;
    void iconOverWords(const Box& box, Icon kind, const std::string& words, Color ink);
    void labelWithKey(const Box& box, const std::string& label, double size, Color ink, Color keyInk, bool centred);
    void noteText(double x, double y, const std::string& words, double size);
    void drawBatch(const Batch& batch, size_t endVertex);

    bool addClickable(const std::string& label, bool hovered);
    bool isDragging(int id) const { return draggedSlider_ == id && (held_ || clicked_); }

    size_t cursorPositionAt(double mouseX, double textLeft, const std::string& text) const;
    void clickTextField(int id, double textLeft, const std::string& text);
    FieldResult editTextField(double textLeft, TypedText kind, std::string& text, size_t maxLength);
    void drawTextField(const Box& box, double textLeft, const std::string& text, bool isFocused, bool hovered);
    void drawFieldBack(const Box& box, bool isFocused, bool hovered, bool enabled);
    void drawTypedText(const Box& box, double textLeft, const std::string& text);
    bool isFocusedField(int id);
    void drawColoredEdge(const Box& box, Color color);
    bool editNumber(const NumberField& field, double textLeft, double& value);
    bool dragNumber(const NumberField& field, bool pressed, double& value);

    std::vector<Vertex> vertices_;
    std::vector<Batch> batches_;
    std::vector<Box> panels_, panelsLast_;
    std::map<int, Scroll> scrolls_;
    std::vector<Box> clips_;
    std::vector<int> scrolling_;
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
    bool isSecondOfTwoClicks_ = false;
    double clickedAtX_ = 0, clickedAtY_ = 0, clickWasSeenAt_ = -1;
    long clickedInFrame_ = -1;
    std::string labelOfClick_;
    int draggedSlider_ = -1;
    long frame_ = 0;

    int focused_ = -1;
    bool keepsFocusThisFrame_ = false;
    bool focusedFieldIsShown_ = false;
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

    struct ScriptedBox {
        std::string label;
        bool on;
    };
    std::optional<ScriptedBox> scriptedBox_;
    std::string scriptedClickLabel_, scriptedSliderLabel_, unmatchedScriptLabel_, captionAbove_;
    double scriptedSliderFraction_ = 0;
    double scriptedSeekFraction_ = -1;
    bool scriptedClickMatched_ = false;
    std::vector<std::string> labelsThisFrame_, labelsLastFrame_;
    std::vector<WrittenText> textsThisFrame_, textsLastFrame_;

    static const int kCharacters = 102;
    int atlasWidth_ = 1;
    int atlasHeight_ = 1;
    int cellWidth_ = 1;
    int cellHeight_ = 1;
    int padding_ = 0;
    int fontSize_ = 1;
    double advance_[kCharacters] = {};
};
