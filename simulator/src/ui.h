#pragma once

#include <map>
#include <string>
#include <vector>

struct Color {
    float r, g, b, a;
};

enum class Key { Left, Right, Home, End, Backspace, Delete, SelectAll, Copy, Cut, Type };

struct KeyPress {
    Key key;
    bool shift = false;
    bool word = false;
    char character = 0;
};

// The menu's colours: dark and a little blue, so that the picture is the brightest thing in the window.
namespace theme {
constexpr Color hex(unsigned int rgb, float alpha = 1) {
    return {((rgb >> 16) & 255) / 255.0f, ((rgb >> 8) & 255) / 255.0f, (rgb & 255) / 255.0f, alpha};
}
constexpr Color panel = hex(0x25282D), rail = hex(0x1C1E22);
constexpr Color field = hex(0x17191C);  // what holds something: the message box, lists, slider tracks
constexpr Color button = hex(0x383C43), hover = hex(0x474C55);
constexpr Color accent = hex(0x1A7FAE), onAccent = hex(0xFFFFFF);  // what is switched on or is the main thing to press, and words on it
constexpr Color fill = hex(0x24566F);                              // the filled part of a slider
constexpr Color strong = hex(0xFFFFFF), text = hex(0xD5D8DC), label = hex(0xA3A9B2), faint = hex(0x8B929C);  // words, from titles to asides
constexpr Color warning = hex(0xFFBD4D);
constexpr Color edge = hex(0x000000, 0.45f);
constexpr Color overlay = hex(0x1C1E22, 0.86f);  // the chips lying over the 3D view
}

enum class Icon { Arm, Recordings, View, Compare, Keys, Hide, Show, Right };

// One of the icons in the rail.
struct Tab {
    std::string label;
    Icon icon;
    bool current = false;
    bool running = false;  // a dot: something is going on in there
    bool enabled = true;
};

class Ui {
public:
    bool init(const std::string& fontFile, std::string& error);

    void keys(const std::vector<KeyPress>& presses, bool enter, bool escape);

    std::string takeCopied();

    void begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held);

    void rect(double x, double y, double w, double h, Color color, double radius = 0);

    // A piece of the menu's background. The mouse over it belongs to the menu, not to the 3D view.
    void panel(double x, double y, double w, double h, Color color, double radius = 0);
    // Whether that point was on such a piece in the last frame drawn.
    bool over(double x, double y) const;

    // Between these two only what falls inside the box is drawn, or feels the mouse.
    void clip(double x, double y, double w, double h);
    void unclip();

    // A column that scrolls when what is in it is taller than its box. The first returns how far down it is scrolled;
    // the second is told how tall the column turned out, and how far the wheel was turned.
    double beginScroll(int id, double x, double y, double w, double h);
    void endScroll(double contentHeight, double wheel);

    void line(double x0, double y0, double x1, double y1, double width, Color color);
    void triangle(double x0, double y0, double x1, double y1, double x2, double y2, Color color);

    void text(double x, double y, const std::string& words, double size, Color color);
    // The same, halfway down a row of height h.
    void textIn(double x, double y, double h, const std::string& words, double size, Color color);
    double textWidth(const std::string& words, double size) const;
    void icon(Icon kind, double centreX, double centreY, double size, Color color);

    double paragraph(double x, double y, double width, const std::string& words, double size, Color color);
    double paragraphHeight(double width, const std::string& words, double size);

    // A label ending in a key, as "Home (R)" does, has the key drawn fainter beside the words.
    bool button(double x, double y, double w, double h, const std::string& label, bool active);
    bool iconButton(double x, double y, double size, Icon kind, const std::string& label);

    // One of several, side by side; returns the one just picked, or -1.
    int choice(double x, double y, double w, double h, const std::vector<std::string>& labels, int current);

    bool tab(double x, double y, double w, double h, const Tab& tab);

    bool row(double x, double y, double w, double h, const std::string& label, bool selected);

    void heading(double x, double y, double h, const std::string& label);
    void caption(double x, double y, const std::string& label);

    bool slider(int id, double x, double y, double w, const std::string& label, const std::string& value, double& fraction);

    bool progress(int id, double x, double y, double w, double& fraction, bool seekable);

    bool toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled = true);

    int textField(int id, double x, double y, double w, std::string& text, size_t longest);

    void focus(int id) { focused_ = id, fieldClicked_ = true, selectAll_ = true; }

    bool editing() const { return focused_ >= 0; }

    bool typingIn(int id) const { return focused_ == id; }

    void pretendClick(const std::string& label) { pretendLabel_ = label; }
    void pretendSlide(const std::string& label, double fraction) { pretendSlider_ = label, pretendFraction_ = fraction; }
    void pretendSeek(double fraction) { pretendSeek_ = fraction; }
    std::string takeUnanswered();
    const std::vector<std::string>& drawn() const { return drawnLast_; }

    bool hovering(double x, double y, double w, double h) const;

    void end();

private:
    void vertex(double x, double y, double u, double v, Color color, double localX = 0, double localY = 0, double halfW = 0,
                double halfH = 0, double radius = -1);
    bool answersTo(const std::string& label);
    void labelIn(double x, double y, double w, double h, const std::string& label, double size, Color ink, Color keyInk, bool centred);
    void ring(double centreX, double centreY, double radius, double width, Color color);
    void glyphQuad(double x, double y, double w, double h, double u0, double v0, double u1, double v1, Color color);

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
        double at = 0, content = 0;
    };

    std::vector<float> vertices_;
    std::vector<Batch> batches_;
    std::vector<Box> panels_, panelsLast_;
    std::map<int, Scroll> scrolls_;
    int scrolling_ = -1;
    unsigned int program_ = 0, vertexArray_ = 0, buffer_ = 0, texture_ = 0;
    int width_ = 1, height_ = 1;
    double scale_ = 1, mouseX_ = 0, mouseY_ = 0;
    bool clicked_ = false, held_ = false;
    int draggedSlider_ = -1;
    int focused_ = -1;
    bool fieldClicked_ = false;
    long frame_ = 0;
    std::string copied_;
    std::vector<KeyPress> presses_;
    size_t cursor_ = 0, anchor_ = 0;
    bool selectAll_ = false;
    bool selecting_ = false;
    double lastClickAt_ = -10;
    bool enter_ = false, escape_ = false;
    std::string pretendLabel_, pretendSlider_, unanswered_;
    double pretendFraction_ = 0, pretendSeek_ = -1;
    bool pretendAnswered_ = false;
    std::vector<std::string> drawn_, drawnLast_;

    int atlasWidth_ = 1, atlasHeight_ = 1, cellWidth_ = 1, cellHeight_ = 1, padding_ = 0, fontSize_ = 1;
    double advance_[95] = {};
};
