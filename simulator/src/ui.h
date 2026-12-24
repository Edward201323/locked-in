#pragma once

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

namespace theme {
const Color panel{0.271f, 0.271f, 0.271f, 1};
const Color bar{0.161f, 0.161f, 0.161f, 1};
const Color header{0.204f, 0.204f, 0.196f, 1};
const Color field{0.122f, 0.129f, 0.137f, 1};
const Color hover{0.227f, 0.227f, 0.227f, 1};
const Color accent{0.102f, 0.569f, 0.773f, 1};
const Color fill{0.165f, 0.369f, 0.482f, 1};
const Color text{0.80f, 0.80f, 0.80f, 1};
const Color label{0.62f, 0.62f, 0.62f, 1};
const Color faint{0.47f, 0.47f, 0.47f, 1};
const Color warning{1.0f, 0.74f, 0.30f, 1};
}

class Ui {
public:
    bool init(const std::string& fontFile, std::string& error);

    void keys(const std::vector<KeyPress>& presses, bool enter, bool escape);

    std::string takeCopied();

    void begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held);

    void rect(double x, double y, double w, double h, Color color, double radius = 0);
    void line(double x0, double y0, double x1, double y1, double width, Color color);
    void triangle(double x0, double y0, double x1, double y1, double x2, double y2, Color color);

    void text(double x, double y, const std::string& words, double size, Color color);
    double textWidth(const std::string& words, double size) const;

    double paragraph(double x, double y, double width, const std::string& words, double size, Color color);
    double paragraphHeight(double width, const std::string& words, double size);

    bool button(double x, double y, double w, double h, const std::string& label, bool active);

    bool row(double x, double y, double w, double h, const std::string& label, bool selected);

    bool section(double x, double y, double w, const std::string& label, bool& open);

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
    void glyphQuad(double x, double y, double w, double h, double u0, double v0, double u1, double v1, Color color);

    std::vector<float> vertices_;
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
