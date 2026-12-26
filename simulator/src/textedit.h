#pragma once

#include <string>

enum class Key { Left, Right, Home, End, Backspace, Delete, SelectAll, Copy, Cut, Type };

enum class TypedText { Name, Number };

struct KeyPress {
    Key key;
    bool shift = false;
    bool byWord = false;
    char character = 0;
};

class TextEdit {
public:
    size_t cursor() const { return cursor_; }
    size_t selectionBegin() const;
    size_t selectionEnd() const;
    bool hasSelection() const { return cursor_ != anchor_; }

    void placeCursor(size_t index);
    void selectTo(size_t index) { cursor_ = index; }
    void selectAll(const std::string& text);
    void selectWordAt(size_t index, const std::string& text);
    void keepWithin(const std::string& text);

    void apply(const KeyPress& press, TypedText kind, std::string& text, size_t maxLength, std::string& copied);

private:
    size_t leftOfCursor(const KeyPress& press, const std::string& text) const;
    size_t rightOfCursor(const KeyPress& press, const std::string& text) const;
    void move(size_t index, bool keepsSelecting);
    bool removeSelection(std::string& text);
    void type(char character, TypedText kind, std::string& text, size_t maxLength);

    size_t cursor_ = 0;
    size_t anchor_ = 0;
};
