#include "textedit.h"

#include <algorithm>

namespace {

bool isAllowed(char c, TypedText kind) {
    const bool isLetter = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
    const bool isDigit = c >= '0' && c <= '9';
    if (kind == TypedText::Number) return isDigit || c == '-' || c == '.';
    return isLetter || isDigit || c == '-' || c == '_' || c == ' ';
}

bool isWordBoundary(char before, char after) {
    return (before == ' ') != (after == ' ');
}

size_t startOfWord(const std::string& text, size_t index) {
    while (index > 0 && !isWordBoundary(text[index - 1], text[std::min(index, text.size() - 1)])) --index;
    return index;
}

size_t endOfWord(const std::string& text, size_t index) {
    while (index < text.size() && !isWordBoundary(text[index > 0 ? index - 1 : 0], text[index])) ++index;
    return index;
}

}

size_t TextEdit::selectionBegin() const {
    return std::min(cursor_, anchor_);
}

size_t TextEdit::selectionEnd() const {
    return std::max(cursor_, anchor_);
}

void TextEdit::placeCursor(size_t index) {
    cursor_ = index;
    anchor_ = index;
}

void TextEdit::selectAll(const std::string& text) {
    anchor_ = 0;
    cursor_ = text.size();
}

void TextEdit::selectWordAt(size_t index, const std::string& text) {
    if (text.empty()) return;
    const size_t character = std::min(index, text.size() - 1);
    anchor_ = startOfWord(text, character);
    cursor_ = endOfWord(text, character + 1);
}

void TextEdit::keepWithin(const std::string& text) {
    cursor_ = std::min(cursor_, text.size());
    anchor_ = std::min(anchor_, text.size());
}

size_t TextEdit::leftOfCursor(const KeyPress& press, const std::string& text) const {
    if (cursor_ == 0) return 0;
    return press.byWord ? startOfWord(text, cursor_ - 1) : cursor_ - 1;
}

size_t TextEdit::rightOfCursor(const KeyPress& press, const std::string& text) const {
    if (cursor_ >= text.size()) return text.size();
    return press.byWord ? endOfWord(text, cursor_ + 1) : cursor_ + 1;
}

void TextEdit::move(size_t index, bool keepsSelecting) {
    cursor_ = index;
    if (!keepsSelecting) anchor_ = index;
}

bool TextEdit::removeSelection(std::string& text) {
    if (!hasSelection()) return false;
    const size_t begin = selectionBegin();
    text.erase(begin, selectionEnd() - begin);
    placeCursor(begin);
    return true;
}

void TextEdit::type(char character, TypedText kind, std::string& text, size_t maxLength) {
    if (!isAllowed(character, kind)) return;
    removeSelection(text);
    if (text.size() >= maxLength) return;
    text.insert(cursor_, 1, character);
    placeCursor(cursor_ + 1);
}

void TextEdit::apply(const KeyPress& press, TypedText kind, std::string& text, size_t maxLength,
                     std::string& copied) {
    const bool collapsesSelection = hasSelection() && !press.shift;
    switch (press.key) {
    case Key::Left:
        move(collapsesSelection ? selectionBegin() : leftOfCursor(press, text), press.shift);
        break;
    case Key::Right:
        move(collapsesSelection ? selectionEnd() : rightOfCursor(press, text), press.shift);
        break;
    case Key::Home:
        move(0, press.shift);
        break;
    case Key::End:
        move(text.size(), press.shift);
        break;
    case Key::Backspace:
        if (!removeSelection(text)) {
            const size_t begin = leftOfCursor(press, text);
            text.erase(begin, cursor_ - begin);
            placeCursor(begin);
        }
        break;
    case Key::Delete:
        if (!removeSelection(text)) text.erase(cursor_, rightOfCursor(press, text) - cursor_);
        break;
    case Key::SelectAll:
        selectAll(text);
        break;
    case Key::Copy:
    case Key::Cut:
        if (hasSelection()) copied = text.substr(selectionBegin(), selectionEnd() - selectionBegin());
        if (press.key == Key::Cut) removeSelection(text);
        break;
    case Key::Type:
        type(press.character, kind, text, maxLength);
        break;
    }
}
