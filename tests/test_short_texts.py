#!/usr/bin/env python3

import dataclasses
import pathlib
import re
import sys

SOURCES = pathlib.Path(__file__).resolve().parent.parent / "simulator" / "src"
MOST_IN_A_NOTE = 45
MOST_OVER_THE_PICTURE = 75
LETTERS_OF_A_VALUE = 6
FEWEST_NOTES = 20
NOT_ON_SCREEN = {"printf", "fprintf", "NewComment", "include"}
NOT_ON_SCREEN_FILES = {"app/command_checks.cpp", "drawing/pencil_numbers.h", "urdf.cpp"}
NOT_ON_SCREEN_TEXTS = {"cannot read the menu font ... (make it with simulator/tools/make_font.py)"}
QUESTION_BEFORE_THE_MOTORS = (
    "The real arm goes stiff, folds to rest if needed, then .... "
    "Keep your hands clear. Stop sends it back to rest."
)
FOUR_COUNTS_OF_A_TRY = "Stood ... in ... Elsewhere ..., dropped ..., not lifted ...."
MAY_BE_LONGER = {QUESTION_BEFORE_THE_MOTORS, FOUR_COUNTS_OF_A_TRY}
TOKEN = re.compile(r'"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\])\'|//[^\n]*|[A-Za-z_]\w*|::|\S')


@dataclasses.dataclass
class Text:
    line: int
    words: str
    length: int
    calls: list[str]
    name: str


@dataclasses.dataclass
class Level:
    call: str
    words: list[str] = dataclasses.field(default_factory=list)
    values: int = 0
    line: int = 0
    name: str = ""


def read(code: str) -> tuple[list[Text], set[str]]:
    texts, names_in_notes, last, levels = [], set(), "", [Level("")]

    def finish() -> None:
        level = levels[-1]
        if level.words:
            length = len("".join(level.words)) + LETTERS_OF_A_VALUE * level.values
            names = [each.name for each in levels if each.name]
            calls = [each.call for each in levels]
            texts.append(Text(level.line, "...".join(level.words), length, calls, names[-1] if names else ""))
        level.words, level.values = [], 0

    for token in TOKEN.finditer(code):
        words, level = token[0], levels[-1]
        if words.startswith("//"): continue
        if words.startswith('"'):
            if not level.words: level.line = code.count("\n", 0, token.start()) + 1
            words = words[1:-1].replace('\\"', '"')
            if level.words and last.startswith('"'): level.words[-1] += words
            else: level.words.append(words)
        elif words in "([{":
            levels.append(Level(last))
        elif words in ")]}":
            finish()
            if len(levels) > 1: levels.pop()
        elif words in ",;?:":
            finish()
            if words == ";": level.name = ""
        elif words == "+":
            level.values += 1
        elif words == "=":
            level.name = last
        elif level.call == "note" and words.isidentifier():
            names_in_notes.add(words)
        last = token[0]
    return texts, names_in_notes


def main() -> int:
    read_files = {}
    for file in sorted(SOURCES.rglob("*")):
        name = file.relative_to(SOURCES).as_posix()
        if file.suffix not in (".cpp", ".h", ".mm") or name in NOT_ON_SCREEN_FILES: continue
        read_files[name] = read(re.sub(r"^\s*#include.*$", "", file.read_text(encoding="utf-8"), flags=re.M))
    constants_in_notes = {name for _, names in read_files.values() for name in names if name.startswith("k")}
    notes, texts, named, wrong = 0, 0, set(), []
    for name, (found, names_in_notes) in read_files.items():
        for text in found:
            if NOT_ON_SCREEN & set(text.calls): continue
            is_note = bool({"note", *names_in_notes, *constants_in_notes} & {*text.calls, text.name})
            notes, texts = notes + is_note, texts + 1
            if text.words in MAY_BE_LONGER | NOT_ON_SCREEN_TEXTS:
                named.add(text.words)
                continue
            most = MOST_IN_A_NOTE if is_note else MOST_OVER_THE_PICTURE
            if text.length > most:
                wrong.append(f"{name}:{text.line}: {text.length} letters, and one line has room for {most}: {text.words}")
            elif is_note and "\\n" in text.words:
                wrong.append(f"{name}:{text.line}: a note of more than one line: {text.words}")
    wrong += [f"this text is named here, but it is gone: {words}" for words in sorted((MAY_BE_LONGER | NOT_ON_SCREEN_TEXTS) - named)]
    if notes < FEWEST_NOTES: wrong.append(f"only {notes} notes of the menu were found, so this checks too little")
    for words in wrong: print("FAIL ", words)
    if wrong: return 1
    print(f"The short texts check passed: {texts} texts, {notes} of them notes in the menu, and each fits in one line.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
