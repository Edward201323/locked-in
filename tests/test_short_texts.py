#!/usr/bin/env python3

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
MAY_BE_LONGER = {
    "The real arm's motors go on. It folds to rest, then ",
    "cannot read the menu font ",
    "<noise> needs electrons_at_white from 100 to 1000000, own_electrons from 0 to 1000 and gain from 1 to 1000",
}
TOKEN = re.compile(r'"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\])\'|//[^\n]*|[A-Za-z_]\w*|\S')


def texts_in(code: str) -> list[tuple[int, str, int, list[str]]]:
    found, last = [], ""
    open_texts = [{"call": "", "words": [], "gaps": 0, "line": 0}]

    def finish() -> None:
        text = open_texts[-1]
        if text["words"]:
            length = len("".join(text["words"])) + LETTERS_OF_A_VALUE * text["gaps"]
            found.append((text["line"], text["words"], length, [each["call"] for each in open_texts]))
        text["words"], text["gaps"] = [], 0

    for token in TOKEN.finditer(code):
        words, text = token[0], open_texts[-1]
        if words.startswith("//"): continue
        if words.startswith('"'):
            if not text["words"]: text["line"] = code.count("\n", 0, token.start()) + 1
            text["words"].append(words[1:-1].replace('\\"', '"'))
        elif words in "([{":
            open_texts.append({"call": last, "words": [], "gaps": 0, "line": 0})
        elif words in ")]}":
            finish()
            if len(open_texts) > 1: open_texts.pop()
        elif words in ",;?:":
            finish()
        elif words == "+":
            text["gaps"] += 1
        last = words
    return found


def main() -> int:
    notes, texts, allowed, wrong = 0, 0, set(), []
    for file in sorted(SOURCES.rglob("*")):
        name = file.relative_to(SOURCES).as_posix()
        if file.suffix not in (".cpp", ".h", ".mm") or name in NOT_ON_SCREEN_FILES: continue
        code = re.sub(r"^\s*#include.*$", "", file.read_text(encoding="utf-8"), flags=re.M)
        for line, words, length, calls in texts_in(code):
            if NOT_ON_SCREEN & set(calls): continue
            is_note = "note" in calls
            notes, texts = notes + is_note, texts + 1
            allowed |= MAY_BE_LONGER & set(words)
            most = MOST_IN_A_NOTE if is_note else MOST_OVER_THE_PICTURE
            if length > most and not MAY_BE_LONGER & set(words):
                wrong.append(f"{name}:{line}: {length} letters, and one line has room for {most}: {'...'.join(words)}")
    wrong += [f"MAY_BE_LONGER names a text that is gone: {words}" for words in sorted(MAY_BE_LONGER - allowed)]
    if notes < FEWEST_NOTES: wrong.append(f"only {notes} notes of the menu were found, so this checks too little")
    for words in wrong: print("FAIL ", words)
    if wrong: return 1
    print(f"The short texts check passed: {texts} texts, {notes} of them notes in the menu, and each fits in one line.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
