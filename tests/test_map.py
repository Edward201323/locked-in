#!/usr/bin/env python3

import dataclasses
import fnmatch
import os
import pathlib
import posixpath
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
CODE = (".cpp", ".h", ".h.in", ".metal", ".mm", ".py", ".sh")
NOT_IN_GIT = {"build", "scenes"}
FILE = re.compile(r"[\w./*-]*[\w*]\.[a-z]\w*")
FOLDER = re.compile(r"[\w./-]+/")
IDENTIFIER = re.compile(r"(\w+::)*\w+(\(\))?")


@dataclasses.dataclass
class Line:
    number: int
    text: str
    files: dict[str, str] = dataclasses.field(default_factory=dict)
    groups: list[list[str]] = dataclasses.field(default_factory=list)
    identifiers: list[str] = dataclasses.field(default_factory=list)
    wrong_names: list[str] = dataclasses.field(default_factory=list)


def git(*words: str) -> str:
    done = subprocess.run(["git", *words], capture_output=True, text=True, encoding="utf-8", cwd=ROOT)
    return done.stdout if done.returncode == 0 else ""


def files_of_the_project() -> list[str]:
    if (ROOT / ".git").exists():
        listed = git("ls-files", "-z", "--cached", "--others", "--exclude-standard").split("\0")
        return [file for file in listed if (ROOT / file).is_file()]
    found = []
    for folder, inside, names in os.walk(ROOT):
        inside[:] = [name for name in inside if name not in NOT_IN_GIT]
        found += [(pathlib.Path(folder) / name).relative_to(ROOT).as_posix() for name in names]
    return found


def words_of(files: list[str]) -> dict[str, set[str]]:
    return {
        file: set(re.findall(r"\w+", (ROOT / file).read_text(encoding="utf-8", errors="replace")))
        for file in files
        if file.endswith((*CODE, "CMakeLists.txt"))
    }


def without_ending(file: str) -> str:
    folder, name = posixpath.split(file)
    return posixpath.join(folder, name.split(".")[0])


def files_called(name: str, places: list[str], files: list[str]) -> list[str]:
    pattern = re.sub(r"\b[A-Z]+\b", "*", name) + ("*" if name.endswith("/") else "")
    for place in [*places, "*"]:
        path = posixpath.normpath(posixpath.join(place, pattern))
        found = [file for file in files if fnmatch.filter((file, file.removesuffix(".in")), path)]
        if found: return found
    return []


def read_line(number: int, text: str, folder: str, files: list[str]) -> Line:
    line = Line(number, text)
    places = [posixpath.join("simulator", folder), "simulator", ""]
    for quoted in re.findall(r"`([^`]+)`", text):
        if IDENTIFIER.fullmatch(quoted):
            line.identifiers.append(quoted)
            continue
        for name in quoted.split():
            is_folder = name == quoted and FOLDER.fullmatch(name)
            if not (is_folder or FILE.fullmatch(name)) or name.startswith("/") or NOT_IN_GIT & set(name.split("/")): continue
            found = files_called(name, places, files)
            if not found:
                line.wrong_names.append(f"names `{name}`, which does not exist")
            elif is_folder:
                line.groups.append(found)
                places.insert(0, posixpath.commonpath(found))
            elif "*" in name:
                line.groups.append(found)
            elif name.endswith(CODE) and len(found) > 1:
                line.wrong_names.append(f"names `{name}`, which could be {' or '.join(found)}")
            else:
                line.files.update(dict.fromkeys(found, name))
    return line


def read_map(text: str, files: list[str]) -> list[Line]:
    lines, folder = [], ""
    for number, line in enumerate(text.split("\n"), 1):
        if line.startswith("#"):
            folder = next(iter(re.findall(r"`([^`]+/)`", line)), "")
        lines.append(read_line(number, line, folder, files))
    return lines


def mistakes_in(text: str, files: list[str], words: dict[str, set[str]]) -> list[str]:
    lines = read_map(text, files)
    mistakes = [f"MAP.md:{line.number} {wrong}" for line in lines for wrong in line.wrong_names]

    everywhere = set().union(*words.values())
    for line in lines:
        here = {without_ending(file) for file in [*line.files, *sum(line.groups, [])]}
        nearby = set().union(*(said for file, said in words.items() if without_ending(file) in here))
        for identifier in line.identifiers:
            if not set(re.findall(r"\w+", identifier)) <= everywhere:
                mistakes.append(f"MAP.md:{line.number} names `{identifier}`, which is nowhere in the code")
            elif identifier[0].islower() and identifier.removesuffix("()") not in nearby:
                mistakes.append(f"MAP.md:{line.number} names `{identifier}`, which is in none of the files that this line names")

    named = {without_ending(file) for line in lines for file in line.files}
    groups = [{without_ending(file) for file in group} for line in lines for group in line.groups]
    covered = named.union(*(group for group in groups if not group & named))
    return mistakes + [
        f"MAP.md does not name {file}" for file in files if file.endswith(CODE) and without_ending(file) not in covered
    ]


def mistakes_it_overlooks(text: str, files: list[str], words: dict[str, set[str]]) -> list[str]:
    known = set(mistakes_in(text, files, words))
    spoiled = {
        "new_thing.cpp": (text, [*files, "simulator/src/app/new_thing.cpp"]),
        "turn.sh": (text, [file for file in files if file != "tests/turn.sh"]),
        "goneFunction": (text + "\n`goneFunction` in `tests/turn.sh`", files),
        "files_called": (text + "\n`files_called` in `tests/turn.sh`", files),
    }
    return [
        what for what, (its_map, its_files) in spoiled.items()
        if not any(what in mistake for mistake in set(mistakes_in(its_map, its_files, words)) - known)
    ]


def lines_to_read_again(text: str, files: list[str]) -> list[str]:
    began = git("merge-base", "HEAD", "origin/main").strip()
    if not began: return []
    changed = set(git("diff", "--name-only", began).split("\n"))
    old_lines = set(git("show", f"{began}:MAP.md").split("\n"))
    again = []
    for line in read_map(text, files):
        if line.text not in old_lines: continue
        for file, name in line.files.items():
            if file in changed:
                at = line.text.index(name)
                again.append(f"MAP.md:{line.number} ...{line.text[max(at - 1, 0):at + 200]}")
    return again


def main() -> int:
    files = files_of_the_project()
    words = words_of(files)
    text = (ROOT / "MAP.md").read_text(encoding="utf-8")
    mistakes = mistakes_in(text, files, words)
    mistakes += [f"this test overlooks a mistake about {what}" for what in mistakes_it_overlooks(text, files, words)]
    if mistakes:
        print("\n".join(f"FAIL {mistake}" for mistake in mistakes))
        return 1
    again = lines_to_read_again(text, files)
    if again:
        print("You changed these files. Does the map still say what they do?")
        print("\n".join(again))
    print(f"The map names every code file and nothing that is gone. Lines to read again: {len(again)}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
