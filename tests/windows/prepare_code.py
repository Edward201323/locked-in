import pathlib
import re
import shutil
import sys

CHANGES = {
    # Windows neither renames nor removes a file that is still open.
    "src/app/recorded_world.cpp": [
        ("    if (!out.fail()) fs::rename(written, recording, failed);",
         "    in.close();\n    if (!out.fail()) fs::rename(written, recording, failed);"),
        ("        fs::remove(ofWorld, ignored);", "        from.close();\n        fs::remove(ofWorld, ignored);"),
    ],
    # A test says only the first four checks that failed. Behind those that fail on every Windows computer, others would go unseen.
    "tests/unit_testing.h": [("if (g_testFailures <= 4) {", "{")],
    "tests/pathtracer_testing.h": [("    if (g_testFailures > 4) return;\n", "")],
}
# A path is made of wide characters on Windows. Where a branch has other lines, the compiler says so.
CHANGES_TO_COMPILE = {
    "src/scene_file.cpp": [("open(path.c_str()", "_wopen(path.c_str()")],
    "src/main.cpp": [("ArmCables::load(cables, error)", "ArmCables::load(cables.string(), error)")],
    "tests/cable_tests.cpp": [('parent_path() / "cables.txt"', 'parent_path().string() + "/cables.txt"')],
    "tests/photo_room_tests.cpp": [("readHdr(path)", "readHdr(path.string())")],
}


def write_if_new(path: pathlib.Path, text: str) -> None:
    if path.exists() and path.read_text(encoding="utf8") == text:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf8", newline="\n")


def copy_code(simulator: pathlib.Path, copy: pathlib.Path) -> None:
    kept = {"CMakeLists.txt"}
    write_if_new(copy / "CMakeLists.txt", (simulator / "CMakeLists.txt").read_text(encoding="utf8"))
    for folder in ("src", "tests", "tools"):
        for file in (simulator / folder).rglob("*"):
            if file.suffix not in (".cpp", ".h", ".in"):
                continue
            name = file.relative_to(simulator).as_posix()
            text = file.read_text(encoding="utf8")
            for before, after in CHANGES.get(name, []):
                if before not in text:
                    sys.exit(f"{name} no longer has the line that Windows needs changed: {before.strip()}\n"
                             "Look at it and bring CHANGES in tests/windows/prepare_code.py up to date.")
                text = text.replace(before, after)
            for before, after in CHANGES_TO_COMPILE.get(name, []): text = text.replace(before, after)
            kept.add(name)
            write_if_new(copy / name, text)
    for file in copy.rglob("*"):
        if file.is_file() and file.relative_to(copy).as_posix() not in kept:
            file.unlink()


def called_functions(copy: pathlib.Path) -> set[str]:
    calls = set()
    for file in (copy / "src").rglob("*"):
        if file.suffix in (".cpp", ".h"):
            calls |= set(re.findall(r"\b(gl[A-Z]\w+)\s*\(", file.read_text(encoding="utf8")))
    return calls


def body_of(name: str, arguments: str, result: str) -> str:
    if name in ("glGetShaderiv", "glGetProgramiv"):
        return "*params = 1;"
    if name == "glCheckFramebufferStatus":
        return "return GL_FRAMEBUFFER_COMPLETE;"
    if name.startswith("glCreate"):
        return "return ++made;"
    if name.startswith("glGen") and name != "glGenerateMipmap":
        count, ids = (argument.split("*")[-1].split()[-1] for argument in arguments.split(","))
        return f"for (GLsizei i = 0; i < {count}; ++i) {ids}[i] = ++made;"
    return "" if result == "void" else "return 0;"


def make_gl(header: pathlib.Path, copy: pathlib.Path, target: pathlib.Path) -> None:
    calls = called_functions(copy)
    lines = ["#include <OpenGL/gl3.h>", "static GLuint made = 0;"]
    for result, name, arguments in re.findall(r"^GLAPI (.+?) ?APIENTRY (gl\w+) \((.*)\);", header.read_text(), re.M):
        if name in calls:
            lines.append(f"{result} APIENTRY {name}({arguments}) {{ {body_of(name, arguments, result)} }}")
    write_if_new(target, "\n".join(lines) + "\n")


def main() -> None:
    simulator, copy = map(pathlib.Path, sys.argv[1:3])
    copy_code(simulator, copy)
    clang = shutil.which("clang++")
    if not clang:
        sys.exit("There is no clang++ on the PATH.")
    make_gl(pathlib.Path(clang).resolve().parent.parent / "include" / "GL" / "glcorearb.h", copy, copy.parent / "pretend_gl.cpp")


if __name__ == "__main__":
    main()
