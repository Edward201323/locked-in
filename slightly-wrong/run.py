#!/usr/bin/env python3
import argparse
import collections
import csv
import datetime
import pathlib
import re
import shutil
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
SIMULATOR = HERE.parent / "simulator"
BUILD = HERE / "build"
MOVES = BUILD / "moves"

LIFT_ZERO_BEFORE_FEATURE_1 = -8.5
NOTHING, EVERYTHING = "nothing wrong", "everything wrong"
WITH_WIDTH_AND_JAW, WITH_OWN = "and width and jaw", "and the thing's own"
ALL_BUT = "all but "
RESAMPLED = 4000
FEW_THINGS = 4
FAILS_OFTEN_BELOW = 0.75


def say(text: str) -> None:
    print(text, flush=True)


def answer_of(*command) -> str:
    return subprocess.run(command, cwd=HERE, capture_output=True, text=True, check=True).stdout.strip()


def build(tinyxml2: str | None) -> pathlib.Path:
    folder = BUILD / "program"
    configure = [shutil.which("cmake") or "cmake", "-S", HERE, "-B", folder, "-DCMAKE_BUILD_TYPE=Release"]
    if shutil.which("ninja"):
        configure += ["-G", "Ninja"]
    if sys.platform == "win32":
        configure += ["-DCMAKE_CXX_COMPILER=clang++"]
    if tinyxml2:
        configure += [f"-DTINYXML2={pathlib.Path(tinyxml2).as_posix()}"]
    subprocess.run(configure, check=True, stdout=subprocess.DEVNULL)
    subprocess.run([configure[0], "--build", folder, "--parallel"], check=True, stdout=subprocess.DEVNULL)
    return folder / ("slightly_wrong.exe" if sys.platform == "win32" else "slightly_wrong")


def zeros_to_run() -> list[str]:
    lift = re.search(r"^shoulder_lift\s+\S+\s+(\S+)", (SIMULATOR / "joint_map.txt").read_text(), re.MULTILINE)
    return ["today", "after"] if float(lift[1]) == LIFT_ZERO_BEFORE_FEATURE_1 else ["after"]


class Rows:
    def __init__(self, file: pathlib.Path):
        self.worked = collections.defaultdict(dict)
        self.how = collections.defaultdict(list)
        self.turned = collections.defaultdict(list)
        with open(file, newline="", encoding="utf-8") as rows:
            for row in csv.DictReader(rows, delimiter="\t", quoting=csv.QUOTE_NONE):
                key = row["move"], row["thing"], row["setting"]
                self.worked[key][int(row["draw"])] = int(row["worked"])
                if row["how"]:
                    self.how[key].append((row["how"], int(row["draw"])))
                self.turned[key].append(abs(float(row["turned"])))
        every_thing = list(dict.fromkeys((move, thing) for move, thing, _ in self.worked))
        self.left_out = [one for one in every_thing if not self.worked[*one, NOTHING][0]]
        self.things = collections.defaultdict(list)
        for move, thing in every_thing:
            if (move, thing) not in self.left_out:
                self.things[move].append(thing)
        self.tried = collections.Counter(move for move, _ in every_thing)
        self.settings = list(dict.fromkeys(setting for _, _, setting in self.worked if setting != NOTHING))

    def table(self, move: str, things: list[str], setting: str) -> np.ndarray:
        return np.array([[worked for _, worked in sorted(self.worked[move, thing, setting].items())] for thing in things], float)


def resampled_means(table: np.ndarray) -> np.ndarray:
    random = np.random.default_rng(1)
    things, draws = table.shape
    means = []
    for _ in range(RESAMPLED):
        some_things = random.integers(things, size=things) if things > FEW_THINGS else np.arange(things)
        means.append(table[some_things][:, random.integers(draws, size=draws)].mean())
    return np.array(means)


def range_of_share(table: np.ndarray) -> tuple[float, float]:
    if len(table) > 1:
        low, high = np.percentile(resampled_means(table), [2.5, 97.5])
        if low < high:
            return low, high
    n, share, z = table.shape[1], table.mean(), 1.96
    middle, half = share + z * z / (2 * n), z * np.sqrt(share * (1 - share) / n + z * z / (4 * n * n))
    return max(0, (middle - half) / (1 + z * z / n)), min(1, (middle + half) / (1 + z * z / n))


def percent(share: float) -> str:
    return f"{100 * share:.0f} %"


def with_range(table: np.ndarray) -> str:
    low, high = range_of_share(table)
    return f"{percent(table.mean())} [{100 * low:.0f}, {100 * high:.0f}]"


def costs_most(rows: Rows, move: str, things: list[str], is_guess: dict[str, bool]) -> str:
    wrong = rows.table(move, things, EVERYTHING)
    names = [setting for setting in rows.settings if setting.startswith(ALL_BUT)]
    gains = {name: rows.table(move, things, name) - wrong for name in names}
    held_for_all_at_once = 5 / len(names) / 2
    lows = {name: np.percentile(resampled_means(gains[name]), held_for_all_at_once) for name in names}
    best = max(names, key=lambda name: (gains[name].mean(), lows[name]))
    low = lows[best]
    if low <= 0:
        return "none clear"

    def is_as_good(name: str) -> bool:
        return lows[name] > 0 and np.percentile(resampled_means(gains[best] - gains[name]), held_for_all_at_once) <= 0

    as_good = sorted(filter(is_as_good, names), key=lambda name: -gains[name].mean())
    errors = [(name.removeprefix(ALL_BUT), 100 * gains[name].mean()) for name in as_good]
    return " or ".join(f"{error} ({gain:+.0f} points when right{', a guess' if is_guess[error] else ''})" for error, gain in errors)


def most_common(hows: list) -> str:
    return collections.Counter(how for how, _ in hows).most_common(1)[0][0] if hows else ""


def table_of(rows: Rows, is_guess: dict[str, bool]) -> str:
    lines = [
        "| Move | Thing | Nothing wrong | Everything wrong | Costs most | Fails mostly because | Width and jaw's zero wrong too | The thing's own force and stand wrong too |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for move, things in rows.things.items():
        together = [(f"all {len(things)} together", things)] if len(things) > 1 else []
        for name, some in together + [(thing, [thing]) for thing in things]:
            hows = [how for thing in some for how in rows.how[move, thing, EVERYTHING]]
            lines.append("| " + " | ".join([
                move, name, f"{len(some)} of {rows.tried[move] if some is things else 1}", with_range(rows.table(move, some, EVERYTHING)),
                costs_most(rows, move, some, is_guess), most_common(hows),
                with_range(rows.table(move, some, WITH_WIDTH_AND_JAW)), with_range(rows.table(move, some, WITH_OWN)),
            ]) + " |")
    return "\n".join(lines)


def film_failures(program: pathlib.Path, rows: Rows, zeros: str, seed: int) -> list[str]:
    folder = BUILD / f"films-{zeros}"
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir()
    made = []
    for move, things in rows.things.items():
        if rows.table(move, things, EVERYTHING).mean() >= FAILS_OFTEN_BELOW:
            continue
        failures = [(how, thing, draw) for thing in things for how, draw in rows.how[move, thing, EVERYTHING]]
        how = most_common([(how, 0) for how, _, _ in failures])
        thing, draw = next((thing, draw) for why, thing, draw in failures if why == how)
        in_program = "take" if move == "take and put back" else move
        file = folder / f"{move.replace(' ', '-')}.txt"
        subprocess.run(
            [program, "film", MOVES, file, "--move", in_program, "--thing", thing, "--setting", EVERYTHING,
             "--draw", str(draw), "--seed", str(seed), "--zeros", zeros], check=True, stdout=subprocess.DEVNULL,
        )
        made.append(f"- `{file.relative_to(HERE).as_posix()}`: {move}, {thing}, draw {draw}: {how}")
    return made


def report_of(program: pathlib.Path, zeros: str, arguments) -> str:
    file = BUILD / f"rows-{zeros}.tsv"
    subprocess.run(
        [program, "measure", MOVES, file, "--seed", str(arguments.seed), "--draws", str(arguments.draws), "--zeros", zeros],
        check=True,
    )
    rows = Rows(file)
    errors = list(csv.reader(answer_of(program, "errors", "--zeros", zeros).splitlines(), delimiter="\t"))
    is_guess = {name: guess == "guess" for name, _, _, guess in errors}
    lines = [f"## Joint zeros: {'as they are today' if zeros == 'today' else 'after feature 1'}", ""]
    if rows.left_out:
        lines += ["Does not work when nothing is wrong, so its other numbers would mean nothing and are in no row below:", ""]
        lines += [f"- {move}, {thing}: {most_common(rows.how[move, thing, NOTHING])}" for move, thing in rows.left_out] + [""]
    lines += [table_of(rows, is_guess), ""]
    pushes = [move for move in rows.things if move.startswith("push")]
    lines += [f"- {move}: turned by {rows.turned[move, thing, NOTHING][0]:.0f} degrees when nothing is wrong, by "
              f"{np.median(rows.turned[move, thing, EVERYTHING]):.0f} (median) when everything is" for move in pushes for thing in rows.things[move]]
    lines += ["", "Most common failure of each move that works less than 3 times in 4, as a recording of the world:", ""]
    lines += film_failures(program, rows, zeros, arguments.seed)
    lines += ["", "| Error | How far off | Rests on | |", "|---|---|---|---|"]
    return "\n".join(lines + [f"| {' | '.join(error)} |" for error in errors] + [""])


def main() -> int:
    parser = argparse.ArgumentParser(description="Plays everyday moves blind in slightly wrong worlds and writes build/report.md.")
    parser.add_argument("--draws", type=int, default=100)
    parser.add_argument("--seed", type=int, default=101)
    parser.add_argument("--tinyxml2", help="the folder with tinyxml2.cpp and tinyxml2.h, if it is not installed")
    arguments = parser.parse_args()

    say("Building")
    program = build(arguments.tinyxml2)
    say("Recording the moves")
    shutil.rmtree(MOVES, ignore_errors=True)
    recorded = answer_of(sys.executable, HERE / "record_moves.py", MOVES)
    say(recorded)
    say("Checking")
    with open(BUILD / "check.txt", "w", encoding="utf-8") as checked:
        holds = subprocess.run([program, "check", MOVES], stdout=checked).returncode == 0
    say(f"{'All checks hold' if holds else 'SOME CHECKS FAILED'}, see {BUILD / 'check.txt'}")

    grab = "simulator/src/app/grab.cpp"
    lines = [
        "# Everyday moves in slightly wrong worlds", "",
        f"- {datetime.date.today()}, commit {answer_of('git', 'log', '-1', '--format=%h %s')}"
        f"{', with changes that are not committed' if answer_of('git', 'status', '--porcelain') else ''}",
        f"- Grab as of {answer_of('git', 'log', '-1', '--format=%h %s', '--', str(HERE.parent / grab))}",
        f"- Seed {arguments.seed}, {arguments.draws} draws for each move and thing. [a, b] is the 95 % range",
        "- \"Costs most\" is the one error that, made right, helps most, if that holds for all errors looked at together. After \"or\" stand those not clearly less",
        f"- {recorded}",
        f"- {'All checks hold' if holds else '**Some checks FAILED: do not trust these numbers before you know why**'} (check.txt)", "",
    ]
    for zeros in zeros_to_run():
        say(f"Measuring with the zeros {zeros}")
        lines.append(report_of(program, zeros, arguments))
    report = BUILD / "report.md"
    report.write_text("\n".join(lines), encoding="utf-8")
    say(f"Written: {report}")
    return 0 if holds else 1


if __name__ == "__main__":
    sys.exit(main())
