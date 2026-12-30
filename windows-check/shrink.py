import argparse
import csv
import os
import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROLLING_SPEED = 0.1
TRIES_AT_ONCE = 4


def replay(heaps, path, seconds):
    said = subprocess.run([heaps, "--replay", path, "0", seconds], capture_output=True, text=True).stdout
    return list(csv.DictReader(said.splitlines(), delimiter="\t"))[-1]


def detail(heaps, path, pattern):
    said = subprocess.run([heaps, "--detail", path, "1.5"], capture_output=True, text=True).stdout
    return float(re.search(pattern, said).group(1))


def is_restless(heaps, path):
    row = replay(heaps, path, "90")
    return float(row["rested_at"]) < 0 and float(row["awake_speed"]) < ROLLING_SPEED


FAULTS = {
    "deep": lambda heaps, path: detail(heaps, path, r", ([\d.]+) mm at") > 10,
    "energy": lambda heaps, path: detail(heaps, path, r"rose by ([\d.e+-]+) J in") > float(os.environ.get("JOULES", "0.02")),
    "restless": is_restless,
    "broken": lambda heaps, path: replay(heaps, path, "8")["broken"] == "1",
    "stuck": lambda heaps, path: float(replay(heaps, path, "8")["end_share"]) > 2,
}


def shrink(things, has_fault):
    size = max(1, len(things) // 2)
    while True:
        start, found = 0, False
        while start < len(things):
            tries = [(s, things[:s] + things[s + size:]) for s in range(start, len(things), size)][:TRIES_AT_ONCE]
            with ThreadPoolExecutor(TRIES_AT_ONCE) as pool:
                still_faulty = list(pool.map(has_fault, [kept for _, kept in tries]))
            hit = next((each for each, is_faulty in zip(tries, still_faulty) if is_faulty), None)
            if hit:
                start, things = hit
                found = True
            else:
                start += size * len(tries)
        if size == 1 and not found:
            return things
        size = max(1, size // 2)


def main():
    parser = argparse.ArgumentParser(description="Takes things out of a heap as long as its fault stays, so that what is left shows the cause.")
    parser.add_argument("heaps", help="the built program heaps.exe")
    parser.add_argument("heap", help="a file of `heaps --write`")
    parser.add_argument("fault", choices=FAULTS, help="energy: a step gains over 0.02 J, or as many as the environment's JOULES")
    parser.add_argument("out")
    options = parser.parse_args()
    with open(options.heap) as file:
        lines = file.read().splitlines()
    notes = [line for line in lines if line.startswith("#")]
    things = [line for line in lines if line and not line.startswith("#")]

    def has_fault(kept):
        handle, path = tempfile.mkstemp(suffix=".txt")
        os.write(handle, "\n".join(notes + kept + [""]).encode())
        os.close(handle)
        try:
            return FAULTS[options.fault](options.heaps, path)
        finally:
            os.unlink(path)

    if not has_fault(things):
        parser.error("the fault is not there to begin with")
    things = shrink(things, has_fault)
    with open(options.out, "w", newline="\n") as file:
        file.write("\n".join(notes + ["# shrunk, fault: " + options.fault] + things + [""]))
    print(options.heap, options.fault, "->", len(things), "things:", ", ".join(" ".join(t.split()[:2]) for t in things))


if __name__ == "__main__":
    main()
