"""Takes things out of a heap as long as its fault stays, so that what is left shows the cause.

    python shrink.py heaps.exe HEAP.txt deep|energy|restless|broken|stuck OUT.txt
"""
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

heaps, source, fault, out = sys.argv[1:5]
lines = open(source).read().splitlines()
note, things = [l for l in lines if l.startswith("#")], [l for l in lines if l and not l.startswith("#")]


def has_fault(kept):
    handle, path = tempfile.mkstemp(suffix=".txt")
    os.write(handle, "\n".join(note + kept + [""]).encode())
    os.close(handle)
    try:
        if fault in ("restless", "broken", "stuck"):
            row = subprocess.run([heaps, "--replay", path, "0", "90" if fault == "restless" else "8"], capture_output=True, text=True).stdout.splitlines()[-1].split("\t")
            if fault == "broken":
                return row[25] == "1"
            if fault == "stuck":
                return float(row[18]) > 2  # Still in each other at the end, by more than twice what is allowed.
            return float(row[21]) < 0 and float(row[23]) < 0.1  # Awake, and not because something still rolls.
        said = subprocess.run([heaps, "--detail", path, "1.5"], capture_output=True, text=True).stdout
        if fault == "deep":
            return float(re.search(r", ([\d.]+) mm at", said).group(1)) > 10
        return float(re.search(r"rose by ([\d.e+-]+) J in", said).group(1)) > float(os.environ.get("JOULES", "0.02"))
    finally:
        os.unlink(path)


assert has_fault(things), "the fault is not there to begin with"
size = max(1, len(things) // 2)
while size >= 1:
    start, found = 0, False
    while start < len(things):
        tries = [(s, things[:s] + things[s + size:]) for s in range(start, len(things), size)][:4]
        with ThreadPoolExecutor(4) as pool:
            hit = next((t for t, bad in zip(tries, pool.map(lambda t: has_fault(t[1]), tries)) if bad), None)
        if hit:
            things, start, found = hit[1], hit[0], True
        else:
            start += size * len(tries)
    if size == 1 and not found:
        break
    size = max(1, size // 2) if size > 1 else 1
open(out, "w", newline="\n").write("\n".join(note + ["# shrunk, fault: " + fault] + things + [""]))
print(source, fault, "->", len(things), "things:", ", ".join(" ".join(t.split()[:2]) for t in things))
