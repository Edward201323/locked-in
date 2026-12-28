"""How many of 10,000 heaps have each fault, from files of `heaps --look`. python rates.py [--by made_of,moving_start] [--same] NAME=FILE ...

--same counts only the seeds that all files have.
"""
import csv
import sys

FAULTS = {
    "over 5 mm deep for a moment": lambda r: r["moving_mm"] > 5,
    "over 10 % of its size deep": lambda r: r["deep_of_size"] > 0.1,
    "stuck at the end, over 2 x allowed": lambda r: r["end_share"] > 2,
    "sticks through a wall at the end": lambda r: r.get("through_mm", 0) > 2,
    "sticks through a wall for a moment": lambda r: r.get("crossed_mm", 0) > 2,
    "its middle passed a wall": lambda r: r.get("passed", 0) > 0,
    "wobbles for ever": lambda r: r["rested_at"] < 0 and r["awake_of"] not in ("ball", "cylinder"),
    "gained over 1 % energy": lambda r: r["gained_share"] > 0.01,
    "centre below the floor": lambda r: r["broken"] > 0,
}
WORDS = {"end_a", "end_b", "hop_of", "awake_of", "made_of"}


def read(path):
    return {r["seed"]: {k: v if k in WORDS else float(v) for k, v in r.items()} for r in csv.DictReader(open(path), delimiter="\t") if r["step_ms"]}


def main():
    words, by, same = sys.argv[1:], [], False
    if words[0] == "--by":
        by, words = words[1].split(","), words[2:]
    if words[0] == "--same":
        same, words = True, words[1:]
    files = {w.split("=")[0]: read(w.split("=")[1]) for w in words}
    seeds = set.intersection(*(set(f) for f in files.values())) if same else None
    groups = {}
    for name, rows in files.items():
        for seed, r in rows.items():
            if seeds is None or seed in seeds:
                groups.setdefault((name, *(("rest", "moving")[int(r[b])] if b == "moving_start" else r[b] for b in by)), []).append(r)
    print("| Fault, per 10,000 heaps | " + " | ".join(" ".join(g) for g in groups) + " |\n|---|" + "---|" * len(groups))
    print("| (heaps counted) | " + " | ".join(str(len(r)) for r in groups.values()) + " |")
    for fault, bad in FAULTS.items():
        print(f"| {fault} | " + " | ".join(f"{10000 * sum(map(bad, r)) / len(r):.0f}" for r in groups.values()) + " |")
    middle = lambda v, share: sorted(v)[int(share * (len(v) - 1))] if v else 0
    deep = {g: [x["very_deep_ms"] for x in r if x["moving_mm"] > 5] for g, r in groups.items()}
    print("| ms over 5 mm deep: middle, 90 %, most | " + " | ".join(f"{middle(v, .5):.0f}, {middle(v, .9):.0f}, {middle(v, 1):.0f}" for v in deep.values()) + " |")
    poke = {g: [x["through_mm"] for x in r if x.get("through_mm", 0) > 2] for g, r in groups.items()}
    print("| mm that stick out: middle, most | " + " | ".join(f"{middle(v, .5):.0f}, {middle(v, 1):.0f}" for v in poke.values()) + " |")
    print("| ms of stepping, all together | " + " | ".join(f"{sum(x['step_ms'] for x in r):.0f}" for r in groups.values()) + " |")


main()
