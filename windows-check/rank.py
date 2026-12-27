"""Counts what went wrong in the heaps of `heaps --run` and lists the worst. python rank.py heaps.tsv ..."""
import csv
import sys

for path in sys.argv[1:]:
    rows = [{k: (v if k.endswith("_a") or k.endswith("_b") or k.endswith("_of") else float(v)) for k, v in r.items()} for r in csv.DictReader(open(path), delimiter="\t")]
    print(f"{path}: {len(rows)} heaps, {sum(r['things'] for r in rows):.0f} things")
    kinds = {
        "NaN or through the floor": (lambda r: r["broken"] > 0, "broken"),
        "in each other at the end, over the allowed depth": (lambda r: r["end_share"] > 1, "end_share"),
        "in each other at the end, over 3 times the allowed depth": (lambda r: r["end_share"] > 3, "end_share"),
        "over 10 mm in each other while moving": (lambda r: r["moving_mm"] > 10, "moving_mm"),
        "gained over 1 % of the starting energy": (lambda r: r["gained_share"] > 0.01, "gained_share"),
        "a thing gained a hop of over a tenth of its size": (lambda r: r["hop_sizes"] > 0.1, "hop_sizes"),
        "not at rest after 60 s, fastest is a ball or cylinder": (lambda r: r["rested_at"] < 0 and r["awake_of"] in ("ball", "cylinder"), "awake_speed"),
        "not at rest after 60 s, fastest is a box, cup or bin": (lambda r: r["rested_at"] < 0 and r["awake_of"] not in ("ball", "cylinder"), "awake_speed"),
    }
    for name, (bad, by) in kinds.items():
        worst = sorted(filter(bad, rows), key=lambda r: -r[by])
        inside = sum(1 for r in worst if r["thinnest_mm"] >= 5 and r["mass_ratio"] <= 10)
        print(f"  {len(worst):6d} ({100 * len(worst) / len(rows):.2f} %), {inside} of them all 5 mm or thicker and weights within 10: {name}")
        print("         worst seeds:", ", ".join(f"{r['seed']:.0f} ({r[by]:.3g})" for r in worst[:10]))
