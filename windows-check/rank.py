import argparse
import csv

WORD_ENDINGS = ("_a", "_b", "_of")
ROLLING_KINDS = ("ball", "cylinder")
FAULTS = {
    "NaN or through the floor": (lambda r: r["broken"] > 0, "broken"),
    "in each other at the end, over the allowed depth": (lambda r: r["end_share"] > 1, "end_share"),
    "in each other at the end, over 3 times the allowed depth": (lambda r: r["end_share"] > 3, "end_share"),
    "over 10 mm in each other while moving": (lambda r: r["moving_mm"] > 10, "moving_mm"),
    "gained over 1 % of the starting energy": (lambda r: r["gained_share"] > 0.01, "gained_share"),
    "a thing gained a hop of over a tenth of its size": (lambda r: r["hop_sizes"] > 0.1, "hop_sizes"),
    "not at rest after 60 s, fastest is a ball or cylinder": (
        lambda r: r["rested_at"] < 0 and r["awake_of"] in ROLLING_KINDS, "awake_speed"),
    "not at rest after 60 s, fastest is a box, cup or bin": (
        lambda r: r["rested_at"] < 0 and r["awake_of"] not in ROLLING_KINDS, "awake_speed"),
}


def read(path):
    with open(path) as file:
        return [{k: v if k.endswith(WORD_ENDINGS) else float(v) for k, v in row.items()} for row in csv.DictReader(file, delimiter="\t")]


def print_worst(path):
    rows = read(path)
    print(f"{path}: {len(rows)} heaps, {sum(r['things'] for r in rows):.0f} things")
    for name, (has_fault, measure) in FAULTS.items():
        worst = sorted(filter(has_fault, rows), key=lambda r: -r[measure])
        ordinary = sum(1 for r in worst if r["thinnest_mm"] >= 5 and r["mass_ratio"] <= 10)
        print(f"  {len(worst):6d} ({100 * len(worst) / len(rows):.2f} %), {ordinary} of them all 5 mm or thicker and weights within 10: {name}")
        print("         worst seeds:", ", ".join(f"{r['seed']:.0f} ({r[measure]:.3g})" for r in worst[:10]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Counts what went wrong in the heaps of `heaps --run` and lists the worst.")
    parser.add_argument("files", nargs="+", help="what `heaps --run` printed")
    for path in parser.parse_args().files:
        print_worst(path)
