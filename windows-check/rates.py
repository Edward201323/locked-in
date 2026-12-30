import argparse
import csv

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
WORD_COLUMNS = {"end_a", "end_b", "hop_of", "awake_of", "made_of"}


def read(path):
    with open(path) as file:
        rows = [row for row in csv.DictReader(file, delimiter="\t") if row["step_ms"]]
    return {row["seed"]: {k: v if k in WORD_COLUMNS else float(v) for k, v in row.items()} for row in rows}


def group_name(file_name, row, columns):
    return (file_name, *(("rest", "moving")[int(row[c])] if c == "moving_start" else row[c] for c in columns))


def quantile(values, share):
    return sorted(values)[int(share * (len(values) - 1))] if values else 0


def print_row(title, cells):
    print(f"| {title} | " + " | ".join(cells) + " |")


def main():
    parser = argparse.ArgumentParser(description="How many of 10,000 heaps have each fault, from files of `heaps --look`.")
    parser.add_argument("--by", default="", metavar="COLUMNS", help="one column of the table for each value of these, such as made_of,moving_start")
    parser.add_argument("--same", action="store_true", help="count only the seeds that all files have")
    parser.add_argument("files", nargs="+", metavar="NAME=FILE")
    options = parser.parse_args()
    columns = options.by.split(",") if options.by else []
    files = {name: read(path) for name, path in (each.split("=")[:2] for each in options.files)}
    common_seeds = set.intersection(*(set(rows) for rows in files.values())) if options.same else set()
    groups = {}
    for name, rows in files.items():
        for seed, row in rows.items():
            if not options.same or seed in common_seeds:
                groups.setdefault(group_name(name, row, columns), []).append(row)

    print_row("Fault, per 10,000 heaps", (" ".join(name) for name in groups))
    print("|---|" + "---|" * len(groups))
    print_row("(heaps counted)", (str(len(rows)) for rows in groups.values()))
    for fault, has_fault in FAULTS.items():
        print_row(fault, (f"{10000 * sum(map(has_fault, rows)) / len(rows):.0f}" for rows in groups.values()))
    deep_ms = [[r["very_deep_ms"] for r in rows if r["moving_mm"] > 5] for rows in groups.values()]
    print_row("ms over 5 mm deep: middle, 90 %, most", (", ".join(f"{quantile(ms, share):.0f}" for share in (0.5, 0.9, 1)) for ms in deep_ms))
    through_mm = [[r["through_mm"] for r in rows if r.get("through_mm", 0) > 2] for rows in groups.values()]
    print_row("mm that stick out: middle, most", (", ".join(f"{quantile(mm, share):.0f}" for share in (0.5, 1)) for mm in through_mm))
    print_row("ms of stepping, all together", (f"{sum(r['step_ms'] for r in rows):.0f}" for rows in groups.values()))


if __name__ == "__main__":
    main()
