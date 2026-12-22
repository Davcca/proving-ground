"""Summarize relative time from each physics intervention to its first USB block.

Uses only CSV exported by pedal-check. No dependencies or device access.
"""
from pathlib import Path
from statistics import median
import csv
import math
import sys


def report(path):
    scenarios = {}
    with path.open(newline="") as src:
        for row in csv.DictReader(src):
            key = tuple(int(row[n]) for n in ("run", "right", "tick", "cue"))
            stream = scenarios.setdefault(key, {})
            mode = int(row["heartbeat"])
            assert mode not in stream
            stream[mode] = row
    assert scenarios and all(stream.keys() == {0, 1} for stream in scenarios.values())
    print(f"\n{path}   {len(scenarios)} pairs\n")
    print("| Pedal | Update | Sent | Median to post | Median to USB | p95 to USB | Worst |")
    print("|---|---|---:|---:|---:|---:|---:|")
    for title, side in (("LT", 0), ("RT", 1), ("Both", None)):
        selected = [s for k, s in scenarios.items() if side is None or k[1] == side]
        for mode, interval in enumerate(("Draw", "4 ms")):
            posted = [float(s[mode]["tick_to_post_ms"]) for s in selected]
            written = sorted(float(s[mode]["tick_to_write_ms"]) for s in selected if s[mode]["tick_to_write_ms"])
            assert min(posted) >= 0 and written[0] >= 0
            print(f"| {title} | {interval} | {len(written)}/{len(posted)} | {median(posted):.2f} | "
                  f"{median(written):.2f} | {written[math.ceil(.95 * len(written))-1]:.2f} | {written[-1]:.2f} |")
    times = [[a[i]["tick_to_write_ms"] for i in (0, 1)] for a in scenarios.values()]
    complete = [(float(a), float(b)) for a, b in times if a and b]
    print(f"\nEarlier first write in {sum(b < a for a, b in complete)} of {len(complete)} complete pairs.")


if __name__ == "__main__":
    for name in sys.argv[1:] or ["reports/pedal-timing.csv", "reports/pedal-offsets.csv"]:
        report(Path(name))
