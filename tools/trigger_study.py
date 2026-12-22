"""Reproduce the startup and actuator timing studies from the desk data."""
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np


DATA = Path(__file__).resolve().parents[1] / "reports"


def grip_start():
    traces = defaultdict(list)
    with (DATA / "grip-start.csv").open() as stream:
        for row in csv.DictReader(stream):
            key = (row["batch"], row["trial"], row["side"], row["start"],
                   float(row["write_after_cue_ms"]), float(row["third_after_first_ms"]))
            traces[key].append((float(row["t_ms"]), float(row["a_milli_g"])))
    grouped = defaultdict(list)
    for (batch, _, side, mode, wait, third), rows in traces.items():
        t, mag = np.array(rows).T
        assert np.min(np.diff(t)) > 0
        baseline = np.median(mag[t < 0])
        use = (t >= 20) & (t <= 134)
        weight = np.maximum(0., mag[use]**2 - baseline**2) * np.minimum(7., np.gradient(t[use]))
        t05, t50, t95 = np.interp([.05, .50, .95], np.cumsum(weight) / np.sum(weight), t[use])
        for group in ("all", batch, side):
            grouped[group, mode].append((third, t05, t50, t95, wait + t05, wait + t50, t95 - t05))
    print("Grip medians in ms. Columns give the third packet, 5%, 50%, 95%, "
          "5% and 50% from the synthetic cue, then duration.")
    for group in ("1", "2", "L", "R", "all"):
        for mode in ("nominal", "quick"):
            a = np.array(grouped[group, mode])
            print(f"{group:>3} {mode:7} {len(a):2}", np.round(np.median(a, axis=0), 2))
    fast = np.array(grouped["all", "quick"])
    slow = np.array(grouped["all", "nominal"])
    assert len(fast) == len(slow) == 14
    assert fast[:, 1].max() < slow[:, 1].min()


def early_motion():
    groups = defaultdict(list)
    with (DATA / "trigger-travel.csv").open() as stream:
        for row in csv.DictReader(stream):
            n, early = int(row["n"]), int(row["primed"])
            for i in (n, -1):
                groups[i, early].append(float(row["event_ms"]))
    print("Time in ms between detecting a cue and submitting the first grip packet")
    for n in (0, 1, 2, 4, 8, -1):
        for early in (0, 1):
            values = groups[n, early]
            print(n if n >= 0 else "all", "early" if early else "cold", len(values),
                  "median and p95", np.round(np.percentile(values, [50, 95]), 2))
            assert len(values) == (40 if n == -1 else 8)


def accent_timing():
    """Compare separately measured envelopes. No inference about felt force."""
    traces = defaultdict(list)
    with (DATA / "pad-motion.csv").open() as stream:
        for r in csv.DictReader(stream):
            traces[r["actuator"], r["side"], r["trial"]].append((float(r["t_ms"]), float(r["a_milli_g"])))
    with (DATA / "grip-start.csv").open() as stream:
        for r in csv.DictReader(stream):
            if r["start"] == "quick":
                traces["opening", r["side"], r["batch"], r["trial"]].append((float(r["t_ms"]), float(r["a_milli_g"])))
    with (DATA / "trigger-grip.csv").open() as stream:
        for r in csv.DictReader(stream):
            traces[r["profile"], r["grip"], r["gain"], r["trial"]].append((float(r["t_ms"]), float(r["a_mg"])))
    print("Isolated taps. Median time of peak acceleration (ms), baseline and response RMS (milli-g)")
    for kind, count in (("pad", 10), ("grip", 8), ("opening", 14), ("Classic", 12), ("Crisp", 12)):
        values = []
        for key, sample in traces.items():
            if key[0] != kind:
                continue
            t, a = np.array(sample).T
            assert np.min(np.diff(t)) > 0
            # Use the same search interval and baseline for every trial.
            pick = (10 < t) & (t < 112)
            peak = t[pick][np.argmax(a[pick])]
            values.append([peak] + [np.sqrt(np.mean(a[(lo <= t) & (t < hi)]**2))
                                    for lo, hi in ((-100, -15), (36, 70))])
        assert len(values) == count
        print(kind, len(values), *np.round(np.median(values, axis=0), 2))
    # Average the observed excess energy. A common Gaussian window
    # handles uneven sampling and avoids treating jitter as a peak.
    grid = np.arange(0., 135., .5)
    for width in (2., 4., 6., 8.):
        samples = defaultdict(list)
        for key, rows in traces.items():
            t, a = np.array(rows).T
            baseline = np.mean(a[(t > -124) & (t < -15)]**2)
            kernel = np.exp(-.5*((grid[:, None]-t[None, :])/width)**2)
            kernel *= np.minimum(7., np.gradient(t))
            samples[key[0]].append((kernel @ (a**2/baseline-1.))/kernel.sum(axis=1))
        mean = {k: np.maximum(0., np.mean(v, axis=0)) for k, v in samples.items()}
        for target in ("opening", "grip", "Classic", "Crisp"):
            def overlap(delay):
                p = np.interp(grid-delay, grid, mean["pad"], left=0., right=0.)
                g = mean[target]
                return (p @ g)/(np.linalg.norm(p)*np.linalg.norm(g))
            delay = max(np.arange(-10., 25., .5), key=overlap)
            print(f"{target}    sigma {width:.0f} ms    greatest overlap at {delay:.1f} ms"
                  f"    predicted overlap for 1.75 / 9.5 ms   {overlap(1.75):.3f} / {overlap(9.5):.3f}")


if __name__ == "__main__":
    grip_start()
    early_motion()
    accent_timing()
