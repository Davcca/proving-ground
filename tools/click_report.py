"""Reproduce the pedal and steering, suspension and impact comparisons offline."""
from collections import defaultdict
import csv
from pathlib import Path
import numpy as np


def stroke(rows):
    t, magnitude, ax, az, gx = np.array(rows).T
    assert np.all(t[1:] > t[:-1])
    quiet = np.median(magnitude[t < 0] ** 2)
    power = np.maximum(0, magnitude ** 2 - quiet)
    weights = np.minimum(np.gradient(t), 7.)
    selected = (t >= 33) & (t <= 153)
    when = t[selected]
    energy = power[selected] * weights[selected]
    cdf = np.cumsum(energy) / energy.sum()
    start, end = np.interp([.05, .95], cdf, when)

    def motion(a, b):
        window = (t >= a) & (t < b)
        return np.sqrt(np.average(power[window], weights=weights[window]))

    def cosine(a, b):
        window = (t >= 38) & (t < 102)
        a, b = a[window], b[window]
        return (a @ b) / np.linalg.norm(a) / np.linalg.norm(b)

    return np.array([motion(34, 58), motion(69, 120), end - start,
                     magnitude[selected].max(), 100 * energy[when >= 69].sum() / energy.sum(),
                     cosine(ax, gx), cosine(ax, az)])


def comparison(filename, cue, expected_pairs):
    source = Path(__file__).resolve().parents[1] / "reports" / filename
    traces = defaultdict(list)
    with source.open() as f:
        for x in csv.DictReader(f):
            key = (x["gain"], x[cue], x["grip"], x["profile"])
            traces[key].append([float(x[field]) for field in
                                ("t_ms", "a_mg", "ax_mg", "az_mg", "gx_counts")])
    metrics = {key: stroke(value) for key, value in traces.items()}
    keys = sorted(set(k[:3] for k in metrics))
    assert len(keys) == expected_pairs and len(metrics) == 2 * expected_pairs
    profiles = ("Classic", "Crisp")
    pairs = np.stack([[metrics[k + (p,)] for p in profiles] for k in keys])
    print(filename, " (Classic/Crisp)")
    print("gain    cue  grip   early RMS     late RMS    90% in ms     peak mg     % after 69")
    for key, pair in zip(keys, pairs):
        print("%5s %6s %s   " % key, "  ".join("%5.1f/%5.1f" % tuple(v) for v in pair.T[:5]))
    for gain in sorted(set(k[0] for k in keys)) + ["All"]:
        subset = pairs[[k[0] == gain or gain == "All" for k in keys]]
        print(gain, "median", np.round(np.median(subset[:, :, :5], axis=0), 2))
        print("Crisp lower in", (subset[:, 1, :5] < subset[:, 0, :5]).sum(axis=0), "of", len(subset))
    for j, profile in enumerate(profiles):
        sign = np.array([1 if k[2] == "L" else -1 for k in keys])[:, None]
        print(profile, "expected signs for ax/gx and ax/az", (pairs[:, j, 5:] * sign > 0).sum(axis=0))
    if cue == "cue":
        def count(k, profile):
            return sum(33 <= row[0] <= 153 for row in traces[k + (profile,)])

        counts = np.array([[count(k, p) for p in profiles] for k in keys])
        subset = pairs[counts.min(axis=1) >= 28]
        print("Distinct samples in 33 to 153 ms", counts.tolist())
        print("Sensitivity check for at least 28 per trace", len(subset), "pairs")
        if len(subset):
            print("median", np.round(np.median(subset[:, :, :5], axis=0), 2))
            print("Crisp lower in", (subset[:, 1, :5] < subset[:, 0, :5]).sum(axis=0))



def interrupted():
    base = Path(__file__).resolve().parents[1] / "reports"
    keys = None
    print("Pressing the stop during another stroke. Digital commands")
    for path in ("trigger-before.csv", "trigger-after.csv"):
        with (base / path).open() as f:
            data = list(csv.DictReader(f))
        meta = [(x["side"], x["previous"], x["first_crisp"], x["second_crisp"],
                 x["gain"], x["gap_ms"]) for x in data]
        assert len(set(meta)) == len(meta) == 320 and (keys is None or keys == meta)
        keys = meta
        bad = sum(abs(float(x["sum"])) > .00001 or abs(float(x["first_moment"])) > .0002
                  for x in data)
        minimum = min(float(x["relative_onset"]) for x in data)
        crisp = min(float(x["relative_onset"]) for x in data
                    if x["first_crisp"] == x["second_crisp"] == "1")
        print(path, "out of balance", bad, "minimum onset", minimum, "Crisp", crisp,
              "max signed fraction after compression", max(abs(float(x["wire_bias"])) for x in data))
        assert all(float(x["wrong_grip"]) == 0 for x in data)
    with (base / "rack-fit.csv").open() as f:
        rows = list(csv.DictReader(f))
    print("Rack predictions at reference level 0.122")
    for window in ("early", "late"):
        levels = np.array([[float(r[p + "_" + window]) for p in ("classic", "v25", "v26")]
                           for r in rows])
        print(window, "median", np.round(np.median(levels, axis=0), 2),
              "v26 above v25", sum(levels[:, 2] > levels[:, 1]),
              "v26 below Classic", sum(levels[:, 2] < levels[:, 0]), "of", len(rows))


def traction():
    source = Path(__file__).resolve().parents[1] / "reports" / "traction-motion.csv"
    traces = defaultdict(list)
    with source.open() as f:
        for x in csv.DictReader(f):
            key = (x["study"], x["grip"], x["profile"], int(x["block"]))
            traces[key].append([float(x[field]) for field in
                                ("t_ms", "a_mg", "ax_mg", "az_mg", "gx_counts")])

    def train(rows):
        t, mag, ax, az, gx = np.array(rows).T
        w = (t >= 37) & (t <= 103)

        def rms(a, b):
            return np.sqrt(np.mean(mag[(t >= a) & (t < b)] ** 2))

        return np.array([max(mag[w]), rms(37, 62), rms(69, 105),
                         rms(23, 38), ax[w] @ gx[w], ax[w] @ az[w]])

    print("Combined trains. Peak, early RMS, late RMS, gap/peak, sign counts")
    for side in "LR":
        for variant in ("Classic", "Crisp"):
            a = np.stack([train(traces["train", side, variant, k]) for k in range(1, 5)])
            ratio = a[1:, 3] / np.minimum(a[:-1, 0], a[1:, 0])
            signs = np.sum(a[:, 4:] * (1 if side == "L" else -1) > 0, axis=0)
            print(side, variant, np.round(np.median(a[:, :3], axis=0), 2),
                  np.round(ratio, 3), signs)

    print("RT cut alone. Early RMS, late RMS, 90% span, peak, fraction after 69 ms in %")
    for study, count, variants in [
        ("selection", 4, ["Original", "Soft", "Short"]),
        ("validation", 6, ["Original", "Short"]),
    ]:
        rows = np.array([[stroke(traces[study, "R", name, k])
                          for k in range(1, count + 1)] for name in variants])
        for name, a in zip(variants, rows):
            print(study, name, np.round(np.median(a[:, :5], axis=0), 2),
                  "lower", np.sum(a[:, :5] < rows[0, :, :5], axis=0), "of", count,
                  "signs", (a[:, 5:] < 0).sum(axis=0))
    assert len(traces) == 40



if __name__ == "__main__":
    comparison("trigger-grip.csv", "trial", 12)
    traction()
    comparison("chassis-motion.csv", "cue", 6)
    interrupted()
