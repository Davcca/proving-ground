"""Compare paired Puck recordings offline. No controller access is needed."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np


REPORTS = Path(__file__).resolve().parents[1] / "reports"


def stroke(rows):
    t, mag = np.array(rows).T
    assert np.all(t[1:] > t[:-1])
    power = np.maximum(0., mag**2 - np.median(mag[t < 0]**2))
    weight = np.minimum(np.gradient(t), 7.)
    keep = (t >= 28) & (t < 128)
    when = t[keep]
    energy = weight[keep] * power[keep]
    start, stop = np.interp([.05, .95], np.cumsum(energy) / energy.sum(), when)
    tail = (t >= 69) & (t < 120)
    rms = np.sqrt(np.average(power[tail], weights=weight[tail]))
    return stop - start, mag[keep].max(), rms, 100 * energy[when >= 69].sum() / energy.sum()


def summarize(name, builds, expected):
    rows, lag = defaultdict(list), {}
    with open(REPORTS / name) as f:
        for record in csv.DictReader(f):
            key = tuple(record[k] for k in ('batch', 'setting', 'cue', 'side', 'pair', 'build'))
            rows[key].append((float(record['t_ms']), float(record['case_mg'])))
            lag[key] = float(record['accent_ms'])
    keys = sorted({key[:-1] for key in rows})
    assert len(keys) == expected and len(rows) == 2 * len(keys)
    pairs = np.array([[stroke(rows[k+(b,)]) for b in builds] for k in keys])
    print("Medians for", " / ".join(builds), "on each row")
    print("Level    Cue       N  width ms   peak milli-g   tail milli-g    tail %    shorter")
    for setting in ('default', 'high', 'all'):
        cues = sorted({k[2] for k in keys}) if setting != 'all' else []
        for cue in [*cues, 'all']:
            selected = [(s == setting or setting == 'all') and (c == cue or cue == 'all')
                        for _, s, c, _, _ in keys]
            a = pairs[selected]
            values = np.median(a, axis=0).T
            print(f"{setting:8} {cue:8} {len(a):3}"," ".join("%5.1f/%5.1f" % tuple(v) for v in values),
                  "  ", sum(a[:, 1, 0] < a[:, 0, 0]))
    for build in builds:
        print(build, "median accent delay in ms", round(np.median([lag[k+(build,)] for k in keys]), 2))


def turns():
    """Compare motion on the same recorded maneuver, including late arrivals."""
    groups = defaultdict(dict)
    with open(REPORTS / 'turn-in.csv') as f:
        for r in csv.DictReader(f):
            key = tuple(r[k] for k in ('effects', 'batch', 'surface', 'turn'))
            assert r['build'] not in groups[key]
            groups[key][r['build']] = r
    # Keep both original results in the CSV, including divergent checksum pairs.
    for key, runs in groups.items():
        a, b = runs['1.30'], runs['1.31']
        assert all(a[k] == b[k] for k in ('peak_ms', 'stick_per_s'))
        if a['final_state'] != b['final_state']:
            print("Excluded for mismatched final checksum", *key, a['final_state'], b['final_state'])
        if max(float(x['baseline_peak_mg']) for x in (a, b)) >= 40.:
            print("Excluded for motion above 40 mg before steering", *key)
    print("Positive lead means that case motion reached the criterion before the outside tire peaked.")
    print("Effects  Surface   Pairs   Criterion  Median lead, ms     Before peak     Earlier")
    for effects in ('tires', 'drive'):
        for surface in ('dry', 'wet', 'ice', 'all'):
            selected = []
            for (mode, _, road, _), runs in groups.items():
                if mode != effects or (surface != 'all' and surface != road):
                    continue
                a, b = runs['1.30'], runs['1.31']
                if a['final_state'] != b['final_state']:
                    continue
                if max(float(x['baseline_peak_mg']) for x in (a, b)) >= 40.:
                    continue
                selected.append((a, b))
            if not selected:
                continue
            for cut in (25, 40):
                leads = np.array([[float(r[f'lead{cut}_ms']) for r in pair] for pair in selected])
                assert leads.min() > -1000, "missing crossing"
                med = np.median(leads, axis=0)
                early = np.sum(leads > 0., axis=0)
                print(f"{effects:8} {surface:8} {len(leads):5}   {cut:4} mg    "
                      f"{med[0]:6.1f} / {med[1]:6.1f}       {early[0]:3} / {early[1]:3}"
                      f"          {sum(leads[:, 1] > leads[:, 0]):3}")
    pairs = [list(g.values()) for g in groups.values()]
    print("Matching traces", sum(a['state_trace'] == b['state_trace'] for a, b in pairs), "of", len(pairs))


def contrast(samples, width_ms):
    """Energy in short moving windows across a sustained loss of grip."""
    data = np.array(samples)
    t = data[:, 0]
    gaps = np.diff(t)
    assert np.all((gaps > 0) & (gaps < 12.5)), "missing or unordered sensor readings"
    grid = np.arange(t[0], t[-1], .25)
    n = round(width_ms * 4)
    def energy(x):
        power = np.interp(grid, t, x * x)
        rms = np.sqrt(np.convolve(power, np.ones(n) / n, 'valid'))
        low, high = np.percentile(rms, [20, 90])
        total = np.sqrt(np.mean(rms * rms))
        return high / low, 100 * np.mean(rms < total / 3), total
    return [*energy(data[:, 1]), *energy(data[:, 2])]


def slides():
    samples = defaultdict(list)
    physics = {}
    drives = defaultdict(set)
    with open(REPORTS / 'slide-motion.csv') as f:
        for row in csv.DictReader(f):
            key = tuple(row[k] for k in ('event', 'levels', 'batch', 'build'))
            trace = (row['drive_inputs'], row['window_trace'], row['final_state'])
            drives[key[:-1]].add(row['state_trace'])
            assert physics.setdefault(key[0], trace) == trace, "mismatched driving inputs or states"
            samples[key].append([float(row[k]) for k in ('time_ms', 'case_mg', 'gyro_dps')])
    keys = sorted({key[:-1] for key in samples})
    print("Matching inputs, window states and final checksums on", len(keys), "pairs.")
    print("Pairs with differences outside the measurement window", [k for k in keys if len(drives[k]) > 1])
    builds = ('1.31', '1.32')
    assert keys and len(samples) == 2 * len(keys)
    for width in (8, 12, 16):
        data = np.array([[contrast(samples[k+(b,)], width) for b in builds] for k in keys])
        gains = np.sum(data[:, 1, :] > data[:, 0, :], axis=0)
        print(f"{width} ms windows, higher p90/p20 in {gains[0]} of {len(keys)} paired runs "
              f"on acceleration and {gains[3]} on rotation")
        if width != 12:
            continue
        print("Each column shows 1.31 / 1.32. Quiet windows measure below 1/3 of the run RMS.")
        print("Level    Event  N   p90/p20     quiet %       mg RMS       gyro ratio   quiet %      deg/s RMS")
        for levels in ('default', 'high'):
            for event in ('ice', 'drift', 'left', 'right'):
                use = [(e == event and l == levels) for e, l, _ in keys]
                values = np.median(data[use], axis=0).T
                print(f"{levels:8} {event:6} {sum(use)}", " ".join("%5.1f/%5.1f" % tuple(v) for v in values))


def drives():
    runs = defaultdict(list)
    with open(REPORTS / 'tire-drive.csv') as f:
        for r in csv.DictReader(f):
            if r['event'] in ('turn', 'slide', 'spin'):
                continue  # Exclude the repeated left turn and both setup exercises.
            runs[r['levels'], r['build'], r['window']].append(float(r['case_mg']))
    columns = ('coast', 'dry', 'ice', 'entry', 'edge', 'slide', 'return', 'tc', 'brake', 'drift')
    print("Motion, milli-g RMS. Turn phases are the mean of mirrored drives.")
    print("Levels    Build", ''.join(f"{name:>8}" for name in columns))
    for levels, version in sorted({k[:2] for k in runs}):
        print(f"{levels:9} {version:5}", ''.join(f"{np.mean(runs[levels, version, k]):8.1f}" for k in columns))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('study', choices=['pedals', 'tires', 'body', 'turns', 'drives', 'slides'],
                        default='pedals', nargs='?', help='Select a hardware comparison')
    study = parser.parse_args().study
    if study == 'turns':
        turns()
    elif study == 'slides':
        slides()
    elif study == 'drives':
        drives()
    elif study == 'body':
        summarize('body-30.csv', ('1.29', '1.30'), 96)
    elif study == 'tires':
        summarize('clicks-29.csv', ('1.28', '1.29'), 176)
    else:
        summarize('clicks-30.csv', ('1.28', '1.30'), 176)
