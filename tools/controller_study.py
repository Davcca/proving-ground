"""Plot measured accelerometer traces. Offline only. No controller access."""
from pathlib import Path
import csv
from collections import defaultdict

import numpy as np

HERE = Path(__file__).resolve().parent.parent / 'reports'
LABELS = {'takeup': 'Initial pull', 'stop': 'Full pull', 'dump': 'ABS release',
          'reapply': 'ABS return', 'reduce': 'Torque cut', 'limit': 'Traction pulse'}
BEFORE, AFTER = '1.14', '1.15'


def read():
    samples = defaultdict(list)
    with (HERE / 'grip-motion.csv').open() as source:
        for row in csv.DictReader(source):
            samples[row['trial'], row['side'], row['version']].append(
                (float(row['t_ms']), float(row['a_milli_g'])))
    return {key: np.array(rows).T for key, rows in samples.items()}


def response(time, magnitude):
    assert (np.diff(time) > 0).all()
    baseline = np.median(magnitude[time < 0])
    mask = (time >= 33) & (time < 153)
    t, y = time[mask], magnitude[mask]
    power = np.maximum(0., y ** 2 - baseline ** 2)
    weight = power * np.minimum(np.gradient(t), 7.)
    cumulative = np.cumsum(weight) / np.sum(weight)
    lo, hi = np.interp([.05, .95], cumulative, t)
    late = np.sum(weight[t >= 79]) / np.sum(weight)
    return hi - lo, late * 100., y.max(), lo


def survey(samples):
    pairs = [(key, hand) for key in LABELS for hand in 'LR']
    scores = np.array([[response(*samples[cue, hand, variant]) for variant in (BEFORE, AFTER)]
                       for cue, hand in pairs])
    print('Each column gives the medians for the original and revised grip pulses')
    for title, pair in zip(['Central duration ms', 'Late fraction %', 'Peak milli-g', '5% crossing ms'],
                           np.median(scores, axis=0).T):
        print(f'{title:20} {pair[0]:4.1f} {pair[1]:4.1f}')
    assert (scores[:, 0, 0] > scores[:, 1, 0]).all()
    assert (scores[:, 0, 1] > scores[:, 1, 1]).sum() == 11
    for hand, onset in [('L', [0, 11, 22, 39]), ('R', [0, 11, 21, 30, 41])]:
        time, y = samples['series', hand, '1.16']
        peaks, gaps = [], []
        for i in onset:
            t = time - i * 7.75
            peaks.append(y[(t >= 43) & (t < 76)].max())
            if i:
                gaps.append(np.sqrt(np.mean(y[(t >= 31) & (t < 43)] ** 2)))
        fraction = gaps / np.minimum(peaks[:-1], peaks[1:])
        print(hand, 'Pre-response RMS / smaller adjacent peak', fraction.round(3))
    return pairs, scores


def plot(samples, pairs, scores):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ink, faint, grid = '#192c36', '#49616a', '#dae3e6'
    old, new, brake = '#925325', '#007067', '#235985'
    plt.rcParams.update({'font.size': 10, 'axes.titleweight': 'bold', 'text.color': ink,
                         'axes.labelcolor': faint, 'ytick.color': faint, 'xtick.color': faint,
                         'axes.grid': False, 'axes.axisbelow': True})
    fig = plt.figure(figsize=(12.4, 7.3), facecolor='white')
    fig.text(.045, .932, 'How quickly the grips settle', fontsize=20, weight='bold')
    fig.text(.045, .886, 'Steam Controller on a desk  /  Onboard motion sensor  /  Grip actuators only',
             color=faint, fontsize=11)
    a = fig.add_axes([.171, .18, .275, .579])
    a.set_title('Middle 90% of vibration energy', pad=19, loc='center', fontsize=12)
    a.set_xlim(20, 70)
    a.set_xticks(np.arange(20, 71, 10))
    a.set_ylim(12, -1.55)
    a.set_xlabel('Duration (ms)', labelpad=9)
    y = np.arange(len(pairs))
    a.set_yticks(y, [f"{LABELS[k]}   {side}" for k, side in pairs])
    for i in range(1, len(pairs) - 1, 2):
        a.axhline(i + .5, color=grid, lw=.65)
    a.hlines(y, scores[:, 1, 0], scores[:, 0, 0], color='#93a6aa', lw=2)
    for i, (color, marker, name) in enumerate([(old, 'o', 'Original'), (new, 'D', 'Revised')]):
        a.scatter(scores[:, i, 0], y, color=color, s=35, marker=marker, label=name, zorder=3)
    a.legend(frameon=False, loc='upper center', bbox_to_anchor=(.50, 1.035),
             ncol=2, handletextpad=.1, columnspacing=1.5)
    a.grid(axis='x', color=grid, lw=.75)
    b = fig.add_axes([.551, .559, .403, .201])
    b.set_title('Right grip during a full trigger pull', loc='left', pad=16, fontsize=12)
    b.set_xlim(24, 152)
    b.set_xticks([30, 50, 70, 90, 110, 130, 150])
    b.set_ylim(0, 68)
    b.set_yticks([0, 20, 40, 60])
    b.set_ylabel('Acceleration (mg)')
    b.set_xlabel('Time from first USB write (ms)')
    b.axvspan(79, 152, color='#f0f4f4', zorder=-3)
    b.text(149, 56, 'Tail after 79 ms', color=faint, ha='right')
    for version, color, marker in [(BEFORE, old, 'o'), (AFTER, new, 'D')]:
        t, signal = samples['stop', 'R', version]
        b.plot(t, signal, color=color, lw=1.65, marker=marker, markersize=3)
    c = fig.add_axes([.551, .176, .403, .20])
    c.set_title('Repeated cues at the revised spacing', loc='left', pad=13, fontsize=12)
    c.set_xlim(0, 420)
    c.set_xticks([0, 100, 200, 300, 400])
    c.set_ylim(0, 88)
    c.set_yticks([0, 20, 40, 60])
    c.set_ylabel('Acceleration (mg)')
    c.set_xlabel('Time from first USB write (ms)')
    for side, color, label in [('L', brake, 'Left · ABS'), ('R', new, 'Right · traction')]:
        t, signal = samples['series', side, '1.16']
        c.plot(t, signal, color=color, lw=1.65, label=label, ls='-' if side == 'L' else '--')
    c.legend(frameon=False, loc='upper center', bbox_to_anchor=(.5, 1.085), ncol=2)
    for ax in (a, b, c):
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.tick_params(length=0, pad=5, labelsize=9.5)
        if ax != a:
            ax.grid(axis='y', color=grid, lw=.75)
    fig.text(.045, .046, '12 paired low-gain trials. Repeated cues were measured separately. '
             'Acceleration in milli-g. Hand-held response can differ.', color=faint, fontsize=10)
    fig.savefig(HERE / 'grips.png', dpi=150)


if __name__ == '__main__':
    data = read()
    plot(data, *survey(data))
