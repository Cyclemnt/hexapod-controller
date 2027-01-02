#!/usr/bin/env python3
"""Fit and check the proprioceptive contact / obstacle detector from rosbags.

    pip install mcap-ros2-support numpy matplotlib
    python3 contact_model.py <folder> [<folder>...] [--plot residuals.png] [--timeline timeline.png]

Each <folder> contains bag folders named rosbag2_...__<name>.

The model is fitted on the bags whose folder name contains "void" (feet in the air).
Cycle period and duty factor are read from the folder name (cycle_2s, duty_0dot5...),
they are only used to cut the recordings into swings for the report.
"""
import glob
import os
import re
import sys

import numpy as np
from mcap_ros2.reader import read_ros2_messages

NAMES = [f'leg_{i}_{j}_joint' for i in range(6) for j in ('coxa', 'femur', 'tibia')]
SIGN = np.tile([-1.0, 1.0, -1.0], 6)          # URDF -> kinematic convention
FRICTION_W = 0.15                             # rad/s
# Keep in sync with contact_model in locomotion_controller.yaml.
FEMUR_THR, COXA_THR, FEMUR_FREE = 0.15, 0.24, 0.12   # Nm
DEBOUNCE = 3                                  # consecutive samples


def load(folder):
    js, cmd = [], []
    for m in read_ros2_messages(glob.glob(folder + '/*.mcap')[0]):
        r = m.ros_msg
        if m.channel.topic == '/joint_states':
            ix = [list(r.name).index(n) for n in NAMES]
            t = r.header.stamp.sec + r.header.stamp.nanosec * 1e-9
            js.append((t, np.array(r.position)[ix], np.array(r.effort)[ix]))
        elif m.channel.topic.endswith('commands'):
            cmd.append((m.publish_time_ns * 1e-9, np.array(r.data)))   # not log_time
    js.sort(key=lambda x: x[0])
    cmd.sort(key=lambda x: x[0])
    t, q, e = (np.array(x) for x in zip(*js))
    tc, c = (np.array(x) for x in zip(*cmd))
    return dict(t=t, q=q * SIGN, e=e * SIGN, tc=tc, c=c * SIGN)


def shift(a, s):
    return a[np.minimum(np.arange(len(a)) + s, len(a) - 1)]


def features(d):
    """For the effort at sample T: velocities at T+1, T+2, T+3 (causal with 3 samples delay)."""
    v = np.zeros_like(d['q'])
    v[1:] = np.diff(d['q'], axis=0) / np.diff(d['t'])[:, None]
    return np.stack([np.ones_like(v), shift(v, 1), shift(v, 2), shift(v, 3),
                     np.tanh(shift(v, 2) / FRICTION_W)], -1)


def usable(d):
    mask = np.ones(len(d['t']), bool)
    mask[:50], mask[-10:] = False, False
    for i in np.where(np.diff(d['t']) > 0.05)[0]:
        mask[max(0, i - 5):i + 50] = False
    return mask


def fit(data):
    """(18, 5) weights: the four slopes are shared per joint type, the offset a0 is per servo."""
    w = np.zeros((18, 5))
    for j in range(3):
        rows, targets = [], []
        for d in data:
            mask = usable(d)
            x, y = features(d)[mask], d['e'][mask]
            for leg in range(6):
                onehot = np.zeros((len(x), 6))
                onehot[:, leg] = 1
                rows.append(np.hstack([onehot, x[:, 3 * leg + j, 1:]]))
                targets.append(y[:, 3 * leg + j])
        sol = np.linalg.lstsq(np.vstack(rows), np.concatenate(targets), rcond=None)[0]
        for leg in range(6):
            w[3 * leg + j] = np.r_[sol[leg], sol[6:]]
    return w


def residual(d, w):
    x = features(d)
    return d['e'] - np.stack([x[:, k] @ w[k] for k in range(18)], 1)


def foot(q):
    """(n,18) kinematic angles -> (n,6,3) foot position in the leg frame."""
    a, b, c = (q.reshape(-1, 6, 3)[..., k] for k in range(3))
    r = .045 + .09 * np.cos(b) + .0195 * np.cos(b + c) + .118405 * np.sin(b + c)
    z = .09 * np.sin(b) + .0195 * np.sin(b + c) - .118405 * np.cos(b + c)
    return np.stack([r * np.cos(a), r * np.sin(a), z], -1)


def swings(d, name):
    """(leg, liftoff, touchdown) from the commanded foot height."""
    cyc = float((re.search(r'cycle_(\d+)s', name) or [0, 4])[1])
    duty_text = re.search(r'duty_(\ddot\d+)', name)
    duty = float(duty_text[1].replace('dot', '.')) if duty_text else 0.60
    duty = {0.67: 2 / 3, 0.83: 5 / 6}.get(duty, duty)
    period = (1 - duty) * cyc
    n, half = int(round(period / 0.02)), int(cyc / 0.02) // 2
    heights, out = foot(d['c'])[..., 2], []
    for leg in range(6):
        z = heights[:, leg]
        base = [np.percentile(z[max(0, i - half):i + half], 15) for i in range(0, len(z), 10)]
        h = z - np.interp(np.arange(len(z)), np.arange(0, len(z), 10), base)
        top = np.percentile(h, 93)
        i = 0
        while top >= 0.006 and i < len(z):
            j = i
            while j < len(z) and h[j] > 0.35 * top:
                j += 1
            if 0.3 * n < j - i < n and h[i:j].max() > 0.7 * top:
                apex = i + int(h[i:j].argmax())
                start = d['tc'][apex] - period / 2
                if (d['tc'][0] + 0.4 < start and start + period < d['tc'][-1] - 0.6
                        and np.all(np.diff(d['tc'][max(0, apex - n):apex + n]) < 0.1)):
                    out.append((leg, start, start + period))
            i = j + 1
    return out


def first(x, thr):
    run = 0
    for i, v in enumerate(x):
        run = run + 1 if v > thr else 0
        if run >= DEBOUNCE:
            return i
    return None


def evaluate(d, r, name):
    cmd = np.stack([np.interp(d['t'] - 0.09, d['tc'], d['c'][:, k]) for k in range(18)], 1)
    z = foot(cmd)[..., 2]
    total = down = high = blocked = 0
    for leg, a, b in swings(d, name):
        i0, i1 = np.searchsorted(d['t'], [a + 0.09, b + 0.09])
        n = i1 - i0
        if i1 > len(d['t']) - 30 or n < 10:
            continue
        total += 1
        s = i0 + int(0.5 * n)
        p = first(r[s:min(i1 + int(0.6 * n), len(z)), 3 * leg + 1], FEMUR_THR)
        if p is not None:
            down += 1
            high += (z[s + p, leg] - np.percentile(z[max(0, i0 - 20):i1 + 20, leg], 10)) > 0.010
        x, y = i0 + int(0.1 * n), i0 + int(0.7 * n)
        coxa = np.where(r[x:y, 3 * leg + 1] < FEMUR_FREE, np.abs(r[x:y, 3 * leg]), 0)
        blocked += first(coxa, COXA_THR) is not None
    return total, down, high, blocked


def option(name):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else None


def main():
    data = {}
    for root in sys.argv[1:]:
        if root.startswith('--'):
            break
        for f in sorted(glob.glob(root + '/rosbag2_*')):
            if os.path.isdir(f) and '__' in os.path.basename(f) and glob.glob(f + '/*.mcap'):
                data[os.path.basename(f).split('__', 1)[1]] = load(f)
    air = [d for n, d in data.items() if 'void' in n]
    if not air:
        sys.exit('Need at least one bag with "void" in its name (feet in the air).')
    w = fit(air)
    print('# paste into locomotion_controller.yaml, under contact_model:')
    for j, name in enumerate(('coxa', 'femur')):
        print(f'      {name}_offsets: {np.round(w[j::3, 0], 4).tolist()}')
        print(f'      {name}_slopes: {np.round(w[j, 1:], 4).tolist()}')
    print(f'\n{"recording":55s} swings  touchdown  >10mm  blocked')
    res = {n: residual(d, w) for n, d in data.items()}
    for n, d in data.items():
        total, down, high, blocked = evaluate(d, res[n], n)
        print(f'{n[:55]:55s} {total:6d} {down:10d} {high:6d} {blocked:8d}')
    if option('--plot'):
        plot(data, res, option('--plot'))
    if option('--timeline'):
        timeline(data, res, option('--timeline'))


def timeline(data, res, path):
    """One row per recording: both residuals over time, one colour per leg."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    names = [n for n in data if re.search('phone|hand', n)] or list(data)[:4]
    fig, ax = plt.subplots(len(names), 2, figsize=(18, 2.6 * len(names)), squeeze=False)
    for row, n in enumerate(names):
        t = data[n]['t'] - data[n]['t'][0]
        for col, (j, label, thr) in enumerate(((1, 'femur', FEMUR_THR), (0, '|coxa|, femur free', COXA_THR))):
            for leg in range(6):
                y = res[n][:, 3 * leg + j]
                if j == 0:   # masked by the femur condition: not shown
                    y = np.where(res[n][:, 3 * leg + 1] < FEMUR_FREE, np.abs(y), np.nan)
                ax[row, col].plot(t, y, lw=.6, label=f'leg {leg}')
            ax[row, col].axhline(thr, color='k', ls='--', lw=.8)
            ax[row, col].set_title(f'{n[:60]} : {label}', fontsize=9)
    ax[0, 0].legend(ncol=6, fontsize=7)
    plt.tight_layout()
    plt.savefig(path, dpi=80)


def plot(data, res, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    groups = (('in the air', lambda n: 'void' in n), ('on the floor', lambda n: not re.search('void|phone|hand', n)),
              ('phone under feet', lambda n: 'phone' in n), ('hand in front', lambda n: 'hand' in n))
    fig, ax = plt.subplots(2, 4, figsize=(17, 7), sharex=True, sharey=True)
    grid = np.linspace(0, 1.6, 100)
    for col, (title, keep) in enumerate(groups):
        for n, d in data.items():
            if not keep(n):
                continue
            for leg, a, b in swings(d, n):
                t = a + 0.09 + grid * (b - a)
                for row, j in ((0, 1), (1, 0)):
                    y = np.interp(t, d['t'], res[n][:, 3 * leg + j])
                    ax[row, col].plot(grid, y if j else np.abs(y), lw=.4, alpha=.12, color='steelblue')
        for row, (label, thr) in enumerate((('femur residual', FEMUR_THR), ('|coxa residual|', COXA_THR))):
            ax[row, col].axhline(thr, color='k', ls='--')
            ax[row, col].set_title(f'{label}: {title}')
            ax[row, col].set_ylim(-0.3, 0.9)
        ax[1, col].set_xlabel('swing phase (1 = planned touchdown)')
    ax[0, 0].set_ylabel('Nm')
    ax[1, 0].set_ylabel('Nm')
    plt.tight_layout()
    plt.savefig(path, dpi=90)


if __name__ == '__main__':
    main()
