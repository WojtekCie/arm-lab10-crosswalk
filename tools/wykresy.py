"""Wykresy do raportu.

  python3 tools/wykresy.py kolizje <katalog wyników> <wyjście.svg>
  python3 tools/wykresy.py droga <wyjście.svg> <podpis=przejazd.pkl[@sekundy]> [...]
"""

import json
import os
import pickle
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

INK, MUTED, GRID = '#191919', '#666666', '#e4e4e4'
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
plt.rcParams.update({'font.family': ['Liberation Sans', 'DejaVu Sans'], 'font.size': 9, 'text.color': INK,
                     'axes.labelcolor': MUTED, 'xtick.color': MUTED, 'ytick.color': INK,
                     'axes.edgecolor': GRID, 'svg.fonttype': 'path'})

MODES = [('', 'pełne rozwiązanie', BLUE), ('look_', 'sprawdź i jedź', AQUA), ('naive_', 'zielone, więc jedź', ORANGE)]
SCENARIOS = [('default', 'default'), ('hard', 'hard'), ('runner', 'runner_test')]


def rows(folder, name):
    path = os.path.join(folder, f'{name}_przejazdy.jsonl')
    return [json.loads(line) for line in open(path)] if os.path.exists(path) else []


def collisions(folder, out):
    fig, ax = plt.subplots(figsize=(6.8, 2.7))
    h = 0.24
    for i, (key, label) in enumerate(SCENARIOS):
        for j, (prefix, name, color) in enumerate(MODES):
            r = [x for part in ('', '_b', '_c') for x in rows(folder, prefix + key + part)]
            if not r:
                continue
            hit = sum(x['auto'] > 0 for x in r)
            y = i + (j - 1) * (h + 0.03)
            ax.barh(y, 100 * hit / len(r), h, color=color, label=name if i == 0 else None, zorder=3)
            ax.text(100 * hit / len(r) + 0.8, y, f'{hit} z {len(r)}', va='center', color=INK, fontsize=8.5)
    ax.set_yticks(range(len(SCENARIOS)), [s[1] for s in SCENARIOS])
    ax.invert_yaxis()
    ax.set_xlabel('przejazdy ze zderzeniem z autem [%]')
    ax.xaxis.grid(True, color=GRID, lw=0.8)
    ax.set_xlim(0, max(10, ax.get_xlim()[1] * 1.12))
    ax.tick_params(length=0)
    for s in ('top', 'right', 'bottom'):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, ncol=3, loc='lower left', bbox_to_anchor=(-0.02, 1.0), handlelength=1, fontsize=8.5)
    fig.tight_layout()
    fig.savefig(out)


def load(path):
    frames = []
    with open(path, 'rb') as f:
        while True:
            try:
                fr = pickle.load(f)
            except EOFError:
                return frames
            if 'status' in fr and 'cars' in fr:
                frames.append(fr)


def space_time(out, clips):
    """Położenie robota w poprzek jezdni w czasie; szare pola: pas zajęty przez jadące auto."""
    fig, axes = plt.subplots(1, len(clips), figsize=(6.8, 2.9), sharey=True, squeeze=False)
    for ax, clip in zip(axes[0], clips):
        title, path = clip.split('=', 1)
        path, _, limit = path.partition('@')                # przejazd.pkl@12: tylko 12 s od wjazdu
        fr = load(path)
        enter = next(f['t'] for f in fr if f['status'].startswith('PRZEJAZD'))
        fr = [f for f in fr if enter - 2 <= f['t'] <= enter + float(limit or 1e9)]
        t = np.array([f['t'] for f in fr]) - enter
        y = np.array([f['pose'][1] for f in fr])
        last = np.argmax(y > 4.1) if (y > 4.1).any() else len(y) - 1
        for lane, (lo, hi) in enumerate(((-3.5, 0.0), (0.0, 3.5))):
            d = (1, -1)[lane]
            busy = np.array([any(c[1] == lane and c[6] >= 2 and c[4] > 0.5
                                 and c[2] > d * f['pose'][0] - 0.32 and c[2] - max(4.0, c[2] - c[3]) < d * f['pose'][0] + 0.32
                                 for c in f['cars']) for f in fr])
            edges = np.flatnonzero(np.diff(np.r_[0, busy.astype(int), 0]))
            for a, b in zip(edges[::2], edges[1::2]):
                if a <= last:
                    ax.axvspan(t[a], t[min(b, len(t) - 1)], (lo + 4.5) / 9, (hi + 4.5) / 9, color='#b9bec6', lw=0, zorder=1)
                    ax.text(t[a] - 0.12, (lo + hi) / 2, 'auto', rotation=90, ha='right', va='center', fontsize=8, color=MUTED)
        ax.axhspan(-4.5, -3.5, color='#f3f4f6', zorder=0)
        ax.axhspan(3.5, 4.5, color='#f3f4f6', zorder=0)
        ax.axhline(0, color=MUTED, lw=1.2, ls=(0, (6, 4)), zorder=2)
        ax.plot(t[:last + 1], y[:last + 1], color=BLUE, lw=2, solid_capstyle='round', zorder=3)
        ax.set_ylim(-4.5, 4.5)
        ax.set_xlim(t[0], t[last] + 0.3)
        ax.set_title(title, fontsize=9.5, loc='left', color=INK, fontweight='bold')
        ax.set_xlabel('czas od decyzji o wjeździe [s]')
        ax.set_yticks([-4, -1.75, 0, 1.75, 4], ['chodnik', 'pas 1', 'azyl', 'pas 2', 'chodnik'])
        ax.tick_params(length=0)
        for s in ax.spines.values():
            s.set_visible(False)
    fig.tight_layout(w_pad=1.5)
    fig.savefig(out)


if __name__ == '__main__':
    if sys.argv[1] == 'kolizje':
        collisions(sys.argv[2], sys.argv[3])
    else:
        space_time(sys.argv[2], sys.argv[3:])
