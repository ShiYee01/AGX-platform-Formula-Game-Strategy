"""Draw the report figures from report/data/results.json and repo analysis files."""
import json
import re
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.dates as mdates  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Patch, Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'report/figures'
OUT.mkdir(parents=True, exist_ok=True)
D = json.loads((ROOT / 'report/data/results.json').read_text())
V5, V6, WIN, GREY = '#a6a6a6', '#1f3b63', 'white', '#666666'
plt.rcParams.update({'font.family': 'Liberation Serif', 'font.size': 9.5, 'axes.edgecolor': 'black',
                     'axes.linewidth': .7, 'xtick.color': 'black', 'ytick.color': 'black',
                     'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': False,
                     'legend.frameon': False, 'hatch.linewidth': .6})


def save(fig, name):
    fig.savefig(OUT / name, dpi=220, bbox_inches='tight')
    plt.close(fig)


def pipeline():
    fig, ax = plt.subplots(figsize=(7.0, 2.5))
    ax.axis('off')
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 3.2)
    top = ['Observation', 'Speed profile', 'Traffic', 'Steering', 'Throttle / brake']
    sub = ['state, preview,\nweather, rivals', 'map + braking\npropagation', 'follow, pass,\ngive way',
           'feed-forward\n+ feedback', 'force model,\nERS mode']
    for i, (a, b) in enumerate(zip(top, sub)):
        x = .1 + i * 2
        ax.add_patch(Rectangle((x, 1.95), 1.75, 1.05, fc='white', ec='black', lw=.8))
        ax.text(x + .875, 2.7, a, ha='center', va='center', fontsize=9.5, fontweight='bold')
        ax.text(x + .875, 2.25, b, ha='center', va='center', fontsize=8)
        if i < 4:
            ax.annotate('', xy=(x + 2.0, 2.47), xytext=(x + 1.85, 2.47),
                        arrowprops=dict(arrowstyle='->', color='black', lw=.8))
    low = [('Grip estimate', 'wetness, wear,\ngrip trust'), ('Safety guards', 'off-line, spin,\nlow fuel'),
           ('Tyre rules', 'two dry compounds,\nwet waiver')]
    for i, (a, b) in enumerate(low):
        x = 1.15 + i * 2.95
        ax.add_patch(Rectangle((x, .15), 2.0, 1.0, fc='#f2f2f2', ec='black', lw=.8, ls='--'))
        ax.text(x + 1.0, .83, a, ha='center', va='center', fontsize=9.5, fontweight='bold')
        ax.text(x + 1.0, .42, b, ha='center', va='center', fontsize=8)
    ax.plot([.1, 9.85], [1.55, 1.55], color=GREY, lw=.6, ls=':')
    ax.text(9.85, 1.6, 'used by every stage', ha='right', va='bottom', fontsize=7.5, color=GREY, style='italic')
    save(fig, 'fig1_pipeline.png')


def rank_trend():
    s = [x for x in D['series'] if x['version'] != 'after']
    t = [datetime.fromisoformat(x['t'][:19]) for x in s]
    r = np.array([x['rank'] for x in s], float)
    w = 12
    roll = np.convolve(r, np.ones(w) / w, mode='valid')
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 2.7), gridspec_kw=dict(width_ratios=[2.3, 1]))
    a1.scatter(t, r, s=4, color='#9a9a9a', lw=0)
    a1.plot(t[w - 1:], roll, color='black', lw=1.1)
    starts = {}
    for i, x in enumerate(s):
        starts.setdefault(x['version'], i)
    a1.axvline(t[starts['V6']], color='black', lw=.6, ls='--')
    a1.text(t[starts['V6']], .35, 'V1–V5 ', fontsize=7.5, va='bottom', ha='right')
    a1.text(t[starts['V6']], .35, ' V6', fontsize=7.5, va='bottom', ha='left')
    a1.set_ylim(10.5, .3)
    a1.set_yticks([1, 2, 4, 6, 8, 10])
    a1.set_ylabel('Finishing position')
    a1.set_xticks([datetime(2026, 11, d) for d in (15, 22, 29)] + [datetime(2026, 12, d) for d in (6, 13)])
    a1.xaxis.set_major_formatter(mdates.DateFormatter('%d %b'))
    pv = D['per_version']
    vs = [v for v in ('V1', 'V2', 'V3-V5', 'V6') if v in pv]
    means = [pv[v]['mean_rank'] for v in vs]
    a2.bar(range(len(vs)), means, color=['#d0d0d0', '#d0d0d0', '#d0d0d0', V6], edgecolor='black', lw=.6, width=.6)
    for i, m in enumerate(means):
        a2.text(i, m + .08, f'{m:.2f}', ha='center', va='bottom', fontsize=8)
    a2.set_xticks(range(len(vs)), vs)
    a2.set_ylim(0, 7.2)
    a2.set_ylabel('Mean finishing position')
    fig.tight_layout(w_pad=2.5)
    save(fig, 'fig2_rank_trend.png')


def tele(kind):
    return [m for m in D['telemetry'][kind] if m['me']['best'] and m['win']['best']]


def lap_gap():
    fig, ax = plt.subplots(figsize=(6.4, 2.6))
    tracks = ['parkland', 'highland', 'crossover']
    rng = np.random.default_rng(1)
    for i, tr in enumerate(tracks):
        for j, (kind, col) in enumerate((('v5', V5), ('v6', V6))):
            vals = [100 * (m['me']['best'] / m['win']['best'] - 1) for m in tele(kind) if m['track'] == tr]
            x = i * 3 + j
            ax.boxplot([vals], positions=[x], widths=.55, patch_artist=True, showfliers=False,
                       boxprops=dict(fc='white', ec='black', lw=.7), medianprops=dict(color='black', lw=1.2),
                       whiskerprops=dict(color='black', lw=.7), capprops=dict(color='black', lw=.7))
            ax.scatter(x + rng.uniform(-.13, .13, len(vals)), vals, s=11, color=col, zorder=3, lw=0)
    ax.set_xticks([.5, 3.5, 6.5], [t.capitalize() for t in tracks])
    ax.set_ylabel('Slower than winner (%)')
    ax.legend(handles=[plt.Line2D([], [], marker='o', ls='', color=V5, label='V5'),
                       plt.Line2D([], [], marker='o', ls='', color=V6, label='V6')], loc='upper right')
    ax.set_ylim(-3, 85)
    save(fig, 'fig3_lap_gap.png')


def capability():
    keys = [('vmax', 'Top speed (km/h)', 1), ('glat99', 'Cornering, p99 (g)', 1),
            ('brake1', 'Braking, p1 (g)', -1), ('fullthr', 'Full throttle (% of time)', 100)]
    fig, axs = plt.subplots(1, 4, figsize=(7.2, 2.1))
    for ax, (k, label, scale) in zip(axs, keys):
        vals = [np.median([m['me'][k] * scale for m in tele('v5')]),
                np.median([m['me'][k] * scale for m in tele('v6')]),
                np.median([m['win'][k] * scale for m in tele('v5') + tele('v6')])]
        bars = ax.bar(range(3), vals, color=[V5, V6, WIN], edgecolor='black', lw=.6, width=.62)
        bars[2].set_hatch('////')
        for i, v in enumerate(vals):
            txt = f'{v:.0f}' if k in ('vmax', 'fullthr') else f'{v:.2f}'
            ax.text(i, v, txt, ha='center', va='bottom', fontsize=7.5)
        ax.set_xticks(range(3), ['V5', 'V6', 'Winner'], fontsize=8)
        ax.set_title(label, fontsize=8.5)
        ax.tick_params(axis='y', labelsize=7.5)
        ax.set_ylim(0, max(vals) * 1.15)
    fig.tight_layout(w_pad=1.2)
    save(fig, 'fig4_capability.png')


def model_laps():
    rows = []
    for line in (ROOT / 'analysis/v6-validation/model-laps.txt').read_text().splitlines():
        m = re.match(r'(\S+)\s+(\w+)\s+wet ([\d.]+) lat ([\d.]+).*?lap ([\d.]+)', line)
        if m and m.group(4) == '24.5':
            rows.append(('V5' if 'v5' in m.group(1) else 'V6', m.group(2), float(m.group(3)), float(m.group(5))))
    fig, ax = plt.subplots(figsize=(6.8, 2.4))
    labels = []
    for i, (tr, wet) in enumerate([(t, w) for t in ('parkland', 'highland', 'crossover') for w in (0.0, 0.5, 1.0)]):
        v5 = next(r[3] for r in rows if r[0] == 'V5' and r[1] == tr and r[2] == wet)
        v6 = next(r[3] for r in rows if r[0] == 'V6' and r[1] == tr and r[2] == wet)
        ax.bar(i - .19, v5, .38, color=V5, edgecolor='black', lw=.5)
        ax.bar(i + .19, v6, .38, color=V6, edgecolor='black', lw=.5)
        labels.append(f'{tr.capitalize()}\nwet {wet:.1f}')
    ax.set_xticks(range(len(labels)), labels, fontsize=7.5)
    ax.set_ylabel('Lap time (s)')
    ax.legend(handles=[Patch(fc=V5, ec='black', lw=.5, label='V5'), Patch(fc=V6, ec='black', lw=.5, label='V6')],
              ncol=2, loc='upper left')
    ax.set_ylim(0, 270)
    save(fig, 'fig5_model_laps.png')


if __name__ == '__main__':
    pipeline()
    rank_trend()
    lap_gap()
    capability()
    model_laps()
    print('figures written to', OUT)
