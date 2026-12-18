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
from matplotlib.patches import FancyBboxPatch  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'report/figures'
OUT.mkdir(parents=True, exist_ok=True)
D = json.loads((ROOT / 'report/data/results.json').read_text())
INK, MUTED, GRID = '#1f2a2e', '#6b7478', '#e3e6e8'
C = {'V1': '#9aa5ab', 'V2': '#7fa1b8', 'V3-V5': '#d08c4a', 'V6': '#2f6f6a', 'win': '#b54a3c'}
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.edgecolor': MUTED,
                     'axes.labelcolor': INK, 'xtick.color': MUTED, 'ytick.color': MUTED,
                     'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
                     'grid.color': GRID, 'grid.linewidth': .6, 'axes.axisbelow': True})


def save(fig, name):
    fig.savefig(OUT / name, dpi=200, bbox_inches='tight')
    plt.close(fig)


def pipeline():
    fig, ax = plt.subplots(figsize=(7.2, 2.6))
    ax.axis('off')
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 3.45)
    boxes = [
        (0.1, 1.9, 'Observation\n(self, preview,\nweather, rivals)', '#eef1f2'),
        (2.1, 1.9, 'Map match +\nspeed profile\n(curvature, braking)', '#e2efed'),
        (4.1, 1.9, 'Traffic plan\n(follow, pass,\nyield to lappers)', '#e2efed'),
        (6.1, 1.9, 'Steering\n(feed-forward +\nfeedback)', '#e2efed'),
        (8.1, 1.9, 'Pedals + ERS\n(force model,\nfull throttle)', '#e2efed'),
        (2.1, 0.25, 'Grip budget\nwetness x wear x\nonline grip trust', '#f6ead9'),
        (5.1, 0.25, 'Safety guards\n(off-line, spin,\nlow fuel, pit lane)', '#f6ead9'),
        (8.1, 0.25, 'Pit / tyre rules\n(dry: two compounds;\nwet: waiver)', '#f6ead9'),
    ]
    for x, y, text, color in boxes:
        ax.add_patch(FancyBboxPatch((x, y), 1.8, 1.05, boxstyle='round,pad=0.03,rounding_size=0.08',
                                    fc=color, ec=MUTED, lw=.8))
        ax.text(x + .9, y + .52, text, ha='center', va='center', fontsize=7.6, color=INK)
    for x0 in (1.9, 3.9, 5.9, 7.9):
        ax.annotate('', xy=(x0 + .2, 2.42), xytext=(x0, 2.42),
                    arrowprops=dict(arrowstyle='->', color=INK, lw=1))
    for x in (3.0, 9.0):
        ax.annotate('', xy=(x, 1.9), xytext=(x, 1.3), arrowprops=dict(arrowstyle='->', color=MUTED, lw=.8))
    ax.annotate('', xy=(5.0, 1.9), xytext=(6.0, 1.3), arrowprops=dict(arrowstyle='->', color=MUTED, lw=.8))
    ax.annotate('', xy=(9.0, 1.9), xytext=(6.9, 1.3), arrowprops=dict(arrowstyle='->', color=MUTED, lw=.8))
    ax.text(9.9, 3.4, 'output: 7-field action at 30 Hz', ha='right', va='top', fontsize=7.5, color=MUTED)
    save(fig, 'fig1_pipeline.png')


def rank_trend():
    s = [x for x in D['series'] if x['version'] != 'after']
    t = [datetime.fromisoformat(x['t'][:19]) for x in s]
    r = np.array([x['rank'] for x in s], float)
    w = 12
    roll = np.convolve(r, np.ones(w) / w, mode='valid')
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.4, 2.8), gridspec_kw=dict(width_ratios=[2.2, 1]))
    from matplotlib.patches import Patch
    handles = []
    for v in ('V1', 'V2', 'V3-V5', 'V6'):
        idx = [i for i, x in enumerate(s) if x['version'] == v]
        if idx:
            a1.axvspan(t[idx[0]], t[idx[-1]], color=C[v], alpha=.16, lw=0)
            handles.append(Patch(color=C[v], alpha=.45, label=v))
    a1.scatter(t, r, s=5, color=MUTED, alpha=.35, lw=0)
    a1.plot(t[w - 1:], roll, color=INK, lw=1.4)
    handles.append(plt.Line2D([], [], color=INK, lw=1.4, label=f'{w}-race average'))
    a1.set_ylim(10.4, .6)
    a1.set_yticks([1, 2, 4, 6, 8, 10])
    a1.set_ylabel('Finishing position (1 = win)')
    a1.set_xticks([datetime(2026, 11, d) for d in (15, 22, 29)] + [datetime(2026, 12, d) for d in (6, 13)])
    a1.xaxis.set_major_formatter(mdates.DateFormatter('%d %b'))
    a1.legend(handles=handles, loc='lower center', fontsize=6.5, frameon=False, ncol=5,
              bbox_to_anchor=(.5, -.32), handlelength=1.2, columnspacing=1)
    a1.set_title('Finishing position per race (dots)', fontsize=9, color=INK, loc='left')
    pv = D['per_version']
    vs = [v for v in ('V1', 'V2', 'V3-V5', 'V6') if v in pv]
    means = [pv[v]['mean_rank'] for v in vs]
    a2.bar(vs, means, color=[C[v] for v in vs], width=.6)
    for i, v in enumerate(vs):
        a2.text(i, means[i] + .05, f"{means[i]:.2f}\nn={pv[v]['matches']}", ha='center', va='bottom',
                fontsize=7, color=INK)
    a2.set_ylim(0, 7.6)
    a2.set_ylabel('Mean finishing position\n(lower is better)')
    a2.set_title('Mean per version', fontsize=9, color=INK, loc='left')
    a2.grid(axis='x', visible=False)
    fig.tight_layout()
    save(fig, 'fig2_rank_trend.png')


def tele(kind):
    return [m for m in D['telemetry'][kind] if m['me']['best'] and m['win']['best']]


def lap_gap():
    fig, ax = plt.subplots(figsize=(7.2, 2.6))
    tracks = ['parkland', 'highland', 'crossover']
    for i, tr in enumerate(tracks):
        for j, (kind, col) in enumerate((('v5', C['V3-V5']), ('v6', C['V6']))):
            vals = [100 * (m['me']['best'] / m['win']['best'] - 1) for m in tele(kind) if m['track'] == tr]
            x = i * 3 + j
            if vals:
                ax.boxplot([vals], positions=[x], widths=.6, patch_artist=True, showfliers=False,
                           boxprops=dict(fc=col, alpha=.35, ec=col), medianprops=dict(color=col, lw=1.6),
                           whiskerprops=dict(color=col), capprops=dict(color=col))
                ax.scatter(np.full(len(vals), x) + np.random.default_rng(1).uniform(-.15, .15, len(vals)),
                           vals, s=10, color=col, zorder=3, lw=0)
                ax.text(x, max(vals) + 3, f'n={len(vals)}', ha='center', fontsize=6.5, color=MUTED)
    ax.set_xticks([.5, 3.5, 6.5], [t.capitalize() for t in tracks])
    ax.set_ylabel('Best race lap slower than\nthe race winner (%)')
    ax.scatter([], [], color=C['V3-V5'], label='V5 (17-19 Nov)')
    ax.scatter([], [], color=C['V6'], label='V6 (19 Nov - 15 Dec)')
    ax.legend(fontsize=7, frameon=False, loc='upper right')
    ax.set_ylim(0, None)
    ax.grid(axis='x', visible=False)
    save(fig, 'fig3_lap_gap.png')


def capability():
    keys = [('vmax', 'Top speed (km/h)', 1), ('glat99', 'Cornering |g_lat| p99 (g)', 1),
            ('brake1', 'Peak braking, p1 (g)', -1), ('fullthr', 'Full-throttle share (%)', 100)]
    fig, axs = plt.subplots(1, 4, figsize=(7.4, 2.3))
    for ax, (k, label, scale) in zip(axs, keys):
        vals = [np.median([m['me'][k] * scale for m in tele('v5')]),
                np.median([m['me'][k] * scale for m in tele('v6')]),
                np.median([m['win'][k] * scale for m in tele('v5') + tele('v6')])]
        bars = ax.bar(['V5', 'V6', 'Winners'], vals, color=[C['V3-V5'], C['V6'], C['win']], width=.6)
        for b, v in zip(bars, vals):
            txt = f'{v:.0f}%' if k == 'fullthr' else (f'{v:.0f}' if v > 10 else f'{v:.2f}')
            ax.text(b.get_x() + b.get_width() / 2, v, txt, ha='center', va='bottom', fontsize=7)
        ax.set_title(label, fontsize=7.6, color=INK)
        ax.tick_params(labelsize=7)
        ax.grid(axis='x', visible=False)
    fig.tight_layout()
    save(fig, 'fig4_capability.png')


def model_laps():
    rows = []
    for line in (ROOT / 'analysis/v6-validation/model-laps.txt').read_text().splitlines():
        m = re.match(r'(\S+)\s+(\w+)\s+wet ([\d.]+) lat ([\d.]+).*?lap ([\d.]+)', line)
        if m and m.group(4) == '24.5':
            rows.append(('V5' if 'v5' in m.group(1) else 'V6', m.group(2), float(m.group(3)), float(m.group(5))))
    fig, ax = plt.subplots(figsize=(7.2, 2.4))
    labels = []
    for i, (tr, wet) in enumerate([(t, w) for t in ('parkland', 'highland', 'crossover') for w in (0.0, 0.5, 1.0)]):
        v5 = next(r[3] for r in rows if r[0] == 'V5' and r[1] == tr and r[2] == wet)
        v6 = next(r[3] for r in rows if r[0] == 'V6' and r[1] == tr and r[2] == wet)
        ax.bar(i - .18, v5, .36, color=C['V3-V5'])
        ax.bar(i + .18, v6, .36, color=C['V6'])
        ax.text(i + .18, v6 - 4, f'-{100 * (1 - v6 / v5):.0f}%', ha='center', va='top', fontsize=5.4,
                color='white', fontweight='bold')
        labels.append(f'{tr[:4].capitalize()}\nwet {wet:.1f}')
    ax.set_xticks(range(len(labels)), labels, fontsize=7)
    ax.set_ylabel('Model lap time (s)')
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=C['V3-V5'], label='V5'), Patch(color=C['V6'], label='V6 (white: change vs V5)')],
              fontsize=7, frameon=False, ncol=2, loc='upper left')
    ax.grid(axis='x', visible=False)
    save(fig, 'fig5_model_laps.png')


if __name__ == '__main__':
    pipeline()
    rank_trend()
    lap_gap()
    capability()
    model_laps()
    print('figures written to', OUT)
