"""Collect the numbers used in the racing report from AGX public data.

Writes report/data/results.json. Downloaded replays are cached outside the
repository (--cache). Needs NumPy; uses tools/replay_analysis.py helpers.

  SSL_CERT_FILE=... python report/collect_data.py --me <display name> --cache /path/to/cache
"""
import argparse
import collections
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import replay_analysis as ra  # noqa: E402

# Version boundaries (UTC), from job ids in analysis/*-validation and replay checks.
# V1 = folders 1-12 (last a193bcc7 11-16 12:04), V2 = folders 13-18 (50209c49 11-16 14:00 ..),
# V3 = race 19 (1688e1b3 11-17 12:10), V4 = race 20 (dfee35f5 11-17 14:10), V5 afterwards,
# V6 = first match whose top speed exceeds V5's 216 km/h cap, until the course deadline
# 15 Dec 23:59:59 UTC+8.
DEADLINE = '2026-12-15T16:00:00'


def version_of(t, v6_start):
    if t < '2026-11-16T13:00':
        return 'V1'
    if t < '2026-11-17T11:00':
        return 'V2'
    if t < v6_start:
        return 'V3-V5'
    if t < DEADLINE:
        return 'V6'
    return 'after'


def retry(fn, *args, tries=4):
    for i in range(tries):
        try:
            return fn(*args)
        except Exception as exc:  # HTTP 503 bursts from the replay service
            if i == tries - 1:
                raise
            time.sleep(5 * (i + 1))
            last = exc
    raise last


def vmax_kmh(job, cache, me):
    retry(ra.extract, job, cache)
    hist = ra.load_history(cache)
    m = ra.Match(cache, job, hist, me)
    r = m.car(m.me)
    return float(r[r[:, m.ix['status']] == 1, m.ix['speed_mps']].max() * 3.6)


def match_metrics(m):
    ix = m.ix
    out = {}
    contacts = collections.Counter(s for e in m.events if e['kind'] == 'incident' and e['phase'] == 'race'
                                   for s in e['seats'])
    ret = {e['seats'][0]: e['payload'].get('reason') for e in m.events if e['kind'] in ('retired', 'disqualified')}
    q = {e['seats'][0]: e['payload'] for e in m.events if e['kind'] == 'qualifying_lap'}
    for who, seat in (('me', m.me), ('win', m.winner)):
        r = m.car(seat)
        alive = r[:, ix['status']] == 1
        best = min((t for t, _ in m.laps(seat)), default=None)
        out[who] = dict(
            laps=int(r[:, ix['lap']].max()), best=best,
            vmax=float(r[alive, ix['speed_mps']].max() * 3.6) if alive.any() else None,
            glat99=float(np.percentile(np.abs(r[alive, ix['g_lat']]), 99)) if alive.any() else None,
            brake1=float(np.percentile(r[alive, ix['g_long']], 1)) if alive.any() else None,
            fullthr=float((r[alive, ix['throttle']] > .98).mean()) if alive.any() else None,
            contacts=contacts.get(seat, 0), retired=ret.get(seat),
            q_valid=bool(q.get(seat, {}).get('valid')), rank=m.h['ranks'][seat] + 1)
    return dict(job=m.job, created=m.h['created_at'], track=m.track,
                wet=float(m.wetness()[m.phase == 1].mean()), **out)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--me', required=True)
    p.add_argument('--cache', required=True)
    p.add_argument('--v5-cache', help='folder with the 21 V5-era replays analysed on 19 Nov')
    p.add_argument('--v6-sample', type=int, default=24)
    a = p.parse_args()
    os.makedirs(a.cache, exist_ok=True)

    class Args:
        out = a.cache
        competition = ra.RACING_COMPETITION
    retry(ra.cmd_history, Args)
    hist = sorted(ra.load_history(a.cache).values(), key=lambda m: m['created_at'])
    mine = [m for m in hist if a.me in m['participants'] and m['state'] == 'succeeded']

    # Find the V6 start: first match on 19 Nov whose top speed exceeds 216 km/h.
    v6_start = None
    for m in [m for m in mine if '2026-11-19T08:30' <= m['created_at'] < '2026-11-20']:
        if vmax_kmh(m['id'], a.cache, a.me) > 220:
            v6_start = m['created_at']
            break
    assert v6_start, 'could not locate V6 start'

    periods = collections.defaultdict(list)
    series = []
    for m in mine:
        v = version_of(m['created_at'], v6_start)
        r = m['ranks'][m['participants'].index(a.me)] + 1
        periods[v].append(r)
        series.append(dict(t=m['created_at'], version=v, rank=r, n=len(m['participants'])))
    per_version = {v: dict(matches=len(r), mean_rank=float(np.mean(r)), median_rank=float(np.median(r)),
                           top3_share=float(np.mean([x <= 3 for x in r])),
                           bottom3_share=float(np.mean([x >= 8 for x in r])),
                           first=min(s['t'] for s in series if s['version'] == v),
                           last=max(s['t'] for s in series if s['version'] == v))
                   for v, r in periods.items()}

    # Telemetry: an evenly spread sample of V6 matches, plus the V5-era set.
    v6_jobs = [m['id'] for m in mine if v6_start <= m['created_at'] < DEADLINE]
    step = max(1, len(v6_jobs) // a.v6_sample)
    sample = v6_jobs[::step][:a.v6_sample]
    v6_metrics = []
    hist_map = ra.load_history(a.cache)
    for job in sample:
        try:
            retry(ra.extract, job, a.cache, tries=2)
            v6_metrics.append(match_metrics(ra.Match(a.cache, job, hist_map, a.me)))
            print('V6', job, flush=True)
        except Exception as exc:
            print('skip', job, exc, flush=True)
    v5_metrics = []
    if a.v5_cache:
        v5_hist = {**hist_map}
        for f in sorted(Path(a.v5_cache).glob('*.npz')):
            job = f.stem
            if job in v5_hist and v5_hist[job]['created_at'] < v6_start:
                v5_metrics.append(match_metrics(ra.Match(a.v5_cache, job, v5_hist, a.me)))

    out = dict(generated=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()), v6_start=v6_start,
               deadline_utc=DEADLINE, per_version=per_version, series=series,
               telemetry=dict(v5=v5_metrics, v6=v6_metrics))
    dest = ROOT / 'report/data/results.json'
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(out, indent=1, ensure_ascii=False, default=float))
    print(json.dumps(per_version, indent=1))
    print('V6 start', v6_start, 'telemetry v5', len(v5_metrics), 'v6', len(v6_metrics))


if __name__ == '__main__':
    main()
