#!/usr/bin/env python3
"""HW5 Monte Carlo (extra credit): many simulated runs, and the coverage guarantees
(spec section 11) checked against them.

  python HW5/sim_cover.py [--seeds 30] [--out HW5/figures/montecarlo] [--logs DIR]

Per seed (F7 setup: HW3-sized errors, nav.yaml defaults): true / estimated coverage, time,
safety (true body to tag line, center outside the fence, localization error delta), the
signed lateral error e of the true robot to its lane line, and the true uncovered area
when patching starts. Outputs montecarlo.csv, montecarlo.md and three figures.
"""
import argparse
import csv
import math
import sys
import tempfile
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / 'robot_control'))
sys.path.insert(0, str(ROOT / 'robot_control' / 'test'))
sys.path.insert(0, str(HERE))

import plot_cover as pc  # noqa: E402
from sim_hw5 import load_yaml, run_hw5  # noqa: E402

from robot_control.coverage import geom_from  # noqa: E402
from robot_control.coverage_map import CoverageMap  # noqa: E402

DEFAULT_OUT = HERE / 'figures' / 'montecarlo'
BLUE, ORANGE = '#257de0', '#f47230'
LANE_HEADING_TOL = math.sin(math.radians(20))
END_ZONE = 0.2          # m at each lane end left out of the seam comparison


# ---------- one run ----------

def norm_pdf(z):
    return math.exp(-z * z / 2) / math.sqrt(2 * math.pi)


def norm_cdf(z):
    return 0.5 * (1 + math.erf(z / math.sqrt(2)))


def expected_excess(mean, sd, c):
    """E[max(0, X - c)] for X ~ N(mean, sd^2)."""
    m = mean - c
    if sd <= 0:
        return max(m, 0.0)
    return m * norm_cdf(m / sd) + sd * norm_pdf(m / sd)


def patch_start_step(run):
    p = run['plan']['patches']
    return p[0]['step'] if p else math.inf


def step_rows(run):
    """steps.csv rows with their behavior row and true pose before / after the step."""
    by_step = {int(r['step']): r for r in run['behaviors']}
    return [(r, by_step[int(r['wp'])]) for r in run['steps']]


def is_sweep(beh):
    return beh['behavior'] == 'sweep' or (beh['behavior'] == 'fence'
                                          and beh['note'].startswith('sweep'))


def lane_of(note):
    """Lane index from a sweep note ('pass 5 (#27)', 'end 4 (#24)'), else None."""
    parts = note.split()
    if len(parts) >= 2 and parts[0] in ('start', 'pass', 'end') and parts[1].isdigit():
        return int(parts[1])
    return None


def lateral_errors(run, trail):
    """Signed e (true y - y of the lane being swept) after each lane drive, before patching.

    The lane comes from the Sweep note (a fence-shortened drive keeps the last one), not
    from the nearest lane line: a robot more than s/2 off would be given the wrong lane.
    Returns [(lane k, direction +1 / -1, e)].
    """
    lane_y = {lane[0]: lane[2] for lane in run['plan']['lanes']}
    stop = patch_start_step(run)
    out, k = [], None
    for (st, beh), p in zip(step_rows(run), trail[1:]):
        if int(st['wp']) >= stop:
            break
        if beh['behavior'] == 'sweep':
            k = lane_of(beh['note'])
        if st['kind'] != 'drive' or not is_sweep(beh) or k is None:
            continue
        if abs(math.sin(p.theta)) > LANE_HEADING_TOL:
            continue
        out.append((k, 1 if k % 2 == 0 else -1, p.y - lane_y[k]))
    return out


def true_map_at(run, trail, last_step):
    """True coverage map replayed from the true trail, drives of steps < last_step."""
    world, r = run['world'], run['world'].robot
    m = CoverageMap(world.arena, run['res'])
    m.sweep(tuple(trail[0][:2]), tuple(trail[0][:2]), r.length, r.width, trail[0].theta)
    for (st, _), a, b in zip(step_rows(run), trail, trail[1:]):
        if int(st['wp']) >= last_step:
            break
        if st['kind'] == 'drive':
            m.sweep((a.x, a.y), (b.x, b.y), r.length, r.width, a.theta, True)
    return m


def interior_uncovered(m, geom):
    """Uncovered area (m^2) away from the lane ends (x in [END_ZONE, 3 - END_ZONE])."""
    xs = m.xs
    cols = (xs >= m.arena.x0 + END_ZONE) & (xs <= m.arena.x1 - END_ZONE)
    return float(np.count_nonzero(m.counts[cols, :] == 0)) * m.res ** 2


def localization_errors(run, trail):
    """|estimate - truth| at every look after a step (m)."""
    by_step = {int(r['step']): r for r in run['behaviors']}
    out = []
    for st, p in zip(run['steps'], trail[1:]):
        nxt = by_step.get(int(st['wp']) + 1)
        if nxt is not None:
            out.append(math.hypot(float(nxt['x']) - p.x, float(nxt['y']) - p.y))
    return out


def outside_fence_steps(trail, fence):
    return sum(not (fence.x0 <= p.x <= fence.x1 and fence.y0 <= p.y <= fence.y1)
               for p in trail)


def direction_stats(errors):
    """{+1 / -1: (mean, sd, n)} of the signed lateral errors."""
    out = {}
    for d in (1, -1):
        e = np.array([v for _, k, v in errors if k == d])
        out[d] = (float(e.mean()), float(e.std(ddof=1)), len(e)) if len(e) > 1 else (0, 0, 0)
    return out


def predicted_seam_area(stats, geom, n_lanes, length):
    """Theorem 3: expected uncovered area between lanes and at the two side edges.

    Lane k runs +x when k is even. Gap between k (below) and k+1 (above) opens when
    e_{k+1} - e_k > w - s; the bottom edge when e_0 > o, the top edge when -e_N > o.
    """
    s = (geom.lane_hi - geom.lane_lo) / (n_lanes - 1)
    c = geom.width - s
    d = [1 if k % 2 == 0 else -1 for k in range(n_lanes)]
    width = 0.0
    for k in range(n_lanes - 1):
        (m0, s0, _), (m1, s1, _) = stats[d[k]], stats[d[k + 1]]
        width += expected_excess(m1 - m0, math.hypot(s0, s1), c)
    m, sd, _ = stats[d[0]]
    width += expected_excess(m, sd, geom.overlap)
    m, sd, _ = stats[d[-1]]
    width += expected_excess(-m, sd, geom.overlap)
    return width * length


def time_model(run, nav):
    """Theorem 4, sweep phase without corrections: every step (drive or spin) has a look.

    Per lane ceil(L / d_max) drives, 1 lane-change drive, 2 turns:
    T = N ((ceil(L / d_max) + 1) (t_d + t_look) + 2 (t_s + t_look)), t measured.
    """
    st = run['steps']
    t_d = np.mean([float(r['T']) for r in st if r['kind'] == 'drive'])
    t_s = np.mean([float(r['T']) for r in st if r['kind'] == 'spin'])
    t_look = float(nav['look']['window_s'])
    drives, n = model_drives(run, nav), run['plan']['n_lanes']
    return n * (drives * (t_d + t_look) + 2 * (t_s + t_look))


def model_drives(run, nav):
    """Drives per lane in the time model: the lane in d_max pieces, plus the lane change."""
    plan = run['plan']
    lane_len = plan['lane_length'] / plan['n_lanes']
    return math.ceil(lane_len / float(nav['control']['max_drive'])) + 1


def sweep_steps(run):
    stop = patch_start_step(run)
    return sum(int(r['step']) < stop for r in run['behaviors'])


def sweep_time(run):
    stop = patch_start_step(run)
    ts = [float(r['t']) for r in run['behaviors'] if int(r['step']) <= stop]
    return ts[-1] if ts else 0.0


def analyze(seed, outcome, nav):
    run = pc.load_run(outcome.summary.run_dir)
    trail, s = outcome.trail, outcome.summary
    geom = geom_from(run['world'], nav['cover'])
    errors = lateral_errors(run, trail)
    stats = direction_stats(errors)
    stop = patch_start_step(run)
    before = true_map_at(run, trail, stop)
    length = run['world'].arena.w - 2 * END_ZONE
    deltas = localization_errors(run, trail)
    return {
        'seed': seed, 'stop_reason': s.stop_reason, 'halted': s.halted,
        'coverage_true': s.coverage_true, 'coverage_est': s.coverage,
        'coverage_true_before_patch': before.fraction(),
        'elapsed_s': s.elapsed_s, 'steps': s.steps, 'distance': s.distance,
        'patch_rounds': run['summary']['patch_rounds'],
        'center_in_arena': outcome.center_in_arena, 'tag_margin': outcome.tag_margin,
        'outside_fence_steps': outside_fence_steps(trail, geom.fence_rect),
        'delta_max': max(deltas) if deltas else 0.0,
        'delta_p95': float(np.percentile(deltas, 95)) if deltas else 0.0,
        'e_mean_pos': stats[1][0], 'e_sd_pos': stats[1][1],
        'e_mean_neg': stats[-1][0], 'e_sd_neg': stats[-1][1],
        'e_abs_max': max(abs(v) for *_, v in errors) if errors else 0.0,
        'seam_predicted': predicted_seam_area(stats, geom, run['plan']['n_lanes'], length),
        'seam_actual': interior_uncovered(before, geom),
        'sweep_time_s': sweep_time(run), 'time_model_s': time_model(run, nav),
        'sweep_steps': sweep_steps(run),
        'model_steps': run['plan']['n_lanes'] * (model_drives(run, nav) + 2),
        '_errors': errors, '_deltas': deltas,
    }


# ---------- many runs ----------

def run_seeds(n, logs, nav):
    rows = []
    for seed in range(n):
        o = run_hw5(Path(logs) / f's{seed}', seed, log_root=Path(logs) / f's{seed}' / 'logs')
        rows.append(analyze(seed, o, nav))
    return rows


def pooled(rows):
    errors = [x for r in rows for x in r['_errors']]
    return errors, direction_stats(errors)


def write_csv(rows, path):
    keys = [k for k in rows[0] if not k.startswith('_')]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 5) if isinstance(v, float) else v)
                        for k, v in r.items() if k in keys})


def col(rows, k):
    return np.array([r[k] for r in rows], dtype=float)


def summary_rows(rows, nav, geom):
    true, est = col(rows, 'coverage_true'), col(rows, 'coverage_est')
    t = col(rows, 'elapsed_s')
    _, st = pooled(rows)
    n_lanes = int(round((geom.lane_hi - geom.lane_lo) / float(nav['cover']['lane_spacing_max'])
                        + 0.4999)) + 1
    length = geom.arena.w - 2 * END_ZONE
    pred_pooled = predicted_seam_area(st, geom, n_lanes, length)
    e_max = max(r['e_abs_max'] for r in rows)
    s = (geom.lane_hi - geom.lane_lo) / (n_lanes - 1)
    return [
        ('seeds', f'{len(rows)} ({sum(r["halted"] != "" for r in rows)} halted)'),
        ('true coverage: mean [min, max]', f'{100 * true.mean():.1f} % [{100 * true.min():.1f},'
                                           f' {100 * true.max():.1f}]'),
        ('runs with true coverage >= 95 %', f'{int((true >= 0.95).sum())} / {len(rows)}'),
        ('estimate - truth: mean [max]', f'{100 * (est - true).mean():.1f} '
                                         f'[{100 * (est - true).max():.1f}] points'),
        ('true coverage before patching: mean [min]',
         f'{100 * col(rows, "coverage_true_before_patch").mean():.1f} % '
         f'[{100 * col(rows, "coverage_true_before_patch").min():.1f}]'),
        ('time: mean [max]', f'{t.mean():.0f} s [{t.max():.0f}] (sim: 1 s per look)'),
        ('true center ever outside the arena', f'{sum(not r["center_in_arena"] for r in rows)}'
                                               f' runs'),
        ('steps with the true center outside the fence',
         f'{int(col(rows, "outside_fence_steps").sum())} in all runs'),
        ('min body distance to the tag line', f'{100 * col(rows, "tag_margin").min():.1f} cm'),
        ('localization error delta: p95 [max]', f'{100 * np.mean(col(rows, "delta_p95")):.1f}'
                                                f' [{100 * col(rows, "delta_max").max():.1f}] cm'),
        ('theorem 1 bound 0.052 - delta_max holds',
         f'{sum(r["tag_margin"] >= 0.052 - r["delta_max"] for r in rows)} / {len(rows)}'),
        ('lateral e, +x lanes: mean, sd', f'{100 * st[1][0]:+.1f}, {100 * st[1][1]:.1f} cm'),
        ('lateral e, -x lanes: mean, sd', f'{100 * st[-1][0]:+.1f}, {100 * st[-1][1]:.1f} cm'),
        ('lateral |e| max', f'{100 * e_max:.1f} cm'),
        ('theorem 2 condition s <= w - 2 e_max',
         f'{s:.4f} <= {geom.width - 2 * e_max:.4f}: '
         f'{"yes" if s <= geom.width - 2 * e_max else "no"}'),
        ('theorem 3 seam area (lane middles), predicted from pooled e',
         f'{pred_pooled:.3f} m^2'),
        ('theorem 3 seam area, simulated true: mean [sd]',
         f'{col(rows, "seam_actual").mean():.3f} [{col(rows, "seam_actual").std():.3f}] m^2'),
        ('theorem 4 sweep time without corrections (model) vs simulated: mean',
         f'{col(rows, "time_model_s").mean():.0f} s vs {col(rows, "sweep_time_s").mean():.0f}'
         f' s ({col(rows, "sweep_steps").mean():.0f} steps; model '
         f'{col(rows, "model_steps").mean():.0f} steps)'),
    ]


def write_md(rows, nav, geom, path, figures):
    lines = ['# HW5 Monte Carlo', '', '| quantity | value |', '|---|---|']
    lines += [f'| {k} | {v} |' for k, v in summary_rows(rows, nav, geom)]
    lines += [''] + [f'![{p.stem}]({p.name})' for p in figures]
    Path(path).write_text('\n'.join(lines) + '\n')


# ---------- figures ----------

def style(ax, xlabel, ylabel='runs'):
    ax.set_xlabel(xlabel, color=pc.INK_2)
    ax.set_ylabel(ylabel, color=pc.INK_2)
    ax.grid(axis='y', color=pc.GRID_LINE, lw=0.6)
    ax.set_axisbelow(True)
    ax.tick_params(colors=pc.INK_2, labelsize=8)
    for s in ax.spines.values():
        s.set_color(pc.GRID_LINE)


def vline(ax, x, text, ls='--'):
    ax.axvline(x, color=pc.INK_2, lw=0.9, ls=ls)
    ax.text(x, ax.get_ylim()[1] * 0.97, f' {text}', fontsize=8, color=pc.INK_2, va='top')


def hist(ax, values, bins, color=BLUE, **kw):
    ax.hist(values, bins=bins, color=color, edgecolor='white', lw=1.5, **kw)


def fig_coverage(rows, nav, out):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.6))
    true = 100 * col(rows, 'coverage_true')
    hist(a1, true, bins=np.arange(math.floor(true.min()) - 0.5, 100.5, 0.25))
    style(a1, 'true coverage (%)')
    vline(a1, 95, 'goal 95 %')
    t = col(rows, 'elapsed_s') / 60
    limit = float(nav['cover']['time_limit_s']) / 60
    hist(a2, t, bins=np.arange(0, limit + 0.5, 0.5))
    style(a2, 'time (min, simulated: 1 s per look)')
    vline(a2, limit, f'{limit:.0f} min limit')
    a2.set_xlim(0, limit * 1.05)
    fig.suptitle(f'{len(rows)} simulated runs: true coverage and time', fontsize=10,
                 color=pc.INK)
    return pc.save(fig, out, 'mc_coverage.png')


def fig_safety(rows, out):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.6))
    hist(a1, 100 * col(rows, 'tag_margin'), bins=12)
    style(a1, 'min true body distance to the tag line (cm)')
    a1.set_xlim(left=min(0, a1.get_xlim()[0]))
    vline(a1, 0, 'tag line', ls='-')
    deltas = 100 * np.concatenate([r['_deltas'] for r in rows])
    hist(a2, deltas, bins=40)
    style(a2, 'localization error |estimate - truth| after each look (cm)', 'looks')
    vline(a2, float(np.percentile(deltas, 95)), 'p95')
    fig.suptitle('safety: theorem 1 (body distance >= 0.052 m - delta)', fontsize=10,
                 color=pc.INK)
    return pc.save(fig, out, 'mc_safety.png')


def fig_lateral(rows, out):
    errors, st = pooled(rows)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
    bins = np.linspace(-0.2, 0.2, 41) * 100
    for d, color, name in ((1, BLUE, '+x lanes'), (-1, ORANGE, '-x lanes')):
        e = 100 * np.array([v for _, k, v in errors if k == d])
        a1.hist(e, bins=bins, histtype='step', lw=2, color=color,
                label=f'{name}: mean {100 * st[d][0]:+.1f}, sd {100 * st[d][1]:.1f} cm')
    style(a1, 'signed lateral error e = true y - lane y (cm)', 'drives')
    a1.legend(fontsize=8, frameon=False, loc='upper left')
    pred, act = col(rows, 'seam_predicted'), col(rows, 'seam_actual')
    a2.plot(pred, act, 'o', ms=6, color=BLUE, mec='white', mew=1)
    hi = 1.1 * max(pred.max(), act.max())
    a2.plot([0, hi], [0, hi], color=pc.INK_2, lw=0.9, ls='--')
    a2.text(hi * 0.98, hi * 0.92, 'predicted = simulated', fontsize=8, color=pc.INK_2,
            ha='right')
    a2.set_xlim(0, hi)
    a2.set_ylim(0, hi)
    style(a2, 'theorem 3 predicted seam area (m², per run)', 'simulated true seam area (m²)')
    a2.grid(color=pc.GRID_LINE, lw=0.6)
    fig.suptitle('lateral error and the seams it leaves before patching (lane middles)',
                 fontsize=10, color=pc.INK)
    return pc.save(fig, out, 'mc_lateral.png')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--out', default=str(DEFAULT_OUT))
    ap.add_argument('--logs', help='keep the run logs here (default: a temporary directory)')
    args = ap.parse_args(argv)
    nav = load_yaml(ROOT / 'robot_control' / 'config' / 'hw5' / 'nav.yaml')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        rows = run_seeds(args.seeds, args.logs or tmp, nav)
        first = next(Path(args.logs or tmp).glob('s0/logs/run_*'))
        geom = geom_from(pc.load_run(first)['world'], nav['cover'])
    write_csv(rows, out / 'montecarlo.csv')
    figs = [fig_coverage(rows, nav, out), fig_safety(rows, out), fig_lateral(rows, out)]
    write_md(rows, nav, geom, out / 'montecarlo.md', figs)
    for p in figs + [out / 'montecarlo.csv', out / 'montecarlo.md']:
        print(p)
    return rows


if __name__ == '__main__':
    main()
