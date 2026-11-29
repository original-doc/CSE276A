#!/usr/bin/env python3
"""HW5 coverage figures: the lane plan, and the figures of one run (robot or simulation).

  python HW5/plot_cover.py [--world ...] [--nav ...] [--out HW5/figures]   # plan only
  python HW5/plot_cover.py --run HW5/logs/run_<time> [--out <run>/figures]

Plan: plan.png. Run: trajectory.png, heatmap.png, coverage.png, behaviors.png, report.md.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import matplotlib
import numpy as np
import yaml

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'robot_control'))

from robot_control.coverage import geom_from, lane_goals, lanes  # noqa: E402
from robot_control.coverage_map import CoverageMap  # noqa: E402
from robot_control.world import load_world, parse_world, Rect  # noqa: E402

DEFAULT_WORLD = ROOT / 'robot_control' / 'config' / 'hw5' / 'world.yaml'
DEFAULT_NAV = ROOT / 'robot_control' / 'config' / 'hw5' / 'nav.yaml'
DEFAULT_OUT = ROOT / 'HW5' / 'figures'

INK = '#191919'
INK_2 = '#666666'
LANE = '#b5b4ae'
GRID_LINE = '#e3e2de'
TARGET = 0.95           # the PDF's goal (true coverage)
# Categorical slots 1-3 (reference palette); fence is rare: ink, dashed, x markers.
BEHAVIOR_STYLE = {
    'sweep': {'color': '#257de0', 'ls': '-'},
    'patch': {'color': '#f47230', 'ls': '-'},
    'localize': {'color': '#00b894', 'ls': '-'},
    'fence': {'color': INK, 'ls': (0, (2, 1.5))},
}
BEHAVIORS = ['sweep', 'patch', 'localize', 'fence', 'stop']


def counts_cmap(name='Blues', lo=0.25, hi=1.0):
    """Sequential one-hue ramp from a light step (count 1) to dark; 0 is masked (white)."""
    return ListedColormap(plt.get_cmap(name)(np.linspace(lo, hi, 256)))


# ---------- loading ----------

def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def read_csv(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def load_run(run_dir):
    """Everything a run figure needs, from the log files only."""
    d = Path(run_dir)
    cfg = load_yaml(d / 'config.yaml')
    run = {
        'dir': d,
        'world': parse_world(cfg['world']),
        'nav': cfg['nav'],
        'plan': load_yaml(d / 'plan.yaml'),
        'summary': load_yaml(d / 'summary.yaml'),
        'behaviors': read_csv(d / 'behaviors.csv'),
        'coverage': read_csv(d / 'coverage.csv'),
        'steps': read_csv(d / 'steps.csv'),
    }
    npz = np.load(d / 'coverage.npz')
    run['counts'] = npz['counts']
    run['counts_true'] = npz['counts_true'] if 'counts_true' in npz else None
    run['res'] = float(npz['res'])
    return run


def poses(rows):
    """behaviors.csv -> array of (x, y, theta rad), one per step (after its look)."""
    return np.array([[float(r['x']), float(r['y']), math.radians(float(r['theta_deg']))]
                     for r in rows])


# ---------- shared drawing ----------

def style_axes(ax, world, pad=0.38):
    a = world.arena
    ax.set_xlim(a.x0 - pad, a.x1 + pad)
    ax.set_ylim(a.y0 - pad, a.y1 + pad)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)', color=INK_2)
    ax.set_ylabel('y (m)', color=INK_2)
    ax.tick_params(colors=INK_2, labelsize=8)
    for s in ax.spines.values():
        s.set_color(GRID_LINE)


def draw_world(ax, world, fence_rect=None, tags=True):
    """Arena edge, tag line (dotted), fence (dashed), tags as arrows into the arena."""
    a, d = world.arena, world.tag_offset
    ax.add_patch(Rectangle((a.x0, a.y0), a.w, a.h, fill=False, ec=INK, lw=1.2, zorder=3))
    if d > 0:
        ax.add_patch(Rectangle((a.x0 - d, a.y0 - d), a.w + 2 * d, a.h + 2 * d, fill=False,
                               ec=INK_2, lw=0.8, ls=':', zorder=3))
    if fence_rect is not None:
        f = fence_rect
        ax.add_patch(Rectangle((f.x0, f.y0), f.w, f.h, fill=False, ec=INK_2, lw=0.8,
                               ls='--', zorder=3))
    if tags:
        for lm in world.landmarks.landmarks.values():
            ax.plot(lm.x, lm.y, 's', ms=6, mfc=INK, mec='white', mew=1, zorder=5)
            ax.annotate('', (lm.x + 0.12 * math.cos(lm.yaw), lm.y + 0.12 * math.sin(lm.yaw)),
                        (lm.x, lm.y), arrowprops={'arrowstyle': '-|>', 'color': INK,
                                                  'lw': 0.8}, zorder=5)
            off = 0.09
            ax.text(lm.x - off * math.cos(lm.yaw), lm.y - off * math.sin(lm.yaw),
                    str(lm.id), ha='center', va='center', fontsize=7, color=INK_2)


def body_corners(x, y, th, length, width):
    c, s = math.cos(th), math.sin(th)
    return [(x + c * u - s * v, y + s * u + c * v)
            for u, v in ((-length / 2, -width / 2), (length / 2, -width / 2),
                         (length / 2, width / 2), (-length / 2, width / 2))]


def draw_body(ax, x, y, th, robot, **kw):
    style = {'fill': False, 'ec': INK, 'lw': 1.0, 'zorder': 6, **kw}
    return ax.add_patch(Polygon(body_corners(x, y, th, robot.length, robot.width), **style))


def draw_lanes(ax, lane_rows, color=LANE, lw=0.8):
    """lane_rows: [k, ax, ay, bx, by] (plan.yaml) or Lane objects."""
    segs = [((r[1], r[2]), (r[3], r[4])) for r in lane_rows]
    ax.add_collection(LineCollection(segs, colors=color, lw=lw, zorder=2))


def counts_image(ax, counts, world, vmax=None, cmap=None):
    a = world.arena
    masked = np.ma.masked_equal(counts.T, 0)
    return ax.imshow(masked, origin='lower', extent=(a.x0, a.x1, a.y0, a.y1),
                     cmap=cmap or counts_cmap(), vmin=1,
                     vmax=vmax or max(int(counts.max()), 2), interpolation='nearest', zorder=1)


def legend_handle(b):
    st = BEHAVIOR_STYLE[b]
    if b == 'localize':     # turns only: a dot where it turned
        return Line2D([], [], ls='none', marker='o', ms=6, mfc=st['color'], mec='white',
                      label='localize (turn)')
    return Line2D([], [], color=st['color'], ls=st['ls'], lw=2,
                  marker='x' if b == 'fence' else None, label=b)


def behavior_legend(ax, present, loc='upper left', anchor=None):
    handles = [legend_handle(b) for b in BEHAVIORS if b in present and b in BEHAVIOR_STYLE]
    ax.legend(handles=handles, loc=loc, bbox_to_anchor=anchor, fontsize=8, frameon=False,
              ncol=len(handles))


# ---------- plan figure ----------

def plot_plan(world, cover_cfg, out_dir):
    geom = geom_from(world, cover_cfg)
    ls = lanes(geom)
    goals = lane_goals(ls, float(cover_cfg['wp_spacing']))
    fig, ax = plt.subplots(figsize=(6.4, 6.4))
    draw_world(ax, world, geom.fence_rect)
    draw_lanes(ax, [(lane.k, *lane.a, *lane.b) for lane in ls], color='#257de0', lw=1.0)
    starts = [g for g in goals if g.kind == 'start']
    for marker, label, pick in (
            ('.', 'pass waypoint', [g for g in goals if g.kind == 'pass']),
            ('s', 'end waypoint', [g for g in goals if g.kind == 'end']),
            ('>', 'start (+x)', [g for g in starts if math.cos(g.pose.theta) > 0.5]),
            ('<', 'start (-x)', [g for g in starts if math.cos(g.pose.theta) < -0.5]),
            ('^', 'start (+y)', [g for g in starts if math.sin(g.pose.theta) > 0.5]),
            ('v', 'start (-y)', [g for g in starts if math.sin(g.pose.theta) < -0.5])):
        if pick:
            pts = np.array([g.pose[:2] for g in pick])
            ax.plot(pts[:, 0], pts[:, 1], marker, ms=4, color=INK, ls='none', zorder=4,
                    label=label)
    s = world.start
    draw_body(ax, s.x, s.y, s.theta, world.robot, ec='#f47230', lw=1.5)
    ax.text(s.x + 0.12, s.y + 0.1, 'start', fontsize=8, color=INK)
    vs = [lane.a[1] if geom.axis == 'x' else lane.a[0] for lane in ls]
    m = geom.margins()
    ax.set_title(f'{len(ls)} lanes, spacing {vs[1] - vs[0]:.4f} m, '
                 f'{sum(lane.length for lane in ls):.2f} m of lanes\n'
                 f'fence (dashed) {geom.fence:.2f} m, tag line (dotted) {world.tag_offset:.2f}'
                 f' m; worst body margin {m["worst"]:.3f} m', fontsize=9, color=INK)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.09), ncol=3, fontsize=8,
              frameon=False)
    style_axes(ax, world)
    fig.tight_layout()
    path = Path(out_dir) / 'plan.png'
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


# ---------- run figures ----------

def trajectory_segments(rows):
    """[(behavior, (x0, y0), (x1, y1))]: step k's move, from its pose to the next one."""
    p = poses(rows)
    return [(rows[k]['behavior'], tuple(p[k, :2]), tuple(p[k + 1, :2]))
            for k in range(len(rows) - 1) if rows[k]['move']]


def draw_trajectory(ax, segments):
    by = {}
    for b, a, c in segments:
        by.setdefault(b, []).append((a, c))
    for b, segs in by.items():
        st = BEHAVIOR_STYLE.get(b, BEHAVIOR_STYLE['sweep'])
        ax.add_collection(LineCollection(segs, colors=st['color'], linestyles=[st['ls']],
                                         lw=1.4, zorder=4))
        if b == 'fence':
            ends = np.array([c for _, c in segs])
            ax.plot(ends[:, 0], ends[:, 1], 'x', ms=5, color=INK, mew=1.0, zorder=5)
    return set(by)


def draw_turns(ax, rows, behavior='localize'):
    """Behaviors that only turn leave no line: mark where they turned."""
    p = poses(rows)
    k = [i for i, r in enumerate(rows) if r['behavior'] == behavior and r['move'] == 'spin']
    if k:
        ax.plot(p[k, 0], p[k, 1], 'o', ms=6, mfc=BEHAVIOR_STYLE[behavior]['color'],
                mec='white', mew=1.2, zorder=6)
    return bool(k)


def plot_trajectory(run, out_dir):
    world, plan = run['world'], run['plan']
    fig, ax = plt.subplots(figsize=(6.4, 7.0))
    draw_world(ax, world, rect_from(plan['geometry']['fence_rect']))
    draw_lanes(ax, plan['lanes'])
    for p in plan['patches']:
        for s in p['segments']:
            ax.plot([s[0], s[2]], [s[1], s[3]], color='#f47230', lw=5, alpha=0.25,
                    solid_capstyle='round', zorder=2)
    present = draw_trajectory(ax, trajectory_segments(run['behaviors']))
    if draw_turns(ax, run['behaviors']):
        present.add('localize')
    last = poses(run['behaviors'])[-1]
    draw_body(ax, *last, world.robot)
    behavior_legend(ax, present, loc='upper center', anchor=(0.5, -0.09))
    s = run['summary']
    ax.set_title(f'estimated trajectory by behavior (wide orange = planned patches)\n'
                 f'{s["steps"]} steps, {s["elapsed_s"]:.0f} s, {s["distance"]:.1f} m, '
                 f'stop: {s["stop_reason"]}', fontsize=9, color=INK)
    style_axes(ax, world)
    fig.tight_layout()
    return save(fig, out_dir, 'trajectory.png')


def rect_from(r):
    return Rect((r[0] + r[2]) / 2, (r[1] + r[3]) / 2, r[2] - r[0], r[3] - r[1])


def holes_of(counts, world, res, min_area):
    m = CoverageMap(world.arena, res)
    m.counts = counts.copy()
    return m.holes(min_area)


def plot_heatmap(run, out_dir):
    world = run['world']
    maps = [('estimate', run['counts'])]
    if run['counts_true'] is not None:
        maps.append(('truth (simulation)', run['counts_true']))
    vmax = max(int(c.max()) for _, c in maps)
    fig, axes = plt.subplots(1, len(maps), figsize=(5.2 * len(maps) + 0.8, 5.0),
                             squeeze=False, layout='constrained')
    min_area = float(run['nav']['cover']['min_hole_area'])
    for ax, (name, counts) in zip(axes[0], maps):
        im = counts_image(ax, counts, world, vmax)
        draw_world(ax, world, tags=False)
        holes = holes_of(counts, world, run['res'], min_area)
        for h in holes:
            x0, y0, x1, y1 = h.bbox
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec='#ec4647',
                                   lw=1.0, zorder=5))
        frac = float(np.count_nonzero(counts)) / counts.size
        ax.set_title(f'{name}: {100 * frac:.1f} % covered, {len(holes)} holes '
                     f'>= {min_area:g} m² (red)', fontsize=9, color=INK)
        style_axes(ax, world, pad=0.05)
    cb = fig.colorbar(im, ax=axes[0].tolist(), shrink=0.8, label='times swept')
    cb.ax.yaxis.set_major_locator(MaxNLocator(integer=True))
    cb.ax.tick_params(labelsize=8)
    return save(fig, out_dir, 'heatmap.png')


def coverage_series(run):
    rows = run['coverage']
    t = np.array([float(r['t']) for r in rows])
    dist = np.array([float(r['distance']) for r in rows])
    est = np.array([float(r['coverage']) for r in rows])
    true = (np.array([float(r['coverage_true']) for r in rows])
            if rows and rows[0]['coverage_true'] else None)
    return t, dist, est, true


def plot_coverage(run, out_dir):
    t, dist, est, true = coverage_series(run)
    world = run['world']
    area = world.arena.w * world.arena.h
    body = world.robot.length * world.robot.width
    target = float(run['nav']['cover']['target'])
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 4))
    for ax, x, xlabel in ((a1, t / 60, 'time (min)'), (a2, dist, 'distance driven (m)')):
        ax.plot(x, 100 * est, color='#257de0', lw=2, label='estimate')
        if true is not None:
            ax.plot(x, 100 * true, color='#f47230', lw=2, label='truth (simulation)')
        x0 = x[0] if len(x) else 0
        ax.axhline(100 * TARGET, color=INK_2, lw=0.8, ls='--')
        ax.text(x0, 100 * TARGET - 4, f'goal {100 * TARGET:.0f} % (true)', fontsize=8,
                color=INK_2)
        if target != TARGET:
            ax.axhline(100 * target, color=INK_2, lw=0.8, ls=':')
            ax.text(x0, 100 * target + 1, f'stop target {100 * target:.0f} % (estimate)',
                    fontsize=8, color=INK_2)
        ax.set_xlabel(xlabel, color=INK_2)
        ax.set_ylim(0, 106)
        ax.grid(color=GRID_LINE, lw=0.6)
        ax.tick_params(colors=INK_2, labelsize=8)
        for s in ax.spines.values():
            s.set_color(GRID_LINE)
    d = np.linspace(0, dist.max() if len(dist) else 1, 50)
    a2.plot(d, np.minimum(100, 100 * (body + world.robot.width * d) / area), color=INK_2,
            lw=1, ls='-.', label='upper bound w·d (no overlap)')
    a1.set_ylabel('coverage (% of the arena)', color=INK_2)
    a2.legend(fontsize=8, frameon=False, loc='lower right')
    if true is not None:
        a1.legend(fontsize=8, frameon=False, loc='lower right')
    fig.suptitle('coverage over time and distance', fontsize=10, color=INK)
    fig.tight_layout()
    return save(fig, out_dir, 'coverage.png')


def behavior_stats(run):
    """{behavior: (steps, seconds)}; a step's time runs until the next step's look ends."""
    rows = run['behaviors']
    t = [float(r['t']) for r in rows]
    out = {}
    for k, r in enumerate(rows):
        dt = (t[k + 1] - t[k]) if k + 1 < len(rows) else 0.0
        n, s = out.get(r['behavior'], (0, 0.0))
        out[r['behavior']] = (n + 1, s + dt)
    return out


def plot_behaviors(run, out_dir):
    stats = behavior_stats(run)
    names = [b for b in BEHAVIORS if b in stats and b != 'stop']
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9, 3.4))
    for ax, k, label in ((a1, 0, 'steps'), (a2, 1, 'time (s)')):
        vals = [stats[b][k] for b in names]
        bars = ax.bar(names, vals, color='#257de0', width=0.6, edgecolor='white', lw=2)
        ax.bar_label(bars, labels=[f'{v:.0f}' for v in vals], fontsize=8, color=INK)
        ax.set_ylabel(label, color=INK_2)
        ax.grid(axis='y', color=GRID_LINE, lw=0.6)
        ax.set_axisbelow(True)
        ax.tick_params(colors=INK_2, labelsize=8)
        for s in ax.spines.values():
            s.set_color(GRID_LINE)
    fig.suptitle('steps and time by winning behavior', fontsize=10, color=INK)
    fig.tight_layout()
    return save(fig, out_dir, 'behaviors.png')


def report_rows(run):
    """(name, value) rows for the statistics table."""
    s, plan = run['summary'], run['plan']
    c = s['counts']
    rows = [('stop reason', s['stop_reason'] + (f' ({s["halted"]})' if s.get('halted') else '')),
            ('time', f'{s["elapsed_s"]:.0f} s ({s["elapsed_s"] / 60:.1f} min)'),
            ('distance driven', f'{s["distance"]:.2f} m'),
            ('steps / drives / spins / looks', f'{s["steps"]} / {c["drive"]} / {c["spin"]} / '
                                               f'{c["look"]}'),
            ('lanes', f'{plan["n_lanes"]} at {plan["spacing"]:.4f} m, '
                      f'{plan["lane_length"]:.2f} m'),
            ('coverage (estimate)', f'{100 * s["coverage"]:.1f} %'),
            ('overlap (estimate)', f'{100 * s["overlap"]:.1f} %')]
    if s.get('coverage_true') is not None:
        rows.append(('coverage (truth, simulation)', f'{100 * s["coverage_true"]:.1f} %'))
    before = s.get('coverage_before_patch')
    rows.append(('coverage before patching', '-' if before is None else f'{100 * before:.1f} %'))
    rows.append(('patch rounds', str(s['patch_rounds'])))
    rows.append(('steps with the estimate outside the fence', str(s['outside_fence_steps'])))
    rows += [(f'steps: {b}', f'{n} ({sec:.0f} s)') for b, (n, sec) in behavior_stats(run).items()]
    return rows


def write_report(run, out_dir, figures):
    lines = [f'# Run {run["dir"].name}', '', '| quantity | value |', '|---|---|']
    lines += [f'| {k} | {v} |' for k, v in report_rows(run)]
    lines += [''] + [f'![{p.stem}]({p.name})' for p in figures]
    path = Path(out_dir) / 'report.md'
    path.write_text('\n'.join(lines) + '\n')
    return path


def save(fig, out_dir, name):
    path = Path(out_dir) / name
    fig.savefig(path, dpi=150, bbox_inches='tight', pad_inches=0.15)
    plt.close(fig)
    return path


def plot_run(run_dir, out_dir=None):
    run = load_run(run_dir)
    out = Path(out_dir or Path(run_dir) / 'figures')
    out.mkdir(parents=True, exist_ok=True)
    figs = [plot_trajectory(run, out), plot_heatmap(run, out), plot_coverage(run, out),
            plot_behaviors(run, out)]
    return figs + [write_report(run, out, figs)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--world', default=str(DEFAULT_WORLD))
    ap.add_argument('--nav', default=str(DEFAULT_NAV))
    ap.add_argument('--out', help='output directory (plan: HW5/figures, run: <run>/figures)')
    ap.add_argument('--run', help='run directory (HW5/logs/run_<time>)')
    args = ap.parse_args(argv)
    if args.run:
        paths = plot_run(args.run, args.out)
    else:
        out = Path(args.out or DEFAULT_OUT)
        out.mkdir(parents=True, exist_ok=True)
        paths = [plot_plan(load_world(args.world), load_yaml(args.nav)['cover'], out)]
    for p in paths:
        print(p)
    return paths


if __name__ == '__main__':
    main()
