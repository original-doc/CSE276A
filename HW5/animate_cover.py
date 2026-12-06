#!/usr/bin/env python3
"""HW5 replay video of one run, rebuilt from its logs only (robot or simulation).

  python HW5/animate_cover.py HW5/logs/run_<time> [--every 1] [--fps 8] [--out FILE]

One frame per step (or every k-th): arena, tags, fence, lanes; the robot body at the
estimate; the trajectory so far by behavior; the coverage map, swept again from the
logged estimates exactly as the run did. MP4 when ffmpeg is installed, else GIF.
"""
import argparse
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plot_cover as pc  # noqa: E402

from robot_control.coverage_map import CoverageMap  # noqa: E402


def replay_maps(run):
    """Coverage map after every step, swept from the logged estimates (as CoverLoop did).

    Yields (k, counts) for k = 0 .. n-1; counts are the map after step k's look.
    """
    world, rows = run['world'], run['behaviors']
    r = world.robot
    m = CoverageMap(world.arena, run['res'])
    s = world.start
    m.sweep((s.x, s.y), (s.x, s.y), r.length, r.width, s.theta)
    p = pc.poses(rows)
    for k in range(len(rows)):
        if k > 0 and rows[k - 1]['move'] == 'drive':
            a, b = p[k - 1], p[k]
            m.sweep(tuple(a[:2]), tuple(b[:2]), r.length, r.width, a[2], True)
        yield k, m.counts


def replay_counts(run):
    counts = None
    for _, counts in replay_maps(run):
        pass
    return counts.copy()


def frame_steps(n, every):
    ks = list(range(0, n, max(1, every)))
    return ks if ks and ks[-1] == n - 1 else ks + [n - 1]


class Replay:
    """Matplotlib artists of one replay, updated frame by frame."""

    def __init__(self, run, fig_size=6.4, dpi=100):
        self.run = run
        world, plan = run['world'], run['plan']
        self.rows = run['behaviors']
        self.p = pc.poses(self.rows)
        self.fig, self.ax = plt.subplots(figsize=(fig_size, fig_size + 0.5), dpi=dpi)
        ax = self.ax
        # gray coverage under colored behaviors (a blue map would hide the sweep line)
        self.im = pc.counts_image(ax, np.zeros((1, 1), dtype=int), world, vmax=4,
                                  cmap=pc.counts_cmap('Greys', 0.15, 0.6))
        pc.draw_world(ax, world, pc.rect_from(plan['geometry']['fence_rect']))
        pc.draw_lanes(ax, plan['lanes'])
        self.lines = {}
        for b, st in pc.BEHAVIOR_STYLE.items():
            lc = LineCollection([], colors=st['color'], linestyles=[st['ls']], lw=1.6,
                                zorder=4)
            self.lines[b] = (ax.add_collection(lc), [])
        loc = pc.BEHAVIOR_STYLE['localize']['color']
        self.turns, = ax.plot([], [], 'o', ms=5, mfc=loc, mec='white', mew=1, zorder=6)
        self.body = pc.draw_body(ax, *self.p[0], world.robot, lw=1.5, fill=True,
                                 fc='#ffffffaa')
        pc.behavior_legend(ax, set(pc.BEHAVIOR_STYLE), loc='upper center',
                           anchor=(0.5, -0.09))
        pc.style_axes(ax, world)
        self.title = ax.set_title('t\nnote', fontsize=9, color=pc.INK)   # 2 lines for layout
        self.fig.tight_layout()
        self.maps = replay_maps(run)
        self.k = -1
        self.counts = None
        self.turn_pts = []

    def advance(self, k):
        """Bring the trajectory and coverage map up to step k."""
        while self.k < k:
            self.k, self.counts = next(self.maps)
            j = self.k
            if j > 0 and self.rows[j - 1]['move']:
                b = self.rows[j - 1]['behavior']
                lc, segs = self.lines.get(b, self.lines['sweep'])
                segs.append((tuple(self.p[j - 1, :2]), tuple(self.p[j, :2])))
                lc.set_segments(segs)
            r = self.rows[j]
            if r['behavior'] == 'localize' and r['move'] == 'spin':
                self.turn_pts.append(self.p[j, :2])

    def draw(self, k):
        self.advance(k)
        r, world = self.rows[k], self.run['world']
        self.im.set_data(np.ma.masked_equal(self.counts.T, 0))
        self.im.set_extent((world.arena.x0, world.arena.x1, world.arena.y0, world.arena.y1))
        if self.turn_pts:
            pts = np.array(self.turn_pts)
            self.turns.set_data(pts[:, 0], pts[:, 1])
        self.body.set_xy(pc.body_corners(*self.p[k], world.robot.length, world.robot.width))
        frac = float(np.count_nonzero(self.counts)) / self.counts.size
        move = f'{r["move"]} {float(r["value"]):.2f}' if r['move'] else 'stop'
        self.title.set_text(f't {float(r["t"]):6.1f} s   step {r["step"]}   '
                            f'{r["behavior"]}: {move}\n{r["note"]}   coverage {100 * frac:.1f} %')
        return [self.im, self.body, self.title, self.turns]


def writer_for(fps):
    if animation.FFMpegWriter.isAvailable():
        return animation.FFMpegWriter(fps=fps), '.mp4'
    return animation.PillowWriter(fps=fps), '.gif'


def make_video(run_dir, every=1, fps=8, out=None, dpi=100):
    run = pc.load_run(run_dir)
    writer, ext = writer_for(fps)
    out = Path(out) if out else Path(run_dir) / 'figures' / f'replay{ext}'
    out.parent.mkdir(parents=True, exist_ok=True)
    rep = Replay(run, dpi=dpi)
    ks = frame_steps(len(run['behaviors']), every)
    ani = animation.FuncAnimation(rep.fig, rep.draw, frames=ks, blit=False)
    ani.save(str(out), writer=writer, dpi=dpi)
    plt.close(rep.fig)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run', help='run directory (HW5/logs/run_<time>)')
    ap.add_argument('--every', type=int, default=1, help='one frame every k steps')
    ap.add_argument('--fps', type=int, default=8)
    ap.add_argument('--dpi', type=int, default=100)
    ap.add_argument('--out', help='output file (default <run>/figures/replay.mp4|gif)')
    args = ap.parse_args(argv)
    out = make_video(args.run, args.every, args.fps, args.out, args.dpi)
    print(out)
    return out


if __name__ == '__main__':
    main()
