"""HW5 coverage map: grid over the arena, counts how often each cell was swept (no ROS).

counts[i, j]: i along x, j along y. A cell is swept when its center lies in the body
rectangle swept by a straight drive. Spins do not cover (conservative).
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

EPS = 1e-9


@dataclass(frozen=True)
class Hole:
    cells: list             # [(i, j)]
    area: float             # m^2
    centroid: tuple         # (x, y)
    bbox: tuple             # (x0, y0, x1, y1), cell edges


class CoverageMap:

    def __init__(self, arena, res):
        self.arena = arena
        self.res = float(res)
        self.nx = int(round(arena.w / self.res))
        self.ny = int(round(arena.h / self.res))
        self.counts = np.zeros((self.nx, self.ny), dtype=np.int32)
        self.xs = arena.x0 + (np.arange(self.nx) + 0.5) * self.res
        self.ys = arena.y0 + (np.arange(self.ny) + 0.5) * self.res

    def center(self, i, j):
        return float(self.xs[i]), float(self.ys[j])

    def _index_range(self, lo, hi, origin, n):
        a = max(0, int(math.floor((lo - origin) / self.res)))
        b = min(n, int(math.ceil((hi - origin) / self.res)) + 1)
        return a, b

    def sweep(self, a, b, length, width, heading=0.0, start_once=False):
        """Mark the body rectangle of a straight drive a -> b; heading is used only if a == b.

        start_once: the body at a was already there before this drive (end of the last
        drive, or a turn): its cells are covered, but their count is not raised again.
        Returns the number of cells covered for the first time.
        """
        dx, dy = b[0] - a[0], b[1] - a[1]
        d = math.hypot(dx, dy)
        ux, uy = (dx / d, dy / d) if d > EPS else (math.cos(heading), math.sin(heading))
        hl, hw = length / 2, width / 2
        corners = [(a[0] + ux * s - uy * t, a[1] + uy * s + ux * t)
                   for s in (-hl, d + hl) for t in (-hw, hw)]
        cx = [p[0] for p in corners]
        cy = [p[1] for p in corners]
        i0, i1 = self._index_range(min(cx), max(cx), self.arena.x0, self.nx)
        j0, j1 = self._index_range(min(cy), max(cy), self.arena.y0, self.ny)
        if i0 >= i1 or j0 >= j1:
            return 0
        px = self.xs[i0:i1, None] - a[0]
        py = self.ys[None, j0:j1] - a[1]
        s = px * ux + py * uy
        t = -px * uy + py * ux
        inside = (s >= -hl - EPS) & (s <= d + hl + EPS) & (np.abs(t) <= hw + EPS)
        block = self.counts[i0:i1, j0:j1]
        new = int(np.count_nonzero(inside & (block == 0)))
        if start_once:
            at_start = inside & (s <= hl + EPS)
            block[at_start & (block == 0)] = 1
            inside = inside & ~at_start
        block[inside] += 1
        return new

    def fraction(self):
        """Covered fraction of the arena."""
        return float(np.count_nonzero(self.counts)) / self.counts.size

    def overlap(self):
        """Fraction of the covered cells swept two or more times."""
        covered = np.count_nonzero(self.counts)
        return float(np.count_nonzero(self.counts >= 2)) / covered if covered else 0.0

    def holes(self, min_area=0.0):
        """4-connected uncovered regions with area >= min_area."""
        free = self.counts == 0
        seen = np.zeros_like(free)
        out = []
        for i, j in zip(*np.nonzero(free)):
            if seen[i, j]:
                continue
            cells = self._flood(free, seen, int(i), int(j))
            area = len(cells) * self.res ** 2
            if area + EPS >= min_area:
                out.append(self._hole(cells, area))
        return out

    def _flood(self, free, seen, i, j):
        seen[i, j] = True
        queue, cells = deque([(i, j)]), []
        while queue:
            ci, cj = queue.popleft()
            cells.append((ci, cj))
            for ni, nj in ((ci + 1, cj), (ci - 1, cj), (ci, cj + 1), (ci, cj - 1)):
                if 0 <= ni < self.nx and 0 <= nj < self.ny and free[ni, nj] \
                        and not seen[ni, nj]:
                    seen[ni, nj] = True
                    queue.append((ni, nj))
        return cells

    def _hole(self, cells, area):
        ii = np.array([c[0] for c in cells])
        jj = np.array([c[1] for c in cells])
        r, x0, y0 = self.res, self.arena.x0, self.arena.y0
        centroid = (float(self.xs[ii].mean()), float(self.ys[jj].mean()))
        bbox = (x0 + ii.min() * r, y0 + jj.min() * r,
                x0 + (ii.max() + 1) * r, y0 + (jj.max() + 1) * r)
        return Hole(cells, area, centroid, tuple(float(v) for v in bbox))
