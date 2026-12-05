#!/usr/bin/env python3
"""
A* against Dijkstra on the Gafsa mine map (the numbers quoted in the technical report, section 2.9).

The mine world is rasterised at the planner's resolution (0.10 m); cells closer than the robot's radius
to a pillar or wall are blocked and cells near walls cost more, as in the Executor's planning grid.
Random start/goal pairs are planned three ways with the same 8-connected moves and step costs:

    A*                    explorer_core.astar   (octile heuristic x cheapest cell cost)
    Dijkstra to the goal  the same search with h = 0, stopped when the goal is settled
    Dijkstra, full field  explorer_core.dijkstra (what the multi-goal planner computes)

For every pair the path cost of A* must equal Dijkstra's (the heuristic is admissible and consistent).

    python3 tools/bench_astar.py            # 200 pairs, seed 1
    python3 tools/bench_astar.py 500 7      # 500 pairs, seed 7
"""
import heapq
import math
import os
import statistics
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)

import sim2d  # noqa: E402
from writer_robot.explorer_core import INF, SQ2, astar, dijkstra  # noqa: E402

RES = 0.10          # m per cell (ExplorerParams.plan_res)
RADIUS = 0.25       # m: cells closer than this to an obstacle are blocked
SOFT = 0.45         # m: cells closer than this cost more (keep away from walls)


def mine_grid():
    world = sim2d.World(os.path.join(ROOT, 'worlds', 'gafsa_mine.world'))
    x0, x1, y0, y1 = world.bounds
    W = int(math.ceil((x1 - x0) / RES))
    H = int(math.ceil((y1 - y0) / RES))
    xs = x0 + (np.arange(W) + 0.5) * RES
    ys = y0 + (np.arange(H) + 0.5) * RES
    X, Y = np.meshgrid(xs, ys)                      # (H, W)
    clear = np.full((H, W), np.inf)
    for (cx, cy, hx, hy, c, s) in world.rc:          # solid boxes: centre, half sizes, yaw
        dx, dy = X - cx, Y - cy
        lx = np.abs(dx * c + dy * s) - hx
        ly = np.abs(-dx * s + dy * c) - hy
        d = np.hypot(np.maximum(lx, 0), np.maximum(ly, 0))
        clear = np.minimum(clear, d)
    trav = clear > RADIUS
    cost = 1.0 + 3.0 * np.clip((SOFT - clear) / (SOFT - RADIUS), 0.0, 1.0)
    return trav, cost


def component(trav, seed):
    """Cells reachable from seed (8-connected): the gallery network."""
    H, W = trav.shape
    seen = np.zeros_like(trav)
    stack = [seed]
    seen[seed] = True
    while stack:
        i, j = stack.pop()
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                a, b = i + di, j + dj
                if 0 <= a < H and 0 <= b < W and trav[a, b] and not seen[a, b]:
                    seen[a, b] = True
                    stack.append((a, b))
    return seen


def dijkstra_to_goal(trav, cost, start, goal):
    """Plain Dijkstra stopped when the goal is settled; returns (cost, cells expanded)."""
    H, W = trav.shape
    W2 = W + 2
    tp = np.zeros((H + 2, W2), dtype=bool)
    tp[1:-1, 1:-1] = trav
    cp = np.ones((H + 2, W2))
    cp[1:-1, 1:-1] = cost
    tl, cl = tp.ravel().tolist(), cp.ravel().tolist()
    dist = [INF] * ((H + 2) * W2)
    s = (start[0] + 1) * W2 + start[1] + 1
    g = (goal[0] + 1) * W2 + goal[1] + 1
    dist[s] = 0.0
    heap = [(0.0, s)]
    nbs = ((1, 1.0), (-1, 1.0), (W2, 1.0), (-W2, 1.0),
           (W2 + 1, SQ2), (W2 - 1, SQ2), (-W2 + 1, SQ2), (-W2 - 1, SQ2))
    expanded = 0
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        expanded += 1
        if u == g:
            return d, expanded
        cu = cl[u]
        for off, wgt in nbs:
            v = u + off
            if tl[v]:
                nd = d + wgt * 0.5 * (cu + cl[v])
                if nd < dist[v]:
                    dist[v] = nd
                    heapq.heappush(heap, (nd, v))
    return INF, expanded


def main():
    n_pairs = int(sys.argv[1]) if len(sys.argv) > 1 else 200
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    trav, cost = mine_grid()
    H, W = trav.shape
    cells = np.argwhere(trav)
    rng = np.random.default_rng(seed)
    # the largest gallery network
    comp = component(trav, tuple(cells[len(cells) // 2]))
    cells = np.argwhere(comp)
    print(f'mine grid {W} x {H} cells at {RES} m, {len(cells)} free cells in the gallery network')
    rows = []
    t_a = t_d = t_f = 0.0
    for _ in range(n_pairs):
        a = tuple(cells[rng.integers(len(cells))])
        b = tuple(cells[rng.integers(len(cells))])
        if a == b:
            continue
        t = time.perf_counter()
        dist, _par, W2, exp_a = astar(comp, cost, a, b)
        t_a += time.perf_counter() - t
        c_a = dist[(b[0] + 1) * W2 + b[1] + 1]
        t = time.perf_counter()
        c_d, exp_d = dijkstra_to_goal(comp, cost, a, b)
        t_d += time.perf_counter() - t
        t = time.perf_counter()
        dist_f, _p, W2f = dijkstra(comp, cost, a)
        t_f += time.perf_counter() - t
        c_f = dist_f[(b[0] + 1) * W2f + b[1] + 1]
        straight = math.hypot(a[0] - b[0], a[1] - b[1]) * RES
        rows.append((straight, c_a, c_d, c_f, exp_a, exp_d, len(cells)))
    n = len(rows)
    same = sum(1 for r in rows if abs(r[1] - r[2]) < 1e-9 and abs(r[1] - r[3]) < 1e-9)
    ratio_goal = [r[4] / r[5] for r in rows]
    ratio_full = [r[4] / r[6] for r in rows]

    def band(lo, hi):
        sel = [r[4] / r[5] for r in rows if lo <= r[0] < hi]
        return (len(sel), statistics.median(sel) if sel else float('nan'))
    print(f'{n} random start/goal pairs (seed {seed})')
    print(f'  same path cost as Dijkstra           : {same}/{n}')
    print(f'  A* cells / Dijkstra-to-goal cells    : mean {100 * statistics.mean(ratio_goal):.0f} %, '
          f'median {100 * statistics.median(ratio_goal):.0f} %')
    print(f'  A* cells / full Dijkstra field       : mean {100 * statistics.mean(ratio_full):.0f} %, '
          f'median {100 * statistics.median(ratio_full):.0f} %')
    for lo, hi in ((0, 3), (3, 10), (10, 100)):
        k, med = band(lo, hi)
        print(f'  goals {lo:>2}-{hi:<3} m away ({k:3d} pairs) : median {100 * med:.0f} % of Dijkstra-to-goal')
    print(f'  time per plan                        : A* {1000 * t_a / n:.1f} ms, Dijkstra-to-goal '
          f'{1000 * t_d / n:.1f} ms, full field {1000 * t_f / n:.1f} ms')
    ok = same == n
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
