"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = float(q[0]), float(q[1])
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = x * x + y * y
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)          # law of cosines
    if c2 > 1.0 + 1e-9 or c2 < -1.0 - 1e-9:                    # outside the annulus |l1-l2| <= r <= l1+l2
        return None
    c2 = min(1.0, max(-1.0, c2))
    q2 = math.acos(c2)
    if elbow_up:
        q2 = -q2                                               # elbow-up branch: q2 <= 0
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, bool)
    out = occ.copy()
    if radius <= 0:
        return out
    rc = radius / res                                          # radius in cells
    r = int(math.floor(rc + 1e-9))
    nx, ny = occ.shape
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            if (di == 0 and dj == 0) or di * di + dj * dj > rc * rc + 1e-9:
                continue
            src = occ[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
            out[max(0, di):nx - max(0, -di), max(0, dj):ny - max(0, -dj)] |= src
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, bool) if occ is None else np.asarray(occ, bool).copy()
    r = np.asarray(ranges, float)
    a = np.asarray(angles, float)
    hit = r < max_range                                        # max_range = no return
    x = pose[0] + r[hit] * np.cos(pose[2] + a[hit])
    y = pose[1] + r[hit] * np.sin(pose[2] + a[hit])
    i = np.floor((x - spec.x0) / spec.res + 1e-9).astype(int)
    j = np.floor((y - spec.y0) / spec.res + 1e-9).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < spec.nx) & (j < spec.ny)   # end points outside the grid are ignored
    hits[i[ok], j[ok]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    g = np.asarray(occ, bool)
    nx, ny = g.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    for c in (start, goal):
        if not (0 <= c[0] < nx and 0 <= c[1] < ny) or g[c]:
            return None, 0
    def h(c):                                                  # octile distance: exact on an empty grid
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)
    cost = {start: 0.0}
    parent = {start: None}
    closed = set()
    n_expanded, tie = 0, 0
    pq = [(h(start), tie, start)]
    while pq:
        _, _, cur = heapq.heappop(pq)
        if cur in closed:
            continue
        closed.add(cur)
        n_expanded += 1
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1], n_expanded
        i, j = cur
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                ni, nj = i + di, j + dj
                if not (0 <= ni < nx and 0 <= nj < ny) or g[ni, nj] or (ni, nj) in closed:
                    continue
                if di and dj and (g[i + di, j] or g[i, j + dj]):   # no corner cutting
                    continue
                nc = cost[cur] + (math.sqrt(2.0) if di and dj else 1.0)
                if nc < cost.get((ni, nj), math.inf):
                    cost[(ni, nj)] = nc
                    parent[(ni, nj)] = cur
                    tie += 1
                    heapq.heappush(pq, (nc + h((ni, nj)), tie, (ni, nj)))
    return None, n_expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start = np.asarray(start, float)[:2]
    goal = np.asarray(goal, float)[:2]
    xmin, ymin, xmax, ymax = bounds
    nodes = np.zeros((n_iter + 1, 2))
    nodes[0] = start
    parent = [-1]
    cost = [0.0]
    children = [[]]
    n = 1
    near_goal = []                                             # nodes that can finish the path
    first_iter = None

    def push_cost(k, delta):                                   # after a rewire, children cost the same less
        stack = [k]
        while stack:
            m = stack.pop()
            for c in children[m]:
                cost[c] += delta
                stack.append(c)

    for it in range(n_iter):
        sample = goal if rng.random() < goal_bias else np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        d2 = np.sum((nodes[:n] - sample) ** 2, axis=1)
        k_near = int(np.argmin(d2))
        d = math.sqrt(float(d2[k_near]))
        if d < 1e-9:
            continue
        new = nodes[k_near] + (sample - nodes[k_near]) * min(1.0, step / d)   # steer at most `step`
        if not is_free(nodes[k_near], new):
            continue
        dist = np.sqrt(np.sum((nodes[:n] - new) ** 2, axis=1))
        nbrs = [int(k) for k in np.flatnonzero(dist <= radius)]
        if k_near not in nbrs:
            nbrs.append(k_near)
        # choose parent: lowest cost-to-come through a free segment
        best, best_cost = k_near, cost[k_near] + float(dist[k_near])
        for k in nbrs:
            c = cost[k] + float(dist[k])
            if c < best_cost - 1e-12 and k != k_near and is_free(nodes[k], new):
                best, best_cost = k, c
        nodes[n] = new
        parent.append(best)
        cost.append(best_cost)
        children.append([])
        children[best].append(n)
        me = n
        n += 1
        # rewire: neighbours whose cost drops when they go through the new node
        for k in nbrs:
            if k == best:
                continue
            c = best_cost + float(dist[k])
            if c < cost[k] - 1e-12 and is_free(new, nodes[k]):
                children[parent[k]].remove(k)
                parent[k] = me
                children[me].append(k)
                delta = c - cost[k]
                cost[k] = c
                push_cost(k, delta)
        if float(np.hypot(*(goal - new))) <= goal_tol and is_free(new, goal):
            near_goal.append(me)
            if first_iter is None:
                first_iter = it
        # keep iterating: later samples and rewires shorten the path (RRT*, not RRT)

    if not near_goal:
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}
    end = min(near_goal, key=lambda k: cost[k] + float(np.hypot(*(goal - nodes[k]))))
    chain = []
    k = end
    while k != -1:
        chain.append(nodes[k].copy())
        k = parent[k]
    path = np.array(chain[::-1])
    if float(np.hypot(*(path[-1] - goal))) > 1e-12:
        path = np.vstack([path, goal])
    else:
        path[-1] = goal
    total = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": n, "cost": total, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.asarray(path, float).copy()
    for _ in range(int(n_iter)):
        if len(p) < 3:
            break
        i, j = sorted(int(k) for k in rng.choice(len(p), size=2, replace=False))
        if j - i < 2:
            continue
        if is_free(p[i], p[j]):                                # straight segment is shorter (triangle inequality)
            p = np.vstack([p[:i + 1], p[j:]])
    return p
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = b - a, c - b, a - c
    cross = ab[:, 0] * (c - a)[:, 1] - ab[:, 1] * (c - a)[:, 0]   # 2 * signed area, > 0 for a left turn
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    k = np.zeros(len(a))
    ok = den > 1e-12
    k[ok] = 2.0 * cross[ok] / den[ok]                          # = 4 area / (|ab| |bc| |ca|)
    return k
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    x, y, yaw = (float(q) for q in pose[:3])
    P = np.asarray(path, float)
    n = len(P)
    idx = int(min(max(idx, 0), n - 1))
    # 1. closest point, only in a short window ahead of idx (never backwards)
    best, best_d, s = idx, math.inf, 0.0
    for k in range(idx, n):
        if k > idx:
            s += float(np.hypot(*(P[k] - P[k - 1])))
            if s > 2.0 * lookahead:
                break
        dk = float(np.hypot(P[k, 0] - x, P[k, 1] - y))
        if dk < best_d:
            best, best_d = k, dk
    idx = max(idx, best)
    # 2. target: first point at least l_d from the robot
    d = np.hypot(P[idx:, 0] - x, P[idx:, 1] - y)
    far = np.flatnonzero(d >= lookahead)
    t = idx + int(far[0]) if len(far) else n - 1
    target = P[t].copy()
    dx, dy = target[0] - x, target[1] - y
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return 0.0, 0.0, idx, target
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    # 3. behind the robot: turn in place
    if abs(alpha) > math.pi / 2:
        return 0.0, float(w_max * math.copysign(1.0, alpha)), idx, target
    v = float(v_ref)
    w = 2.0 * v * math.sin(alpha) / L                          # curvature 2 sin(alpha) / L times v
    if abs(w) > w_max:                                         # keep the radius v / w, clip w
        v = v * w_max / abs(w)
        w = math.copysign(w_max, w)
    return v, float(w), idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    P = resample(path, 0.05)
    goal = P[-1]
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0])
    traj = [state.copy()]
    idx = 0
    status = "timeout"
    for _ in range(int(round(max_time / DT))):
        dist = float(np.hypot(*(goal - state[:2])))
        v_use = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)   # slow down near the goal
        v, w, idx, _ = pure_pursuit(state[:3], P, idx, lookahead, v_use)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.hypot(*(goal - state[:2]))) <= goal_tol:
            status = "goal"
            break
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
