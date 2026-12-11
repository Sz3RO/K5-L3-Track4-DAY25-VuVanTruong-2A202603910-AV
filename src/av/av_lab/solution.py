"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = (float(q) for q in np.asarray(state, float)[:4])
    lr = wheelbase / 2.0
    beta = math.atan(lr / wheelbase * math.tan(steer))      # slip angle at the centre of the car
    x += v * math.cos(yaw + beta) * dt
    y += v * math.sin(yaw + beta) * dt
    yaw += v / lr * math.sin(beta) * dt
    v = max(0.0, v + accel * dt)                             # no reversing
    return np.array([x, y, yaw, v])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    t = math.tan(steer)
    if t == 0.0:
        return math.inf
    return wheelbase / t                                     # sign follows the steering
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    g = np.asarray(blocked, bool)
    H, W = g.shape
    start, goal = tuple(int(q) for q in start), tuple(int(q) for q in goal)
    for r, c in (start, goal):
        if not (0 <= r < H and 0 <= c < W) or g[r, c]:
            return None
    h = lambda n: math.hypot(n[0] - goal[0], n[1] - goal[1])   # Euclid: admissible and consistent
    g_cost = {start: 0.0}
    parent = {start: None}
    closed = set()
    tie = 0                                                     # FIFO tie-break, never compares tuples of cells
    pq = [(h(start), tie, start)]
    while pq:
        _, _, cur = heapq.heappop(pq)
        if cur in closed:
            continue
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        closed.add(cur)
        r, c = cur
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nr, nc = r + dr, c + dc
                if not (0 <= nr < H and 0 <= nc < W) or g[nr, nc] or (nr, nc) in closed:
                    continue
                if dr and dc and (g[r, nc] or g[nr, c]):        # no corner cutting
                    continue
                ng = g_cost[cur] + (math.sqrt(2.0) if dr and dc else 1.0)
                if ng < g_cost.get((nr, nc), math.inf):
                    g_cost[(nr, nc)] = ng
                    parent[(nr, nc)] = cur
                    tie += 1
                    heapq.heappush(pq, (ng + h((nr, nc)), tie, (nr, nc)))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    cell = float(env.cell)
    sx, sy = float(env.start[0]), float(env.start[1])
    gx, gy = float(env.goal[0]), float(env.goal[1])
    s_cell, g_cell = env.cell_of(sx, sy), env.cell_of(gx, gy)

    cells = None
    for m in range(int(margin_cells) + 1, -1, -1):              # thick margin first, thinner if no path
        grid = inflate(env.grid, m) if m > 0 else np.asarray(env.grid, bool).copy()
        grid[s_cell] = grid[g_cell] = False
        cells = astar(grid, s_cell, g_cell)
        if cells is not None:
            break
    if cells is None:
        return None

    pts = np.array([[(c + 0.5) * cell, (r + 0.5) * cell] for r, c in cells], float)
    pts[0], pts[-1] = (sx, sy), (gx, gy)
    if len(pts) == 1:
        pts = np.array([[sx, sy], [gx, gy]])

    def seg_free(a, b):
        """Car footprint free every 0.25 m along a->b, also shifted ``margin`` m to each side."""
        dx, dy = b - a
        L = math.hypot(dx, dy)
        if L < 1e-9:
            return True
        hd = math.atan2(dy, dx)
        nx, ny = -dy / L, dx / L
        n = max(1, int(math.ceil(L / 0.25)))
        for k in range(n + 1):
            u = k / n
            x, y = a[0] + dx * u, a[1] + dy * u
            for off in (0.0, margin, -margin):
                if not env.pose_free(x + nx * off, y + ny * off, hd):
                    return False
        return True

    # greedy shortcut: from each kept point jump to the farthest point still reachable in a straight line
    keep = [0]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not seg_free(pts[i], pts[j]):
            j -= 1
        keep.append(j)
        i = j
    short = pts[keep]

    smooth = fillet(short, radius, env.pose_free)
    return resample(smooth, spacing)
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    T = float(T)
    c0, c1, c2 = float(d0), float(d_dot0), 0.0                 # d(0), d'(0), d''(0)/2
    # remaining 3 unknowns from d(T) = d1, d'(T) = 0, d''(T) = 0
    A = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    b = np.array([d1 - (c0 + c1 * T + c2 * T ** 2),
                  0.0 - (c1 + 2 * c2 * T),
                  0.0 - 2 * c2])
    c3, c4, c5 = np.linalg.solve(A, b)
    coeffs = np.array([c0, c1, c2, c3, c4, c5])
    n = int(round(T / dt))
    t = np.arange(n + 1) * dt
    t[-1] = T
    d = sum(coeffs[i] * t ** i for i in range(6))
    jerk = 6 * c3 + 24 * c4 * t + 60 * c5 * t ** 2
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    return {"t": t, "s": s, "d": d, "xy": np.stack([x, y], axis=1),
            "jerk_cost": float(np.sum(jerk ** 2) * dt), "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(float(D))
    if D < 1e-12:
        return 0.0
    T_acc = math.sqrt(10.0 / math.sqrt(3.0) * D / a_lat_max)   # 10/sqrt(3) D / T^2 = a_lat_max
    T_jerk = (60.0 * D / j_lat_max) ** (1.0 / 3.0)            # 60 D / T^3 = j_lat_max
    return max(T_acc, T_jerk)                                  # the binding (longer) limit wins
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, prev = state
    integral = float(integral) + err * dt
    integral = max(-i_limit, min(i_limit, integral))           # anti wind-up: clamp the integral
    deriv = 0.0 if prev is None else (err - prev) / dt         # no derivative kick on the first call
    u = kp * err + ki * integral + kd * deriv
    u = max(-limit, min(limit, u))
    return u, (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    dx, dy = float(target[0]) - x, float(target[1]) - y
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy              # lateral offset of the target, car frame
    l2 = dx * dx + dy * dy
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2.0 * wheelbase * ly, l2)                # = atan(2 L sin(alpha) / l_d)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    fx, fy = x + 0.5 * wheelbase * math.cos(yaw), y + 0.5 * wheelbase * math.sin(yaw)   # front axle
    P = np.asarray(path_xy, float)
    i = int(np.argmin((P[:, 0] - fx) ** 2 + (P[:, 1] - fy) ** 2))
    pyaw = float(np.asarray(path_yaw, float)[i])
    # signed distance, positive when the front axle is LEFT of the path direction
    e = -math.sin(pyaw) * (fx - P[i, 0]) + math.cos(pyaw) * (fy - P[i, 1])
    return _wrap(pyaw - yaw) + math.atan2(-k * e, v + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        road = self.road
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d = float(obs["frenet"][0]), float(obs["frenet"][1])
        if self.lane_d is None:                                  # remember the start lane once
            self.lane_d = float(road.lane_d(road.lane_index(d)))
        if self.law == "pure_pursuit":
            # pure pursuit geometry is about the rear axle: aim from there at a point l_d ahead on the lane
            ld = max(self.ld_min, self.ld_gain * v)
            rx, ry = x - 0.5 * WHEELBASE * math.cos(yaw), y - 0.5 * WHEELBASE * math.sin(yaw)
            rs, _, _ = road.project(rx, ry, hint=s)
            tx, ty, _ = road.to_xy(rs + ld, self.lane_d)
            steer = pure_pursuit((rx, ry, yaw), (float(tx), float(ty)))
        else:
            # lane centre densely sampled around the front axle, error measured at the front axle
            ss = s + np.arange(-2.0, 12.0, 0.1)
            px, py, pyaw = road.to_xy(ss, self.lane_d)
            steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:                                          # feed-forward for the road curvature
                steer += math.atan(WHEELBASE * float(road.curvature_at(s + 0.5 * WHEELBASE)))
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        v_ref = curve_speed(road, s, self.v_set)                 # slow down before curves
        accel, self.pid = pid_step(self.pid, v_ref - v, 0.05, self.kp_v, self.ki_v, limit=3.0, i_limit=20.0)
        return steer, float(accel)
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        # softer longitudinal jerk limits than the scaffold's 6 / 4 m/s^3: the ACC chatters on noisy
        # perception when pacing a slower car in the next lane, and that chatter set jerk_max_settled
        scaffold_kw.setdefault("j_brake", 4.0)
        scaffold_kw.setdefault("j_up", 2.5)
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        p = self.plan
        if p is None:
            return np.full(np.shape(t), float(lane_d)) if np.ndim(t) else float(lane_d)
        tau = np.clip(np.asarray(t, float) - p["t0"], 0.0, p["T"])     # before t0 / after T: hold the ends
        c = p["coeffs"]
        d = c[0] + tau * (c[1] + tau * (c[2] + tau * (c[3] + tau * (c[4] + tau * c[5]))))
        return d if np.ndim(t) else float(d)
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        road, t = self.road, float(obs["t"])
        if self.plan is not None and t - self.plan["t0"] < self.plan["T"]:
            return                                                  # never re-plan in the middle of a change
        self.plan = None
        cur = self.target
        new = cur
        if self.cooldown <= 0.0:
            lane_d = float(road.lane_d(cur))
            if self.blocked_ahead(lane_d, s, v, acts):
                # a slower car blocks us: overtake on the left if safe, else pass on the right
                for cand in (cur + 1, cur - 1):
                    if self.lane_is_safe(cand, s, d, v, acts) and not self.blocked_ahead(
                            float(road.lane_d(cand)), s, v, acts):
                        new = cand
                        break
            elif cur > 0:
                # keep right: move back one lane right when that lane is free and not slower
                right = cur - 1
                lead = self.lead_gap(float(road.lane_d(right)), s, acts)
                free = lead is None or (lead[1] >= v - 0.5 and lead[0] > 30.0 + 2.0 * v)
                if free and self.lane_is_safe(right, s, d, v, acts):
                    new = right
        if new != cur:
            d1 = float(road.lane_d(new))
            psi = float(obs["frenet"][2])
            d_dot0 = v * math.sin(psi)                              # current lateral speed
            T = max(self.t_lc, min_duration(d1 - d))
            plan = quintic_lane_change(road, s, d, d_dot0, d1, v, T)
            plan["t0"], plan["T"] = t, T
            self.plan, self.target = plan, new
            self.cooldown = T + 3.0                                 # settle in the new lane before deciding again
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        road = self.road
        dt = 0.05
        t = float(obs["t"])
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d = float(obs["frenet"][0]), float(obs["frenet"][1])
        acts = self.perceive(obs)
        if self.target is None:
            self.target = int(road.lane_index(d))
        self.cooldown = max(0.0, self.cooldown - dt)
        self._decide(obs, s, d, v, acts)

        lane_d = float(road.lane_d(self.target))
        # reference path around the front axle: planned d(t) mapped to s with the current speed
        ss = s + np.arange(-2.0, 12.0, 0.1)
        vv = max(v, 1.0)
        dref = self._d_ref(t + (ss - s) / vv, lane_d)
        px, py, _ = road.to_xy(ss, dref)
        pyaw = np.unwrap(np.arctan2(np.gradient(py), np.gradient(px)))
        steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k_lat, k_soft=self.k_soft)
        steer += math.atan(WHEELBASE * float(road.curvature_at(s + 0.5 * WHEELBASE)))   # road feed-forward
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))

        lanes = [lane_d]
        if self.plan is not None:                                   # during a change watch both lanes
            lanes.append(float(road.lane_d(road.lane_index(d))))
        self.accel = float(self.speed_command(s, d, v, lanes, acts, self.accel, dt))
        extras = {"hud": {"target_lane": self.target, "changing": self.plan is not None}}
        if self.plan is not None:
            extras["plan"] = np.asarray(self.plan["xy"])
        return steer, self.accel, extras
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    N = int(horizon)
    vs = np.broadcast_to(np.asarray(v, float), (N,)).astype(float)
    ks = np.broadcast_to(np.asarray(kappa, float), (N,)).astype(float)
    refs = np.broadcast_to(np.asarray(ref, float), (N,)).astype(float)
    u_prev = float(np.clip(steer_prev, -max_steer, max_steer))

    def rollout(u):
        ey, ep = np.empty(N + 1), np.empty(N + 1)
        ey[0], ep[0] = e_y, e_psi
        for k in range(N):
            ey[k + 1] = ey[k] + vs[k] * dt * ep[k]
            ep[k + 1] = ep[k] + vs[k] * dt / wheelbase * u[k] - vs[k] * ks[k] * dt
        return ey, ep

    # errors are affine in u: e = free + S u. Build S column by column from unit inputs.
    fy, fp = rollout(np.zeros(N))
    Sy, Sp = np.zeros((N, N)), np.zeros((N, N))
    for j in range(N):
        e = np.zeros(N)
        e[j] = 1.0
        ey, ep = rollout(e)
        Sy[:, j], Sp[:, j] = ey[1:] - fy[1:], ep[1:] - fp[1:]
    D = np.eye(N) - np.eye(N, k=-1)                       # (D u)[k] = u[k] - u[k-1]
    d0 = np.zeros(N)
    d0[0] = -u_prev                                        # u[0] - steer_prev
    # cost = q_y |fy + Sy u - ref|^2 + q_psi |fp + Sp u|^2 + r |u|^2 + r_rate |D u + d0|^2
    H = 2.0 * (q_y * Sy.T @ Sy + q_psi * Sp.T @ Sp + r * np.eye(N) + r_rate * D.T @ D)
    g = 2.0 * (q_y * Sy.T @ (fy[1:] - refs) + q_psi * Sp.T @ fp[1:] + r_rate * D.T @ d0)
    c = q_y * float(np.sum((fy[1:] - refs) ** 2)) + q_psi * float(np.sum(fp[1:] ** 2)) + r_rate * u_prev ** 2
    step = 1.0 / float(np.linalg.eigvalsh(H).max())

    def project(u):
        u = np.clip(u, -max_steer, max_steer)
        lo = u_prev
        for k in range(N):                                 # rate limit, in order
            u[k] = min(max(u[k], lo - max_rate * dt), lo + max_rate * dt)
            lo = u[k]
        return u

    u = project(np.array(warm, float)[:N].copy() if warm is not None and len(warm) >= N else np.full(N, u_prev))
    for _ in range(int(iters)):
        u = project(u - step * (H @ u + g))
    ey, ep = rollout(u)
    cost = float(0.5 * u @ H @ u + g @ u + c)
    return float(u[0]), {"u": u, "e_y": ey, "e_psi": ep, "cost": cost}
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    steer, accel, v = float(steer), float(accel), float(v)
    lat_clamped = False
    if v > 1e-3:
        lim = math.atan(a_lat_max * wheelbase / (v * v))   # v^2 tan(delta) / L <= a_lat_max
        if abs(steer) > lim:
            steer = math.copysign(lim, steer)
            lat_clamped = True
    ttc, brake = math.inf, False
    closing = v - float(v_lead)
    if gap is not None and closing > 0.0:
        ttc = float(gap) / closing
        if ttc < ttc_min:
            a_need = -closing ** 2 / (2.0 * max(float(gap) - d0, 0.5))   # stop the closing before d0
            a_need = max(a_need, a_brake)                  # the car cannot brake harder than a_brake
            if a_need < accel:                             # never weaker than the planner's own braking
                accel = a_need
            brake = True
    return steer, accel, {"lat_clamped": lat_clamped, "ttc": ttc, "brake": brake}
    # END BONUS
