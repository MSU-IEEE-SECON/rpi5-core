"""Racing-line laps for the arena: a fixed smooth loop, shifted sideways around obstacles.

(No ROS, testable off-robot.) Replaces the stop-turn-go Bug2 driving:

* One closed path through the lane centres with ROUNDED corners (arena.py geometry).
  The rover turns while it drives (mecanum), facing along the path so the LiDAR looks
  ahead, and slows down for the curves instead of stopping.
* Obstacles shift the path sideways. Toy cars seen by the LiDAR go into a board map
  (they don't move during a run, so laps 2 and 3 already know them). Every scan, a small
  dynamic program picks a lateral offset for the next metre of path: as close to the
  lane centre as possible, never touching a wall/rail/corner board/pit fence, avoiding
  cars, and changing gradually (no jerks). If a car leaves no room, it squeezes past
  slowly, touching the car rather than a wall.
* Smooth control: pure-pursuit style tracking of the shifted path, speed and
  acceleration limits.
* Corners (Nov 20): by default not the rounded curve. Near each corner the rover drives straight
  to a pivot point clear of walls, rail and cars, turns 90 deg in place and carries on
  (`pivot_turns`). The rounded curve is the fallback when no pivot point is clear.

Poses are the ROVER CENTRE (x, y, th) in board metres (see arena.py).
"""
import math
from dataclasses import dataclass

import numpy as np

from rover_bringup import arena as A


@dataclass
class PathParams:
    speed: float = 0.26            # m/s on the straights (0.20 before Nov 20, 0.28 Nov 20-21; Bowen: 2:20 is
                                   # enough; 0.24 put the slowest sim run at 131 s, too close)
    corner_speed: float = 0.12     # m/s in the rounded corners
    squeeze_speed: float = 0.09    # m/s when the plan has to touch a car
    accel: float = 0.5             # m/s^2 speed change limit (smooth starts/stops)
    max_wz: float = 1.2            # rad/s
    max_strafe: float = 0.12       # m/s sideways
    k_lat: float = 2.5             # 1/s pull onto the (shifted) path
    k_head: float = 1.5            # 1/s heading correction
    lead: float = 0.06             # m reference point ahead of the projection
    preview: float = 0.3           # s: look this far ahead for the turn feed-forward (motor lag)
    k_pre: float = 1.0             # 1/s: also steer toward the heading the path will have then
    half_len: float = 0.127        # rover body half length: 10 in long (measured Nov 14)
    half_wid: float = 0.13         # rover body half width incl. wheels (10.2 in)
    wall_clear: float = 0.022      # never closer than this to walls/rail/board/fence. 1.2 cm let
                                   # the rover graze the wall when a car pushed the plan to the edge;
                                   # above 2.3 cm the racing line itself breaks it (bottom-right corner)
    heading_tol: float = 0.14      # rad (~8 deg): walls must stay clear even this far off heading
    heading_tol_straight: float = 0.05  # rad (~3 deg) on straights (real runs: within 2 deg); 8 deg
                                   # there made a car near the rail look impassable on the wall side
    car_clear: float = 0.05        # wanted gap to cars. 0.03 planned 1.45 in past car B and the
                                   # rover's side clipped it every lap (board runs 11-12)
    car_min_clear: float = 0.025   # pivot approaches and strafes try car_clear, then this, and 0.01
                                   # only in a gap too narrow for more (a strafe 0.85 in below car B
                                   # backed into it as the wheels drifted, run 12)
    max_offset: float = 0.17       # m sideways from the racing line, either way (walls limit it)
    offset_step: float = 0.01      # m offset resolution
    plan_ds: float = 0.05          # m between planned points
    horizon: float = 1.5           # m planned ahead
    slope: float = 1.2             # max offset change per metre travelled. 0.8 was too flat to
                                   # slip between two staggered cars (Nov 19); mecanum strafes fine
    w_centre: float = 15.0         # cost of being off the racing line (per m^2). 30 pulled it back to the
                                   # middle between two cars by the rail on the same side; 8 let it drift
                                   # into walls (sim, Nov 21)
    pivot_follow: float = 1.0      # pivot spot nearest the rover's own line (1) or the lane centre (0)
    pivot_room: float = 2.0        # preference for pivot spots with room from cars
    recheck_margin: float = 0.0    # m from a pivot's turning circle to a mapped car, re-checking a turn
                                   # (1 in re-planned too often in tight spots: cars hit in the sim)
    w_smooth: float = 2.0          # cost of offset slope (per (m/m)^2)
    car_cost: float = 1000.0       # cost of a planned point inside the car_clear margin
    car_hard_cost: float = 20000.0  # extra cost per 2 cm of body overlapping a car
    laps: int = 3
    lidar_fwd: float = 0.102       # LiDAR 1 in from the front = 4 in ahead of the body centre
    cell: float = 0.01             # obstacle map cell (m)
    hits: int = 3                  # scans a cell must be seen in to count as an obstacle
    obstacle_range: float = 1.6    # m: farther LiDAR points are too uncertain to map
    known_gap: float = 0.07        # m: points this close to known geometry are not obstacles. 0.045
                                   # left stray cells 2-3 in inside the walls (beside car B, run 12);
                                   # a car flush to a wall still shows: its inner face is 3.5 in out
    start_wait: float = 0.5        # s: stand still at the start so the LiDAR maps cars first
    # pit stop (Bowen's notebook SECON_Pit_Stop_Navigation, Nov 20): in lap `pit_after`, instead
    # of turn 2 (bottom left), drive forward into the pit through the LEFT opening, strafe along
    # the aisle, drive into the bay, wait, reverse to the aisle, strafe right, pivot 180 deg and
    # drive out through the right (start-box) opening like the start, for the last lap.
    # Aisle and bay from the notebook (inches into the pit from the separator), NOT measured.
    pit_after: int = 2             # pit stop in this lap (lap 2), in place of turn 2; 0 = none
    pit_bay_x: float = 24 * A.IN   # bay centre: pit 1/2/3 = 8/24/40 in from the left wall
    pit_aisle_y: float = A.Y_SEP + A.T - 10 * A.IN   # rover centre while strafing in the pit
    pit_park_y: float = A.Y_SEP + A.T - 21.5 * A.IN  # rover centre parked: middle of the 11 in bay
    pit_wait: float = 2.0          # s stopped in the bay
    pit_speed: float = 0.22        # m/s in the pit (0.12 before the Nov 20 speed-up)
    turn_speed: float = 0.20       # m/s on the straight moves of a corner turn (they pass cars closely)
    # 90-degree pivot turns at all 4 corners (Bowen, Nov 20, after notebook
    # SECON_End_Turn_Obstacle_Sim): the rounded turns swung the rear into cars next to the corners.
    # Near a corner: straight (heading held) to a pivot point whose turning circle misses walls,
    # rail and cars, pivot 90 deg, back on the racing line for the next straight.
    pivot_turns: bool = True
    turn_trigger: float = 0.8      # m before the corner the turn is planned
    k_head_wp: float = 3.0         # 1/s heading gain for waypoint moves and pivots
    wp_min_speed: float = 0.08     # m/s: slowest approach to a stop (planned; sent / gain ~1.2). 0.02-0.05 didn't move the real
                                   # motors, and it sat 1.5-2.5 s at every stop (board run 11)
    wp_tol: float = 0.02           # m: close enough to a waypoint that isn't a pivot or parking spot
    max_wz_wp: float = 1.6         # rad/s pivot rate limit


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---- the racing line ---------------------------------------------------------------
Y_TOP_LINE = (A.RAIL_Y1 + A.Y_TOP) / 2          # middle of the top crossing
Y_BOT_LINE = (A.Y_SEP + A.T + A.RAIL_Y0) / 2    # middle of the pit-side crossing
START_X = (A.SEP_X1 + A.X1) / 2                  # middle of the right-hand pit opening
# corners CCW (up the right lane first) and their fillet radii; the bottom-left one is big
# so the curve stays clear of the 45-degree corner board there
RADIUS_BR = 0.17
CORNERS = [((A.LANE_R, Y_TOP_LINE), 0.17), ((A.LANE_L, Y_TOP_LINE), 0.17),
           ((A.LANE_L, Y_BOT_LINE), 0.26), ((A.LANE_R, Y_BOT_LINE), RADIUS_BR)]


def build_path(corners=CORNERS, step=0.01):
    """Closed loop with rounded corners -> (P (N,2), T (N,2) unit tangents, K (N,) curvature, s (N,))."""
    pts, kap = [], []
    n = len(corners)
    fil = []
    for i in range(n):
        c = np.array(corners[i][0], float)
        r = corners[i][1]
        a = c - np.array(corners[i - 1][0], float)
        b = np.array(corners[(i + 1) % n][0], float) - c
        a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
        turn = math.atan2(a[0] * b[1] - a[1] * b[0], a @ b)        # + = left
        t = r * math.tan(abs(turn) / 2)
        p_in, p_out = c - a * t, c + b * t
        left = np.array([-a[1], a[0]]) * (1 if turn > 0 else -1)
        centre = p_in + left * r
        fil.append((p_in, p_out, centre, r, turn))
    for i in range(n):
        p_in, p_out, centre, r, turn = fil[i]
        # arc
        a0 = math.atan2(p_in[1] - centre[1], p_in[0] - centre[0])
        m = max(2, int(abs(turn) * r / step))
        for k in range(m):
            ang = a0 + turn * k / m
            pts.append(centre + r * np.array([math.cos(ang), math.sin(ang)]))
            kap.append(math.copysign(1.0 / r, turn))
        # straight to the next corner's arc
        q_in = fil[(i + 1) % n][0]
        L = np.linalg.norm(q_in - p_out)
        m = max(1, int(L / step))
        for k in range(m):
            pts.append(p_out + (q_in - p_out) * k / m)
            kap.append(0.0)
    P = np.array(pts)
    d = np.roll(P, -1, 0) - P
    seg = np.linalg.norm(d, axis=1)
    T = d / seg[:, None]
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    return P, T, np.array(kap), s, float(seg.sum())


# travel direction INTO corner i (= along leg i); out of it is AXES[i + 1]
AXES = [np.array(v, float) for v in ((0, 1), (-1, 0), (0, -1), (1, 0))]

STATIC_SEGS = A.WALLS + A.RAIL + A.PIT_FENCE        # never touch (WALLS has the corner board)
STATIC_PTS = A.sample_segments(STATIC_SEGS, 0.01)


def _rect_hits(pts, cx, cy, th, hl, hw):
    """Boolean per pose: any of pts inside the rectangle(s). cx, cy, th: (M,) arrays."""
    c, s = np.cos(th), np.sin(th)
    rx = pts[None, :, 0] - cx[:, None]
    ry = pts[None, :, 1] - cy[:, None]
    bx = rx * c[:, None] + ry * s[:, None]
    by = -rx * s[:, None] + ry * c[:, None]
    return np.any((np.abs(bx) <= hl) & (np.abs(by) <= hw), axis=1)


def _rect_overlap(pts, cx, cy, th, hl, hw):
    """Per pose: how far (m) the deepest of pts reaches sideways into the rectangle, 0 if none."""
    c, s = np.cos(th), np.sin(th)
    rx = pts[None, :, 0] - cx[:, None]
    ry = pts[None, :, 1] - cy[:, None]
    bx = rx * c[:, None] + ry * s[:, None]
    by = -rx * s[:, None] + ry * c[:, None]
    pen = np.where(np.abs(bx) <= hl, hw - np.abs(by), 0.0)
    return np.clip(pen.max(axis=1), 0.0, None)


class PathLap:

    def __init__(self, params=None):
        self.p = p = params or PathParams()
        self.P, self.T, self.K, self.s, self.L = build_path()
        self.N = np.stack([-self.T[:, 1], self.T[:, 0]], 1)      # left normal (toward the inside)
        self.offsets = np.round(np.arange(-p.max_offset, p.max_offset + 1e-9, p.offset_step), 4)
        # plan grid along the loop and its static feasibility table (done once)
        self.gs = np.arange(0.0, self.L, p.plan_ds)
        gi = np.searchsorted(self.s, self.gs).clip(0, len(self.s) - 1)
        self.g_idx = gi
        self.static_ok = np.zeros((len(self.gs), len(self.offsets)), bool)
        th = np.arctan2(self.T[gi, 1], self.T[gi, 0])
        # full heading tolerance in and near corners (within 0.15 m of a curve), less on straights
        near_curve = np.array([np.abs(self.K[(i + np.arange(-15, 16)) % len(self.K)]).max() > 1e-6
                               for i in gi])
        tol = np.where(near_curve, p.heading_tol, p.heading_tol_straight)
        for j, d in enumerate(self.offsets):
            cx = self.P[gi, 0] + d * self.N[gi, 0]
            cy = self.P[gi, 1] + d * self.N[gi, 1]
            hit = np.zeros(len(gi), bool)
            for k0 in range(0, len(gi), 16):
                sl = slice(k0, k0 + 16)
                # the real heading wanders a few degrees off the path: check that too
                for sgn in (-1.0, 0.0, 1.0):
                    hit[sl] |= _rect_hits(STATIC_PTS, cx[sl], cy[sl], th[sl] + sgn * tol[sl],
                                          p.half_len + p.wall_clear, p.half_wid + p.wall_clear)
            self.static_ok[:, j] = ~hit
        # known geometry distance check for mapping (cars vs walls), 2 cm grid
        self._known = A.sample_segments(STATIC_SEGS + [(A.X0, A.T, A.X1, A.T)], 0.02)
        self.grid = np.zeros((int(A.W / p.cell) + 2, int(A.L / p.cell) + 2), np.int16)
        self.reset(None)

    # ---- state -----------------------------------------------------------------
    def reset(self, pose):
        self.grid[:] = 0              # new run: cars may have been moved, forget the old map
        self.laps_done = 0
        self.progress = 0.0           # metres travelled along the loop since the start
        self.k = None                 # index of the current projection on the path
        self.v = 0.0                  # current commanded speed (ramped)
        self.plan_d = np.zeros(int(self.p.horizon / self.p.plan_ds) + 1)
        self.plan_s0 = 0.0
        self.squeezing = False
        # starting in the start box (pit side of the separator): drive straight out through the
        # right-hand opening first, then join the racing line in the right lane
        self.start_leg = pose is not None and pose[1] < A.Y_SEP + A.T + 0.10
        self.start_x = START_X
        self.start_t = 0.0
        self.pit = None               # waypoints left (pit stop or far-end turn), while doing one
        self.wp_mode = 'pit'
        self.pit_done = False
        self.turned = 3               # corner (leg) of the last pivot turn: don't plan it again (the
                                      # start leg comes out past corner 3)
        self.turn_fail = None         # (leg, x, y) of the last pivot search that found nothing
        self.wp_from = None           # waypoint moves: the waypoint the current move started from
        self.turn_replans = 0         # turns planned again because a newly mapped car was in the way
        self.turn_from = None         # where the current turn was planned from (its first move's start)
        self.turn_plans = {}          # corner -> (pivot point, lane position it passed cars at):
                                      # cars stay put, so the next lap tries the same turn first
        self.after_turn = False       # just pivoted: the projection may not go back onto the arc
        if pose is not None and not self.start_leg:
            self.k = self._project(pose[0], pose[1], None)

    def _project(self, x, y, k_prev, back=True):
        if k_prev is None:
            cand = np.arange(len(self.P))
        else:
            span = int(0.4 / 0.01)
            cand = (k_prev + np.arange(-span // 4 if back else 0, span)) % len(self.P)
        d = np.hypot(self.P[cand, 0] - x, self.P[cand, 1] - y)
        return int(cand[int(np.argmin(d))])

    # ---- obstacle map ------------------------------------------------------------
    def _remember(self, pts, lidar_xy, pose=None):
        p = self.p
        if len(pts) == 0:
            return
        if pose is not None:
            # never map the rover itself (wheels/frame the self mask misses): on the real
            # rover these left a trail of fake obstacles along its own path, so every later
            # pass thought it was squeezing past a car and crawled (Nov 14)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            rx, ry = pts[:, 0] - pose[0], pts[:, 1] - pose[1]
            bx, by = rx * c + ry * s, -rx * s + ry * c
            pts = pts[~((np.abs(bx) <= p.half_len + 0.04) & (np.abs(by) <= p.half_wid + 0.04))]
            if len(pts) == 0:
                return
        r = np.hypot(pts[:, 0] - lidar_xy[0], pts[:, 1] - lidar_xy[1])
        pts = pts[r < p.obstacle_range]
        inside = ((pts[:, 0] > A.X0 + 0.02) & (pts[:, 0] < A.X1 - 0.02) &
                  (pts[:, 1] > A.Y_SEP + A.T + 0.02) & (pts[:, 1] < A.Y_TOP - 0.02))
        pts = pts[inside]
        if len(pts) == 0:
            return
        # not an obstacle if it's known geometry (wall, rail, corner board)
        far = np.ones(len(pts), bool)
        for k0 in range(0, len(pts), 256):
            q = pts[k0:k0 + 256]
            dmin = np.min(np.hypot(q[:, None, 0] - self._known[None, :, 0],
                                   q[:, None, 1] - self._known[None, :, 1]), axis=1)
            far[k0:k0 + 256] = dmin > p.known_gap
        pts = pts[far]
        ix = (pts[:, 0] / p.cell).astype(int)
        iy = (pts[:, 1] / p.cell).astype(int)
        cells = np.unique(np.stack([ix, iy], 1), axis=0)
        self.grid[cells[:, 0], cells[:, 1]] += 1

    def add_camera(self, pts, cam_xy, pose):
        """Floor points of cars seen by the webcam (board frame). Same map as the LiDAR,
        but each point marks a 2x2 cm patch: the camera's floor estimate wobbles by about a
        centimetre from frame to frame, and a car has to be seen in `hits` frames to count."""
        pts = np.asarray(pts, float).reshape(-1, 2)
        if len(pts) == 0:
            return
        c = self.p.cell
        snap = (np.floor(pts / (2 * c)) * 2 + 0.5) * c          # lower-left cell of the patch
        quad = np.concatenate([snap + [dx * c, dy * c] for dx in (0, 1) for dy in (0, 1)])
        self._remember(np.unique(np.round(quad / c).astype(int), axis=0) * c + 0.5 * c,
                       cam_xy, pose)

    def not_cars(self, local_pts, lidar_pose, pad=3):
        """LiDAR points (rover-aligned frame) minus those within `pad` cells of a mapped car, for the
        wall matching. Board runs 5-8 (Nov 21): from the top-left corner, cars by the left wall and by
        the rail in the right lane hid both walls, and their faces (parallel to the walls, 8-10 in in
        front) were matched as walls: the pose jumped 4 in and the rover strafed into the cars."""
        if lidar_pose is None or not len(local_pts) or not (self.grid >= self.p.hits).any():
            return local_pts
        x, y, th = lidar_pose
        c, s = math.cos(th), math.sin(th)
        w = local_pts @ np.array([[c, s], [-s, c]]) + [x, y]
        ix = np.clip((w[:, 0] / self.p.cell).astype(int), 0, self.grid.shape[0] - 1)
        iy = np.clip((w[:, 1] / self.p.cell).astype(int), 0, self.grid.shape[1] - 1)
        car = np.zeros(len(w), bool)
        for dx in range(-pad, pad + 1):
            for dy in range(-pad, pad + 1):
                car |= self.grid[np.clip(ix + dx, 0, self.grid.shape[0] - 1),
                                 np.clip(iy + dy, 0, self.grid.shape[1] - 1)] >= self.p.hits
        return local_pts[~car]

    def obstacles(self):
        ix, iy = np.nonzero(self.grid >= self.p.hits)
        return np.stack([(ix + 0.5) * self.p.cell, (iy + 0.5) * self.p.cell], 1)

    # ---- planning ---------------------------------------------------------------
    def _plan(self, s_now, d_now):
        """Lateral offsets for the next `horizon` metres (dynamic programming)."""
        p = self.p
        H = len(self.plan_d)
        ss = (s_now + np.arange(H) * p.plan_ds) % self.L
        gi = np.round(ss / p.plan_ds).astype(int) % len(self.gs)
        ok = self.static_ok[gi]                          # (H, J)
        obs = self.obstacles()
        car = np.zeros_like(ok)
        depth = np.zeros(ok.shape)      # sideways overlap of the body with a car, in units of 2 cm
        margin = np.zeros(ok.shape)     # how far into the car_clear margin, 0..1 (1 = at the body)
        if len(obs):
            idx = self.g_idx[gi]
            th = np.arctan2(self.T[idx, 1], self.T[idx, 0])
            # only obstacles near the horizon
            box_lo = self.P[idx].min(0) - 0.4
            box_hi = self.P[idx].max(0) + 0.4
            obs = obs[np.all((obs >= box_lo) & (obs <= box_hi), axis=1)]
            if len(obs):
                for j, d in enumerate(self.offsets):
                    cx = self.P[idx, 0] + d * self.N[idx, 0]
                    cy = self.P[idx, 1] + d * self.N[idx, 1]
                    car[:, j] = _rect_hits(obs, cx, cy, th, p.half_len + p.car_clear,
                                           p.half_wid + p.car_clear)
                    if car[:, j].any():
                        m = car[:, j]
                        depth[m, j] = _rect_overlap(obs, cx[m], cy[m], th[m],
                                                    p.half_len, p.half_wid) / 0.02
                        margin[m, j] = np.minimum(1.0, _rect_overlap(
                            obs, cx[m], cy[m], th[m], p.half_len + p.car_clear,
                            p.half_wid + p.car_clear) / p.car_clear)
        # a margin-only touch costs car_cost; each 2 cm of real body overlap costs more on top,
        # so when a car can't be cleared the plan still moves toward its edge (with a flat
        # cost every touching offset looked equal and the plan drove through the middle)
        # inside the margin the cost grows toward the body, so the plan centres in a gap (a flat
        # cost let it pass 0.3 in from a car as readily as 1.9 in: sim of the run-12 layout)
        node = (p.w_centre * self.offsets[None, :] ** 2 + np.where(car, p.car_cost, 0.0)
                + p.car_cost * margin + p.car_hard_cost * depth)
        node = np.where(ok, node, np.inf)
        J = len(self.offsets)
        dd = self.offsets[None, :] - self.offsets[:, None]          # (prev, next)
        trans = p.w_smooth * (dd / p.plan_ds) ** 2 * p.plan_ds
        trans = np.where(np.abs(dd) <= p.slope * p.plan_ds + 1e-9, trans, np.inf)
        # start: the offset the rover is at now
        j0 = int(np.argmin(np.abs(self.offsets - np.clip(d_now, -p.max_offset, p.max_offset))))
        cost = np.full(J, np.inf)
        cost[j0] = 0.0
        back = np.zeros((H, J), int)
        for h in range(1, H):
            tot = cost[:, None] + trans                              # prev x next
            back[h] = np.argmin(tot, axis=0)
            cost = tot[back[h], np.arange(J)] + node[h]
        if not np.isfinite(cost).any():
            return None, True
        j = int(np.argmin(cost))
        path = [j]
        for h in range(H - 1, 0, -1):
            j = back[h, j]
            path.append(j)
        path.reverse()
        d = self.offsets[path]
        near = max(2, int(0.35 / p.plan_ds))               # only contact coming up soon counts
        touches = bool(car[np.arange(near), path[:near]].any())
        if touches:     # aims for car_clear, but slows to squeeze only within car_min_clear
            h = np.arange(near)
            k = self.g_idx[gi[h]]
            cx = self.P[k, 0] + d[:near] * self.N[k, 0]
            cy = self.P[k, 1] + d[:near] * self.N[k, 1]
            touches = bool(_rect_hits(obs, cx, cy, np.arctan2(self.T[k, 1], self.T[k, 0]),
                                      p.half_len + p.car_min_clear, p.half_wid + p.car_min_clear).any())
        return d, touches

    # ---- main step ----------------------------------------------------------------
    def step(self, pose, obstacle_pts, dt=0.1):
        """pose: rover centre (x, y, th). obstacle_pts: (N,2) world points from the LiDAR.
        Returns (vx_fwd, vy_left, wz, state, info) in the ROVER's frame."""
        p = self.p
        x, y, th = pose
        if self.laps_done >= p.laps:
            self.v = 0.0
            return 0.0, 0.0, 0.0, 'DONE', {'laps': self.laps_done, 'leg': None}
        lidar = (x + p.lidar_fwd * math.cos(th), y + p.lidar_fwd * math.sin(th))
        self._remember(np.asarray(obstacle_pts, float).reshape(-1, 2), lidar, pose)
        if self.pit is not None and self.wp_mode == 'turn' and not self._turn_still_clear(x, y, th):
            # a car mapped after the turn was planned is in the way (board, Nov 21: planned on a
            # partial view of a car, then drove into it): plan the turn again from here, or hand
            # back to the lane planner if there's none
            self.turn_replans += 1
            self.turn_plans.pop(self.turned, None)
            wps = self._corner_turn(self.turned, x, y)
            self.pit, self.wp_from, self.turn_from = wps, None, (x, y)
            if wps is None:
                self.after_turn = False
        if self.pit is not None:
            return self._pit_step(pose, dt)
        if self.start_leg:
            tx, _ = self._start_target(x, y)
            # out of the pit and lined up to miss any car ahead (or far enough): racing line
            if (y > Y_BOT_LINE + 0.10 and abs(tx - x) < 0.02) or y > Y_BOT_LINE + 0.30:
                self.start_leg = False
                self.k = self._project(x, y, None)
                # first plan starts where the rover really is (it may be well off the line to
                # miss a car), not from the empty plan, which pulled it back toward the car
                self.plan_d[:] = float((np.array([x, y]) - self.P[self.k]) @ self.N[self.k])
                self.plan_s0 = self.s[self.k]
            else:
                return self._start_step(pose, dt, tx)

        k_prev = self.k
        self.k = self._project(x, y, k_prev, back=not self.after_turn)
        if self.after_turn and (np.array([x, y]) - self.P[self.k]) @ self.T[self.k] > 0:
            self.after_turn = False                         # on the next straight now
        if k_prev is not None:
            ds = (self.s[self.k] - self.s[k_prev]) % self.L
            if ds > self.L / 2:
                ds -= self.L                                    # moved backwards a bit
            self.progress += ds
            self.laps_done = max(self.laps_done, int(self.progress // self.L))
        # the pit in lap pit_after, and again at the end of the last lap to finish parked in the bay
        last = self.pit_done and self.laps_done == p.laps - 1
        pit_lap = 0 < p.pit_after <= p.laps and (last or (not self.pit_done and self.laps_done == p.pit_after - 1))
        if pit_lap and self._leg(self.s[self.k]) == 2 and y < A.RAIL_Y0 + p.half_len - 0.01:
            # left lane, heading down, the front already below the rail end: cars sit above it,
            # so nothing is ahead. Straight down until the whole body is below them too, across
            # to the left opening, then in nose first (notebook sequence).
            D, U = -math.pi / 2, math.pi / 2
            x_in = (A.X0 + A.SEP_X0) / 2                  # middle of the left opening
            y_hold = A.RAIL_Y0 - p.half_len - p.car_clear
            ya, bx = p.pit_aisle_y, p.pit_bay_x
            x_turn = A.X1 - math.hypot(p.half_len, p.half_wid) - 0.065  # pivot clear of the wall
            self.pit = [(x, y_hold, D, 0), (x_in, y_hold, D, 0), (x_in, ya, D, 0), (bx, ya, D, 0),
                        (bx, p.pit_park_y, D, 1), (bx, ya, D, 0), (x_turn, ya, D, 0),
                        (x_turn, ya, U, 0), (START_X, ya, U, 0)]
            if last:
                self.pit = self.pit[:4] + [(bx, p.pit_park_y, D, 0)]   # in and parked: done
            self.wp_mode = 'pit'
            self.pit_v = self.v * self.T[self.k]           # board-frame velocity, ramped
            self.pit_t, self.wp_from = 0.0, None
            return self._pit_step(pose, dt)
        leg = self._leg(self.s[self.k])
        # pivot search: after one that found nothing, wait until the rover has moved 10 cm (board run
        # 11: a blocked lane made it search every scan, 6-7 s each on the Pi, and the rover crawled)
        tf = self.turn_fail
        if (p.pivot_turns and leg != self.turned and not (pit_lap and leg == 2)  # turn 2 of a pit lap is the pit
                and not (tf and tf[0] == leg and math.hypot(x - tf[1], y - tf[2]) < 0.10)):
            wps = self._corner_turn(leg, x, y)
            self.turn_fail = None if wps else (leg, x, y)
            self.turn_from = (x, y)
            if wps:
                self.pit, self.wp_mode, self.wp_k, self.turned = wps, 'turn', self.k, leg
                self.pit_v = self.v * self.T[self.k]
                self.pit_t, self.wp_from = 0.0, None
                return self._pit_step(pose, dt)
        s_now = self.s[self.k]
        e = np.array([x, y]) - self.P[self.k]
        d_now = float(e @ self.N[self.k])

        # start the new plan from where the previous plan says we should be now (keeps the
        # plan steady; the tracking controller takes care of the small error to it)
        adv = ((s_now - self.plan_s0) % self.L) if k_prev is not None else 0.0
        d_prev = float(np.interp(adv, np.arange(len(self.plan_d)) * p.plan_ds, self.plan_d))
        d_start = d_prev if abs(d_prev - d_now) < 0.10 else d_now
        plan, touches = self._plan(s_now, d_start)
        state = 'PATH'
        if plan is None:                     # no static-safe offsets at all (shouldn't happen)
            plan, touches = np.zeros(len(self.plan_d)), True
            state = 'BLOCKED'
        self.plan_d, self.plan_s0 = plan, s_now
        self.squeezing = touches

        # reference point a little ahead on the shifted path
        s_ref = (s_now + p.lead) % self.L
        kr = int(np.searchsorted(self.s, s_ref)) % len(self.P)
        d_ref = float(np.interp(p.lead, np.arange(len(plan)) * p.plan_ds, plan))
        ref = self.P[kr] + d_ref * self.N[kr]
        t_hat = self.T[kr]
        th_ref = math.atan2(t_hat[1], t_hat[0])

        # speed: slow for curves ahead, for sideways shifts, and when squeezing
        ahead = (self.k + np.arange(0, 30)) % len(self.P)      # next 0.3 m
        v_tgt = p.corner_speed if np.max(np.abs(self.K[ahead])) > 1e-6 else p.speed
        slope_ahead = np.max(np.abs(np.diff(plan[:6]))) / p.plan_ds if len(plan) > 1 else 0.0
        v_tgt = min(v_tgt, p.speed * (1.0 - 0.6 * min(1.0, slope_ahead / p.slope)))
        if touches:
            v_tgt = min(v_tgt, p.squeeze_speed)
            state = 'SQUEEZE'
        if self.progress + p.lead >= p.laps * self.L:      # finishing: brake to the line
            v_tgt = min(v_tgt, max(0.03, (p.laps * self.L - self.progress) * 1.5))
        dv = p.accel * dt
        self.v = min(self.v + dv, v_tgt) if v_tgt > self.v else max(self.v - 2 * dv, v_tgt)

        err = ref - np.array([x, y])
        err_perp = err - (err @ t_hat) * t_hat
        vb = self.v * t_hat + p.k_lat * err_perp
        c, s = math.cos(th), math.sin(th)
        vx = c * vb[0] + s * vb[1]
        vy = -s * vb[0] + c * vb[1]
        vy = max(-p.max_strafe, min(p.max_strafe, vy))
        # curvature feed-forward PREVIEWED ahead: the motors lag (~0.2-0.3 s), so start and end
        # turning a little early, or the rover overshoots out of every corner (it then swings
        # its nose into cars right after the turn)
        kp = (self.k + int(self.v * p.preview / 0.01)) % len(self.P)
        th_pre = math.atan2(self.T[kp, 1], self.T[kp, 0])
        wz = self.v * self.K[kp] + p.k_head * wrap(th_ref - th) + p.k_pre * wrap(th_pre - th_ref)
        wz = max(-p.max_wz, min(p.max_wz, wz))
        # big heading error (start, after a bump): turn mostly in place
        if abs(wrap(th_ref - th)) > math.radians(35):
            vx, vy = 0.3 * vx, 0.3 * vy
        leg = self._leg(s_now)
        info = {'laps': self.laps_done, 'leg': leg, 'offset': round(d_ref, 3),
                'progress': round(self.progress, 2), 'obstacles': int((self.grid >= p.hits).sum())}
        return float(vx), float(vy), float(wz), state, info

    def _start_target(self, x, y):
        """x to drive up the right lane at after leaving the start box: the one closest to the
        opening's centre whose body misses every mapped car in the next 0.8 m (with car_clear if
        there is room). A car just past the opening was hit on every start before (Nov 17): the
        start leg drove straight at it and the planner took over 4 cm before it.
        Returns (x, y of the nearest car in the way at the current x, or None)."""
        p = self.p
        o = self.obstacles()
        o = o[(o[:, 1] > y - p.half_len) & (o[:, 1] < y + 0.8) & (o[:, 0] > A.RAIL_X)]
        if not len(o):
            return self.start_x, None
        xs = np.arange(A.RAIL_X + A.RAIL_HALF + p.half_wid + p.wall_clear,
                       A.X1 - p.half_wid - p.wall_clear + 1e-9, 0.005)
        gap = np.min(np.abs(o[None, :, 0] - xs[:, None]), axis=1) - p.half_wid
        tx = float(xs[np.argmax(gap)])                   # nothing clears it: the most room
        for need in (p.car_clear, 0.0):
            ok = gap >= need
            if ok.any():
                tx = float(xs[ok][np.argmin(np.abs(xs[ok] - self.start_x))])
                break
        ahead = o[np.abs(o[:, 0] - x) < p.half_wid + p.car_clear, 1]
        return tx, (float(ahead.min()) if len(ahead) else None)

    def _start_step(self, pose, dt, tx=None):
        """Up out of the start box through the right-hand pit opening, then sideways to tx
        (clear of any car ahead), slowing or stopping so the sideways move is done before it."""
        p = self.p
        x, y, th = pose
        dv = p.accel * dt
        self.start_t += dt
        y_out = A.Y_SEP + A.T + p.half_len + 0.01         # body clear of the pit separator
        tx = self.start_x if tx is None else tx
        v_tgt = p.speed
        if abs(tx - x) > 0.02:
            v_tgt = p.squeeze_speed if y > y_out - 0.04 else p.speed
            _, car_y = self._start_target(x, y)
            # brake for the car only once the body is out and can strafe: stopping below y_out
            # (Nov 20, after the pit) waited forever, as the sideways move never started there
            if car_y is not None and y > y_out:
                room = car_y - p.half_len - p.car_clear - y - 0.03
                v_tgt = min(v_tgt, max(0.0, room) * p.max_strafe / abs(tx - x))
        if self.start_t < p.start_wait:
            v_tgt = 0.0
        self.v = min(self.v + dv, v_tgt) if v_tgt > self.v else max(self.v - 2 * dv, v_tgt)
        err_x = (tx if y > y_out else self.start_x) - x
        lat = p.k_lat * err_x
        if abs(err_x) > 0.02:   # 1-2 cm off asked for 0.03 m/s, which the motors ignore: sim stalled 140 s
            lat = math.copysign(max(abs(lat), p.wp_min_speed), err_x)
        vb = np.array([max(-p.max_strafe, min(p.max_strafe, lat)), self.v])
        c, s = math.cos(th), math.sin(th)
        vx = c * vb[0] + s * vb[1]
        vy = -s * vb[0] + c * vb[1]
        wz = max(-p.max_wz, min(p.max_wz, p.k_head * wrap(math.pi / 2 - th)))
        if abs(wrap(math.pi / 2 - th)) > math.radians(25):
            vx, vy = 0.3 * vx, 0.3 * vy
        return float(vx), float(vy), float(wz), 'START', {'laps': 0, 'leg': 'start', 'offset': 0.0,
                                                          'progress': 0.0, 'obstacles': 0}

    def _corner_turn(self, i, x, y):
        """Waypoints for a 90-degree pivot turn at corner i (the end of leg i), or None (not close
        yet, or no clear pivot point: then the rounded line as before).
        Pivot point: near the lane-centre corner, its turning circle clear of walls, rail and cars,
        reachable in a straight line with the heading held (or strafe first, then straight), and
        preferably with the next straight clear of cars."""
        p = self.p
        a, b = AXES[i], AXES[(i + 1) % 4]
        pos = np.array([x, y])
        c0 = np.array(CORNERS[i][0], float)
        if (c0 - pos) @ a > p.turn_trigger:
            return None
        r = math.hypot(p.half_len, p.half_wid) + 0.015        # corner sweep when pivoting
        # u along a (= the out-lane position), w along b (later along the next straight is fine).
        # Corner 3 (bottom right): pivot before the LiDAR passes the separator's end. Facing the
        # right wall past it, it sees only that wall, so y drifts (sim, Nov 20: 10-30 cm). After
        # the pivot it strafes into the lane facing up.
        u_lo, u_hi = (-0.30, -0.22) if i == 3 else (-0.15, 0.15)
        uu, ww = np.meshgrid(np.arange(u_lo, u_hi + 1e-9, 0.015), np.arange(-0.15, 0.451, 0.015))
        uu, ww = uu.ravel(), ww.ravel()
        C = c0 + uu[:, None] * a + ww[:, None] * b             # u: along a (= out-lane position)
        ok = np.min(np.hypot(C[:, None, 0] - STATIC_PTS[None, :, 0],
                             C[:, None, 1] - STATIC_PTS[None, :, 1]), axis=1) > r
        if i == 0:
            # facing up into the top wall at the top-right pivot, the LiDAR was 9.5 cm from it, under
            # its 12 cm minimum range: that wall vanished from the scan, little else was in view, and
            # the pose drifted 13 cm (sim, Nov 21). Keep it 15 cm away. (At the top-left the top wall
            # stays in view beside the rover, and the wall-side pivot there is needed for car B.)
            ok &= A.Y_TOP - (C[:, 1] + p.lidar_fwd) > 0.15
        if not ok.any():
            return None
        # nearest the rover's own line, not the lane centre (Bowen, Nov 21: it moved to the wall side
        # for one car by the rail, then the turn pulled it back to the middle, next to the second one)
        w_now = float((pos - c0) @ b)
        C, cost = C[ok], (np.abs(uu) + np.abs(ww - p.pivot_follow * w_now))[ok]
        near = np.hypot(*(STATIC_PTS - (c0 + pos) / 2).T) < np.hypot(*(c0 - pos)) / 2 + 0.9
        self._static, self._memo = STATIC_PTS[near], {}
        o = self.obstacles()
        o = o[np.hypot(o[:, 0] - c0[0], o[:, 1] - c0[1]) < 1.2] if len(o) else o
        th_a, th_b = math.atan2(a[1], a[0]), math.atan2(b[1], b[0])
        if len(o):
            dmin = np.min(np.hypot(C[:, None, 0] - o[None, :, 0], C[:, None, 1] - o[None, :, 1]), axis=1)
            # next straight: body along b for 0.4 m from the pivot
            ex = np.zeros(len(C))
            for t in (0.15, 0.3, 0.45):     # graded: inside car_clear costs some, inside min more
                q = C + t * b
                for m, w in ((p.car_clear, 0.25), (p.car_min_clear, 0.5)):
                    ex += w * _rect_hits(o, q[:, 0], q[:, 1], np.full(len(C), th_b), p.half_len, p.half_wid + m)
            cost = cost + ex
            # and with room to spare from cars where there is some: the real car reaches past its
            # mapped faces (run 16 pivoted 1 in from one's mapped corner and hit it)
            cost = cost + p.pivot_room * np.clip(r + 0.08 - dmin, 0.0, None)
        else:
            dmin = np.full(len(C), np.inf)
        cost = cost + np.where((C - pos) @ a < 0.0, 10.0, 0.0)   # don't go back

        S_STEP = 0.04

        def clear_seg(p0, p1, clear):
            return self._sweep_clear(p0, p1, th_a, o, clear)

        def lane_path(lb, end, c, clear):
            """Straight on for s, strafe to lane position lb, straight on to `end` (along a), then to c
            (c None: just reach `end`). The earliest strafe point that works. Board, Nov 21: with a car
            on the rail side and one on the wall side further up, strafing at once clipped the first
            and strafing at the end drove into the second; the gap between them was never tried."""
            dl = lb - pos @ b
            for s_ in np.arange(0.0, max(0.0, end - 0.02) + 1e-9, S_STEP):
                p1 = pos + s_ * a
                if s_ > 0 and not clear_seg(pos, p1, clear):
                    return None                                 # blocked further on in this lane
                p2 = p1 + dl * b
                p3 = p2 + (end - s_) * a
                if clear_seg(p1, p2, clear) and clear_seg(p2, p3, clear) and (c is None or clear_seg(p3, c, clear)):
                    return ([pos, p1] if s_ > 0 else [pos]) + [p2, p3] + ([c] if c is not None else [])
            return None

        def first_clear(c, lanes, clear):
            end = float((c - pos) @ a)
            for path in ([pos, c], [pos, pos + ((c - pos) @ b) * b, c],   # straight; strafe first
                         [pos, pos + end * a, c]):                        # straight past a car, then strafe
                if all(clear_seg(path[k], path[k + 1], clear) for k in range(len(path) - 1)):
                    return path
            for lb in lanes:   # or strafe (where there's room) to a lane position clear of the cars
                path = lane_path(lb, end, c, clear)
                if path:
                    return path
            return None

        found = None
        if i in self.turn_plans:                 # the turn that worked last lap, if still clear
            c, lb = self.turn_plans[i]
            dc = np.min(np.hypot(*(o - c).T)) if len(o) else np.inf
            for clear in (p.car_clear, p.car_min_clear, 0.01):
                if found is None and (c - pos) @ a >= 0.0 and dc > r + clear:
                    path = first_clear(c, [] if lb is None else [lb], clear)
                    found = path and (c, path)
        # lane positions (along b) for the strafe-past-a-car approach, 0.5 cm apart (gaps can be 1 cm
        # wide), kept only if the rover can get there somewhere and drive on at least to the nearest
        # pivot point: checked once here, so a blocked lane ends the search quickly
        reach = max(0.0, float(np.min((C - pos) @ a)))
        lanes = [pos @ b + dl for dl in (sorted(np.arange(-0.30, 0.301, 0.005), key=abs) if found is None else [])
                 if lane_path(pos @ b + dl, reach, None, 0.01)]
        for clear in (p.car_clear, p.car_min_clear, 0.01):
            for j in np.argsort(np.where(dmin > r + clear, cost, np.inf))[:40]:
                if found is not None or not dmin[j] > r + clear:
                    break
                path = first_clear(C[j], lanes, clear)
                found = path and (C[j], path)
        self._memo = None
        if not found:
            return None
        c, path = found
        self.turn_plans[i] = (c, float(path[-3] @ b) if len(path) >= 4 else None)
        wps = [(float(q[0]), float(q[1]), th_a, 0) for q in path[1:]]
        wps.append((float(c[0]), float(c[1]), th_b, 0))
        if i == 3:
            self._memo = {}
            wps.append(self._exit_strafe(c, c0, a, b, th_b, o))
            self._memo = None
        return wps

    def _turn_still_clear(self, x, y, th):
        """The rest of the planned turn, along its planned lines (not from wherever the rover is
        now: it is never exactly on them), still has no mapped car inside the body's path. Checked
        with no margin: a 1 cm margin from the rover's own position re-planned turns all the time
        near cars, from worse spots (sim, Nov 21)."""
        o = self.obstacles()
        if not len(o):
            return True
        r = math.hypot(self.p.half_len, self.p.half_wid) + 0.015
        prev = np.array(self.wp_from if self.wp_from is not None else self.turn_from)
        for k, w in enumerate(self.pit):
            q = np.array(w[:2])
            if np.hypot(*(q - prev)) > 0.005 and not self._sweep_clear(prev, q, w[2], o, 0.0):
                return False
            if k and abs(wrap(w[2] - self.pit[k - 1][2])) > 0.01 and np.min(np.hypot(*(o - q).T)) < r + self.p.recheck_margin:
                return False                                     # the pivot's turning circle
            prev = q
        return True

    def _exit_strafe(self, c, c0, a, b, th_b, o):
        """After an early pivot: sideways (along a, facing b) to the lane position nearest the
        lane centre whose next 0.45 m is clear of cars."""
        p = self.p
        for ue in sorted(np.arange(-0.15, 0.151, 0.015), key=abs):
            q = c + ((c0 + ue * a - c) @ a) * a
            if (self._sweep_clear(c, q, th_b, o, p.car_min_clear)
                    and self._sweep_clear(q, q + 0.45 * b, th_b, o, p.car_clear)):
                return (float(q[0]), float(q[1]), th_b, 0)
        q = c + ((c0 - c) @ a) * a
        return (float(q[0]), float(q[1]), th_b, 0)

    def _sweep_clear(self, p0, p1, th, o, clear):
        """Body at heading th moved in a straight line p0 -> p1 misses walls, rail and the cars o.
        Inside a pivot search, results are remembered (many approach paths share segments) and only
        the walls near the corner are checked."""
        memo = getattr(self, '_memo', None)
        key = (round(p0[0], 3), round(p0[1], 3), round(p1[0], 3), round(p1[1], 3), round(th, 3), clear)
        if memo is not None and key in memo:
            return memo[key]
        ok = self._sweep(p0, p1, th, o, clear, self._static if memo is not None else STATIC_PTS)
        if memo is not None:
            memo[key] = ok
        return ok

    def _sweep(self, p0, p1, th, o, clear, static):
        p = self.p
        n = max(2, int(np.hypot(*(p1 - p0)) / 0.02) + 1)
        q = p0 + np.linspace(0, 1, n)[:, None] * (p1 - p0)
        th = np.full(n, th)
        if _rect_hits(static, q[:, 0], q[:, 1], th, p.half_len + p.wall_clear,
                      p.half_wid + p.wall_clear).any():
            return False
        return not (len(o) and _rect_hits(o, q[:, 0], q[:, 1], th, p.half_len + clear,
                                           p.half_wid + clear).any())

    def _pit_step(self, pose, dt):
        """Pit stop: straight moves between waypoints (x, y, heading, park), holding the heading;
        a waypoint with a new heading turns in place. Ends below the right-hand opening facing the
        course and hands over to the start leg, which drives out and joins the racing line."""
        p = self.p
        x, y, th = pose
        tx, ty, hd, park = self.pit[0]
        d = np.array([tx - x, ty - y])
        dist = float(np.hypot(*d))
        state = 'PIT' if self.wp_mode == 'pit' else 'TURN'
        nxt = self.pit[1] if len(self.pit) > 1 else None
        # stop at a waypoint before a pivot, where the direction of travel changes (rolling
        # through, the motor lag carried a strafe 2.5 cm past its line, onto the rail: sim, Nov 21),
        # in the bay, and at the end; drive through the rest
        stop = (park or nxt is None or abs(wrap(nxt[2] - hd)) > 0.01 or abs(wrap(hd - th)) > 0.1
                or abs(wrap(math.atan2(nxt[1] - ty, nxt[0] - tx) - math.atan2(d[1], d[0]))) > 0.3)
        passed = not stop and dist < p.wp_tol
        # pivot points, the bay and the finish are exact: a pivot's turning circle has only 1.5 cm to
        # spare from the walls (2 cm let it touch the top wall, sim, Nov 21). Other stops take 2 cm:
        # the next move steers back onto its line (exact everywhere made it creep and stall)
        tol = 0.012 if park or nxt is None or abs(wrap(nxt[2] - hd)) > 0.01 else p.wp_tol
        # once the bay stop has started, stay stopped: the pose wobbles about 1 cm in the bay and
        # dropped in and out of tolerance, so 2 s took 4.3 s (board run 12)
        if passed or (park and self.pit_t > 0) or (dist < tol and abs(wrap(hd - th)) < 0.05):
            if park and self.pit_t < p.pit_wait:
                self.pit_t += dt                            # stopped in the bay
                state = 'PIT_STOP'
            else:
                self.wp_from = self.pit.pop(0)[:2]          # the next move follows the line from here
                if not self.pit and self.wp_mode == 'turn':    # past the car, turned: the line again
                    self.pit = None
                    k0, self.k = self.wp_k, self._project(x, y, None)
                    for _ in range(60):                     # past the rest of the rounded corner
                        if abs(self.K[self.k]) < 1e-6:
                            break
                        self.k = (self.k + 1) % len(self.P)
                    self.progress += (self.s[self.k] - self.s[k0]) % self.L
                    self.plan_d[:] = float((np.array([x, y]) - self.P[self.k]) @ self.N[self.k])
                    self.plan_s0 = self.s[self.k]
                    self.v, self.after_turn = 0.0, True
                    return 0.0, 0.0, 0.0, 'TURN', {'laps': self.laps_done, 'leg': 1, 'offset': 0.0,
                                                   'progress': round(self.progress, 2),
                                                   'obstacles': int((self.grid >= p.hits).sum())}
                if not self.pit and self.pit_done:          # parked after the last lap
                    self.pit, self.laps_done, self.progress = None, p.laps, p.laps * self.L
                    self.v = 0.0
                    return 0.0, 0.0, 0.0, 'DONE', {'laps': self.laps_done, 'leg': None}
                if not self.pit:                            # below the right opening: drive out
                    self.pit, self.pit_done = None, True
                    # lap 2 ends at the pit (it replaces turn 2): lap 3 is a full lap from here
                    self.progress = p.pit_after * self.L
                    self.laps_done = p.pit_after
                    self.start_leg, self.start_t, self.v, self.turned = True, p.start_wait, 0.0, 3
                    return self._start_step(pose, dt)
        # straight ahead at cruise speed; strafes and the pit at pit_speed
        fwd = abs(d @ np.array([math.cos(th), math.sin(th)])) > 0.9 * dist
        v_max = p.turn_speed if (self.wp_mode == 'turn' and fwd) else p.pit_speed
        v_end = 0.0 if stop else v_max
        want = (d / dist * min(v_max, max(v_end, p.wp_min_speed, 2.0 * dist))
                if dist > 0.004 and state != 'PIT_STOP' else np.zeros(2))
        if self.wp_from is not None and want.any():
            # back onto the line from the last waypoint (aiming at the end alone, a stop 1 cm off the
            # lane line stayed 1 cm off it past the car, and the lag carried a strafe an inch past its
            # line onto the rail: sim of the run-12 layout)
            seg = np.array([tx, ty]) - np.array(self.wp_from)
            if np.hypot(*seg) > 0.05:
                u = seg / np.hypot(*seg)
                e = np.array([x, y]) - np.array(self.wp_from)
                e = e - (e @ u) * u
                corr = -p.k_lat * e
                n_c = float(np.hypot(*corr))
                want = want + (corr * 0.08 / n_c if n_c > 0.08 else corr)
        dv = want - self.pit_v
        n = float(np.hypot(*dv))
        lim = 2 * p.accel * dt
        self.pit_v = self.pit_v + (dv * lim / n if n > lim else dv)
        c, s = math.cos(th), math.sin(th)
        vx = c * self.pit_v[0] + s * self.pit_v[1]
        vy = -s * self.pit_v[0] + c * self.pit_v[1]
        wz = max(-p.max_wz_wp, min(p.max_wz_wp, p.k_head_wp * wrap(hd - th)))
        self.v = 0.0
        return float(vx), float(vy), float(wz), state, {'laps': self.laps_done, 'leg': self.wp_mode,
                                                        'offset': 0.0, 'progress': round(self.progress, 2),
                                                        'obstacles': int((self.grid >= p.hits).sum())}

    def _leg(self, s):
        """0 right lane, 1 top crossing, 2 left lane, 3 pit-side crossing."""
        x, y = self.P[int(np.searchsorted(self.s, s)) % len(self.P)]
        if y > Y_TOP_LINE - 0.12:
            return 1
        if y < Y_BOT_LINE + 0.12:
            return 3
        return 0 if x > A.RAIL_X else 2


class SpeedGain:
    """Learns how fast the rover really moves per unit of command (uncalibrated, non-linear
    motors), from consecutive localized poses, so commands can be scaled to get the planned
    speed. scale = (translation gain, rotation gain); send planned / gain."""

    def __init__(self, rate=0.05, lo=0.4, hi=3.0):
        self.rate, self.lo, self.hi = rate, lo, hi
        self.t, self.r = 1.0, 1.0

    def update(self, before, after, planned, dt, lidar_fwd):
        if before is None or after is None or dt <= 0:
            return
        vx, vy, wz = planned
        moved = math.hypot(after[0] - before[0], after[1] - before[1]) / dt
        sp = math.hypot(vx, vy + wz * lidar_fwd)
        if sp > 0.06:
            g = moved / (sp / self.t)
            self.t += self.rate * (min(self.hi, max(self.lo, g)) - self.t)
        turned = abs(wrap(after[2] - before[2])) / dt
        if abs(wz) > 0.4:
            g = turned / (abs(wz) / self.r)
            self.r += self.rate * (min(self.hi, max(self.lo, g)) - self.r)

    def scale(self, cmd):
        vx, vy, wz = cmd
        return vx / self.t, vy / self.t, wz / self.r
