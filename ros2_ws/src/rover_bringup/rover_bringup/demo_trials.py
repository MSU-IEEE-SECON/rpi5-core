"""Demonstration rubric (fixed, Nov 2026): the 12 requirements, a trial log, and the measurements
the dashboard makes for them. No ROS, so it can be tested off the robot.

Trials are kept in ~/rover_data/trials.json: {req_id: [{"ok": bool, "t": unix time, ...data}]}.
"""
import json
import math
import os
import time

import numpy as np

from rover_bringup import arena as A

IN = 0.0254
TRIALS = os.path.expanduser(os.path.join(os.environ.get('ROVER_DATA', '~/rover_data'), 'trials.json'))

# id, subsystem, requirement (rubric wording), trials planned, pass rate needed, how it is recorded
REQS = [
    ('A1', 'Autonomy', 'Navigates around objects and walls while avoiding collisions in >= 80% of runs '
     'on the competition board.', 20, 0.80, 'lap'),
    ('A2', 'Autonomy', 'Navigates to the pit stop correctly in >= 80% of runs on the competition board '
     '(same runs as A1).', 20, 0.80, 'lap'),
    ('A3', 'Autonomy', 'Localizes with an accuracy of 2 in >= 80% of the time on the competition board.',
     13, 0.80, 'loc'),
    ('P1', 'Perception', 'The LiDAR detects each toy car within 24 in and +/-75 deg of the heading in '
     '>= 80% of scans.', 20, 0.80, 'detect'),
    ('P2', 'Perception', 'From the start box, starts moving within 3.0 s of the start flag being raised '
     'in >= 80% of trials.', 10, 0.80, 'flag'),
    ('P3', 'Perception', 'The camera reads the AprilTag within 16 in with >= 80% accuracy '
     '(7 trials of each tag).', 21, 0.80, 'tag'),
    ('D1', 'Drivetrain', 'Fast enough to finish within 2:45 at least 80% of the time (3 manual laps '
     '+ 30 s for the tire change).', 20, 0.80, 'laptime'),
    ('D2', 'Drivetrain', 'Maneuvers through the 15 in gap at both turns without hitting walls or '
     'dividers at least 80% of the time.', 20, 0.80, 'pf'),
    ('D3', 'Drivetrain', 'Maneuvers around a legally placed obstacle without contact at least 80% of '
     'the time (cycle all zones).', 20, 0.80, 'pf'),
    ('R1', 'Articulation', 'Picks up a tire within 15 s with at least 80% accuracy.', 20, 0.80, 'timed15'),
    ('R2', 'Articulation', 'Places a tire within 15 s with at least 80% accuracy.', 20, 0.80, 'timed15'),
    ('R3', 'Articulation', 'Raises the flag within 3 s with 95% accuracy.', 20, 0.95, 'timed3'),
]
REQ = {r[0]: r for r in REQS}
LOC_TOL = 2 * IN           # A3
DETECT_R = 24 * IN         # P1
DETECT_DEG = 75.0
FIRST_SEEN_IN = 22.0       # P1: the car must be seen first at 22 in or more (placed past 24 in)
FLAG_S = 3.0               # P2
FLAG_ZONE = (0.05, 0.30, 0.06)   # P2 LiDAR flag: lowered = points 5-30 cm ahead of the LiDAR, within 6 cm of its axis
LAPTIME_S = 165.0          # D1: 2:45, including the 30 s tire change
TIRE_S = 30.0


class TrialLog:
    def __init__(self, path=TRIALS):
        self.path = path
        try:
            with open(path) as f:
                self.d = json.load(f)
        except (OSError, ValueError):
            self.d = {}

    def _save(self):
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        tmp = self.path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.d, f, indent=1)
        os.replace(tmp, self.path)

    def add(self, req, ok, **data):
        if req not in REQ:
            raise KeyError(req)
        self.d.setdefault(req, []).append(dict(data, ok=bool(ok), t=round(time.time(), 1)))
        self._save()

    def undo(self, req):
        if self.d.get(req):
            self.d[req].pop()
            self._save()

    def summary(self):
        out = []
        for rid, sub, text, n, need, kind in REQS:
            tr = self.d.get(rid, [])
            k = sum(t['ok'] for t in tr)
            rate = k / len(tr) if tr else None
            out.append({'id': rid, 'subsystem': sub, 'text': text, 'planned': n, 'need': need, 'kind': kind,
                        'done': len(tr), 'passed': k, 'rate': None if rate is None else round(rate, 3),
                        'met': None if len(tr) < n else rate >= need, 'trials': tr})
        return out


def export_js(summary):
    """The website's assets/demo_results.js: the results without the per-trial details."""
    slim = [{k: v for k, v in r.items() if k not in ('trials', 'text')} for r in summary]
    return ('// Written by the rover dashboard (Demo page, "Export for website"), '
            + time.strftime('%Y-%m-%d %H:%M') + '\nwindow.DEMO_RESULTS = '
            + json.dumps({'updated': time.strftime('%Y-%m-%d'), 'reqs': slim}) + ';\n')


# ---- A3: LiDAR position vs the tape measure ---------------------------------------
def localize(pts, measured, lidar_fwd=0.102, loc=None):
    """pts: LiDAR points, rover-aligned frame (x forward, y left). measured: rover centre
    (x m, y m, heading rad) from the tape measure. The search starts near it (the board looks
    the same turned 180 deg, so a hint is needed) and the result is the LiDAR's own estimate.
    Returns (estimated centre pose, match quality, position error m)."""
    loc = loc or A.Localizer()
    pts = np.asarray(pts, float).reshape(-1, 2)
    x, y, th = measured
    lx, ly = x + lidar_fwd * math.cos(th), y + lidar_fwd * math.sin(th)
    d = math.degrees(th)
    pose, q = loc.global_search(pts, (lx - 0.2, lx + 0.2), (ly - 0.2, ly + 0.2), (d - 20, d + 20),
                                step=0.04, th_step=4.0)
    if pose is None:
        return None, 0.0, None
    pose, q = loc.icp(pts, pose)
    c = (pose[0] - lidar_fwd * math.cos(pose[2]), pose[1] - lidar_fwd * math.sin(pose[2]), pose[2])
    return c, q, math.hypot(c[0] - x, c[1] - y)


# ---- P1: is a car in the LiDAR's view within 24 in? --------------------------------
def car_in_view(pts, lidar_pose=None, loc=None, min_pts=3):
    """Nearest range (m) of non-wall LiDAR points within 24 in and +/-75 deg, or None.
    With the LiDAR's board pose, points within 4 cm of a wall are not counted (on the board the
    lane walls are inside 24 in); without it, every point counts (open floor)."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    if not len(pts):
        return None
    r = np.hypot(pts[:, 0], pts[:, 1])
    keep = (r <= DETECT_R) & (np.abs(np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))) <= DETECT_DEG)
    if lidar_pose is not None and keep.any():
        x, y, th = lidar_pose
        c, s = math.cos(th), math.sin(th)
        world = pts[keep] @ np.array([[c, s], [-s, c]]) + [x, y]
        _, _, dn = (loc or A.Localizer())._match(world)
        k = np.flatnonzero(keep)
        keep[k[dn < 0.04]] = False
    return float(r[keep].min()) if keep.sum() >= min_pts else None


# ---- P2: is the start flag lowered in front of the LiDAR? -------------------------------
def flag_points(pts, zone=FLAG_ZONE):
    """Number of LiDAR points (x forward, y left, m) in the flag zone straight ahead.
    From the start box the next thing ahead is ~1.8 m away and the start opening's sides are
    ~19 cm to each side, so only a lowered flag (or a hand) lands here."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    x0, x1, hw = zone
    return int(((pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (np.abs(pts[:, 1]) <= hw)).sum())
