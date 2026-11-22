"""Demo rubric helpers: localization vs a measured spot, the car check, the trial log."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import sim_arena as S  # noqa: E402
from rover_bringup import arena as A  # noqa: E402
from rover_bringup import demo_trials as D  # noqa: E402


def scan(centre, segs, noise=0.005):
    x, y, th = centre
    lx, ly = x + S.LIDAR_FWD * math.cos(th), y + S.LIDAR_FWD * math.sin(th)
    ang = np.radians(np.arange(-75, 75.01, 0.5))
    r = S.ray_cast(lx, ly, ang + th, segs) + np.random.default_rng(1).normal(0, noise, len(ang))
    ok = np.isfinite(r)
    return np.stack([r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], 1), (lx, ly, th)


def test_localize_finds_the_true_spot_from_a_tape_measure_guess():
    true = (A.LANE_L, 1.50, -math.pi / 2)
    pts, _ = scan(true, A.WALLS)
    guess = (true[0] + 0.03, true[1] - 0.04, true[2] + math.radians(4))   # measuring error
    est, q, err = D.localize(pts, guess)
    assert q > 0.8 and math.hypot(est[0] - true[0], est[1] - true[1]) < 0.01
    assert abs(err - math.hypot(0.03, 0.04)) < 0.01


def test_car_in_view_ignores_lane_walls_and_sees_a_car_inside_24_in():
    pose = (A.LANE_R, 1.10, math.pi / 2)
    car = S.box(A.LANE_R, 1.10 + 0.102 + 0.45, *S.CAR, 0.0)          # 45 cm ahead of the LiDAR
    pts, lp = scan(pose, A.WALLS + car)
    r = D.car_in_view(pts, lp)
    assert r is not None and abs(r - (0.45 - S.CAR[1] / 2)) < 0.02
    pts, lp = scan(pose, A.WALLS)
    assert D.car_in_view(pts, lp) is None                               # walls only
    far = S.box(A.LANE_R, 1.10 + 0.102 + 0.80, *S.CAR, 0.0)
    pts, lp = scan(pose, A.WALLS + far)
    assert D.car_in_view(pts, lp) is None                               # beyond 24 in


def test_trial_log_rates_and_export(tmp_path):
    log = D.TrialLog(str(tmp_path / 't.json'))
    for ok in (True, True, False):
        log.add('P3', ok, truth=1, read=1 if ok else 2)
    log.undo('P3')
    s = {r['id']: r for r in D.TrialLog(str(tmp_path / 't.json')).summary()}
    assert s['P3']['done'] == 2 and s['P3']['rate'] == 1.0 and s['P3']['met'] is None
    assert len(s) == 12 and 'window.DEMO_RESULTS' in D.export_js(list(s.values()))


def test_green_flag_fraction_sees_green_only_in_its_region():
    from rover_bringup import camera_vision as cv
    rgb = np.full((240, 320, 3), 200, np.uint8)               # grey-white board
    rgb[150:, :, :] = (220, 40, 40)                           # a red car low in the picture
    _, U, V = cv.rgb_to_yuv(rgb)
    assert cv.green_fraction(U, V) == 0.0
    rgb[10:60, 100:220] = (20, 160, 60)                       # green flag, raised into the top
    _, U, V = cv.rgb_to_yuv(rgb)
    assert abs(cv.green_fraction(U, V) - 50 * 120 / (96 * 320)) < 0.005   # flag area / top 40%


def test_lidar_flag_zone_sees_a_lowered_flag_only():
    import numpy as np
    course = np.array([[1.8, y] for y in np.linspace(-0.1, 0.1, 20)])      # course ahead, 1.8 m
    sides = np.array([[0.1, 0.19], [0.2, -0.19], [0.15, 0.2]])             # start opening sides
    flag = np.array([[0.08, y] for y in np.linspace(-0.04, 0.04, 9)])      # flag down, ~3 in ahead
    assert D.flag_points(np.vstack([course, sides])) == 0
    assert D.flag_points(np.vstack([course, sides, flag])) == 9
