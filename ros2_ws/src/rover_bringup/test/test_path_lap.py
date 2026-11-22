"""Racing-line planner: the loop clears every wall, and the plan steps around a car."""
import math

import numpy as np

from rover_bringup import arena as A
from rover_bringup import path_lap as PL


def test_racing_line_clears_static_geometry_everywhere():
    pl = PL.PathLap()
    j0 = int(np.argmin(np.abs(pl.offsets)))
    assert pl.static_ok[:, j0].all()                 # centre line is always legal
    assert 3.0 < pl.L < 4.0                          # one lap is ~3.5 m


def test_plan_shifts_around_a_car_and_back():
    pl = PL.PathLap()
    # a car on the rail side of the right lane, 0.5 m ahead of a rover heading up the lane
    car = np.array([[x, y] for x in np.arange(0.70, 0.80, 0.01) for y in np.arange(1.50, 1.63, 0.01)])
    pose = (A.LANE_R, 1.00, math.pi / 2)
    pl.reset(pose)
    for _ in range(4):
        pl._remember(car, (A.LANE_R, 1.13))
    vx, vy, wz, state, info = pl.step(pose, car)
    d = pl.plan_d
    assert state in ('PATH', 'SQUEEZE')
    beside = d[int(0.55 / pl.p.plan_ds)]             # planned offset next to the car
    assert beside < -0.05                            # moved right (away from the rail)
    assert abs(d[-1]) < 0.03                         # and back to the line afterwards


def test_unavoidable_car_is_skimmed_not_driven_through():
    """A car too close to the lane centre to clear: the plan must still move toward its
    edge (least overlap), not stay on the line because every touching offset costs the same."""
    pl = PL.PathLap()
    # right lane heading up: + offset = toward the rail (-x). Car 3 cm toward the rail.
    cx = A.LANE_R - 0.03
    car = np.array([[x, y] for x in np.arange(cx - 0.045, cx + 0.046, 0.01)
                    for y in np.arange(1.40, 1.53, 0.01)])
    pose = (A.LANE_R, 1.00, math.pi / 2)
    pl.reset(pose)
    for _ in range(4):
        pl._remember(car, (A.LANE_R, 1.10))
    pl.step(pose, car)
    beside = pl.plan_d[int(0.45 / pl.p.plan_ds)]
    assert beside < -0.10                            # pressed to the wall side, not ~0


def test_start_waits_then_steers_around_a_car_past_the_opening():
    """A car straight ahead of the pit opening (hit on every start on Nov 17): the rover first
    stands still to map it, then the start leg picks a lane x clear of it and slows down."""
    pl = PL.PathLap()
    pose = (PL.START_X, 0.52, math.pi / 2)
    pl.reset(pose)
    car = np.array([[x, y] for x in np.arange(0.975, 1.066, 0.01) for y in np.arange(1.19, 1.32, 0.01)])
    vx, _, _, state, _ = pl.step(pose, car)
    assert state == 'START' and vx < 0.01            # waiting for the map
    for _ in range(4):
        pl.step(pose, car)
    tx, car_y = pl._start_target(PL.START_X, 0.95)
    assert tx < 0.975 - pl.p.half_wid - pl.p.car_clear + 1e-6   # rail side, body + margin clear
    assert car_y is not None and abs(car_y - 1.19) < 0.02
    # just out of the pit with the car 15 cm ahead and 20 cm to move sideways: nearly stopped
    pl.v = 0.2
    vx, vy, _, state, _ = pl.step((PL.START_X, 0.90, math.pi / 2), car)
    assert state == 'START' and vy > 0.05 and pl.v < 0.2


def test_pit_stop_in_lap_two_enters_left_parks_in_bay_two_and_exits_right():
    """Notebook sequence (Nov 20): in lap 2, instead of turn 2, in nose first through the left
    opening, 2 s in bay 2, pivot, out through the right opening for lap 3."""
    pl = PL.PathLap()
    pose = [A.LANE_L, 1.40, -math.pi / 2]
    pl.reset(tuple(pose))
    pl.progress = 1.5 * pl.L                          # in lap 2, coming down the left lane
    seen, stopped, parked, cross = [], 0.0, None, []
    for _ in range(2000):
        vx, vy, wz, state, _ = pl.step(tuple(pose), np.zeros((0, 2)), 0.1)
        seen.append(state)
        if state == 'PIT_STOP':
            stopped += 0.1
            parked = tuple(pose)
        if state == 'PATH' and 'PIT_STOP' in seen:
            break
        c, s = math.cos(pose[2]), math.sin(pose[2])          # ideal motion
        new = [pose[0] + (c * vx - s * vy) * 0.1, pose[1] + (s * vx + c * vy) * 0.1, pose[2] + wz * 0.1]
        if (pose[1] - A.Y_SEP) * (new[1] - A.Y_SEP) <= 0:
            cross.append(round(new[0], 2))                   # x where it crosses the separator line
        pose = new
    runs = [st for i, st in enumerate(seen) if i == 0 or st != seen[i - 1]]
    assert runs == ['PATH', 'PIT', 'PIT_STOP', 'PIT', 'START', 'PATH']
    assert cross[0] < A.SEP_X0 and cross[-1] > A.SEP_X1          # in on the left, out on the right
    assert stopped >= pl.p.pit_wait - 1e-6
    assert abs(parked[0] - 24 * A.IN) < 0.012 and abs(parked[1] - pl.p.pit_park_y) < 0.012
    assert abs(PL.wrap(parked[2] + math.pi / 2)) < 0.05         # nose into the bay
    assert pl.laps_done == 2 and pl.pit_done


def test_last_lap_finishes_parked_in_the_pit_bay():
    """Bowen, Nov 20: finish in the same place it pitted. Lap 3 ends in bay 2, not at the start."""
    pl = PL.PathLap()
    pose = [A.LANE_L, 1.40, -math.pi / 2]
    pl.reset(tuple(pose))
    pl.progress, pl.laps_done, pl.pit_done = 2.5 * pl.L, 2, True     # lap 3, left lane
    seen = []
    for _ in range(2000):
        vx, vy, wz, state, _ = pl.step(tuple(pose), np.zeros((0, 2)), 0.1)
        seen.append(state)
        if state == 'DONE':
            break
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = [pose[0] + (c * vx - s * vy) * 0.1, pose[1] + (s * vx + c * vy) * 0.1, pose[2] + wz * 0.1]
    runs = [st for i, st in enumerate(seen) if i == 0 or st != seen[i - 1]]
    assert runs == ['PATH', 'PIT', 'DONE']
    assert abs(pose[0] - 24 * A.IN) < 0.012 and abs(pose[1] - pl.p.pit_park_y) < 0.012
    assert abs(PL.wrap(pose[2] + math.pi / 2)) < 0.05 and pl.laps_done == 3


def test_start_leg_does_not_stall_below_the_opening():
    """Nov 20, after the pit: map cells near the right wall just above the opening left no room,
    and the start leg stopped below the opening, where it can't strafe, for good."""
    pl = PL.PathLap()
    pl.reset((PL.START_X, 0.56, math.pi / 2))
    pl.start_t = 1.0
    car = np.array([[x, y] for x in np.arange(1.13, 1.18, 0.01) for y in np.arange(1.00, 1.06, 0.01)])
    for _ in range(4):
        pl._remember(car, (1.02, 0.95))
    pose = [PL.START_X, 0.56, math.pi / 2]
    for _ in range(100):
        vx, vy, _, state, _ = pl.step(tuple(pose), np.zeros((0, 2)), 0.1)
        if state != 'START':
            break
        pose = [pose[0] - vy * 0.1, pose[1] + vx * 0.1, pose[2]]
    assert state != 'START'


def test_far_end_turn_passes_the_car_then_pivots():
    """Nov 20 (board run 7): a car on the wall side at the end of the right lane was hit by the
    rear swinging out in the rounded turn. Now: pass it with the heading held, pivot past it."""
    pl = PL.PathLap(PL.PathParams(pit_after=0))
    pose = [A.LANE_R, 1.50, math.pi / 2]
    pl.reset(tuple(pose))
    pl.progress = 0.5
    car = np.array([[x, y] for x in np.arange(1.03, 1.12, 0.01) for y in np.arange(1.86, 1.99, 0.01)])
    for _ in range(4):
        pl._remember(car, (A.LANE_R, 1.60))
    seen = []
    for _ in range(400):
        vx, vy, wz, state, _ = pl.step(tuple(pose), np.zeros((0, 2)), 0.1)
        seen.append(state)
        if pose[0] < 0.7:                                     # on the top crossing
            break
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = [pose[0] + (c * vx - s * vy) * 0.1, pose[1] + (s * vx + c * vy) * 0.1, pose[2] + wz * 0.1]
        assert not PL._rect_hits(car, np.array([pose[0]]), np.array([pose[1]]), np.array([pose[2]]),
                                 pl.p.half_len, pl.p.half_wid)[0]
    assert 'TURN' in seen and pose[0] < 0.7
    assert abs(PL.wrap(pose[2] - math.pi)) < 0.1 and pose[1] > A.RAIL_Y1   # pivoted onto the top


def test_pivot_passes_a_car_in_the_narrow_gap_by_the_rail_end():
    """Sim, Nov 21: a car next to the rail's far end leaves 6.6 cm to spare. No straight or
    one-strafe approach reached a pivot point, so the rounded line clipped the car. Now: strafe
    into the gap, straight past the car, pivot."""
    pl = PL.PathLap(PL.PathParams(pit_after=0))
    pose = [A.LANE_R, 1.40, math.pi / 2]
    pl.reset(tuple(pose))
    pl.progress = 0.5
    car = np.array([[x, y] for x in np.arange(0.92, 1.04, 0.01) for y in np.arange(1.78, 1.93, 0.01)])
    for _ in range(4):
        pl._remember(car, (A.LANE_R, 1.40))
    seen = []
    for _ in range(400):
        vx, vy, wz, state, _ = pl.step(tuple(pose), np.zeros((0, 2)), 0.1)
        seen.append((state, pose[1]))
        if pose[0] < 0.7:
            break
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = [pose[0] + (c * vx - s * vy) * 0.1, pose[1] + (s * vx + c * vy) * 0.1, pose[2] + wz * 0.1]
        assert not PL._rect_hits(car, np.array([pose[0]]), np.array([pose[1]]), np.array([pose[2]]),
                                 pl.p.half_len, pl.p.half_wid)[0]
        assert pose[1] > A.RAIL_Y1 or pose[0] - pl.p.half_wid > A.RAIL_X + A.RAIL_HALF   # off the rail
    turn_y = next(y for st, y in seen if st == 'TURN')
    assert turn_y < 1.78 - pl.p.half_len                    # the turn is planned before the car
    assert abs(PL.wrap(pose[2] - math.pi)) < 0.1 and pose[1] > A.RAIL_Y1


def test_top_left_pivot_misses_a_car_by_the_rail():
    """Board run 10 (Nov 20): coming out of the top-left turn into the left lane, the rounded
    turn touched a car next to the rail. Now both top corners are pivots and it drives down past
    the car on the wall side."""
    pl = PL.PathLap(PL.PathParams(pit_after=0))
    pose = [A.LANE_R, 1.50, math.pi / 2]
    pl.reset(tuple(pose))
    pl.progress = 0.5
    car = np.array([[x, y] for x in np.arange(0.38, 0.54, 0.01) for y in np.arange(1.73, 1.97, 0.01)])
    for _ in range(4):
        pl._remember(car, (0.6, 2.2))
    seen = []
    for _ in range(600):
        vx, vy, wz, state, _ = pl.step(tuple(pose), np.zeros((0, 2)), 0.1)
        seen.append(state)
        if pose[1] < 1.5:
            break
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = [pose[0] + (c * vx - s * vy) * 0.1, pose[1] + (s * vx + c * vy) * 0.1, pose[2] + wz * 0.1]
        assert not PL._rect_hits(car, np.array([pose[0]]), np.array([pose[1]]), np.array([pose[2]]),
                                 pl.p.half_len, pl.p.half_wid)[0]
    runs = [st for i, st in enumerate(seen) if i == 0 or st != seen[i - 1]]
    assert runs[:3] == ['TURN', 'PATH', 'TURN']                            # both top corners pivot
    assert pose[1] < 1.5 and pose[0] < 0.38                                # down the wall side


def test_speed_gain_learns_fast_motors():
    g = PL.SpeedGain(rate=0.2)
    pose = (0.9, 1.0, math.pi / 2)
    for _ in range(60):                              # rover really goes 1.9x what is sent
        sent = g.scale((0.2, 0.0, 0.0))[0]
        new = (pose[0], pose[1] + 1.9 * sent * 0.1, pose[2])
        g.update(pose, new, (0.2, 0.0, 0.0), 0.1, 0.13)
        pose = new
    assert abs(g.t - 1.9) < 0.1


def test_own_body_is_never_mapped():
    pl = PL.PathLap()
    pose = (A.LANE_R, 1.30, math.pi / 2)
    pl.reset(pose)
    wheels = np.array([[A.LANE_R + sx * 0.12, 1.30 + fy] for sx in (-1, 1) for fy in (-0.07, 0.06)])
    for _ in range(5):
        pl._remember(wheels, (A.LANE_R, 1.40), pose)
    assert len(pl.obstacles()) == 0


def test_next_lap_reuses_the_remembered_pivot():
    """Bowen, Nov 21: cars don't move between laps, so remember the turn. Board run 11 re-searched
    every scan (6-7 s each on the Pi) and crawled through lap 3."""
    pl = PL.PathLap(PL.PathParams(pit_after=0))
    pl.reset((A.LANE_R, 1.40, math.pi / 2))
    car = np.array([[x, y] for x in np.arange(0.92, 1.04, 0.01) for y in np.arange(1.78, 1.93, 0.01)])
    for _ in range(4):
        pl._remember(car, (A.LANE_R, 1.40))
    first = pl._corner_turn(0, A.LANE_R, 1.45)
    n = [0]
    sweep = pl._sweep

    def counted(*a):
        n[0] += 1
        return sweep(*a)
    pl._sweep = counted
    again = pl._corner_turn(0, A.LANE_R, 1.47)                # next lap, a little further on
    assert first and again and np.allclose(first[-1][:2], again[-1][:2])   # same pivot point
    assert n[0] <= 50                                          # checked (a full search is hundreds)


def test_run12_layout_keeps_half_an_inch_from_car_b():
    """Board runs 11-12 (Bowen's map): the rover's side clipped car B (left lane, by the rail, far
    end) every lap, and its corner-2 strafe backed into it. Now: never within 0.5 in of it."""
    IN = A.IN
    cars = {'A': (8.25, 50.5), 'B': (17.75, 74.5), 'C': (39.75, 74.0)}   # centres, 3.5 x 5.1 in
    pts = {k: np.array([[x, y] for x in np.arange((cx - 1.75) * IN, (cx + 1.75) * IN + 1e-6, 0.005)
                        for y in np.arange((cy - 2.55) * IN, (cy + 2.55) * IN + 1e-6, 0.005)])
           for k, (cx, cy) in cars.items()}
    allpts = np.vstack(list(pts.values()))
    pl = PL.PathLap(PL.PathParams(pit_after=0))
    pose = [A.LANE_R, 1.00, math.pi / 2]
    pl.reset(tuple(pose))
    pl.progress = 0.2
    for _ in range(4):                       # mapped as seen from both lanes
        pl._remember(allpts, (A.LANE_R, 1.40))
        pl._remember(allpts, (A.LANE_L, 2.20))
    for _ in range(1500):
        vx, vy, wz, state, _ = pl.step(tuple(pose), np.zeros((0, 2)), 0.1)
        if pl.laps_done >= 1 and pose[1] < 1.2:
            break
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = [pose[0] + (c * vx - s * vy) * 0.1, pose[1] + (s * vx + c * vy) * 0.1, PL.wrap(pose[2] + wz * 0.1)]
        assert not PL._rect_hits(pts['B'], np.array([pose[0]]), np.array([pose[1]]), np.array([pose[2]]),
                                 pl.p.half_len + IN / 2, pl.p.half_wid + IN / 2)[0], (state, pose)
    assert pl.laps_done >= 1


def test_wall_matching_ignores_points_on_mapped_cars():
    """Board runs 5-8: car faces parallel to the walls were matched as walls. Points on mapped cars
    are left out of the wall matching; wall points stay."""
    pl = PL.PathLap()
    pl.reset((A.LANE_L, 2.20, -math.pi / 2))
    car = np.array([[x, y] for x in np.arange(0.24, 0.29, 0.01) for y in np.arange(1.86, 2.00, 0.01)])
    for _ in range(4):
        pl._remember(car, (A.LANE_L, 2.20))
    lidar = (A.LANE_L, 2.10, -math.pi / 2)                     # facing down the left lane
    world = np.vstack([car[::3], [[A.X0, y] for y in np.arange(1.5, 2.0, 0.05)]])
    c, s = math.cos(lidar[2]), math.sin(lidar[2])
    local = (world - lidar[:2]) @ np.array([[c, -s], [s, c]])
    kept = pl.not_cars(local, lidar)
    assert len(kept) == 10                                      # the 10 wall points, no car points


def test_turn_is_planned_again_when_more_of_a_car_is_mapped():
    """Board, Nov 21 (runs 3-9): the top-right turn was planned on a partial view of the second car
    (by the rail, far end of the right lane), then followed blindly into it."""
    IN = A.IN
    car = np.array([[x, y] for x in np.arange(30.25 * IN, 33.75 * IN, 0.005)
                    for y in np.arange(72.95 * IN, 78.05 * IN, 0.005)])
    seen = car[car[:, 0] < 31.5 * IN]                  # first view: only the rail-side part
    pl = PL.PathLap(PL.PathParams(pit_after=0))
    pose = [0.98, 1.40, math.pi / 2]
    pl.reset(tuple(pose))
    pl.turned, pl.progress = 3, 0.3
    for _ in range(4):
        pl._remember(seen, (0.98, 1.45))
    for i in range(300):
        pts = car if i >= 8 else np.zeros((0, 2))      # the rest of the car shows up a moment later
        vx, vy, wz, state, _ = pl.step(tuple(pose), pts, 0.1)
        if pose[0] < 0.75:
            break
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = [pose[0] + (c * vx - s * vy) * 0.1, pose[1] + (s * vx + c * vy) * 0.1, PL.wrap(pose[2] + wz * 0.1)]
        assert not PL._rect_hits(car, np.array([pose[0]]), np.array([pose[1]]), np.array([pose[2]]),
                                 pl.p.half_len, pl.p.half_wid)[0], (i, state, pose)


def test_planned_turn_through_a_newly_mapped_car_is_flagged():
    """The re-check behind turn re-planning: a planned move that now runs through a mapped car is
    not clear; the same plan with the car elsewhere is."""
    IN = A.IN
    pl = PL.PathLap(PL.PathParams(pit_after=0))
    pl.reset((0.92, 1.45, math.pi / 2))
    up = math.pi / 2
    pl.pit, pl.wp_mode, pl.wp_from, pl.turn_from = [(0.92, 2.16, up, 0), (0.92, 2.16, math.pi, 0)], 'turn', None, (0.92, 1.45)
    assert pl._turn_still_clear(0.92, 1.45, up)
    car = np.array([[x, y] for x in np.arange(30.25 * IN, 33.75 * IN, 0.005) for y in np.arange(72.95 * IN, 78.05 * IN, 0.005)])
    for _ in range(4):
        pl._remember(car, (0.92, 1.50))
    assert not pl._turn_still_clear(0.92, 1.45, up)
