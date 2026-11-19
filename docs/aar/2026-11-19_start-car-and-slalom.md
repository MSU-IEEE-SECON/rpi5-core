# After Action Report: car at the start exit, staggered cars in the left lane

**Date:** 2026-11-19  **Session:** Claude Code (desktop) + Bowen at the board, Pi on Ethernet
**Code version:** `bca8dae` + the start fix (uncommitted) on the board; this report's commit adds
`slope` 1.2. Camera still off (`use_camera: false`).

## 1. Planned
- Fix the contact with a car placed just past the start-box exit (Bowen, Nov 17 run 4b: "it
  contacted every time").
- Test on the board with cars, then check the sim regression.

Success: no contact with a passable car at the exit, and no new wall contacts, pit entries or
stuck runs in the sim.

## 2. What happened
1. **Cause found in the sim:** one car just past the opening, 15 positions x 3 seeds: 43 of 45 runs
   touched it. The start leg drove straight out at 0.2 m/s and ignored the obstacle map. The planner
   took over at y 1.02 m, 4 cm before the car, needing 17 cm of sideways move. The car was already
   in the map by y 0.85 m.
2. **Second bug:** at the handover the first plan started from offset 0 (the empty plan), not from
   where the rover was, so it pulled the rover back toward the car.
3. **Changes (`path_lap.py`):**
   - `start_wait` 0.5 s: stand still at the start so the LiDAR maps cars first (Bowen's idea).
   - Start leg picks a lane x that clears every mapped car in the next 0.8 m (with `car_clear` if
     there is room), moves there once the body is out of the pit, and slows or stops so the
     sideways move is done before the car. It hands over only when lined up.
   - The first plan after the start starts from the rover's real offset.
   - `heading_tol_straight` 0.05 rad (3 deg) on straights, 8 deg kept within 0.15 m of a curve.
     Real heading on straights stays within 2 deg (88 to 92 deg in the logs).
4. Sim, car at the exit, after the changes: cars at x 1.02 and 1.08 m clean in 9 of 9 runs each
   (were 9 of 9 touching). Cars at 0.84 and 0.96 m still touch: about 1 cm of room, less than the
   tracking error. 0.90 m cannot be passed on either side.
5. **Board run 5 (start fix, 3 cars, LiDAR only):** first start right (quality 0.92), drove out
   and lined up. 3 laps, 41.1/34.8/36.1 s (112 s from the second Triangle press; the first press was stopped after 0.9 s). No car at the exit this time. Bowen: "contacted
   the cars several times, but just barely". Plan time median 16.7 ms, max 34.6 ms.
   Cars: left lane wall side y 47 to 53 in (A), left lane rail side y 68 to 78 in (B), right lane
   wall side y 69 to 75 in. The worst body overlap with the map: 3.4 cm at (12, 64) in on lap 3, at
   car B. A and B are staggered: the rover has to move about 11 cm sideways in about 13 cm of
   travel, and `slope` 0.8 allows 10 cm.
6. **Slalom in the sim** (run-5 layout, 3 seeds, contact steps per car): slope 0.8: B 51, A 106.
   Slope 1.2: B 19, A 85. Car A is hit while the rover turns into the bottom-left corner.
7. **Regression** (40 seeds with 3 random cars, 16 empty), against `a3e45d1` (Nov 17):

| | Nov 17 | Start fix | + slope 1.2 (committed) |
|---|---|---|---|
| Passable runs, median car steps | 76 | 38 | 32 |
| Not passable, median car steps | 275 | 232 | 224 |
| Wall contacts | 0 | 3 | 0 |
| Finished / stuck / pit | 40 / 0 / 0 | 40 / 0 / 0 | 40 / 0 / 0 |
| Empty board, median time | 79 s | 80 s | 78 s |

8. Unit tests: 56 passed, 1 skipped, 1 failed (the old Windows-only dashboard test). New test:
   `test_start_waits_then_steers_around_a_car_past_the_opening`.

## 3. Why
- **Confirmed (sim):** the start leg ignored cars and handed over too late to steer around them.
- **Confirmed (sim):** the stale first plan pulled the rover back toward the car.
- **Likely (log + sim):** run-5 contact at car B is the slope limit. Not yet checked on the board.
- **Not known:** why car A is touched in the sim at the corner entry. On the board A was only
  0.5 cm, within map error.

## 4. Keep doing
- Rebuild the board layout in the sim from the logged map before changing code.
- Run the 40-seed bench for every planner change.

## 5. Change
- `slope` 0.8 to 1.2, start wait and car-aware start leg (above).

## 6. Next steps
1. Board run with the committed code: the run-5 layout (cars A and B) and a car at the exit
   (Bowen).
2. Car A at the bottom-left corner entry in the sim (Claude).
3. Camera false detections in the left lane (Claude + Bowen).
4. Start leg dodges early for a car 0.8 m ahead (run 5 moved left at y 1.0 m for a car at
   y 1.80 m, then the planner moved back). Harmless, but could look only 0.5 m ahead (Claude).
5. SSH key on the Pi.

## 7. Not tested
- The committed code (`slope` 1.2) on the board.
- A car at the exit on the board with the start fix (run 5 had none there).
- Camera with real cars.

Logs: run 5 `~/demo.log` on the Pi, downloaded to the laptop scratchpad (not committed).
