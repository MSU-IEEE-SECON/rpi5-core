# After Action Report: pit stop in bay 2 (sim, then board run 6 and redesign)

**Date:** 2026-11-20  **Session:** Claude Code (desktop), laptop only. The Pi could not take new code
today.  **Code version:** `e66d1cf` + this report's commit

## 1. Planned
- Add the pit stop between laps 2 and 3, in pit 2 (demo). Baseline: Bowen's notebook
  `SECON_Pit_Stop_Navigation_final2.ipynb` (enter, strafe to the bay, drive in, wait 2 s, back out,
  strafe to the exit, pivot 180 deg, drive out).
- Test it in the sim (`test/sim_arena.py`).

Success: in the sim, every run stops in bay 2 for 2 s with more than 75% of the body inside the
bay, then finishes lap 3, with no wall contact and no new car contact.

## 2. What happened
1. **Changed the notebook sequence to fit our map.** In `arena.py` the left pit opening is closed by
   the 45 deg corner board (measured Nov 13), so the rover can't exit on the left as the notebook
   does. The rover goes in and out through the right-hand opening instead (the start-box opening,
   15 in wide, 2.4 in spare each side). It keeps its heading at 90 deg (facing the course) the whole
   time, so there is no pivot, and the LiDAR sees the same view as in the start box, where the start
   search works (quality 0.89 to 1.00 on the board).
2. **Sequence (`path_lap.py`, `PathLap._pit_step`):** when lap 2 ends (right lane, heading up):
   1. Straight back to the bottom crossing (y 0.92 m). No car can be below the rail end, so this is
      clear even when the rover is beside a car.
   2. Strafe to the opening centre (x 1.02 m).
   3. Back down until the body is 2 cm below the separator.
   4. Straight to bay 2 (x 24 in, rover centre in the middle of the 11 in bay).
   5. Stop for 2.0 s (`PIT_STOP`).
   6. Straight back to the opening, then hand over to the start leg, which drives out (car-aware)
      and joins the racing line for lap 3.

   Pit speed is 0.12 m/s with the usual acceleration limit, and the rover nearly stops at each
   waypoint. Settings: `path_pit_after` (2; 0 turns the pit off), `path_pit_bay_x` (pit 1/2/3 =
   0.203/0.610/1.016 m) and `path_pit_wait` in `config/lap.yaml`.
3. **Sim model changes (`test/sim_arena.py`):**
   - The pit counts as a failure only when the planner is not doing the pit stop.
   - New: body fraction inside the bay while stopped (`pit_bay`), and stop time (`pit_s`).
   - The guessed 1x1 dividers between the pit boxes are removed. The notebook has painted bays, and
     the old dividers at 18.5 and 21.5 in were inside bay 2.
4. **First version** went along the notebook's aisle (10 in into the pit) with L-shaped moves: 4 of 4
   empty runs fine, 23 s for the pit. Going straight from the opening to the bay saved about 5 s.
5. **Sim results (final code):**

| Bench | Runs | Finished | Pit stops in bay 2 | Body in bay (min) | Stop (min) | Wall contacts | Car steps, median (passable / not) | Time, median |
|---|---|---|---|---|---|---|---|---|
| Empty board | 16 | 16 | 16 | 100% | 2.0 s | 0 | 0 | 100 s |
| 3 random cars, pit | 40 | 40 | 40 | 100% | 2.0 s | 0 | 32 / 220 | 126 s / 132 s |
| 3 random cars, no pit | 40 | 40 | - | - | - | 0 | 33 / 224 | 103 s / 109 s |
| One car above the opening (9 spots x 2 seeds) | 18 | 18 | 18 | 100% | 2.0 s | 0 | 2 runs with 1 step | 105 to 113 s |

   The pit adds about 21 s (empty board: 79 s before, 100 s now). The slowest car run, 132 s
   median, is well under the 2:45 bonus time. A pit speed of 0.18 m/s saved only 3 s (97 s median).
6. Unit tests: 57 passed, 1 skipped, 1 failed (the old Windows-only dashboard test). New test:
   `test_pit_stop_after_lap_two_parks_in_bay_two_and_rejoins`.

## 3. Why
- **Confirmed (map):** the notebook's left exit is closed on our board, so in and out go through
  the right opening.
- **Found (sim):** with the dividers removed, seed 15 (no pit) had a 15.1 cm localization error for
  0.6 s in lap 2, while squeezing past a car at (1.10, 1.25) m that hid the right wall. With the
  old dividers it was 1.5 cm: through the opening they gave a second x reference. This is the same
  spot where the pit starts. In that seed the pit still parked 100% in the bay with no contact.
  What the real LiDAR sees through the opening is not known.

## 4. Keep doing
- Reuse the start leg for leaving the pit (car-aware exit, already tested on the board).
- Run the 40-seed bench with and without a new feature to separate its effect.

## 5. Change
- New pit stop in `path_lap.py`, settings in `config/lap.yaml`. On by default (`path_pit_after: 2`).

## 6. Next steps
1. Measure the pit: the bay centres and depth, whether the bays are painted or walled, and the
   start box vs pit 3 (the notebook puts pit 3 at 40 in, where our start box is) (Bowen).
2. Board test, empty board first: watch the back-down through the opening (2.4 in spare each side)
   and the park in bay 2 (Bowen + Claude, when the Pi can take code).
3. Take a still scan (`/api/scan`) from the bottom crossing at x 1.02 m to see what the LiDAR sees
   through the opening. Put it in the sim map (Claude).
4. AprilTag bay choice instead of `path_pit_bay_x` (tags on the board first).
5. Tires: the drop and pick-up are not part of this (no mechanism yet).

## 7. Not tested
- Anything on the real rover. Nothing was deployed.
- Pits 1 and 3 (pit 2 only, for the demo).
- Localization in the pit on the real board, and the real pit layout.

Baseline: Bowen's notebook (not committed; it is his file in Downloads). Sim outputs are in the
session scratchpad (not committed).

---

## Part 2 (same day): board run 6, then the pit redesign

**Code on the board:** `7a6c6ae` (part 1 pit + D-pad left starts laps). Empty board.

### What happened
1. Run 6: first start right (quality 0.84). Laps 1 and 2 normal. At the end of lap 2 the rover
   backed into the pit through the right opening, went to bay 2 and stopped 2 s at
   (0.61, 0.19) m, heading 94 deg, then came back to the opening and started the start leg.
2. **Lap 3 never started.** The start leg stopped at (1.02, 0.86) m with zero speed for 30 s,
   until Bowen stopped it ("DISABLED (laps done: 2)").
3. Bowen: it entered the pit backwards and from the wrong side. It should go into the pit
   instead of turn 2 of lap 2 (turn 1 = far end, turn 2 = pit end), on the side away from the
   start box. The left opening is clear: the 45 deg board in our map is not there.

### Why
- **Confirmed (log + offline replay): lap 3 stall.** The start leg only strafes once the body is
  out of the pit (y > 0.867 m), but it stopped below that line when a mapped car left no room.
  So it could neither strafe nor go on. A mapped cell within about 1.5 in of the right wall
  just above the opening is enough. The log prints only the first 200 of the 220 map cells (sorted
  by x), so the cells near the right wall are not in it. Replaying the stall with such a cell: the
  old code stops at (1.02, 0.85) m, the same as the board.
- **Confirmed:** the backwards entry came from the corner board in the map. With the board in the
  map, the left opening was shut, so part 1 used the right opening.

### Change
- `arena.py`: the 45 deg corner board is out of the map (Bowen: the left opening is clear).
- `path_lap.py` pit, notebook sequence:
  1. Lap 2, left lane, heading down, with the front below the rail end (no car can be ahead).
  2. Straight down until the body is below the car zone, strafe to the left opening (x 8 in),
     and drive in nose first to the aisle (10 in into the pit).
  3. Strafe to bay 2 and drive in. Stop 2 s.
  4. Reverse to the aisle, strafe right, and pivot 180 deg 0.07 m from the right wall's reach.
  5. Strafe to the right opening, then the start leg drives out.

  Lap 2 counts as done at the pit, so lap 3 is a full lap from the exit.
- `path_lap.py` start leg: brakes for a car only once it can strafe, so it no longer stalls below
  the opening. New test: `test_start_leg_does_not_stall_below_the_opening`.

### Sim results (left entry, right exit)

| Bench | Runs | Finished | Bay 2 stops | Body in bay (min) | Wall contacts | Car steps, median (passable / not) | Time, median |
|---|---|---|---|---|---|---|---|
| Empty board | 16 | 16 | 16 | 100% | 0 | 0 | 103 s |
| 3 random cars, pit | 40 | 40 | 40 | 91% | 0 | 22 / 222 | 129 / 134 s |
| 3 random cars, no pit (board out of map) | 40 | 40 | - | - | 0 | 26 / 236 | 102 / 109 s |
| One car above the right opening | 18 | 18 | 18 | 91% | 0 | 2 runs with 1 step | - |

- The sim trace crosses the separator line at x 0.20 m going in and 1.02 m going out.
- The worst localization error is 2.1 cm. The 15.1 cm of part 1 (seed 15) is gone with the board
  out of the map.
- Unit tests: 59 passed, 1 skipped, 1 failed (the old dashboard test).

### Not tested
- The new pit on the board.
- Localization while facing the pit end wall. In the bay the LiDAR is about 6 cm from the wall,
  so only beams 58 to 75 deg off centre are past the 0.12 m minimum range. They see the end wall
  only, so x comes from odometry while parked.
- The real pit layout (aisle and bay positions are still from the notebook).

### Next steps
1. Board run, empty board: watch the left entry (2 in spare each side), the park, and the pivot.
2. Print the whole obstacle map in the log, not just the first 200 cells.
3. Phantom cells near the right wall (CLAUDE.md known issue): they caused the stall.

