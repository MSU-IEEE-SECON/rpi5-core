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

---

## Part 3: board run 7 (pit works), far-end turn with a car

**Code on the board:** `0345cd2`. 3 cars.

### What happened
1. Run 7: **3 laps with the pit in 148.9 s** (lap 1 40 s, lap 2 with the pit 70 s, lap 3 39 s).
   In through the left opening, 2 s in bay 2, out through the right opening. No stall.
2. Bowen: at the far-end right turn (turn 1), the rear swung out and hit a car on the wall side at
   the end of the right lane.
3. Log: car mapped at x 38 to 45 in, y 70 to 79 in, with a smear up and left to y 85 in (likely
   pushed). On all 3 laps the rover came up at x 0.82 m, drifted out to 0.96 to 0.98 m as it
   started the turn (y 2.05 to 2.12 m), and stayed in SQUEEZE. The rail-side gap
   (centre x 0.77 to 0.81 m) was there.

### Why
- **Likely (log + sim):** the plan can only shift the rounded racing line sideways. Near the
  rail end that leaves no way to go straight past the car and then turn, so it squeezed through
  the turn and the rear swung into the car.

### Change (`path_lap.py`, after Bowen's notebook `SECON_End_Turn_Obstacle_Sim`)
When a car's far end is within 0.30 m (`end_turn_zone`) of the rail end and the rover is within
0.5 m of it in the right lane:
1. Strafe to the gap nearest the rover (3 cm clear, or 1 cm if that's all there is).
2. Drive up with the heading held at 90 deg until the whole pivot circle (corner reach 0.18 m +
   2 cm) is past the car and the rail end. The car is taken as at least 14 cm long, because from
   below only its near end is seen.
3. Move off the wall if needed, pivot to 180 deg, and rejoin the line.

`end_turn_zone: 0` turns it off. New test: `test_far_end_turn_passes_the_car_then_pivots`.

### Sim
| Bench | Runs | Car contact | Wall contacts | Time, median |
|---|---|---|---|---|
| One car at the far-end corner, motors lag 0.35 s, before | 36 | 12 runs | 0 | 84 s |
| Same, after | 36 | 0 runs | 0 | 94 s |
| 3 random cars + pit, maneuver off | 40 | med 22 / 222 steps | 0 | 129 / 134 s |
| 3 random cars + pit, maneuver on | 40 | med 22 / 224 steps | 0 | 134 / 137 s |

- The first version pivoted 15 cm from the right wall when the gap was on the wall side, and
  clipped it (267 wall-contact steps over 40 runs). Fixed by moving off the wall first.
- The worst localization error in the random-car bench went from 2.1 to 6.1 cm (one run).
- Unit tests: 60 passed, 1 skipped, 1 failed (the old dashboard test).

### Not tested
- The maneuver on the board.
- The same problem at the bottom-left turn (left lane into the bottom crossing) in laps 1 and 3.
  The maneuver is only for the far-end right turn.


## Part 4: finish parked in the pit bay

### Plan
Bowen, after the first board run of 9770db2 ("good so far"): the rover has to finish in the
same place it pitted. Rules: end in the assigned pit box, more than 75% inside, for 15 points.

### Change (`path_lap.py`)
In the last lap, the planner uses the same pit entry in place of turn 2: straight down the left
lane, across, and in nose first through the left opening to bay 2. Once parked, the run is DONE
(laps = 3). It doesn't pivot or drive out. `pit_after: 0` turns off both the pit stop and the
finish. New test: `test_last_lap_finishes_parked_in_the_pit_bay`. The sim now also records how
much of the body is in the bay at the finish (`end_bay`).

### Sim
| Bench | Runs | Finished in bay | Body in bay, min | Wall contacts | Time, median |
|---|---|---|---|---|---|
| 3 random cars + pit | 40 | 40/40 | 91% (39 of 40 fully in) | 0 | 142 / 144 s (passable / not) |
| Empty board | 16 | 16/16 | 100% | 0 | 111 s |

- The finish adds about 8 s compared with part 3 (134 / 137 s before, 103 s empty).
- Car contact is unchanged: median 16 / 224 steps (passable / not).
- Unit tests: 61 passed, 1 skipped, 1 failed (the old dashboard test).

### Not tested
- On the board. The commit isn't deployed yet: Ethernet was unplugged.
- Whether the lap timer stops at the start line or at the finish in the bay. The rules don't say,
  so check the Game Manual.

## Part 5: board run 10 (3862880, 3 cars)

Log: `demo.log` pulled after the run (2343 lines). Before the run the ESP32 had dropped off
USB (`/dev/esp32` missing after the deploy and after a reseat). It came back after a Pi reboot.

### What happened
- 3 laps with the pit stop, finished parked in bay 2: x 0.61 m, y 0.19–0.20 m, heading -90 deg.
- **177.4 s** from AUTO to DONE: under the 3:00 limit, over the 2:45 bonus.
  - Lap 1: 42 s.
  - Lap 2 with the pit: 78 s. In 24.3 s, 2.0 s stopped in the bay, out 17.9 s.
  - Lap 3: 57 s. The finish into the bay took 20.1 s.
- **The far-end turn ran on every lap** (state TURN), for 12.5, 13.7 and 15.1 s. Each time it
  strafed left to x 0.78–0.81 m, between the rail and the car, drove up to y 2.19–2.20 m, then
  pivoted. Whether it touched the car is not in the log: ask the person who watched.
- Cars mapped (1-in cells):
  - x 36–45 in, y 73–79 in (far-end right corner, the car the TURN avoids);
  - x 15–21 in, y 68–77 in (left lane, top);
  - x 26–33 in, y 47–53 in (right lane, bottom, next to the rail).
- No LOST or relocalization. Match quality 0.76–1.00.

### Compared with run 7 (0345cd2, 148.9 s)
| | Run 7 | Run 10 |
|---|---|---|
| Lap 1 | 40 s | 42 s |
| Lap 2 with pit | 70 s | 78 s |
| Lap 3 | 39 s (ends at the start line) | 57 s (ends in the bay) |
| Total | 148.9 s | 177.4 s |

The cars were placed differently, so the lap times are not a strict comparison.

### Why it is slow
- The waypoint moves run at `pit_speed` 0.12 m/s, against 0.20 m/s on the racing line.
- The rover stops at every waypoint (5 in, 4 out, 4 in the TURN). Each stop costs about 2 s to
  slow down, settle within 1.2 cm and speed up again.

### Next
- Faster waypoint moves: raise `pit_speed`, and don't stop at waypoints where the heading doesn't
  change (drive through them). Test in the sim first.
- Confirm with the person who watched whether the far-end car was touched.
