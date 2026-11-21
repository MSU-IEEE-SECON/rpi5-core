# After Action Report: pivot corners, far-corner fix, demo rubric tools

**Date:** 2026-11-21  **Session:** Claude Code (desktop), with Bowen  **Code version:** b34ba00, 5c9010f, demo commit (this one)

## 1. Planned
1. Speed up every move. Make all four lap corners 90 deg pivots. Fix the car contact coming out of
   the top-left turn (board run 10).
2. Get the far-corner car bench to 0 car touches and 0 wall contacts.
3. Make every requirement in the fixed demonstration rubric (`SeconStockCar_DemonstrationRubric.pdf`)
   demonstrable on the dashboard, and add a section for it to the capstone website.

## 2. What happened
**Pivots and speed (b34ba00), sim only:**
- Straights 0.28 m/s (was 0.20). Pit moves 0.22 m/s (was 0.12).
- The bottom-right corner pivots early, then strafes into the lane. Facing the right wall past the
  separator, the LiDAR sees only that wall, and y drifted 10-33 cm.

| Bench | Before | After |
|---|---|---|
| 3 random cars + pit, 40 runs | median 142-144 s | median 111-117 s; 40/40 parked in bay 2; 0 wall contacts |
| Empty board, 16 runs | median 111 s | median 86 s; 16/16 parked; 0 wall contacts |
| Far-corner car, SIM_LAG 0.35, 36 runs | median 94 s | median 75.5 s; 2 runs touched the car (2-3 steps each); 1 run touched the rail (4 steps) |

**Far-corner fix (5c9010f), sim only:**
- 36 runs: 0 car touches, 0 wall contacts, median 79.7 s.
- Random cars: median 113-119 s, 40/40 in the bay, 0 wall contacts.
- Empty board: median 86 s, 16/16, 0 wall contacts.

**Demo rubric:**
- New dashboard page `/demo`, with one card per requirement (all 12, word for word from the
  rubric). Trials are saved in `~/rover_data/trials.json`.
- What each card measures:
  - A3 compares the LiDAR pose with a tape-measured spot;
  - P1 counts the scans that see a car within 24 in and ±75°, ignoring walls;
  - P2 has a "start on flag" toggle and shows the flag state;
  - P3 shows live tag reads;
  - A1 and A2 take the run's states and time from AUTO;
  - the other six are stopwatch and pass/fail.
- Camera: a green-flag check every frame (`camera/flag`) and AprilTag reads about once a second
  (`camera/tags`, in their own thread).
- The lap driver holds in FLAG until the flag goes from lowered to raised, if
  `~/rover_data/start_on_flag` exists.
- Website: section "05 / Demonstration" with the 12 requirements, their demo setups, and results
  read from `assets/demo_results.js`. The page exports that file. Backup of the old page:
  `index_backup_2026-11-21.html`.
- Checked: unit tests (67 passed, 1 skipped, plus the old Windows-only dashboard test, which was left
  out). A local run of the dashboard server with fake scans exercised every API call (localize error
  1.41 in against a 1 in guess offset; car seen in 10 of 10 scans). The JavaScript passed a syntax
  check. One card's button was clicked through in the browser, and the website was viewed at phone
  and desktop widths.

## 3. Why
- **Rail touch:** the waypoint follower rolled through the corner between a strafe and a straight.
  The motor lag carried the strafe 2.5 cm past its line, onto the rail. Localization was within
  0.3 cm, so it was not the cause. It now stops wherever the direction of travel changes.
- **Lap-1 car touches:** the car was fully mapped, so my earlier guess (only half mapped) was
  wrong. A pivot point past the car existed, but none of the three approach paths could reach it,
  so the rounded line squeezed past and clipped the car's corner. A fourth approach (strafe into
  the gap, straight past the car, strafe to the pivot point) fixed it.
- **Random-car touches remain:** in 15 of the 18 runs where the cars leave room, the rover touches
  a car, nearly always in SQUEEZE on a straight. LiDAR noise makes the mapped car about 2.5 cm
  bigger than the real one, so small gaps look closed. Bowen: good enough for now; the demo layout
  will be easy.

## 4. Keep doing
- Diagnose from per-step traces (true pose, estimated pose, state) before changing the planner.
- Measure what the rubric asks for automatically, and record pass/fail in the same place, so the
  report numbers come from one file.

## 5. Change
- Correct for the mapped car's ~2.5 cm inflation, to cut squeeze touches in narrow gaps (`path_lap.py`).
- Tune the flag region and threshold (`flag_roi`, `flag_green`) on the real flag.

## 6. Next steps
1. Deploy (bundle with this commit) and run laps on the board: pivots, speed, cars. (Bowen + Claude)
2. On the board, check the P2 card's green % with the flag down and up; tune `flag_roi` and `flag_green`. (Bowen)
3. Check tag reads at 16 in for tags 1-3 on the P3 card. (Bowen)
4. Run the rubric trials. Export `demo_results.js` to the website's `assets/`. (Team)
5. Drivetrain and articulation owners: record their trials on the same page. (Team)

## 7. Not tested
- Nothing in this report has run on the rover. The Ethernet adapter was missing all session.
- The camera flag check, the tag thread on the Pi (CPU load during laps), the FLAG start, the
  localization against a real measured spot, and P1 with a real car.
- The A1 collision count is entered by hand (the rover has no bump sensor).
- P2's true raise-to-move time is measured by a stopwatch or video. The rover can only time from
  when it sees the flag.

---

# Part 2: board run 11 (da10c24) and the fix (e225abd)

**Log:** `demo.log` pulled after the run (lap driver lines 53-279). **Code run:** da10c24. **Fix:** e225abd.

## 1. Planned
First board run of the pivot corners and the speed-up, with cars (Bowen's layout).

## 2. What happened
- Found in the start box (quality 0.92). Lap 1: 437.1 s to 487.9 s (about 51 s).
  Lap 2 with the pit stop in bay 2: 487.9 s to 550.7 s (about 63 s).
  Pivots at all four corners, at 1.6 rad/s. Bowen: "speed was excellent".
- **Lap 3 hung** in the right lane at y 1.41-1.86 m:
  - planner steps took 6.2-7.7 s (normally 0.3-20 ms);
  - in about 48 s it moved 0.45 m;
  - Bowen stopped it with the controller at 598.7 s.
- Lap 1 had the same thing once: two steps of 3.3 s and 2.8 s in the left lane at y 1.71.
- **Pauses:** at every stop before a pivot, and at several pit waypoints, it sat for 1.5-2.5 s. The
  planner was commanding 0.02-0.05 m/s and the rover did not move (example: 447.1-449.0 s at
  x 0.80, y 2.19).
- Obstacle map at the end, 119 cells:
  - a car at the right wall, x 39-45 in, y 68-75 in;
  - a 1-cell row straight across the right lane at y ≈ 72 in, x 31-36 in;
  - cars by the rail in the left lane, and at the left wall.

## 3. Why
- **Hang (confirmed on the laptop with the run's map):**
  - The cell row across the lane leaves no gap (6.6 in from the rail, 3 in to the wall car; the
    rover is 10.2 in wide), so no pivot path exists.
  - The pivot search found nothing, and it repeated every scan. Each search tried about 4300 path
    checks: 4.4 s on the laptop, 6-7 s on the Pi.
  - The extra approach paths from 5c9010f made a failed search much longer.
- **The cell row:** in laps 1 and 2 the rover drove straight up through that spot, so the row only
  appeared in lap 3. Either a car was knocked into the lane, or it is a false reading. Not known yet.
- **Pauses:** the slowest approach speed (0.02 m/s, or 2 × the distance left) is below what the
  motors move at. The command sent is also divided by the learned speed gain (1.1-1.3).

## 4. Keep doing
- Speeds: 0.28 m/s on straights, 0.22 m/s for pit moves, 1.6 rad/s pivots.

## 5. Change (done in e225abd, sim-tested)
- **Remember each corner's turn (Bowen's idea: cars don't move between laps).**
  - It saves the pivot point and the lane position used to pass the car.
  - The next lap re-checks that path first, in 9 path checks or fewer.
  - It only searches again if something new is in the way.
- **Faster search:**
  - repeated path checks are reused within a search;
  - only walls near the corner are checked;
  - each lane position is checked once up front.
  - With the run-11 map: 4.4 s down to 0.05-0.15 s on the laptop.
  - After a failed search, it doesn't search again until the rover has moved 5 cm.
- **Stops:**
  - approach at 0.08 m/s or more (planned speed);
  - arrive within 2 cm (1.2 cm in the bay and at the finish, where the position matters).
- **Sim:** new `SIM_DEADBAND` setting (speeds below it don't move the wheels). At 0.06 m/s:

| Test | Run-11 code | e225abd |
|---|---|---|
| Empty board, 16 runs | 3 of 16 stalled until the time limit; median 95 s | 16/16 parked in bay 2; median 84 s |
| 3 random cars, 40 runs | | 40/40 OK, 0 wall contacts, median 109-116 s |
| Far-corner car, 36 runs | | 0 car touches, 0 wall contacts |

- One random-car run (seed 15) had a 14.4 cm position error for 10 steps, in the start leg just
  past the opening (x 0.85, y 1.01). The start leg was not changed today. Not looked into yet.

## 6. Next steps
1. Board run with e225abd (deployed, laps started). Watch lap 3 and the stops. (Bowen)
2. Find out if a car was moved in lap 3, or if the row across the lane is a false reading. (Bowen)
3. If false readings recur: clear map cells the rover's own body has driven over. (Claude)

## 7. Not tested
- e225abd on the rover. The Pi's search time (the laptop is about 3 times faster).
- Whether 0.08 m/s is enough for the real motors at every stop.

---

# Part 3: board run 12 (e225abd), car B, and the fix (9a383c2)

**Log:** `demo.log` pulled after run 12. **Car layout:** Bowen's board map
(https://claude.ai/artifact/PiYPeoj4TX4cnuYWHVwSex). Car centres, in inches from the left wall
and the bottom wall:
- A: (8.25, 50.5), left lane, wall side;
- B: (17.75, 74.5), left lane, rail side, far end;
- C: (39.75, 74.0), right lane, wall side, far end.

Each car is 3.5 x 5.1 in.

## 1. Planned
Check the e225abd fixes: the lap-3 hang and the pauses at stops.

## 2. What happened
- All 3 laps done, parked in bay 2 (DONE), in **120.6 s**. Laps were about 38 s, about 48 s with
  the pit stop, and 34 s. The slowest planner step was 174 ms (run 11: 7.7 s).
- Bowen: the rover's **left side clips car B** nearly every lap, and it sometimes **backs into
  car B** during a strafe.
- Coming down the left lane, the log has it at x 0.24 m (9.4 in). Its side was then about 1.45 in
  from car B as mapped.
- The corner-2 turn was planned at y 1.68 m. It strafed right right away, with its back edge about
  0.85 in below car B's bottom end.
- In the bay, the PIT_STOP state flickered for 4.3 s instead of a steady 2 s.

## 3. Why
- **The side clip:** the planner only wanted 1.2 in from cars, and charged the same whether it
  passed at 1.2 in or 0.1 in.
  - Stray map cells 2-3 in inside the left wall, beside car B, made the gap look too narrow, so
    it squeezed toward B.
  - 1.45 in planned left no room for real-world error.
- **Backing into B:** a pivot approach accepted 0.4 in from a car. The strafe started while the
  rover was right beside B, and the wheels drift during strafes.
- **Bay flicker:** the pose wobbles about 1 cm in the bay. The stop dropped in and out of the
  1.2 cm tolerance, and the 2 s timer only counted while inside it.

## 4. Keep doing
- Use the board map to agree on where the cars are and which one is hit.
- Replay the exact layout in the sim (`board12.py`), with motor lag and a dead band, before deploying.

## 5. Change (done in 9a383c2, sim-tested)
- Points within 2.75 in of a wall count as wall (was 1.8 in). A car flush to a wall still shows,
  because its inner face is 3.5 in out.
- The rover aims for 2 in from cars, and the cost grows the closer it gets, so it centres in gaps.
  It slows to squeeze speed only within 1 in.
- Pivot approaches and strafes try 2 in, then 1 in, and 0.4 in only in a gap too narrow for more.
  The next-straight check is graded the same way.
- Waypoint moves steer back onto the line from the last waypoint.
- Pivot points, the bay and the finish stop within 1.2 cm; other stops within 2 cm.
- Once the bay stop starts, it stays stopped for the full 2 s.
- **Tried and dropped:** waiting at every stop until the rover had stopped moving.
  - A first version deadlocked: it overshot and then waited forever.
  - Fixed, it still cost about 14 s a run and gave 31 wall-contact steps in 12 runs.
- **Tried and dropped:** 1.2 cm at every stop. It crept along a top-wall strafe until the position
  drifted (stuck in 1 far-corner run), and stalled 2 of 40 random-car runs.

**Sim results, Bowen's layout, 20 runs (lag 0.3 s, dead band 0.06 m/s):**

| | Run-12 code (e225abd) | 9a383c2 |
|---|---|---|
| Car B within 1 in | 20 runs | 1 run (1 step) |
| Car B within 0.5 in | 7 runs | 0 |
| Car B touched | 1 run | 0 |
| Car A touched | 0 | 1 run (8 steps) |
| Wall-contact steps | 32 | 0 |
| Parked in bay | 19/20 | 20/20 |
| Median time | 116 s | 111 s |

The car A touch is in the run with slow simulated motors: the sideways move to pass A lags.

**Other benches, 9a383c2:**

| Bench | Result |
|---|---|
| Far-corner car, 36 runs | 0 car touches, 0 wall contacts |
| Empty board, 16 runs | 16 OK, 85 s |
| Random cars, 40 runs | 40 OK, 0 wall contacts, 39/40 fully in the bay |

Unit tests: 69 passed, including a new test with Bowen's layout. It fails on the run-12 code where
it backed into car B.

## 6. Next steps
1. Deploy 9a383c2 and run the same layout. Note any contact on the board map. (Bowen + Claude)
2. If car A gets touched on the board: give the crossover from car B to car A more distance. (Claude)

## 7. Not tested
- 9a383c2 on the rover. The sim's dead band and lag are guesses at the real motors.
- My bench counted every car-margin check twice until a fix in this session. The "runs with any"
  counts were not affected.
