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

---

# Part 4: car layouts on 9a383c2 (8 AUTO runs) and the fix (264e250)

**Log:** `demo.log` with 8 AUTO runs on 9a383c2. Car positions are from each run's obstacle map
(1-in cells, the faces the LiDAR saw), in inches from the left wall and the bottom wall.

## 1. Planned
Try different car layouts on 9a383c2 (Bowen: "some worked").

## 2. What happened

| Run | Cars, mapped (x, y in) | Result |
|---|---|---|
| 1 | left wall low (4-10, 47-54); left rail far (16-21, 71-77); right wall far (38-44, 71-77) | done, 108 s |
| 2 | left wall far (6-12, 73-80); left rail near (17-21, 43-48); right wall near (40-44, 42-49) | done, 113 s |
| 3, 4 | left rail far (16-21, 74-80); left rail near (17-21, 44-48); right rail near (27-33, 43-49) | done, 102 s and 103 s |
| 5, 6 | left wall far (5-11, 73-81); left middle near (12-18, 45-51); right rail far (27-33, 73-78) | stopped by hand at about 20 s |
| 7 | left wall far (3-9, 71-78); left middle near (13-19, 43-51); right rail far (27-33, 73-80) | done, 109 s |
| 8 | left wall far (4-9, 71-78); right rail far (27-32, 73-79); right wall near (39-44, 45-52) | stopped by hand in lap 2 |

- All three stops were at the top of the left lane, just after the top-left pivot.
- In each, the match quality fell from about 0.9 to 0.44-0.66. The pose jumped up to 4 in
  sideways within a second (run 5: x 16.1 → 20.5 → 16.5 in), and the rover strafed to follow it.
- The heading estimate drifted 25 deg while the planner commanded a turn the other way.
- The LOST lines after DONE in runs 2-4 are the rover being picked up while AUTO was still on.

## 3. Why
- **Every failing run had a car by the left wall at the far end AND a car by the rail in the right
  lane at the far end.** Runs 1-4 never had both.
- Facing down the left lane from the top-left corner, the rover fixes its x from the left wall and
  from the right wall beyond the rail. The rail is invisible to the LiDAR.
- Those two cars hide parts of both walls. Their inner faces are flat, parallel to the walls, and
  8-10 in in front of them, so the wall matching took car faces for walls. *(This is inferred from
  the log; not confirmed with raw scans.)*
- Run 7 had the same two cars and finished. That car was about 2 in closer to the wall, and the
  rover drove through at 0.25 m/s instead of squeezing at 0.09 m/s.
- Layout 5/6 is also very tight on its own. In the sim it is within 0.5 in of two cars in every run:
  1.2 in past the left-wall car, then across to pass the middle car on the wall side.
- **Found by the bench, separate from the board runs:** leaving the start box, the start leg asked
  for 0.03 m/s sideways when 1-2 cm off its lane position. That is below the dead band, and it held
  forward speed at 0. One random-car run stalled for 140 s.

## 4. Keep doing
- Read each run's obstacle map as the car layout. It gives the layouts without anyone noting them.

## 5. Change (done in 264e250)
- LiDAR points within 3 cm of mapped car cells are left out of the wall matching and the
  relocalization search (`PathLap.not_cars`), in lap_driver and in the sim.
- Start leg: it strafes at 0.08 m/s or more when more than 2 cm off its lane position, and counts
  within 2 cm as there.

**Sim results (dead band 0.06 m/s):**

| Bench | Result |
|---|---|
| Far-corner car, 36 runs | 0 car touches, 0 wall contacts |
| Car-B layout, 20 runs | 20 OK; car B never within 0.5 in; car A touched in 1 run (9 steps) |
| Layout 5/6, 12 runs | 12 OK; no touches; within 0.5 in of two cars in every run |
| Empty board, 16 runs | 16 OK |
| Random cars, 40 runs | 40 OK, 0 wall contacts |

Unit tests: 70 passed.

## 6. Next steps
1. Run layouts 5/6 and 8 again on 264e250. (Bowen)
2. Before that, if possible: rover at the top-left pivot spot facing down, with layout 5's cars,
   then dashboard **Snapshot**. That checks the wall matching on real scans, with and without the
   change. (Bowen, then Claude)
3. Draw the legal car zones on the board map, and check them against Game Manual Fig. 3.2.1. The
   zone description in `docs/07_arena.md` doesn't add up: 2 + 16 + 2 in is less than the 22.9 in lane. (Claude)

## 7. Not tested
- 264e250 on the rover. The sim can't reproduce the localization jumps (box cars, clean LiDAR), so
  the fix for runs 5, 6 and 8 is not yet confirmed.

---

# Part 5: car C, the IMU, and "it keeps hitting the second car" (3627d45 to ce2679c)

## 1. Planned
- Fix the rover driving into car C (board map: A (42.5, 51.5), B (16.25, 75.5), C (32, 75.5) in).
- Use the BNO055 IMU.
- Check that `/odom` is used, and find where its turn rate comes from.

## 2. What happened
- **Car C (run 11, 264e250):**
  - Up the right lane, the top-right turn took over at y 57.5 in, beside car A.
  - It strafed at once to x 38.4 in and drove up past C; the rover's left side was at 33.3 in,
    C's right edge at 33.75 in.
- **Firmware (esp32-firmware 440aff0, read with the dashboard's `fwinfo`):**
  - `/odom`'s turn rate is from the wheel encoders only.
  - `/imu` is `sensor_msgs/Imu` at 50 Hz, from the BNO055 in IMUPLUS (no magnetometer).
  - Its gyro rate is in deg/s, not rad/s (Adafruit `getVector(VECTOR_GYROSCOPE)`).
- **Lap log on 80d5ef6:**
  - `/odom` fresh at 9-20 Hz, its turn rate tracking the LiDAR's.
  - The IMU calibrated on the first pivot: scale +0.93 to +0.98.
- **After the first lap launch following a reboot:** the ESP32 link retried 39 times, and `/imu`
  and `/wheel_speeds` were missing. Restarting laps fixed it.
- **Runs 3, 5, 7, 9 on 80d5ef6 (all stopped by hand).** Mapped cars:
  - left wall near (6-10, 46-50);
  - right lane by the rail, near end (28-32, 47-51);
  - right lane by the rail, far end (27-33, 73-77).

  The top-right turn drove up at x 0.93-0.96 m (36.6-37.8 in), into the second car. Run 2 (other
  layout) finished in 118.7 s.

## 3. Why
- **Car C:** the corner planner could strafe only at the start (beside A) or at the end (through
  C). It never tried the gap between them, so it fell back to 0.4 in clearance.
- **Second car:** the turn was planned on a partial view of the car, then followed with no re-check.
  - With the end-of-run map, the search picks x 1.02 m, which clears.
  - The sim never showed this: its cars are boxes that are mapped whole as soon as they're in view.
- **IMU:** with deg/s readings the learned scale would be about 1/57. My first version only accepted
  0.7-1.4, so it would never have switched on (caught by reading the firmware, before a board run).
- **Getting "worse":** today's failures came from harder layouts the sim can't reproduce (partial
  car views, localization jumps), plus many changes deployed in one day without a fixed set of
  board checks.

## 4. Keep doing
- Read the firmware before using a sensor (`fwinfo`).
- Reproduce each board failure in a unit test that fails without the fix (`test_turn_is_planned_again_when_more_of_a_car_is_mapped`).

## 5. Change (done)
- **3627d45:** turn approaches can drive straight, strafe in the gap, then go on. The top-right pivot
  keeps the LiDAR 15 cm from the top wall (9.5 cm was under its 12 cm minimum range).
- **c5cab9a, 80d5ef6:**
  - IMU heading: it learns sign and scale from good LiDAR turns, and uses the fused orientation
    (gyro rate only as a fallback, deg/s allowed).
  - A poor scan whose heading disagrees with the IMU by more than 3.4 deg is re-solved with the
    heading held.
  - The log shows `/odom` freshness and the turn rate from the LiDAR, `/odom` and the gyro.
- **a3cbcc3:** during a turn, the planned path is re-checked every step against the current map
  (along the planned lines, no margin). If a car is inside it, the turn is planned again.
  - A first version (1 cm margin, swept from the rover's own position) re-planned far too often:
    the mid-lane car in setup 4 was hit in 12 of 12 sim runs. Dropped.
- **ce2679c:** straights 0.26 m/s (was 0.28), turn moves 0.20 m/s (was 0.28). Bowen: 2:20 is enough.

**Sim results at ce2679c (dead band 0.06 m/s):**

| Bench | Result |
|---|---|
| Two cars by the rail, 20 runs | no car touched; median 106 s |
| Car C layout | C never within 0.5 in; one 1-step wall touch in 20 runs |
| Car B layout, setup 4, far corner | as before, 0 wall contacts |
| Random cars, 40 runs | all OK; slowest 130 s |

Board runs have been 5-10 s slower than the sim.

## 6. Next steps
1. Deploy ce2679c and rerun the two-cars-by-the-rail layout. Watch `replans=` in the log. (Bowen + Claude)
2. **A fixed set of 4 board layouts**, run on every version: easy, car B, slalom (car C), and two
   cars by the rail. (Bowen places, Claude adds them to the board map)
3. Make the sim map cars partially (some faces missing, cars appearing gradually), so it catches
   what the board shows. (Claude)
4. Add the same re-check to the pit sequence. (Claude)
5. Car A above the start opening is still brushed after the pit stop in the sim (start leg). (Claude)

## 7. Not tested
- a3cbcc3 and ce2679c on the rover.
- The IMU's effect on the top-left-corner failures (runs 5, 6, 8 of part 4): the sim can't
  reproduce them.
