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
