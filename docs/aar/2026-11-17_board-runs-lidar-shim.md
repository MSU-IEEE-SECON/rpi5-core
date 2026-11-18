# After Action Report: board runs, camera phantoms, LiDAR floor hits, first car runs

**Date:** 2026-11-17 (evening)  **Session:** Claude Code (desktop) + Bowen at the board, Pi on Ethernet
**Code version:** `6becc28` (planner car-contact fix `a3e45d1` + plan time in the log), with
`use_camera: false` in `config/lap.yaml` from run 2 on

## 1. Planned
- Deploy the planner fix from earlier today and check 3 laps on the empty board.
- Measure planner time per step on the Pi.
- Then laps with cars.

Success: empty-board laps about as good as the 81 s run (30/25/25 s), then 3 laps with cars.

## 2. What happened
1. Deployed `8907bb8` from the dashboard (no SSH: the Pi has no key for this laptop yet). Added
   `plan=..ms max=..ms` to the lap log line (`6becc28`) so the Pi reports planner time.
2. **Run 1, empty board, camera on:** 3 laps, 36.8/34.2/40.0 s (111 s). 153 of 223 log lines
   in SQUEEZE. 896 one-inch obstacle cells on an empty board, mostly a band 2 to 9 in from the
   left wall (y 31 to 88 in). Planner time grew with them: median 10/31/63 ms per lap, max 254 ms
   (scans come every 100 ms). 193,623 camera points were added to the map.
3. **Run 2, empty board, camera off:** 35.5/29.1/29.7 s (94 s). 58 of 186 lines in SQUEEZE,
   33 cells, plan time median 7.4 ms, max 15.6 ms. Still slow and jittery in the far-end turn of
   the right lane. First start went wrong again.
4. **Floor hits:** with the rover still in the start box, 20 beams straight ahead returned 1.29 to
   1.56 m (a diagonal line across the right lane, nothing there). From the opening (y 0.93 m) the
   line was again 1.3 to 1.5 m ahead, so it moved with the rover. The LiDAR plane was tilted about
   2 degrees down to the front-right and hit the floor.
5. **First-start goof reproduced offline:** the start search on the real start-box scan (rover at
   y 0.52 m) returned y 0.90 m, quality 0.75, against 0.77 for the right answer. The floor line
   hides the far wall (the only y reference in view) and the search matches the line to the wall.
6. **Bowen shimmed the LiDAR.** Straight ahead now reads 1.80 to 1.81 m (the far wall). 0 points
   off the map inside the ±75 degree view (was 20). Start search: y 0.52 m, quality 0.89.
7. **Run 3, empty board, camera off, shimmed:** first start right (quality 1.00). 28.7/24.5/24.9 s
   (**78.9 s**, best so far). 0 SQUEEZE, 2 obstacle cells, plan time median 2.8 ms, max 8.5 ms,
   localization quality never below 0.91, largest offset from the racing line 6.2 cm.
8. **Run 4, 3 cars, camera off (LiDAR only), two runs:**

| | 4a | 4b |
|---|---|---|
| Laps | 36.1 / 32.8 / 33.8 s (103.5 s) | 37.9 / 34.6 / 34.3 s (106.8 s) |
| First start | right (quality 0.92) | right (quality 0.87) |
| LOST / STUCK | 0 / 0 | 0 / 0 |
| Plan time (both runs) | median 12.0 ms, p95 16.3, max 26.1 | |
| Lowest localization quality | 0.67 (right lane, y 1.0 m, cars hiding walls) | |

   Cars in the LiDAR map: left lane against the left wall at y 45 to 51 in; right lane near the
   rail at the far end, y 72 to 78 in; in 4b a right-lane car on the rail side at y 46 to 53 in
   (4a had a small blob in the left lane at 16 in, y 69 to 71 in instead).
   Rover body vs the end-of-run car map, more than 2 cm overlap (possible contact):
   4a at the left car (3.2 cm) and at (12, 64) in (3.4 to 3.6 cm, laps 2 and 3);
   4b at the right-lane car just after the start (2 to 7 cm for about 5 s) and at the left car
   (3.6 and 4.3 cm). The map is in 1 in cells and from the end of the run, so this is +-2 cm, and
   a pushed car smears the map. Not confirmed by eye yet.
   Two short tries between 4a and 4b (stopped after 0.1 s and 10.6 s) were Bowen stopping it.

## 3. Why
- **Confirmed:** the camera made the left-lane phantoms. With `use_camera` off they were gone.
  What it sees there is not known yet (from the start box it marks nothing).
- **Confirmed:** the phantoms made the planner slow (time grows with obstacle cells), which made
  the corners late and jittery in run 1.
- **Confirmed:** the LiDAR floor hits made the far-end phantom and the wrong first start. The shim
  removed both.
- **Not known:** whether the rover touched cars in run 4. The overlaps above are within map error
  for 0.5 to 2 cm and need Bowen's notes.

## 4. Keep doing
- One change per run, then compare SQUEEZE count, obstacle cells, lap times and plan time.
- Pull a still scan (`/api/scan`) and check it against the map when something looks phantom.

## 5. Change
- Check the LiDAR is level after any work on the mount: from the start box, straight ahead must
  read about 1.8 m.
- `config/lap.yaml`: `use_camera: false` until the camera false detections are fixed.
- `lap_driver.py`: plan time in the log line.

## 6. Next steps
1. Bowen: say where the cars were in run 4 and whether the rover bumped or pushed any.
2. Camera false detections in the left lane: park the rover in the left lane facing the pit and
   grab `/files/live.png` (cars in red) to see what it marks (Claude + Bowen).
3. If run 4 did touch cars: look at the right-lane car right after the start (the plan joins the
   racing line there with an offset of -0.06 m) (Claude).
4. Cap planner work so a busy obstacle map can't push a step past about 50 ms (Claude).
5. Optional: lower `obstacle_range` from 1.6 m to 1.2 m and search the start box first, as a
   second guard against floor hits (Claude).
6. Put an SSH key on the Pi (Bowen types the password once) so Claude can run scripts there.

## 7. Not tested
- Camera car detection with real cars (camera was off from run 2 on).
- Whether the 2.2 cm wall margin matters by itself (no wall contact seen in run 3).
- Pit stop, AprilTags.

Logs: `~/demo.log` on the Pi for each run, downloaded to the laptop scratchpad during the session
(not committed). Commits: `8907bb8`, `6becc28`, and this report's commit.
