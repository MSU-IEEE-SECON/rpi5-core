# After Action Report: perception demo trials (P1, P2, P3)

**Date:** 2026-11-23 (prep on 2026-11-21 evening)  **Session:** Bowen + Claude Code  **Code version:** 9af4a28

## 1. Planned
Run the three perception requirements of the demonstration rubric on the rover and record them on the
dashboard **Demo trials** page:

| Req | Requirement | Trials | Pass |
|---|---|---|---|
| P1 | LiDAR detects each toy car within 24 in and ±75° of the heading in ≥ 80% of scans | 20 | ≥ 80% |
| P2 | From the start box, starts moving within 3.0 s of the flag being raised | 10 | ≥ 80% |
| P3 | Camera reads the AprilTag within 16 in | 21 (7 per tag) | ≥ 80% |

Two changes first (Bowen's requests): the start flag read by the LiDAR instead of the camera, and P1 run
from the controller with no typing.

## 2. What happened
Results (all trials: [2026-11-23_perception-trials.json](2026-11-23_perception-trials.json); also
`Desktop\CAPSTONE\Perception_Demo_Results.xlsx`, one sheet per requirement):

| Req | Trials | Passed | Result | Numbers |
|---|---|---|---|---|
| P1 | 20 (car A 1-10, car B 11-20) | 20 | MET | first seen at 22.7-23.9 in; 19 trials 100% of scans, lowest 93% (trial 18, 40/43); closest 2.0-8.6 in |
| P2 | 10 | 10 | MET | raise to moving 0.21-0.62 s (stopwatch); rover log, flag seen to drive command: 0.40 s (first), 0.00 s (other 9) |
| P3 | 24 (tag 1: 7, tag 2: 10, tag 3: 7) | 24 | MET | camera read the true tag every time; lens 16 in from the wall by tape; decode margin ~62-77 |

In order:
1. **LiDAR flag (1708302).** Lowered = at least 3 points 5-30 cm straight ahead of the LiDAR, within 6 cm of
   its axis; raised = that zone clear for 2 scans. On the real flag in the start box: 52-56 points down, 0 up.
   With the flag up, the nearest point ahead was the start opening's side, 7.2 in to the right (outside the zone).
2. **P1 from the controller (1708302).** Cross starts counting, Cross again stops and records; rumble 1x pass,
   2x fail. The rumble works through `joy/set_feedback`.
3. **Bug: P1 trial not saved (c7315fe).** The second Cross press stopped the count, then crashed
   (`ok` passed twice to `TrialLog.add`), so nothing was recorded and there was no second rumble.
4. **ESP32 after a reboot:** "session re-established" flood, no `/imu`, and manual driving (L1 + stick) did
   nothing. Restarting laps once fixed it (same as before).
5. **First real P1 trial: 50% (67/134 scans), failed.** Two causes in the dashboard counter, fixed in ade3b06:
   points closer than 12 cm were dropped, so the car vanished for the last 4.7 in; and scans before the car was
   inside 24 in counted as misses. Now: points down to 5 cm (the C1's minimum), and counting starts at the first
   sighting inside 24 in; the car must be seen first at 22 in or more, then in ≥ 80% of the scans after.
   The two bad trials were removed.
6. **Angled P1 trials driven straight forward: 3 of 4 failed (69-80%).** Last seen at 17.1-19.6 in. The car
   left the ±75° view as the rover passed it. Removed and redone driving toward the car (strafing): 4/4 at 100%.
7. An extra P1 trial (10:11, a stray Cross press after the 20) was removed at Bowen's request.
8. **P2:** 10 flag starts, timed by hand. All well under 3.0 s.
9. **P3:** first placement showed tag 1 cut off at the left edge of the picture (the camera is 2 in right of
   centre); after shifting the rover left it read steadily. One placement read ID 3: tag 1 and 3 had been
   swapped on the wall. The 21 trials came out 6/10/5 (the true tag was left on 2 for some); 3 more trials
   (1 of tag 1, 2 of tag 3) made it 7/10/7. Trials 23 and 24 were read from the same placement.
10. **Tag distance estimate (9af4a28):** recorded 24.5-29.8 in with the lens at 16 in. Corrected after the trials
    (see 3); now reads 13.7 in on the same tag.

## 3. Why
- P1 dropped the closest scans: the dashboard used the lap driver's 12 cm minimum range (there to cut the rover
  body); the C1 measures from 5 cm and the self mask removes the body anyway. Confirmed from `rmin_in` 4.8 in.
- Angled trials: confirmed by geometry. A car first seen at 24 in and lost at 17.1-19.6 in, with the rover driving
  straight, is at about 45-52° off the heading; it passes 75° at those distances.
- Tag distance: `tagStandard41h12` corners are the black border, 5 of the tag's 9 cells, but the estimate used the
  full 68 mm. 27 in × 5/9 = 15 in, matching the tape. Confirmed on the rover after the fix.
- P2 stopwatch times are mostly the timer's reaction; the rover's own delay is one or two scans (0.1-0.2 s).
- ESP32 reconnect flood after reboot: cause not found (firmware or agent); a lap restart clears it.

## 4. Keep doing
- Record trials on the dashboard and keep both the target (`truth`) and what the sensor gave (`read`, scans):
  it showed the P3 tag mix was really 6/10/5, and kept the data honest.
- Check sensor data on the rover before the trials (flag down and up, live camera picture).
- Controller-run trials: 20 P1 trials in about 20 minutes with no typing.

## 5. Change
- P1 procedure: for cars off to the side, drive toward the car (strafe), not straight ahead
  (in `docs/RUNNING_THE_ROVER.md`).
- P3 procedure: change the true tag on the card each trial; move the rover away and back between trials;
  shift the rover about 2 in left so the tag is centred for the camera.
- After every reboot, check `/imu` is up before driving; restart laps if not.
- Untick **start on the flag** after P2, or every AUTO run waits for a flag.

## 6. Next steps
1. Export the perception results to the website as one Perception demo (Bowen).
2. Autonomy trials A1-A3 on the board (Bowen + Claude).
3. Find why the ESP32 needs a second lap start after a reboot (drivetrain teammate).
4. Push these commits once Bowen has reviewed them (Bowen).

## 7. Not tested
- The flag start from a full lap run with the camera flag backup (`flag_source: camera`); only the LiDAR was used.
- P2 timed by video (the stopwatch includes reaction time).
- The corrected tag distance beyond one placement.
- Board runs with a9f06be (stay on the rover's own line); see the 2026-11-21 AAR.
