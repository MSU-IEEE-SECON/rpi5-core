# Running the rover from the laptop

Everything goes through **`rover.ps1`** in the repo root. Open PowerShell in the
repo folder (GitHub Desktop: *Repository → Open in Command Prompt*, then type
`powershell`; or right-click the folder → *Open in Terminal*).

**Pi layout (since Nov 10):** code = git clone at `~/repos/rpi5-core` (update with
`git pull` when the Pi has internet, or `.\rover.ps1 deploy` from the laptop);
per-rover settings (self mask, LiDAR calibration) = `~/rover_data`, never touched by
pulls/deploys. The old `~/rover` folder is kept as `~/rover_archive`. ESP32 firmware
can be flashed from the Pi: `ESP_SKETCH_ROOT=~/repos/rpi5-core/firmware bash
~/sewer/esp32-firmware/upload.sh mecanum_auto` (compile.sh first).

## Web dashboard (no terminal needed)

Open **http://192.168.137.50:8080** in a browser on the laptop (or `.\rover.ps1 dashboard`).
The Pi starts it at boot. From the page you can:
- **STOP** (big red): stops the driving code at once, then shuts the demo down.
- Start **Arena laps** or the hallway demo; restart or stop.
- Run the LiDAR tools: Look, Snapshot, Self mask, Calibrate. Their output shows on the page.
- Watch status: is the demo running, LiDAR and ESP32 plugged in, scan rate, AUTO or manual.
- See the live LiDAR scan (shaded = the arc the driving code uses), the rover on the arena
  during laps (position, heading, leg, laps), and the live `demo.log`.
- Download `demo.log` or the latest snapshot.

**One-time install:** `.\rover.ps1 deploy`, then `.\rover.ps1 setup` (asks for the Pi password once
for sudo). After that, every `deploy` restarts the dashboard with the new code. It only runs
commands when a button is clicked. It never drives on its own. You still press **Y** on the controller.
If the page doesn't load: `ssh` in and run `journalctl -u rover-dashboard -n 30`.

### Updating the code from the dashboard

The **Update code** box installs a new version without PowerShell:
1. On the laptop: `python tools/make_bundle.py` makes `deploy/rover_code.tar.gz`
   (Claude makes it for you when it changes the code).
2. In the dashboard, pick that file and click **Upload + rebuild**. The page shows the build
   output, then the dashboard restarts by itself. Restart laps to use the new code.

Only code folders are accepted (`ros2_ws/src`, `pi_setup`, `tools`, `firmware`, `docs`). The
files it replaces are kept in `~/rover_data/deploy/backup_*.tar.gz` (last 5). The page shows
which version is on the Pi. The first time, the dashboard itself has to be updated with
`.\rover.ps1 deploy` once.

## Camera (Logitech USB webcam)

- The camera runs automatically during **Arena laps** (`camera_node`, 10 pictures a second).
  To look at it with the rover parked, press **Camera view** (runs for 3 minutes).
- The **Camera** card shows the live picture. Cyan = white lane paint it found, red = something
  coloured or dark on the floor (a car). During laps the paint (cyan) and cars (orange) are
  also drawn on the **Arena** map.
- Cars the camera sees go into the same obstacle map as the LiDAR's, so the racing line
  steers around them. Each one has to be seen in 3 pictures first, which filters out flicker.
- Calibration: the camera's angle and lens were worked out from a picture in the start box
  (pitch about 22 degrees down, turned 4 degrees left). If the camera mount gets bumped,
  re-take that picture. The numbers can be overridden in `~/rover_data/camera_calib.json`.
- `camera:=false` on the lap launch turns it off.

## Demo trials (the demonstration rubric)

Open **Demo trials** at the top of the dashboard (`http://192.168.137.50:8080/demo`). There is one
card per rubric requirement. Each card shows the trials done, the pass rate and whether the
requirement is met (once all the planned trials are in). **Undo last** removes a mistaken trial.
Trials are saved on the Pi in `~/rover_data/trials.json`.

Start **Arena laps** first for every rover test: it runs the LiDAR, the camera and the lap driver.

| Req | How to record it |
|---|---|
| A1, A2 | Run laps with AUTO as usual. The card shows the newest run's states and time (and ticks "pit stop correct" if it stopped in the pit). Enter the number of collisions you saw, check the pit box, **Record run**. One run = one A1 and one A2 trial. |
| A3 | Put the rover on a spot, tape-measure its **centre** (inches from the left wall and the bottom wall) and heading (90 = facing up the course). Enter them, **Measure with the LiDAR**, **Record**. Pass if the LiDAR is within 2 in. The board looks the same turned around, so the search starts near your numbers. |
| P1 | **From the controller, no typing.** Open floor, no walls or feet within 24 in of the car. Put the car past the 24 in mark on the ruler. Drive the rover toward it (AUTO off): press **Cross** when the car is at the 24 in mark (one rumble: counting), press **Cross** again at the car. Scans count from the first time the car is seen inside 24 in; it must be seen first at 22 in or more. The trial is recorded: one rumble = pass (seen in at least 80% of scans), two = fail, three = nothing counted. Mix the cars and which way they face. For a car off to the side, drive **toward** it (strafe), not straight ahead, or it leaves the +/-75 deg view and the scans count as misses. Drive with L1 held + stick; don't press D-pad left (restarts laps). (The card's buttons do the same. On the board, do A3 at the starting spot first and tick "on the board" so the walls are ignored.) |
| P2 | The **LiDAR** reads the flag: lowered = something 5-30 cm straight ahead of the LiDAR (2-12 in past the front), raised = that zone clear for 2 scans. The card shows "LiDAR: lowered/RAISED (n pts ahead)" live; check it with the flag down and up first. Tick **start on the flag**, put the rover in the start box with the flag lowered, press AUTO (the rover shows FLAG and waits), raise the flag. Time raise to first motion with a phone video, **Record**. The card also shows the rover's own time from seeing the flag to moving. Untick it after, or every AUTO waits for the flag. (Camera instead: lap driver parameter `flag_source: camera`.) |
| P3 | Rover in the pit facing a tag, camera no more than 16 in from the wall (the camera is 2 in right of centre: shift the rover about 2 in left so the tag is centred). Change the true tag on the card every trial and move the rover away and back between trials. Pick the true tag, **Read + record** (pass if the camera's best tag matches). The card shows what it sees live, about once a second. 7 trials of each tag. |
| D1-D3, R1-R3 | Manual tests: stopwatch and Pass/Fail buttons (D1 adds the 30 s tire change and passes at 2:45 or less). |

**Export for website** downloads `demo_results.js`. Copy it to the capstone website folder as
`assets/demo_results.js`; the website's Demonstration section then shows the results.

Start-flag tuning (camera parameters, `ros2 param set /camera_node ...` or in the launch):
`flag_roi` = part of the picture to watch (fractions x0, y0, x1, y1; default the top 40%),
`flag_green` = green share of it that means raised (default 0.03). Check the live green % on
the P2 card with the flag down and up before the trials. `tag_period` (default 1.0 s) sets how
often tags are read (0 turns tag reading off).

## Flag servo (pin 32)

- The flag servo signal goes to **GPIO12, physical pin 32**. Power the servo from 5 V, not the Pi's 3.3 V, and tie its ground to a Pi ground.
- It goes **down** when laps start (D-pad left or **Arena laps**) and **up** when lap 3 starts.
- To move it by hand, use **D-pad up** / **D-pad down** (this works with AUTO on or off), or the **Flag up** / **Flag down** buttons on the dashboard. The line under the buttons shows its state, or the error.
- Code: `flag_servo.py` (the dashboard drives it). To tune the positions, POST `/api/flag {"us": 1500}` (500-2500), then set `DOWN_US` / `UP_US` in `flag_servo.py` and redeploy.
- One-time setup on the Pi (it asks for the sudo password): `bash ~/repos/rpi5-core/pi_setup/rover.sh flagsetup`, then `sudo reboot`. This turns on the hardware PWM (`dtoverlay=pwm,pin=12,func=4`) and installs `flag-pwm.service`, which gives the dashboard access to it at each boot.

## Terminal commands

| Command | What it does |
|---|---|
| `.\rover.ps1 key` | **One time per laptop:** stops SSH asking for the Pi password every time |
| `.\rover.ps1 deploy` | Copies this repo's code to the Pi and rebuilds |
| `.\rover.ps1 mask` | Records the rover's own body in the LiDAR (rover in open space, nothing within 0.3 m of the front half) |
| `.\rover.ps1 calibrate` | **After moving/rotating the LiDAR:** finds the rover's front and the usable front arc. Hold a box ~50 cm in front, then front-left, when it says so. Saved on the Pi (`~/rover_data/lidar_calib.json`), survives deploys |
| `.\rover.ps1 look` | 20 s of the closest thing front/left/back/right, as the driving code sees it |
| `.\rover.ps1 lap` | **Arena laps** (Bug2): rover in the right lane facing up, then reconnect the controller and press **Y** |
| `.\rover.ps1 snapshot` | Save 2 s of raw LiDAR scans into this folder for Claude to analyse |
| `.\rover.ps1 start` | Starts the demo. Then connect the controller and press **Y** |
| `.\rover.ps1 stop` | Stops the demo |
| `.\rover.ps1 restart` | Stop + start (after `deploy` or `mask`) |
| `.\rover.ps1 status` | Running or not + last log lines |
| `.\rover.ps1 log` | Watch the log live (Ctrl+C stops watching, not the rover) |
| `.\rover.ps1 getlog` | Copies `demo.log` from the Pi into this folder, e.g. to send to Claude |
| `.\rover.ps1 dashboard` | Opens the web dashboard in the browser |
| `.\rover.ps1 ssh` | Just log in to the Pi |

Pi on a different address: add `-Pi rover@192.168.137.50`.
"Running scripts is disabled": run once `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`.

**Typical session after new code is pushed:**
```powershell
.\rover.ps1 deploy
.\rover.ps1 mask        # only after the rover's hardware changed (or the first time)
.\rover.ps1 restart
# connect the controller, press Y, test
.\rover.ps1 getlog
```

The same commands work on the Pi itself: `bash ~/repos/rpi5-core/pi_setup/rover.sh start` etc.

Note: when the Pi opens the ESP32's USB port the ESP32 restarts, so (re)connect the
controller **after** `start`/`restart`.
