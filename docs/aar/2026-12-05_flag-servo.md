# After Action Report: flag-raise servo on pin 32

**Date:** 2026-12-05  **Session:** Bowen + Claude Code  **Code version:** e682aca

## 1. Planned
Add the team's flag-raise servo to the Pi:
- down for the race, up when lap 3 starts;
- raised and lowered by hand from the controller.

It works if:
- the servo moves on command from the dashboard and the controller;
- the down and up positions are right.

Bowen's choices:
- **Wiring:** signal on physical pin 32 (GPIO12).
- **Positions:** tunable.
- **Buttons:** D-pad up raises and D-pad down lowers.

## 2. What happened
1. **Design (b4ef99a).** The dashboard drives the servo, because it runs from boot and already reads the controller.
   - **Lap 3:** it raises when `lap/info` reports 2 laps done. After the pit stop, lap 2 counts as done and lap 3 starts.
   - **Laps start:** it lowers whenever laps start (D-pad left or **Arena laps**).
   - **By hand:** D-pad up/down works with AUTO on or off. There are also dashboard buttons and `POST /api/flag`.
2. **Hardware PWM, first try (f67c428).** The Pi has no GPIO Python library (no `lgpio`, `gpiod`, `gpiozero` or `RPi.GPIO`) and no internet.
   - The first plan was the Pi 5's hardware PWM.
   - Bowen ran `rover.sh flagsetup` (sudo) and rebooted. It added `dtoverlay=pwm,pin=12,func=4` and a service that exports the channel.
3. **Hardware PWM refused every period (e7295b6, 72d08a6, e57bbd5).**
   - After the reboot there were two 4-channel PWM chips: `1f00098000.pwm` (pin 32) and `1f0009c000.pwm` (fan).
   - On the right chip, every period was refused with `EINVAL`: 20 ms, 10 ms, 5 ms, 1 ms and 0.1 ms. `period` stayed 0.
4. **Diagnostics (f94c193).** `rover.sh flagdiag`, a dashboard action that needs no sudo, showed `/dev/gpiochip4` is `root:dialout`, mode `rw`. The `rover` user is in `dialout`. Kernel `6.8.0-1068-raspi`.
5. **Software pulses (6f08335, 8a14fdf).**
   - The dashboard requests GPIO12 through the Linux GPIO character device (uAPI v2, pure Python, no packages).
   - A child process sends 50 Hz pulses for 1 s per move. Busy-waiting the high part gives accurate timing, and the separate process keeps Python's GIL out of the way.
   - The first pulse worked: "flag moved (1500 us, GPIO12 software pulses)".
   - The hardware PWM setup was removed from the repo.
6. **Directions (e682aca).** The defaults (down 1000 µs, up 2000 µs) were backwards: D-pad down raised the flag. Swapped to down 2000 µs, up 1000 µs. Bowen: the positions are "PERFECT".

## 3. Why
- **Hardware PWM:** a period of 0 that refuses every new value points to the RP1 PWM0 clock not running under Ubuntu's kernel/device tree. This is a guess: the clock tree needs root to read, and it wasn't checked.
- **Directions:** the servo is mounted so that a longer pulse turns the flag down. Confirmed by Bowen on the rover.

## 4. Keep doing
- Read-only diagnostics through a dashboard action (`flagdiag`) instead of asking for an SSH session. Errors that name the exact file and value pointed straight at the cause.
- Test one pulse before tuning positions.

## 5. Change
- Check device permissions and installed libraries (`flagdiag`) before choosing how to drive new hardware. It would have skipped the sudo step and the reboot.
- Leftover on the Pi from step 2, harmless but no longer needed:
  - the `dtoverlay=pwm,pin=12,func=4` line in `/boot/firmware/config.txt`;
  - `flag-pwm.service`.

  To remove them (sudo): delete the overlay line, then run `sudo systemctl disable flag-pwm`.

## 6. Next steps
1. A full lap run to check the flag stays down for laps 1-2 and raises at lap 3 (Bowen + Claude).
2. Watch whether the flag sags while driving. The pulses stop after 1 s, and the servo holds only by gear friction. If it sags, keep the pulses on (`MOVE_S` in `flag_servo.py`) (Claude).
3. Optional: remove the overlay line and `flag-pwm.service` (Bowen, needs sudo).

## 7. Not tested
- The lap 3 raise on the board (unit test only: `test_flag_dpad_up_down_and_raise_once_at_lap_3`).
- Pulse timing under full lap load (LiDAR, lap driver and camera running).
- The flag holding position while driving over the board.
