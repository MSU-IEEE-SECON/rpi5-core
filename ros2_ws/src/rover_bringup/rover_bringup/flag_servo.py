"""flag_servo: the flag-raise servo on GPIO12 (physical pin 32), driven by the dashboard.

Down for the race, up when lap 3 starts (lap/info 'laps' reaches RAISE_AT_LAPS); D-pad up/down on
the controller and the dashboard buttons move it by hand. Wiring: signal to pin 32, servo power
from 5 V (not the Pi's 3.3 V), servo ground to a Pi ground.

The Pi has no GPIO library and Ubuntu leaves the RP1 PWM clock off (every period is refused), so
the pulses are timed in software through the GPIO character device (/dev/gpiochip4 on this Pi is
open to the dialout group; no sudo). A child process sends 50 Hz pulses for MOVE_S after each
move, then stops so the servo doesn't jitter.
# ponytail: pulses stop after MOVE_S (the servo holds by gear friction); pulse forever if the flag sags.
"""
import glob
import os
import struct
import subprocess
import sys
import threading
import time

PIN = 12                       # BCM GPIO12 = physical pin 32 (line 12 of the RP1 chip)
DOWN_US, UP_US = 2000, 1000    # pulse widths (us). Tune with POST /api/flag {"us": ...}, then set here.
RAISE_AT_LAPS = 2              # raise when 2 laps are done (lap 3 starts)
MOVE_S = 1.0                   # seconds of pulses per move

# Linux GPIO uAPI v2 (linux/gpio.h)
CHIPINFO = (2 << 30) | (68 << 16) | (0xB4 << 8) | 0x01            # GPIO_GET_CHIPINFO_IOCTL
GET_LINE = (3 << 30) | (592 << 16) | (0xB4 << 8) | 0x07           # GPIO_V2_GET_LINE_IOCTL
SET_VALUES = (3 << 30) | (16 << 16) | (0xB4 << 8) | 0x0F          # GPIO_V2_LINE_SET_VALUES_IOCTL
FLAG_OUTPUT = 1 << 3
REQ = struct.Struct('=64I32sQI5I240xII5Ii')                        # struct gpio_v2_line_request


def request_line(pin=PIN):
    """-> fd of `pin` as an output on the RP1 GPIO chip (label pinctrl-rp1)."""
    import fcntl                   # Linux only (the tests run on Windows too)
    errs = []
    for dev in sorted(glob.glob('/dev/gpiochip*')):
        try:
            chip = os.open(dev, os.O_RDWR)
        except OSError as e:
            errs.append(f'{dev}: {e.strerror}')
            continue
        try:
            info = bytearray(68)
            fcntl.ioctl(chip, CHIPINFO, info)
            if b'rp1' not in info[32:64]:
                continue
            req = bytearray(REQ.pack(*([pin] + [0] * 63), b'flag_servo', FLAG_OUTPUT, 0, *[0] * 5,
                                     1, 0, *[0] * 5, 0))
            fcntl.ioctl(chip, GET_LINE, req)
            return REQ.unpack(req)[-1]
        except OSError as e:
            errs.append(f'{dev}: {e.strerror}')
        finally:
            os.close(chip)
    raise RuntimeError('no RP1 GPIO chip we can open (%s)' % ('; '.join(errs) or 'none found'))


def pulse(fd, us, secs):
    """50 Hz pulses of `us` for `secs`; busy-waits the high part (run in its own process: no GIL)."""
    import fcntl
    hi, lo = struct.pack('=QQ', 1, 1), struct.pack('=QQ', 0, 1)
    end = time.monotonic() + secs
    while time.monotonic() < end:
        t0 = time.perf_counter()
        fcntl.ioctl(fd, SET_VALUES, hi)
        while time.perf_counter() - t0 < us * 1e-6:
            pass
        fcntl.ioctl(fd, SET_VALUES, lo)
        time.sleep(max(0.0, 0.02 - (time.perf_counter() - t0)))


def _open():
    """-> (send(us), how). send starts a child process that pulses the line (killing the last one)."""
    fd = request_line()
    child = [None]

    def send(us):
        if child[0] is not None and child[0].poll() is None:
            child[0].kill()
            child[0].wait()
        child[0] = subprocess.Popen([sys.executable, '-m', 'rover_bringup.flag_servo', str(fd), str(us)],
                                    pass_fds=(fd,))
    return send, 'GPIO12 software pulses'


class FlagServo:
    def __init__(self, opener=_open):
        self.opener = opener
        self.send = self.how = self.up = self.us = self.error = None
        self.lock = threading.Lock()

    def set(self, up=None, us=None):
        """Raise (up=True), lower (up=False), or send a raw pulse width (us, for tuning)."""
        with self.lock:
            us = int(min(2500, max(500, us if us is not None else UP_US if up else DOWN_US)))
            try:
                if self.send is None:
                    self.send, self.how = self.opener()
                self.send(us)
            except Exception as e:  # noqa: BLE001  (no GPIO, permissions, ...: report, never crash)
                self.error = f'{type(e).__name__}: {e}'
                return False, 'flag servo: ' + self.error
            self.up, self.us, self.error = up, us, None
            return True, 'flag %s (%d us, %s)' % ({True: 'UP', False: 'DOWN'}.get(up, 'moved'), us, self.how)

    def state(self):
        return {'up': self.up, 'us': self.us, 'how': self.how, 'error': self.error}


if __name__ == '__main__':      # child: python -m rover_bringup.flag_servo <fd> <us>
    pulse(int(sys.argv[1]), int(sys.argv[2]), MOVE_S)
