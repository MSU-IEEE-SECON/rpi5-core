"""flag_servo: the flag-raise servo on GPIO12 (physical pin 32), driven by the dashboard.

Down for the race, up when lap 3 starts (lap/info 'laps' reaches RAISE_AT_LAPS); D-pad up/down on
the controller and the dashboard buttons move it by hand. Wiring: signal to pin 32, servo power
from 5 V (not the Pi's 3.3 V), servo ground to a Pi ground.

Pulses come from python3-lgpio if it is installed, else from the Pi 5's hardware PWM (the Pi has
no lgpio): one time, `rover.sh flagsetup` (sudo) adds `dtoverlay=pwm,pin=12,func=4` to
/boot/firmware/config.txt and flag-pwm.service, which exports the channel for the dashboard. Reboot.
"""
import glob
import os
import threading
import time

PIN = 12                       # BCM GPIO12 = physical pin 32 (PWM0 channel 0 on the Pi 5)
DOWN_US, UP_US = 1000, 2000    # pulse widths (us). Tune with POST /api/flag {"us": ...}, then set here.
RAISE_AT_LAPS = 2              # raise when 2 laps are done (lap 3 starts)


def _write(path, value):
    try:
        with open(path, 'w') as f:
            f.write(str(value))
    except OSError as e:
        raise OSError(e.errno, f'{e.strerror} writing {value} to {os.path.basename(path)}') from e


def _open():
    """-> (send(us), how). Raises RuntimeError if neither lgpio nor hardware PWM is available."""
    try:
        import lgpio
    except ImportError:
        lgpio = None
    if lgpio:
        for chip in (0, 4):    # the Pi 5's header is gpiochip4 on older kernels, gpiochip0 on newer
            try:
                h = lgpio.gpiochip_open(chip)
            except lgpio.error:
                continue
            if 'rp1' in lgpio.gpiochip_get_info(h)[3]:
                lgpio.gpio_claim_output(h, PIN, 0)
                return (lambda us: lgpio.tx_servo(h, PIN, us, 50)), 'lgpio'
            lgpio.gpiochip_close(h)
    errs = []
    # the Pi 5 has two 4-channel PWM blocks: 1f00098000.pwm drives GPIO12 (the overlay), the other the fan
    chips = sorted(glob.glob('/sys/class/pwm/pwmchip*'), key=lambda c: '98000.pwm' not in os.path.realpath(c))
    for chip in chips:
        name = '%s (%s)' % (os.path.basename(chip), os.path.realpath(chip).split('/')[-3])
        try:
            if open(chip + '/npwm').read().strip() != '4':     # the RP1 PWM blocks have 4 channels
                errs.append(name + ': not 4 channels')
                continue
            ch = chip + '/pwm0'
            if not os.path.isdir(ch):
                _write(chip + '/export', 0)
                time.sleep(0.2)
            try:
                _write(ch + '/period', 20_000_000)              # 50 Hz
            except OSError as e:                                # probe what the driver takes (debug)
                ok = []
                for p in (10_000_000, 5_000_000, 1_000_000, 100_000):
                    try:
                        _write(ch + '/period', p)
                        ok.append(p)
                    except OSError:
                        pass
                info = {f: open(f'{ch}/{f}').read().strip() for f in ('period', 'duty_cycle', 'enable')}
                raise OSError(e.errno, f'{e.strerror}; periods that work: {ok}; now {info}') from e
            _write(ch + '/enable', 1)
            return (lambda us: _write(ch + '/duty_cycle', us * 1000)), 'hardware PWM ' + name
        except OSError as e:
            errs.append(f'{name}: {e}')
    raise RuntimeError('no python3-lgpio and no hardware PWM on GPIO12 (%s); run once on the Pi: '
                       'bash ~/repos/rpi5-core/pi_setup/rover.sh flagsetup, then reboot' % ('; '.join(errs) or 'no PWM chips'))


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
