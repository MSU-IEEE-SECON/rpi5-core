"""IMU heading for the localizer (BNO055 on the ESP32, /imu). No ROS, so it can be tested off the robot.

It uses the orientation's yaw changes (the firmware runs the BNO055 in IMUPLUS: gyro + accelerometer,
no magnetometer), or integrates the gyro's yaw rate when there is no orientation. The units of the
rate are not assumed either (the firmware's is deg/s). The mounting is not assumed: during the first turns, while the LiDAR match is good, it compares its
own heading change with the LiDAR's and learns the sign and scale. Only then is it used.
"""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class ImuHeading:
    def __init__(self, need_turn=1.5, min_corr=0.9, stale_s=0.3):
        self.need_turn = need_turn     # rad of LiDAR-seen turning before it is trusted (~1 pivot)
        self.min_corr = min_corr
        self.stale_s = stale_s
        self.yaw = 0.0                 # integrated raw yaw (rad)
        self.t = None                  # time of the newest reading
        self.last_rate = None
        self.rate_seen = False
        self.last_q = None
        self.taken = 0.0               # self.yaw at the last take()
        self.sxy = self.sxx = self.syy = self.turned = 0.0
        self.scale = None              # learned: lidar_dth = scale * raw_dth

    def feed(self, t, rate=None, qyaw=None):
        """One reading at time t (s): yaw rate (rad/s) and/or orientation yaw (rad)."""
        ok_rate = rate is not None and math.isfinite(rate)
        if ok_rate and rate != 0.0:
            self.rate_seen = True          # a gyro at rest can read exactly 0; an unfilled field always does
        if ok_rate and (self.rate_seen or qyaw is None):
            if self.t is not None and self.last_rate is not None and 0 < t - self.t < 0.5:
                self.yaw += 0.5 * (rate + self.last_rate) * (t - self.t)
            self.last_rate = rate
        elif qyaw is not None and math.isfinite(qyaw):
            if self.last_q is not None:
                self.yaw += wrap(qyaw - self.last_q)
            self.last_q = qyaw
        else:
            return
        self.t = t

    def take(self, now):
        """Raw heading change since the last take(), or None if the IMU has gone quiet."""
        d = self.yaw - self.taken
        self.taken = self.yaw
        if self.t is None or now - self.t > self.stale_s:
            return None
        return d

    def observe(self, raw_dth, lidar_dth, good):
        """Learn sign and scale from scans where the LiDAR match is good and the rover turned."""
        if raw_dth is None or not good or abs(lidar_dth) < 0.03:
            return
        self.sxy += raw_dth * lidar_dth
        self.sxx += raw_dth * raw_dth
        self.syy += lidar_dth * lidar_dth
        self.turned += abs(lidar_dth)
        if self.turned >= self.need_turn and self.sxx > 0 and self.syy > 0:
            corr = self.sxy / math.sqrt(self.sxx * self.syy)
            k = self.sxy / self.sxx
            ok_k = 0.7 <= abs(k) <= 1.4 or 0.7 <= abs(k) * 57.2958 <= 1.4   # rad or deg readings
            self.scale = k if abs(corr) >= self.min_corr and ok_k else None

    def dth(self, raw_dth):
        """Calibrated heading change for the localizer, or None (not calibrated / no data)."""
        return None if raw_dth is None or self.scale is None else self.scale * raw_dth

    def status(self):
        if self.t is None:
            return 'no data'
        if self.scale is None:
            return 'learning (%.1f of %.1f rad)' % (self.turned, self.need_turn)
        return 'on (scale %+.2f)' % self.scale
