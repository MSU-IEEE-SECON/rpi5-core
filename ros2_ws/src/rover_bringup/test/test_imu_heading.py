"""IMU heading: learns sign and scale from good LiDAR turns before it is used; drops out when quiet."""
import math

from rover_bringup.imu_heading import ImuHeading


def test_learns_an_upside_down_gyro_then_gives_calibrated_turns():
    imu = ImuHeading()
    t = 0.0
    for _ in range(40):                          # turning at 1 rad/s; gyro mounted upside down, 5 % high
        raw0 = imu.take(t)
        for _ in range(10):
            t += 0.01
            imu.feed(t, rate=-1.05 * 1.0)
        raw = imu.take(t)
        assert raw0 is None or imu.scale is not None or imu.dth(raw) is None   # not used until learned
        imu.observe(raw, 0.1, good=True)         # the LiDAR saw 0.1 rad per scan
    assert imu.scale is not None and abs(imu.scale + 1 / 1.05) < 0.02
    imu.feed(t + 0.1, rate=-1.05)
    assert abs(imu.dth(imu.take(t + 0.1)) - 0.1) < 0.01
    assert imu.take(t + 1.0) is None             # no data for 0.9 s: not used


def test_rate_reading_zero_at_rest_still_counts_as_data():
    imu = ImuHeading()
    imu.feed(0.0, rate=0.3)
    imu.feed(0.1, rate=0.0)                      # a BNO055 at rest reads exactly 0
    imu.feed(0.2, rate=0.0)
    assert imu.take(0.25) is not None and abs(imu.yaw - 0.015) < 1e-9


def test_a_gyro_in_degrees_per_second_is_learned_too():
    """The firmware's gyro rate is Adafruit getVector(VECTOR_GYROSCOPE): deg/s."""
    imu = ImuHeading()
    t = 0.0
    for _ in range(40):
        imu.take(t)
        for _ in range(10):
            t += 0.01
            imu.feed(t, rate=math.degrees(1.0))
        imu.observe(imu.take(t), 0.1, good=True)
    assert imu.scale is not None and abs(imu.scale - 1 / 57.2958) < 0.001


def test_orientation_yaw_steps_across_the_wrap_are_small():
    imu = ImuHeading()
    imu.feed(0.0, qyaw=3.10)
    imu.feed(0.1, qyaw=-3.10)                    # +0.083 rad across +-pi
    assert abs(imu.take(0.15) - (2 * math.pi - 6.20)) < 1e-9
