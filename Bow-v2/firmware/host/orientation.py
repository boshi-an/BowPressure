"""Gravity-referenced IMU orientation for the live viewer."""
from math import atan2, cos, expm1, hypot, isfinite, pi, sin


def _multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _rotate(q, v):
    w, x, y, z = q
    vx, vy, vz = v
    # v + 2w(q.xyz × v) + 2q.xyz × (q.xyz × v)
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def _tilt_toward_up(vector, fraction=1.0):
    """Rotate by a fraction of the smallest angle to world up."""
    x, y, z = vector
    horizontal = hypot(x, y)
    if horizontal < 1e-12:
        if z >= 0:
            return (1.0, 0.0, 0.0, 0.0)
        # Upside down admits any horizontal rotation axis.
        half_angle = fraction * pi / 2
        return (cos(half_angle), sin(half_angle), 0.0, 0.0)
    half_angle = fraction * atan2(horizontal, z) / 2
    scale = sin(half_angle) / horizontal
    return (cos(half_angle), y * scale, -x * scale, 0.0)


class Orientation:
    """Estimate a body-to-world quaternion in (w, x, y, z) order.

    The accelerometer's specific force points up at rest, so +Z is up
    in the world frame. Gravity constrains tilt; heading is relative.
    """

    _UPDATE_US = 5_000
    _MAX_INTERVAL_US = 100_000
    _TILT_TIME_US = 750_000
    _MAX_GRAVITY_ERROR_G = .25
    _RADIANS_PER_DPS_US = pi / 180_000_000

    def __init__(self):
        self.reset()

    def _clear_interval(self):
        self._elapsed_us = 0
        self._angular_sum = [0.0, 0.0, 0.0]
        self._accel_sum = [0.0, 0.0, 0.0]

    def reset(self):
        self.quaternion = None
        self._stamp_us = None
        self._segment = None
        self._clear_interval()

    def update(self, stamp_us, acceleration_g, angular_velocity_dps, *, segment=None):
        """Consume one chronological sample and return the latest orientation.

        Use the IMU sample clock in microseconds. Segment changes discard the
        ambiguous interval while keeping the current pose. Use reset() when
        starting a different device or MCU epoch.
        """
        if stamp_us is None or not isfinite(stamp_us):
            return self.quaternion
        previous = self._stamp_us
        if segment != self._segment:
            self._clear_interval()
            self._segment = segment
            previous = None
        elif previous is not None and (stamp_us < previous or stamp_us - previous > self._MAX_INTERVAL_US):
            self.reset()
            self._segment = segment
            previous = None
        self._stamp_us = stamp_us

        if self.quaternion is None:
            if abs(hypot(*acceleration_g) - 1) < self._MAX_GRAVITY_ERROR_G:
                self.quaternion = _tilt_toward_up(acceleration_g)
            return self.quaternion
        if previous is None or stamp_us == previous:
            return self.quaternion
        gx, gy, gz = angular_velocity_dps
        # The IMU reports ±4000 degrees per second. Ignore invalid samples.
        if not (-4000 <= gx <= 4000 and -4000 <= gy <= 4000 and -4000 <= gz <= 4000):
            self._clear_interval()
            return self.quaternion
        dt = stamp_us - previous
        ax, ay, az = acceleration_g
        self._angular_sum[0] += gx * dt
        self._angular_sum[1] += gy * dt
        self._angular_sum[2] += gz * dt
        self._accel_sum[0] += ax * dt
        self._accel_sum[1] += ay * dt
        self._accel_sum[2] += az * dt
        self._elapsed_us += dt
        if self._elapsed_us < self._UPDATE_US:
            return self.quaternion

        elapsed = self._elapsed_us
        rx, ry, rz = (value * self._RADIANS_PER_DPS_US for value in self._angular_sum)
        angle = hypot(rx, ry, rz)
        pose = self.quaternion
        if angle > 0:
            scale = sin(angle / 2) / angle
            pose = _multiply(pose, (cos(angle / 2), rx * scale, ry * scale, rz * scale))

        # Reduce correction weight as translational acceleration becomes
        # visible in the time-weighted specific-force magnitude.
        norm = hypot(*self._accel_sum) / elapsed
        error = abs(norm - 1)
        if error < self._MAX_GRAVITY_ERROR_G:
            confidence = 1 - error / self._MAX_GRAVITY_ERROR_G
            gain = confidence * -expm1(-elapsed / self._TILT_TIME_US)
            tilt = _tilt_toward_up(_rotate(pose, self._accel_sum), gain)
            pose = _multiply(tilt, pose)

        length = hypot(*pose)
        self.quaternion = tuple(value / length for value in pose)
        self._clear_interval()
        return self.quaternion


class BowOrientation(Orientation):
    """Add a left-facing heading reference for the gravity-down viewer."""

    def reset(self):
        super().reset()
        self._heading = None

    def _gravity_down_pose(self):
        w, x, y, z = self.quaternion
        # Rotate the filter's world frame 180° about X.
        return -x, w, -z, y

    def update(self, stamp_us, acceleration_g, angular_velocity_dps, *, segment=None):
        pose = super().update(stamp_us, acceleration_g, angular_velocity_dps, segment=segment)
        if pose is not None and self._heading is None:
            gravity_down = self._gravity_down_pose()
            # Local +Y runs toward the tip and viewer +Y projects to screen left.
            x, y, _ = _rotate(gravity_down, (0, 1, 0))
            if hypot(x, y) > .01:
                angle = atan2(x, y)
            else:
                # A vertical bow uses its transverse axis to establish heading.
                x, y, _ = _rotate(gravity_down, (1, 0, 0))
                angle = -atan2(y, x)
            self._heading = (cos(angle / 2), 0, 0, sin(angle / 2))
        return pose

    @property
    def viewer_quaternion(self):
        if self._heading is None:
            return None
        return _multiply(self._heading, self._gravity_down_pose())
