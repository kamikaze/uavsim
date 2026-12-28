"""Works out attitude, speed and position from the sensors, many times per second. No hardware here.

The gyroscope and the accelerometer carry the values from one moment to the next. They drift, so the GPS receiver,
the barometer and the compass pull them back slowly:

- The accelerometer can't tell a tilt from an acceleration. But a wrong tilt turns a part of gravity into a speed that
  the GPS receiver does not see. So the difference in speed corrects the tilt, also in turns and in climbs.
- The compass corrects the heading. Without one the direction of the flight has to do.
- The barometer corrects height and climb. It depends on the weather, so the GPS height corrects the barometer.

Axes: x, y, z are forward, right and down in the aircraft. Outside they are north, east and down.
"""

from math import asin, atan2, cos, degrees, pi, radians, sin, sqrt

from magnetic import declination
from runway import METRES_PER_MINUTE

GRAVITY = 9.80665
MS_PER_KNOT = 0.514444


def turned(angle):
    """The same angle from -pi to pi."""
    return (angle + pi) % (2 * pi) - pi


def pressure_altitude(pressure_hpa):
    """Metres above sea level in the standard atmosphere."""
    return 44330.8 * (1 - (pressure_hpa / 1013.25) ** 0.190263)


def expected_airspeed(speed_kt, altitude_m):
    """Knots, calibrated: what the airspeed sensor should show at this speed when there is no wind.

    It is less than the real speed, because the air higher up is thin.
    """
    return speed_kt * (1 - 2.2558e-5 * min(20000, max(0, altitude_m))) ** 2.128


class FlightState:
    """What the autopilot and the screens know about the aircraft. None means unknown."""

    def __init__(self):
        self.lat = None  # (degrees, minutes, 'N' or 'S')
        self.lon = None  # (degrees, minutes, 'E' or 'W')
        self.altitude_m = None
        self.climb = None  # m/s
        self.speed_kt = None  # Over the ground
        self.course = None  # Direction of movement. It differs from the heading in a crosswind.
        self.airspeed_kt = None
        self.height_m = None  # Above the ground, not above sea level
        self.too_high = False  # True when the sensor for it works, but the ground is out of its reach
        self.heading = None
        self.roll = None
        self.pitch = None
        self.time = None  # UTC, as 'hh:mm:ss'


class Estimator:
    # How fast each correction works, in radians per second: slowly in flight, and fast at the start.
    TILT = 0.2
    HEADING = 0.1
    HEIGHT = 0.5
    START = 1.0
    START_SECONDS = 20
    READY_SECONDS = 3
    SETTLE_SECONDS = 8  # Until then a difference comes from a wrong attitude, not from the gyroscope.
    POSITION = 1.0  # Share of a position error that is corrected per second
    WEATHER_SECONDS = 40  # How slowly the GPS height corrects the barometer
    LARGEST_BIAS = 0.02  # Radians per second. Twice what the data sheet of the gyroscope allows.
    # A larger difference than this means a wrong attitude, not a wrong gyroscope.
    SMALL_ANGLE = 0.2  # Radians
    SMALL_SPEED = 3  # m/s
    # A larger difference than this is a jump, such as an aircraft that was moved in the simulator.
    JUMP_MS = 30
    JUMP_M = 300
    SILENT_SECONDS = 2  # After this long the next best source takes over.
    COURSE_SPEED = 20  # m/s. Faster than this the aircraft points roughly where it flies.
    STEADY = 10  # Samples
    TRIES = 25  # After so many unsteady samples it starts anyway, as if level, and the GPS corrects it.
    UPSIDE_DOWN = 20  # Fixes in a row
    STEEP = 0.9  # Cosine of the bank from which on the compass does not count
    HISTORY = 32

    def __init__(self, gps_delay):
        self.gps_delay = gps_delay  # Seconds
        self._q = None  # Attitude as a quaternion
        self._steady = (0, 0, 0, 0)  # How many steady samples, and their sum
        self._tries = 0
        self._wrong = 0  # Fixes in a row with gravity from the wrong side
        self._r = (1, 0, 0, 0, 1, 0, 0, 0, 1)  # The same as a rotation matrix, from the aircraft to the outside
        self.bias = (0.0, 0.0, 0.0)  # What the gyroscope shows when nothing turns
        self._vn = self._ve = self._vu = 0.0
        self._fn = self._fe = self._fd = 0.0  # Acceleration since the last fix, times the seconds
        self._up = None  # Metres above sea level
        self._lift = 0.0  # Error of the upward acceleration
        self._offset = None  # Metres to add to the height of the barometer
        self._lat = self._lon = None  # [degrees, minutes], both with the sign
        self._shrink = 1.0  # Length of a minute of longitude, compared with one of latitude
        self._declination = 0.0
        self._declination_at = None
        self._has_heading = False
        self._past = [0.0] * (2 * self.HISTORY)  # The latest speeds
        self._next = 0
        self._step = 0.02
        self._moved = 0.0  # Seconds since the position was moved on
        self._running = 0.0  # Seconds since the start
        self._age = 0.0  # Seconds since the start, or since a jump
        self._gps_age = self._compass_age = self._baro_age = 1e3

    @property
    def ready(self):
        """True when everything that the autopilot needs is known."""
        known = self._lat is not None and self._up is not None and self._has_heading
        return known and self._running > self.READY_SECONDS

    def _speed_of(self, usual):
        return max(usual, self.START * (1 - self._age / self.START_SECONDS))

    # The motion sensor

    def motion(self, dt, gx, gy, gz, ax, ay, az):
        """Rates of turn in radians per second and acceleration in m/s2, over the last dt seconds.

        The acceleration is the one that a sensor feels: 9.8 upward, so -9.8 for z, when the aircraft stands still.
        """
        if self._q is None and not self._level(ax, ay, az):
            return

        a, b, c, d = self._q
        bx, by, bz = self.bias
        half = dt / 2
        x, y, z = (gx - bx) * half, (gy - by) * half, (gz - bz) * half
        w = 1 - (x * x + y * y + z * z) / 2
        a, b, c, d = (
            a * w - b * x - c * y - d * z,
            a * x + b * w + c * z - d * y,
            a * y - b * z + c * w + d * x,
            a * z + b * y - c * x + d * w,
        )
        n = 1.5 - 0.5 * (a * a + b * b + c * c + d * d)  # Keeps the length at 1.
        a, b, c, d = a * n, b * n, c * n, d * n
        self._q = a, b, c, d

        bb, cc, dd = 2 * b * b, 2 * c * c, 2 * d * d
        bc, ad, bd, ac, cd, ab = 2 * b * c, 2 * a * d, 2 * b * d, 2 * a * c, 2 * c * d, 2 * a * b
        self._r = r = (1 - cc - dd, bc - ad, bd + ac, bc + ad, 1 - bb - dd, cd - ab, bd - ac, cd + ab, 1 - bb - cc)

        north = r[0] * ax + r[1] * ay + r[2] * az
        east = r[3] * ax + r[4] * ay + r[5] * az
        down = r[6] * ax + r[7] * ay + r[8] * az
        up = -down - GRAVITY
        self._running += dt
        self._age += dt
        self._gps_age += dt
        self._compass_age += dt
        self._baro_age += dt
        self._step = dt

        if self._gps_age < self.SILENT_SECONDS:
            self._vn += north * dt
            self._ve += east * dt
            self._fn += north * dt
            self._fe += east * dt
            self._fd += down * dt
        elif abs(up) < 1:
            # Without GPS the direction of gravity has to do. It is right as long as the speed is steady.
            gain = self._speed_of(self.TILT) * dt / GRAVITY
            self._correct(-gain * east, gain * north, 0, self.TILT / 4)

        if self._up is not None:
            self._up += (self._vu + up * dt / 2) * dt
            self._vu += (up + self._lift) * dt

        self._past[self._next] = self._vn
        self._past[self._next + 1] = self._ve
        self._next = (self._next + 2) % len(self._past)
        self._moved += dt

    def _level(self, ax, ay, az):
        """The first attitude, from the direction of gravity. Returns False until the sensor has been steady."""
        self._tries += 1
        if self._tries > self.TRIES:
            self._steady = (self.STEADY, 0, 0, 0)
            ax, ay, az = 0, 0, -GRAVITY
        elif abs(sqrt(ax * ax + ay * ay + az * az) - GRAVITY) > 2:
            self._steady = (0, 0, 0, 0)
            return False

        count, x, y, z = self._steady
        self._steady = count, ax, ay, az = count + 1, x + ax, y + ay, z + az
        if count < self.STEADY:
            return False

        roll, pitch = atan2(-ay, -az) / 2, atan2(ax, sqrt(ay * ay + az * az)) / 2
        self._steady = (0, 0, 0, 0)
        self._tries = 0
        self._has_heading = False
        self._q = cos(roll) * cos(pitch), sin(roll) * cos(pitch), cos(roll) * sin(pitch), -sin(roll) * sin(pitch)
        return True

    def _correct(self, north, east, down, share):
        """Turns the attitude by small angles around the outside axes, and takes over a share of them as bias."""
        a, b, c, d = self._q
        x, y, z = north / 2, east / 2, down / 2
        self._q = (
            a - x * b - y * c - z * d,
            b + x * a + y * d - z * c,
            c + y * a + z * b - x * d,
            d + z * a + x * c - y * b,
        )
        if not share or self._age < self.SETTLE_SECONDS:
            return

        r, most = self._r, self.LARGEST_BIAS
        self.bias = tuple(
            [
                min(most, max(-most, self.bias[i] - share * (r[i] * north + r[i + 3] * east + r[i + 6] * down)))
                for i in range(3)
            ]
        )

    # The compass

    def compass(self, x, y, z):
        """The magnetic field in the aircraft, in any unit."""
        if self._q is None:
            return

        r = self._r
        north = r[0] * x + r[1] * y + r[2] * z
        east = r[3] * x + r[4] * y + r[5] * z
        error = turned(radians(self._declination) - atan2(east, north))
        dt, self._compass_age = self._compass_age, 0.0
        # In a bank a small error of the tilt becomes a large one of the heading, where the field points steeply down.
        # At the start the heading itself can be far off, so it counts then.
        level = min(1, max(0, 1 - self._age / self.START_SECONDS, (r[8] - self.STEEP) / (1 - self.STEEP)))
        self._correct_heading(error, dt, level * self._speed_of(self.HEADING))

    def _correct_heading(self, error, dt, speed):
        if not self._has_heading:
            self._has_heading = True
            self._turn(error)
        else:
            learn = dt < 1 and abs(error) < self.SMALL_ANGLE
            self._correct(0, 0, min(1, 2 * speed * dt) * error, min(speed, self.HEADING) / 2 if learn else 0)

    def _turn(self, angle):
        """Any angle around the down axis, at once."""
        a, b, c, d = self._q
        w, z = cos(angle / 2), sin(angle / 2)
        self._q = w * a - z * d, w * b - z * c, w * c + z * b, w * d + z * a

    # The barometer

    def pressure(self, hpa):
        height = pressure_altitude(hpa)

        if self._offset is None:
            self._offset = 0.0

        dt, self._baro_age = self._baro_age, 0.0
        self._correct_height(height + self._offset, dt, self.HEIGHT)

    def _correct_height(self, height, dt, speed):
        if self._up is None or abs(height - self._up) > self.JUMP_M / 3:
            self._up, self._vu = height, 0.0
        elif dt < 1:
            step = speed * dt
            error = height - self._up
            self._up += 3 * step * error
            self._vu += 3 * step * speed * error
            self._lift = min(1, max(-1, self._lift + step * speed * speed * error))

    # The GPS receiver

    def fix(self, lat, lon, altitude_m, north, east):
        """Position as [degrees, minutes] with signs, height above sea level, and speed in m/s."""
        if self._q is None or not self._gps_age:
            return

        dt, self._gps_age = self._gps_age, 0.0

        if self._lat is None or dt > self.SILENT_SECONDS:
            self._jump(lat, lon, north, east)
        else:
            self._correct_motion(lat, lon, north, east, dt)

        self._correct_barometer(altitude_m, dt)

        if self._compass_age > self.SILENT_SECONDS and north * north + east * east > self.COURSE_SPEED**2:
            r = self._r
            self._correct_heading(turned(atan2(east, north) - atan2(r[3], r[0])), min(dt, 0.5), self.HEADING / 2)

        at = lat[0], lon[0]
        if self._declination_at != at:
            self._declination_at = at
            self._declination = declination(lat[0] + lat[1] / 60, lon[0] + lon[1] / 60)

    def _jump(self, lat, lon, north, east):
        if self._lat is None or abs(north - self._vn) + abs(east - self._ve) > self.JUMP_MS:
            self._age = 0.0

        self._lat, self._lon = list(lat), list(lon)
        self._shrink = cos(radians(lat[0] + lat[1] / 60))
        self._vn, self._ve = north, east
        self._past = [north, east] * self.HISTORY
        self._fn = self._fe = self._fd = 0.0
        self._moved = self.gps_delay

    def _correct_motion(self, lat, lon, north, east, dt):
        self._move()
        # The fix is a little old, so compare it with the past.
        steps = min(self.HISTORY - 1, round(self.gps_delay / self._step))
        i = (self._next - 2 - 2 * steps) % len(self._past)
        slow_n, slow_e = north - self._past[i], east - self._past[i + 1]
        size = METRES_PER_MINUTE
        off_n = ((lat[0] - self._lat[0]) * 60 + lat[1] - self._lat[1]) * size + self._vn * self.gps_delay
        whole = (lon[0] - self._lon[0] + 180) % 360 - 180
        off_e = (whole * 60 + lon[1] - self._lon[1]) * size * self._shrink + self._ve * self.gps_delay

        if abs(slow_n) + abs(slow_e) > self.JUMP_MS or abs(off_n) + abs(off_e) > self.JUMP_M:
            self._jump(lat, lon, north, east)
            return

        # Three corrections with one speed: speed, tilt and the bias of the gyroscope.
        speed = self._speed_of(self.TILT)
        gain = min(1, 3 * speed * dt)
        self._vn += gain * slow_n
        self._ve += gain * slow_e
        # In a turn the acceleration also has a part to the side, which shows an error of the heading.
        seconds = dt * GRAVITY
        fn, fe, fd = self._fn / seconds, self._fe / seconds, self._fd / seconds
        self._fn = self._fe = self._fd = 0.0
        self._wrong = self._wrong + 1 if fd > 0 else 0
        if self._wrong > self.UPSIDE_DOWN:
            self._q = None  # The attitude is far off, so start again.
            self._wrong = 0
            return

        fd = min(fd, -0.5)
        gain *= speed / GRAVITY
        share = self.TILT / 3 if abs(slow_n) + abs(slow_e) < self.SMALL_SPEED else 0
        self._correct(-gain * fd * slow_e, gain * fd * slow_n, gain * (fn * slow_e - fe * slow_n), share)
        gain = min(1, self.POSITION * dt)
        self._lat[1] += gain * off_n / size
        self._lon[1] += gain * off_e / (size * self._shrink)

    def _correct_barometer(self, altitude_m, dt):
        if self._baro_age > self.SILENT_SECONDS:
            self._offset = None
            self._correct_height(altitude_m, dt, self.HEIGHT / 2)
        elif self._up is not None:
            error = altitude_m + self._vu * self.gps_delay - self._up
            if abs(error) > self.JUMP_M / 3:
                self._offset += error
                self._up += error
            else:
                seconds = min(self.WEATHER_SECONDS, max(1, self._age))
                self._offset += error * min(dt, 1) / seconds

    # The result

    def _move(self):
        """Moves the position on to the present."""
        dt, self._moved = self._moved, 0.0
        lat, lon = self._lat, self._lon
        lat[1] += self._vn * dt / METRES_PER_MINUTE
        lon[1] += self._ve * dt / (METRES_PER_MINUTE * self._shrink)

        for angle in (lat, lon):
            if abs(angle[1]) >= 60:
                whole = int(angle[1] / 60)
                angle[0] += whole
                angle[1] -= whole * 60
        # From -180 up to 180, so 180 itself becomes -180.
        if lon[0] >= 180:
            lon[0] -= 360
        elif lon[0] < -180 or (lon[0] == -180 and lon[1] < 0):
            lon[0] += 360
        self._shrink = max(0.01, cos(radians(lat[0] + lat[1] / 60)))

    def upright(self):
        """From 1, level, over 0, on the side, to -1, upside down."""
        return self._r[8]

    def publish(self, state):
        """Writes what is known now into the flight state."""
        if self._q is None:
            return

        r = self._r
        state.roll = degrees(atan2(r[7], r[8]))
        state.pitch = degrees(asin(min(1, max(-1, -r[6]))))
        state.heading = degrees(atan2(r[3], r[0])) % 360 if self._has_heading else None
        state.altitude_m, state.climb = self._up, self._vu

        if self._lat is None:
            return

        self._move()
        state.lat, state.lon = split_half(self._lat, 'NS'), split_half(self._lon, 'EW')
        speed = sqrt(self._vn * self._vn + self._ve * self._ve)
        state.speed_kt = speed / MS_PER_KNOT
        state.course = degrees(atan2(self._ve, self._vn)) % 360 if speed > 2 else None


def split_half(angle, halves):
    """Turns [degrees, minutes] with signs into (degrees, minutes, half) without."""
    whole, minutes = angle

    if whole > 0 and minutes < 0:
        whole, minutes = whole - 1, minutes + 60
    elif whole < 0 and minutes > 0:
        whole, minutes = whole + 1, minutes - 60

    south = whole < 0 or (whole == 0 and minutes < 0)
    return abs(whole), abs(minutes), halves[south]
