"""The sensors: what the numbers from each chip mean, and when they arrived. No hardware here.

Every sensor has a source with a method take(), which returns the next bytes of the chip, or None when there is nothing
new. The app is one source: it simulates the chips. The wires to the real chips are the other one, in drivers.py.
The bytes are the same, so nothing here or in the autopilot changes with the source.
"""

import struct
import time
from math import atan2, degrees, pi

import gps
from estimator import GRAVITY, MS_PER_KNOT, Estimator, FlightState, expected_airspeed, split_half

IMU = 'imu'  # Gyroscope and accelerometer: ICM-42688-P
COMPASS = 'compass'  # LSM303DLHC
BAROMETER = 'baro'  # BMP280
AIRSPEED = 'airspeed'  # MS4525DO, connected to a pitot tube
HEIGHT = 'height'  # Height above the ground: Benewake TF-Luna
GPS = 'gps'  # Any receiver that sends NMEA sentences, for example an ATGM336H
NAMES = (IMU, COMPASS, BAROMETER, AIRSPEED, HEIGHT, GPS)

_RATE = 2000 / 32768 * pi / 180  # Radians per second, for a range of 2000 degrees per second
_ACCELERATION = 16 / 32768 * GRAVITY  # m/s2, for a range of 16 g
_GAUSS_XY = 1 / 1100
_GAUSS_Z = 1 / 980
_PSI = 6894.757
_SOUND_KT = 661.479  # Speed of sound at sea level
# How the simulated chips are mounted, x forward, y left and z up, and the range of the simulated pitot sensor.
MOUNTED = (1, -2, -3)
SIMULATED_PSI = 5
# Each BMP280 has its own numbers inside, which are needed to read it. The simulated one has those of the data sheet.
SIMULATED_BMP280 = (27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000)

# Not a sensor: the true motion from the simulator, for flying as precisely as possible.
EXACT = 'exact'
_EXACT_FORMAT = '<Hii9f'
_EXACT_MS = 200  # Without new exact values for this long, the sensors take over.


def to_aircraft(axes, x, y, z):
    """Turns the axes of a chip into forward, right and down. (1, -2, -3) means x, minus y, minus z."""
    chip = (x, y, z)
    return [chip[axis - 1] if axis > 0 else -chip[-axis - 1] for axis in axes]


def motion(data):
    """Acceleration in m/s2 and rates of turn in radians per second, each for x, y and z of the chip."""
    ax, ay, az, gx, gy, gz = struct.unpack('>hhhhhh', data)
    a, g = _ACCELERATION, _RATE
    return (ax * a, ay * a, az * a), (gx * g, gy * g, gz * g)


def field(data):
    """The magnetic field in gauss, for x, y and z of the chip."""
    x, z, y = struct.unpack('>hhh', data)  # The chip sends X, Z, Y.
    return x * _GAUSS_XY, y * _GAUSS_XY, z * _GAUSS_Z


def pressure(data, numbers):
    """The pressure of the air in hPa, from the bytes of a BMP280 and its own numbers. The formula of its data sheet."""
    t1, t2, t3, p1, p2, p3, p4, p5, p6, p7, p8, p9 = numbers
    count = (data[0] << 16 | data[1] << 8 | data[2]) >> 4
    warm = (data[3] << 16 | data[4] << 8 | data[5]) >> 4

    a = warm / 131072 - t1 / 8192
    fine = (warm / 16384 - t1 / 1024) * t2 + a * a * t3
    x = fine / 2 - 64000
    y = (x * x * p6 / 32768 + x * p5 * 2) / 4 + p4 * 65536
    z = (1 + (p3 * x * x / 524288 + p2 * x) / 524288 / 32768) * p1

    if z <= 0:
        return 0.0

    p = (1048576 - count - y / 4096) * 6250 / z
    return (p + (p9 * p * p / 2147483648 + p * p8 / 32768 + p7) / 16) / 100


def pitot_pressure(data, range_psi):
    """The pressure of the oncoming air in Pa, or None when the chip has nothing new or a fault."""
    count = data[0] << 8 | data[1]
    if count >> 14:
        return None
    return ((count - 1638.3) / 13106.4 * 2 - 1) * range_psi * _PSI


def airspeed(pitot_pa):
    """Knots, calibrated: the speed at sea level that gives this pressure."""
    if pitot_pa <= 0:
        return 0.0
    return _SOUND_KT * (5 * ((pitot_pa / 101325 + 1) ** (2 / 7) - 1)) ** 0.5


def ground_distance(data, longest):
    """Metres, or None when the ground is out of reach, or too little light comes back."""
    metres = (data[0] | data[1] << 8) / 100
    light = data[2] | data[3] << 8
    if light < 100 or light == 65535:
        return None
    return metres if 0 < metres < longest else None


class Mailbox:
    """The source of a sensor that the app simulates."""

    def __init__(self, period=0.0):
        self.period = period  # Seconds between two samples
        self.seconds = period  # Before the last sample
        self.number = None  # Of the last sample
        self.lost = 0
        self._waiting = []

    def put(self, number, data):
        self._waiting.append((number, data))

        if len(self._waiting) > 20:
            self._waiting.pop(0)

    def take(self):
        if not self._waiting:
            return None

        number, data = self._waiting.pop(0)
        missed = 0 if self.number is None else (number - self.number - 1) & 255
        if missed < 50:  # Otherwise the app has started again.
            self.lost += missed
            self.seconds = self.period * (1 + missed)
        self.number = number
        return data


class Sensors:
    """Reads all sensors and keeps the flight state up to date."""

    STUCK = 30  # A real sensor never sends the same bytes so many times in a row, because of its noise.
    AIRSPEED_SMOOTHING = 0.4  # Share of a new value
    AIRSPEED_TOLERANCE_KT = 80  # More wind than this is less likely than a blocked pitot tube.
    MOVING_KT = 50
    ZERO_SHARE = 0.02
    STILL_KT = 1

    def __init__(self, config, sources):
        self.config = config
        self.sources = sources
        self.state = FlightState()
        imu, compass, pitot = [config.SENSORS[name] == 'board' for name in (IMU, COMPASS, AIRSPEED)]
        self._imu_axes = config.IMU_AXES if imu else MOUNTED
        self._compass_axes = config.COMPASS_AXES if compass else MOUNTED
        self._compass_offset = config.COMPASS_OFFSET if compass else (0, 0, 0)
        self._range_psi = config.AIRSPEED_RANGE_PSI if pitot else SIMULATED_PSI
        self._zero = config.AIRSPEED_ZERO_PA if pitot else 0
        self.estimator = Estimator(config.GPS_DELAY_MS / 1000)
        self.receiver = gps.Receiver()
        self.magnetic = None  # The heading of a level compass, for its screen
        self._received_at = {}
        self._last = {}  # The last bytes of each sensor, and how many times they came
        self._distance = None
        self._airspeed = None
        self._numbers = getattr(sources[BAROMETER], 'numbers', None) or SIMULATED_BMP280
        self._exact = None  # The last exact values
        self._exact_ms = 0
        self._exact_seconds = 0.0  # Since the last poll
        self._readers = (
            (COMPASS, self._read_compass),
            (BAROMETER, self._read_barometer),
            (AIRSPEED, self._read_airspeed),
            (HEIGHT, self._read_height),
        )

    def recent(self, name, now):
        received_at = self._received_at.get(name)
        return received_at is not None and time.ticks_diff(now, received_at) <= self.config.TELEMETRY_TIMEOUT_MS

    def faults(self, now):
        """One digit for each sensor in NAMES, 1 for one that sends nothing useful."""
        return ''.join(['0' if self.recent(name, now) else '1' for name in NAMES])

    def lost(self):
        return sum([getattr(source, 'lost', 0) for source in self.sources.values()])

    def wait(self, now):
        """The simulator is paused, so no sensor is late."""
        for name in self._received_at:
            if self.recent(name, now):
                self._received_at[name] = now

    def poll(self, now):
        """Reads what is new. Returns the seconds of new motion."""
        source = self.sources[GPS]
        for _ in range(4):
            line = source.take()
            if line is None:
                break
            self._read_gps(line, now)

        for name, read in self._readers:
            data = self._take(name)
            if data is not None and read(data):
                self._received_at[name] = now

        seconds = 0.0
        for _ in range(10):
            data = self._take(IMU)
            if data is None:
                break
            dt = self.sources[IMU].seconds
            seconds += dt
            self._read_motion(data, dt)
            self._received_at[IMU] = now

        # The exact values come in smaller steps, and still when the motion sensor has failed.
        exact, self._exact_seconds = self._exact_seconds, 0.0
        return exact if self._fresh(now) else seconds

    def exact(self, data, now):
        """Takes the true motion from the simulator."""
        if len(data) != struct.calcsize(_EXACT_FORMAT):
            return

        values = struct.unpack(_EXACT_FORMAT, data)
        passed = (values[0] - self._exact_ms) & 0xFFFF
        if self._exact is not None and passed < 500:
            self._exact_seconds += passed / 1000
        self._exact_ms, self._exact = values[0], values[1:]
        self._received_at[EXACT] = now

    def _fresh(self, now):
        at = self._received_at.get(EXACT)
        return at is not None and time.ticks_diff(now, at) <= _EXACT_MS

    def ready(self, now):
        """True while position, speed and attitude are known."""
        if self.recent(EXACT, now):
            return True
        return self.estimator.ready and self.recent(IMU, now) and self.recent(GPS, now)

    def _take(self, name):
        try:
            data = self.sources[name].take()
        except OSError:
            return None  # A loose wire must not stop the control loop.

        if data is None:
            return None

        # The laser, and the pitot tube of an aircraft that stands, can show the same for real.
        moving = self.state.speed_kt is not None and self.state.speed_kt > self.MOVING_KT
        if name in (IMU, COMPASS, BAROMETER) or (name == AIRSPEED and moving):
            before, count = self._last.get(name, (None, 0))
            count = count + 1 if data == before else 0
            self._last[name] = data, count
            if count >= self.STUCK:
                return None

        return data

    def _read_motion(self, data, dt):
        a, g = motion(data)
        axes = self._imu_axes
        self.estimator.motion(dt, *(to_aircraft(axes, *g) + to_aircraft(axes, *a)))

    def _read_compass(self, data):
        x, y, z = field(data)
        dx, dy, dz = self._compass_offset
        x, y, z = to_aircraft(self._compass_axes, x - dx, y - dy, z - dz)
        self.magnetic = degrees(atan2(-y, x))
        self.estimator.compass(x, y, z)
        return True

    def _read_barometer(self, data):
        hpa = pressure(data, self._numbers)
        if not 100 < hpa < 1200:
            return False
        self.estimator.pressure(hpa)
        return True

    def _read_airspeed(self, data):
        s = self.state
        pascal = pitot_pressure(data, self._range_psi)
        if pascal is None:
            return False

        # Standing still, the pressure is the error of the sensor.
        if s.speed_kt is not None and s.speed_kt < self.STILL_KT and abs(pascal) < 500:
            self._zero += self.ZERO_SHARE * (pascal - self._zero)

        value = airspeed(pascal - self._zero)
        if self._airspeed is not None:
            value = self._airspeed + self.AIRSPEED_SMOOTHING * (value - self._airspeed)
        self._airspeed = value

        # The rest of the difference has to be wind.
        if s.speed_kt is not None and s.altitude_m is not None:
            wind = value - expected_airspeed(s.speed_kt, s.altitude_m)
            return abs(wind) < self.AIRSPEED_TOLERANCE_KT
        return True

    def _read_height(self, data):
        self._distance = ground_distance(data, self.config.HEIGHT_RANGE_M)
        return True  # The ground can be too far away for a sensor that works.

    def _read_gps(self, line, now):
        r = self.receiver
        if not r.read(line):
            return

        self._received_at[GPS] = now
        self.state.time = r.time
        self.estimator.fix(r.lat, r.lon, r.altitude_m, r.north, r.east)

    def update_state(self, now):
        """Call it before the state is used."""
        s, e = self.state, self.estimator

        if self._fresh(now) or (self.recent(EXACT, now) and not e.ready):
            self._publish_exact(s)
            return

        e.publish(s)

        if s.lat is None and self.receiver.lat is not None:
            r = self.receiver  # Without a motion sensor the screen can still show the position.
            s.lat, s.lon = split_half(r.lat, 'NS'), split_half(r.lon, 'EW')

        s.airspeed_kt = self._airspeed if self.recent(AIRSPEED, now) else None
        if s.airspeed_kt is None:
            self._airspeed = None  # It starts afresh.

        # The laser points down from the aircraft, so it measures a slanted line in a bank.
        s.too_high = self._distance is None and self.recent(HEIGHT, now)
        if self._distance is None or not self.recent(HEIGHT, now) or s.roll is None:
            s.height_m = None
        else:
            s.height_m = self._distance * max(0, e.upright())

    def _publish_exact(self, s):
        lat, lon, s.altitude_m, north, east, s.climb, s.roll, s.pitch, s.heading, s.airspeed_kt, height = self._exact
        s.lat, s.lon = _angle(lat, 'NS'), _angle(lon, 'EW')
        s.too_high = False
        s.height_m = height if height == height else None  # Not a number means that the simulator does not know it.
        speed = (north * north + east * east) ** 0.5
        s.speed_kt = speed / MS_PER_KNOT
        s.course = degrees(atan2(east, north)) % 360 if speed > 2 else None


def _angle(value, halves):
    """Turns ten millionths of a degree into (degrees, minutes, half)."""
    whole, rest = divmod(abs(value), 10000000)
    return whole, rest * 6 / 1000000, halves[value < 0]
