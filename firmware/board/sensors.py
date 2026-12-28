"""The sensors: what the numbers from each chip mean, and when they arrived. No hardware here.

Every sensor has a source with a method take(), which returns the next bytes of the chip, or None when there is nothing
new. The app is one source: it simulates the chips. The wires to the real chips are the other one, in drivers.py.
The bytes are the same, so nothing here or in the autopilot changes with the source.
"""

import struct
import time
from math import atan2, degrees, pi

import gps
from estimator import GRAVITY, Estimator, FlightState, expected_airspeed, split_half

IMU = 'imu'  # Gyroscope and accelerometer: ICM-42688-P
COMPASS = 'compass'  # LSM303DLHC
BAROMETER = 'baro'  # LPS22HB
AIRSPEED = 'airspeed'  # MS4525DO, connected to a pitot tube
HEIGHT = 'height'  # Height above the ground: LightWare SF11/C
GPS = 'gps'  # Any receiver that sends NMEA sentences, for example u-blox M10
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


def pressure(data):
    """The pressure of the air in hPa."""
    return (data[0] | data[1] << 8 | data[2] << 16) / 4096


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
    """Metres, or None when the ground is out of reach."""
    metres = (data[0] << 8 | data[1]) / 100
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

        return seconds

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
        hpa = pressure(data)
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
        if s.airspeed_kt is not None:
            value = s.airspeed_kt + self.AIRSPEED_SMOOTHING * (value - s.airspeed_kt)
        s.airspeed_kt = value

        # The rest of the difference has to be wind.
        if s.speed_kt is not None and s.altitude_m is not None:
            wind = value - expected_airspeed(s.speed_kt, s.altitude_m)
            return abs(wind) < self.AIRSPEED_TOLERANCE_KT
        return True

    def _read_height(self, data):
        self._distance = ground_distance(data, self.config.HEIGHT_RANGE_M)
        return self._distance is not None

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
        e.publish(s)

        if s.lat is None and self.receiver.lat is not None:
            r = self.receiver  # Without a motion sensor the screen can still show the position.
            s.lat, s.lon = split_half(r.lat, 'NS'), split_half(r.lon, 'EW')

        if not self.recent(AIRSPEED, now):
            s.airspeed_kt = None

        # The laser points down from the aircraft, so it measures a slanted line in a bank.
        if self._distance is None or not self.recent(HEIGHT, now) or s.roll is None:
            s.height_m = None
        else:
            s.height_m = self._distance * max(0, e.upright())
