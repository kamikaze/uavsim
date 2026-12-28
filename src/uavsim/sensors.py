"""Simulates the sensors: turns the true motion from FlightGear into the bytes that real chips would send.

Every sensor has its own rate, range, resolution, errors and faults. The chips and the bytes are the ones that the board
reads in firmware/board/sensors.py, so that it can't tell a simulated sensor from a real one. The numbers for noise come
from the data sheets. The offsets are typical for a sensor after a simple calibration.

Outside the aircraft the axes are north, east and down, inside forward, right and down. The simulated chips are mounted
with x forward, y left and z up.
"""

import math
import random
import struct
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from datetime import UTC, datetime

from uavsim import nmea

IMU = 'imu'
COMPASS = 'compass'
BAROMETER = 'baro'
AIRSPEED = 'airspeed'
HEIGHT = 'height'
GPS = 'gps'
# In the order of the message kinds in firmware/board/link.py
NAMES = (IMU, COMPASS, BAROMETER, AIRSPEED, HEIGHT, GPS)

WORKING = 'working'
SILENT = 'silent'  # As if its wire is broken
FROZEN = 'frozen'  # Sends its last value again and again
CONDITIONS = (WORKING, SILENT, FROZEN)

Vector = tuple[float, float, float]

STANDARD_GRAVITY = 9.80665
EARTH_RADIUS = 6371000
EARTH_RATE = 7.292115e-5  # Radians per second
HPA_PER_INHG = 33.8639
PA_PER_PSI = 6894.757
SOUND_KT = 661.479
SEA_LEVEL_PA = 101325

# Something moved the aircraft when it changes more than this between two frames. No sensor could follow.
JUMP_SPEED = 40
JUMP_M = 300
JUMP_ANGLE = 0.7
LONGEST_GAP = 1.0

# Without any noise a sensor looks broken to the board, because it repeats the same bytes.
SMALLEST_NOISE = 0.05


@dataclass(frozen=True)
class Motion:
    """The true motion of the aircraft at one moment."""

    time: float  # Seconds in the simulator
    latitude: float
    longitude: float
    altitude_m: float
    velocity: Vector  # m/s to the north, to the east and down
    roll: float  # Radians
    pitch: float
    heading: float


@dataclass(frozen=True)
class Surroundings:
    """What changes slowly enough to ask for it less often."""

    altitude_m: float
    height_m: float | None  # Above the ground
    pressure_hpa: float
    temperature_c: float
    airspeed_kt: float
    declination_deg: float
    dip_deg: float


def _quaternion(motion: Motion) -> tuple[float, float, float, float]:
    cr, sr = math.cos(motion.roll / 2), math.sin(motion.roll / 2)
    cp, sp = math.cos(motion.pitch / 2), math.sin(motion.pitch / 2)
    ch, sh = math.cos(motion.heading / 2), math.sin(motion.heading / 2)

    return (
        cr * cp * ch + sr * sp * sh,
        sr * cp * ch - cr * sp * sh,
        cr * sp * ch + sr * cp * sh,
        cr * cp * sh - sr * sp * ch,
    )


def _turn_between(p, q) -> Vector:
    """The turn from attitude p to q as an angle around each axis of the aircraft."""
    w = p[0] * q[0] + p[1] * q[1] + p[2] * q[2] + p[3] * q[3]
    x = p[0] * q[1] - p[1] * q[0] - p[2] * q[3] + p[3] * q[2]
    y = p[0] * q[2] + p[1] * q[3] - p[2] * q[0] - p[3] * q[1]
    z = p[0] * q[3] - p[1] * q[2] + p[2] * q[1] - p[3] * q[0]

    if w < 0:
        w, x, y, z = -w, -x, -y, -z

    size = math.hypot(x, y, z)
    factor = 2 if size < 1e-9 else 2 * math.atan2(size, w) / size

    return x * factor, y * factor, z * factor


def _blend(a, b, share: float) -> tuple:
    return tuple(x + share * (y - x) for x, y in zip(a, b, strict=True))


def _into_aircraft(q, vector: Vector) -> Vector:
    """Turns a vector from the outside axes into the ones of the aircraft."""
    a, b, c, d = q
    n, e, v = vector

    return (
        (1 - 2 * (c * c + d * d)) * n + 2 * (b * c + a * d) * e + 2 * (b * d - a * c) * v,
        2 * (b * c - a * d) * n + (1 - 2 * (b * b + d * d)) * e + 2 * (c * d + a * b) * v,
        2 * (b * d + a * c) * n + 2 * (c * d - a * b) * e + (1 - 2 * (b * b + c * c)) * v,
    )


def _cross(a: Vector, b: Vector) -> Vector:
    return a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]


@dataclass(frozen=True)
class Moment:
    """The motion at the time of a sample, between two frames of the simulator."""

    time: float
    latitude: float
    longitude: float
    altitude_m: float
    velocity: Vector
    attitude: tuple[float, float, float, float]

    @classmethod
    def of(cls, motion: Motion) -> Moment:
        return cls(
            motion.time,
            motion.latitude,
            motion.longitude,
            motion.altitude_m,
            motion.velocity,
            _quaternion(motion),
        )

    def until(self, other: Moment, time: float) -> Moment:
        share = (time - self.time) / (other.time - self.time)
        p, q = self.attitude, other.attitude

        if sum(x * y for x, y in zip(p, q, strict=True)) < 0:
            q = tuple(-x for x in q)

        attitude = _blend(p, q, share)
        size = math.hypot(*attitude)
        east = (other.longitude - self.longitude + 180) % 360 - 180

        return Moment(
            time,
            self.latitude + share * (other.latitude - self.latitude),
            (self.longitude + share * east + 180) % 360 - 180,
            self.altitude_m + share * (other.altitude_m - self.altitude_m),
            _blend(self.velocity, other.velocity, share),
            tuple(x / size for x in attitude),
        )

    def jumped(self, before: Moment) -> bool:
        """True when nothing real could have moved like this since then."""
        north = (self.latitude - before.latitude) * 111195
        east = ((self.longitude - before.longitude + 180) % 360 - 180) * 111195 * math.cos(math.radians(self.latitude))
        gap = self.time - before.time

        return (
            not 0 < gap < LONGEST_GAP
            or math.dist(self.velocity, before.velocity) > JUMP_SPEED
            or math.hypot(north, east, self.altitude_m - before.altitude_m) > JUMP_M
            or math.hypot(*_turn_between(before.attitude, self.attitude)) > JUMP_ANGLE
        )


def _count(value: float, bits: int = 16) -> int:
    """The nearest number that the chip can send."""
    largest = 1 << (bits - 1)

    return min(largest - 1, max(-largest, round(value)))


class Errors:
    """Random errors, all scaled by one factor. 1 is typical and 0 is a nearly perfect sensor."""

    def __init__(self, seed: int):
        self._random = random.Random(seed)  # noqa: S311
        self.scale = 1.0

    def noise(self, sigma: float, least: float = 0) -> float:
        return self._random.gauss(0, 1) * max(least, sigma * max(self.scale, SMALLEST_NOISE))

    def draw(self, sigma: float, count: int = 3) -> tuple[float, ...]:
        """Offsets that stay as they are. Multiply them with the scale."""
        return tuple(self._random.gauss(0, sigma) for _ in range(count))

    def wander(self, value: float, sigma: float, seconds: float, dt: float) -> float:
        """An error that changes slowly, for example of a GPS position while the satellites move."""
        keep = math.exp(-dt / seconds)

        return keep * value + self._random.gauss(0, sigma * math.sqrt(1 - keep * keep))


class Imu:
    """ICM-42688-P: gyroscope and accelerometer, averaged over the time between two samples."""

    rate = 50
    delay = 0.0
    GYRO_LSB = math.radians(2000 / 32768)
    ACCELERATION_LSB = 16 / 32768 * STANDARD_GRAVITY
    GYRO_NOISE = math.radians(0.0028) * math.sqrt(25)
    GYRO_OFFSET = math.radians(0.15)
    GYRO_WANDER = math.radians(0.02)
    ACCELERATION_OFFSET = 0.005 * STANDARD_GRAVITY
    VIBRATION = 0.15  # m/s2. More than the noise of the chip itself, 0.004.

    def __init__(self, errors: Errors):
        self._errors = errors
        self._gyro_offset = errors.draw(self.GYRO_OFFSET)
        self._acceleration_offset = errors.draw(self.ACCELERATION_OFFSET)
        self._wander = [0.0] * 3
        self._before: Moment | None = None

    def restart(self) -> None:
        self._before = None

    def sample(self, now: Moment, around: Surroundings) -> bytes | None:
        before, self._before = self._before, now

        if before is None:
            return None

        dt = now.time - before.time
        middle = before.until(now, (before.time + now.time) / 2)
        north, east, _ = middle.velocity
        latitude = math.radians(middle.latitude)
        earth = EARTH_RATE * math.cos(latitude), 0.0, -EARTH_RATE * math.sin(latitude)
        # The horizon turns too, because the aircraft flies around the earth.
        horizon = east / EARTH_RADIUS, -north / EARTH_RADIUS, -east * math.tan(latitude) / EARTH_RADIUS
        turning = _into_aircraft(middle.attitude, tuple(e + h for e, h in zip(earth, horizon, strict=True)))
        rates = [t / dt + r for t, r in zip(_turn_between(before.attitude, now.attitude), turning, strict=True)]

        gravity = 9.780327 * (1 + 0.0053024 * math.sin(latitude) ** 2) - 3.086e-6 * middle.altitude_m
        coriolis = _cross(tuple(2 * e + h for e, h in zip(earth, horizon, strict=True)), middle.velocity)
        felt = [(new - old) / dt + c for new, old, c in zip(now.velocity, before.velocity, coriolis, strict=True)]
        felt[2] -= gravity
        forces = _into_aircraft(middle.attitude, tuple(felt))

        e = self._errors
        self._wander = [e.wander(value, self.GYRO_WANDER, 300, dt) for value in self._wander]
        counts = []

        for value, offset, sign in zip(forces, self._acceleration_offset, (1, -1, -1), strict=True):
            counts.append(_count((sign * value + e.scale * offset + e.noise(self.VIBRATION)) / self.ACCELERATION_LSB))

        for value, offset, wander, sign in zip(rates, self._gyro_offset, self._wander, (1, -1, -1), strict=True):
            error = e.scale * (offset + wander) + e.noise(self.GYRO_NOISE)
            counts.append(_count((sign * value + error) / self.GYRO_LSB))

        return struct.pack('>6h', *counts)


class Compass:
    """LSM303DLHC, with some iron nearby."""

    rate = 15
    delay = 0.0
    IRON = 0.004  # Gauss
    NOISE = 0.002

    def __init__(self, errors: Errors):
        self._errors = errors
        self._iron = errors.draw(self.IRON)

    def restart(self) -> None:
        pass

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        dip, declination = math.radians(around.dip_deg), math.radians(around.declination_deg)
        # The field of a bar magnet: twice as strong at the poles as at the equator.
        equator = math.atan(math.tan(dip) / 2)
        strength = 0.3 * math.sqrt(1 + 3 * math.sin(equator) ** 2)
        level = strength * math.cos(dip)
        field = level * math.cos(declination), level * math.sin(declination), strength * math.sin(dip)
        e = self._errors
        x, y, z = (
            sign * value + e.scale * iron + e.noise(self.NOISE)
            for value, iron, sign in zip(_into_aircraft(now.attitude, field), self._iron, (1, -1, -1), strict=True)
        )

        return struct.pack('>3h', _count(x * 1100, 12), _count(z * 980, 12), _count(y * 1100, 12))


class Barometer:
    """LPS22HB. The wind around the aircraft disturbs it more than its own noise of 0.0075 hPa."""

    rate = 25
    delay = 0.0
    OFFSET = 0.3  # hPa, about 2.5 m
    NOISE = 0.02

    def __init__(self, errors: Errors):
        self._errors = errors
        (self._offset,) = errors.draw(self.OFFSET, 1)

    def restart(self) -> None:
        pass

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        climbed = now.altitude_m - around.altitude_m
        true = around.pressure_hpa * math.exp(-0.0341632 * climbed / (around.temperature_c + 273.15))
        hpa = true + self._errors.scale * self._offset + self._errors.noise(self.NOISE)

        return min(0x7FFFFF, max(0, round(hpa * 4096))).to_bytes(3, 'little')


class Pitot:
    """MS4525DO that measures from -5 to 5 psi."""

    rate = 20
    delay = 0.0
    RANGE_PSI = 5
    OFFSET = 60  # Pa
    NOISE = 6
    GUSTS = 0.004  # Share of the pressure
    LSB = 2 * RANGE_PSI * PA_PER_PSI / 0.8 / 16383

    def __init__(self, errors: Errors):
        self._errors = errors
        (self._offset,) = errors.draw(self.OFFSET, 1)

    def restart(self) -> None:
        pass

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        pascal = SEA_LEVEL_PA * ((1 + 0.2 * (max(0, around.airspeed_kt) / SOUND_KT) ** 2) ** 3.5 - 1)
        e = self._errors
        pascal += e.scale * self._offset + e.noise(self.NOISE + self.GUSTS * pascal, self.LSB)
        share = (pascal / (self.RANGE_PSI * PA_PER_PSI) + 1) / 2
        count = min(0x3FFF, max(0, round((0.1 + 0.8 * share) * 16383)))
        temperature = min(2047, max(0, round((around.temperature_c + 50) / 200 * 2047)))

        return struct.pack('>HH', count, temperature << 5)


class Laser:
    """LightWare SF11/C, pointing down through the floor. It sees nothing beyond 100 m."""

    rate = 20
    delay = 0.0
    RANGE_M = 100
    OFFSET = 0.03
    NOISE = 0.04
    NOTHING = 13000

    def __init__(self, errors: Errors):
        self._errors = errors
        (self._offset,) = errors.draw(self.OFFSET, 1)

    def restart(self) -> None:
        pass

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        upright = _into_aircraft(now.attitude, (0, 0, 1))[2]
        centimetres = self.NOTHING

        if around.height_m is not None and upright > 0.2:
            distance = (around.height_m + now.altitude_m - around.altitude_m) / upright
            distance += self._errors.scale * self._offset + self._errors.noise(self.NOISE)

            if distance < self.RANGE_M:
                centimetres = max(1, round(distance * 100))

        return struct.pack('>H', centimetres)


class Receiver:
    """A GPS receiver such as the u-blox M10: 10 fixes per second, each a little old when it arrives."""

    rate = 10
    delay = 0.12
    POSITION = 1.2  # Metres, to the north and to the east
    HEIGHT = 2.0
    WANDER_SECONDS = 200
    POSITION_NOISE = 0.05
    SPEED_NOISE = 0.05  # m/s

    def __init__(self, errors: Errors, clock: Callable[[], datetime]):
        self._errors = errors
        self._clock = clock
        self._off = [*errors.draw(self.POSITION, 2), *errors.draw(self.HEIGHT, 1)]

    def restart(self) -> None:
        pass

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        e = self._errors
        sigmas = self.POSITION, self.POSITION, self.HEIGHT
        self._off = [
            e.wander(value, sigma, self.WANDER_SECONDS, 1 / self.rate)
            for value, sigma in zip(self._off, sigmas, strict=True)
        ]
        north, east, up = (e.scale * value + e.noise(self.POSITION_NOISE) for value in self._off)
        latitude = now.latitude + north / 111195
        longitude = now.longitude + east / (111195 * max(0.01, math.cos(math.radians(now.latitude))))
        north, east = (value + e.noise(self.SPEED_NOISE) for value in now.velocity[:2])
        lines = nmea.gps_sentences(
            latitude, (longitude + 180) % 360 - 180, now.altitude_m + up, north, east, self._clock()
        )

        return '\n'.join(lines).encode()


def _utc_now() -> datetime:
    return datetime.now(tz=UTC)


class SensorSuite:
    """All sensors together. Put in the motion of each frame and get out what the sensors send."""

    def __init__(self, seed: int = 1, clock: Callable[[], datetime] = _utc_now):
        self.errors = Errors(seed)
        self.conditions = dict.fromkeys(NAMES, WORKING)
        self._sensors = {
            IMU: Imu(self.errors),
            COMPASS: Compass(self.errors),
            BAROMETER: Barometer(self.errors),
            AIRSPEED: Pitot(self.errors),
            HEIGHT: Laser(self.errors),
            GPS: Receiver(self.errors, clock),
        }
        self._around: Surroundings | None = None
        self._before: Moment | None = None
        self._started_at = 0.0
        self._samples = dict.fromkeys(NAMES, 0)  # Taken since the start
        self._last = {}
        self._waiting = deque()  # (time of arrival, name, data), for sensors with a delay

    def set_surroundings(self, around: Surroundings) -> None:
        self._around = around

    def _restart(self, moment: Moment) -> None:
        self._before = moment
        self._started_at = moment.time
        self._samples = dict.fromkeys(NAMES, 0)
        self._waiting.clear()

        for sensor in self._sensors.values():
            sensor.restart()

    def add(self, motion: Motion) -> list[tuple[str, bytes]]:
        """Returns the name and the bytes of every sample that arrives until this moment, the oldest first."""
        now = Moment.of(motion)

        if self._around is None or (self._before is not None and now.time == self._before.time):
            return []

        if self._before is None or now.jumped(self._before):
            self._restart(now)
            return []

        due = []

        for name, sensor in self._sensors.items():
            while (at := self._started_at + self._samples[name] / sensor.rate) <= now.time:
                self._samples[name] += 1
                due.append((at, name))

        for at, name in sorted(due):
            data = self._read(name, self._before.until(now, at))

            if data is not None:
                self._waiting.append((at + self._sensors[name].delay, name, data))

        self._before = now
        ready = sorted((item for item in self._waiting if item[0] <= now.time), key=lambda item: item[0])
        self._waiting = deque(item for item in self._waiting if item[0] > now.time)

        return [(name, data) for _, name, data in ready if self.conditions[name] != SILENT]

    def _read(self, name: str, moment: Moment) -> bytes | None:
        data = self._sensors[name].sample(moment, self._around)

        if self.conditions[name] == FROZEN:
            return self._last.get(name, data)

        self._last[name] = data

        return data
