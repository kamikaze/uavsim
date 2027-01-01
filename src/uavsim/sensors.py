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
    """BMP280 with a low-pass filter. The wind around the aircraft disturbs it more than its own noise of 1.3 Pa."""

    rate = 25
    delay = 0.0
    # Every chip has other numbers inside. These are the example in the data sheet, and the board knows them.
    NUMBERS = (27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000)
    OFFSET = 0.3  # hPa, about 2.5 m
    NOISE = 0.024

    def __init__(self, errors: Errors):
        self._errors = errors
        (self._offset,) = errors.draw(self.OFFSET, 1)

    def restart(self) -> None:
        pass

    @staticmethod
    def counts(data: bytes) -> tuple[int, int]:
        return int.from_bytes(data[:3]) >> 4, int.from_bytes(data[3:]) >> 4

    @classmethod
    def _fine(cls, warm: int) -> float:
        t1, t2, t3 = cls.NUMBERS[:3]
        a = warm / 131072 - t1 / 8192

        return (warm / 16384 - t1 / 1024) * t2 + a * a * t3

    @classmethod
    def pressure(cls, count: int, warm: int) -> float:
        """hPa. The formula in the data sheet."""
        p1, p2, p3, p4, p5, p6, p7, p8, p9 = cls.NUMBERS[3:]
        x = cls._fine(warm) / 2 - 64000
        y = (x * x * p6 / 32768 + x * p5 * 2) / 4 + p4 * 65536
        z = (1 + (p3 * x * x / 524288 + p2 * x) / 524288 / 32768) * p1
        p = (1048576 - count - y / 4096) * 6250 / z

        return (p + (p9 * p * p / 2147483648 + p * p8 / 32768 + p7) / 16) / 100

    @staticmethod
    def _find(value: float, function: Callable[[int], float]) -> int:
        """The 20 bit number for which a function that grows with it comes closest to the value."""
        low, high = 0, (1 << 20) - 1

        while low < high:
            middle = (low + high) // 2
            if function(middle) < value:
                low = middle + 1
            else:
                high = middle

        return low

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        climbed = now.altitude_m - around.altitude_m
        true = around.pressure_hpa * math.exp(-0.0341632 * climbed / (around.temperature_c + 273.15))
        hpa = true + self._errors.scale * self._offset + self._errors.noise(self.NOISE)
        celsius = min(85, max(-40, around.temperature_c))
        warm = self._find(celsius * 5120, self._fine)
        count = self._find(-hpa, lambda count: -self.pressure(count, warm))

        return (count << 4).to_bytes(3) + (warm << 4).to_bytes(3)


class Pitot:
    """MS4525DO. There are versions for different pressures. The smaller the range, the smaller the errors."""

    rate = 20
    delay = 0.0
    OFFSET = 12  # Pa for each psi of the range
    NOISE = 1.2  # The same
    GUSTS = 0.004  # Share of the pressure

    def __init__(self, errors: Errors):
        self._errors = errors
        self.range_psi = 1.0
        (self._offset,) = errors.draw(self.OFFSET, 1)

    def restart(self) -> None:
        pass

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        pascal = SEA_LEVEL_PA * ((1 + 0.2 * (max(0, around.airspeed_kt) / SOUND_KT) ** 2) ** 3.5 - 1)
        e = self._errors
        largest = self.range_psi * PA_PER_PSI
        step = 2 * largest / 0.8 / 16383  # Of the number that the chip sends
        pascal += e.scale * self._offset * self.range_psi
        pascal += e.noise(self.NOISE * self.range_psi + self.GUSTS * pascal, step)
        share = (pascal / largest + 1) / 2
        count = min(0x3FFF, max(0, round((0.1 + 0.8 * share) * 16383)))
        temperature = min(2047, max(0, round((around.temperature_c + 50) / 200 * 2047)))

        return struct.pack('>HH', count, temperature << 5)


class Laser:
    """Benewake TF-Luna, pointing down through the floor.

    The data sheet says 8 m over a white floor and 2.5 m over a black one. A runway is dark, so this is a guess between
    them.
    """

    rate = 20
    delay = 0.0
    RANGE_M = 4
    CLOSEST_M = 0.2
    OFFSET = 0.02
    NOISE = 0.02
    WEAK = 100  # Less light than this, and the chip gives no distance.

    def __init__(self, errors: Errors):
        self._errors = errors
        (self._offset,) = errors.draw(self.OFFSET, 1)

    def restart(self) -> None:
        pass

    def sample(self, now: Moment, around: Surroundings) -> bytes:
        upright = _into_aircraft(now.attitude, (0, 0, 1))[2]

        if around.height_m is None or upright < 0.2:
            return struct.pack('<HH', 0, 0)

        distance = max(self.CLOSEST_M, (around.height_m + now.altitude_m - around.altitude_m) / upright)
        light = min(30000, round(self.WEAK * (self.RANGE_M / distance) ** 2))
        distance += self._errors.scale * self._offset + self._errors.noise(self.NOISE)

        return struct.pack('<HH', max(0, round(distance * 100)) if light >= self.WEAK else 0, light)


class Receiver:
    """ATGM336H: 10 fixes per second, each a little old when it arrives."""

    rate = 10
    delay = 0.12
    POSITION = 2.0  # Metres, to the north and to the east
    HEIGHT = 3.5
    WANDER_SECONDS = 200
    POSITION_NOISE = 0.05
    SPEED_NOISE = 0.07  # m/s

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

    def set_airspeed_range(self, psi: float) -> None:
        self._sensors[AIRSPEED].range_psi = psi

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
