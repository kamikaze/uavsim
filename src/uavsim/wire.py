"""The fast messages between the app and the board. See docs/board-commands.md.

They are binary, written as base64 on a line that starts with #. To read a log of the link, run

    UAVSIM_LINK_LOG=link.log python -m uavsim
    python -m uavsim.wire link.log
"""

import math
import struct
import sys
from binascii import a2b_base64, b2a_base64, crc32
from dataclasses import dataclass
from pathlib import Path

from uavsim import sensors

CONTROLS = 16
PAUSED = 32
EXACT = 33

UNTOUCHED = 255
_CONTROLS_FORMAT = '<BhhhhBBB'
_EXACT_FORMAT = '<Hii9f'
_SHORTEST = 4  # Kind, number and checksum


@dataclass(frozen=True)
class Controls:
    """What the board does with the controls. None for one that it has not touched."""

    seen: int  # The number of the last motion message that the board had
    throttle: float
    aileron: float
    elevator: float
    rudder: float
    gear: float | None
    flaps: float | None
    brakes: float | None


def pack(kind: int, number: int, data: bytes = b'') -> bytes:
    body = bytes((kind, number & 255)) + data

    return b'#' + b2a_base64(body + struct.pack('<H', crc32(body) & 0xFFFF))


def unpack(line: bytes) -> tuple[int, int, bytes] | None:
    """Returns (kind, number, data), or None for a damaged message."""
    try:
        body = a2b_base64(line[1:])
    except ValueError:
        return None

    if len(body) < _SHORTEST or int.from_bytes(body[-2:], 'little') != crc32(body[:-2]) & 0xFFFF:
        return None

    return body[0], body[1], body[2:-2]


def parse_controls(data: bytes) -> Controls | None:
    try:
        seen, *surfaces, gear, flaps, brakes = struct.unpack(_CONTROLS_FORMAT, data)
    except struct.error:
        return None

    return Controls(
        seen,
        *(value / 10000 for value in surfaces),
        *(None if value == UNTOUCHED else value / 200 for value in (gear, flaps, brakes)),
    )


def exact(motion: sensors.Motion, around: sensors.Surroundings) -> bytes:
    """The true motion of the aircraft, for a board that flies without sensors."""
    height = math.nan if around.height_m is None else around.height_m + motion.altitude_m - around.altitude_m
    north, east, down = motion.velocity

    return struct.pack(
        _EXACT_FORMAT,
        round(motion.time * 1000) & 0xFFFF,
        round(motion.latitude * 1e7),
        round(motion.longitude * 1e7),
        motion.altitude_m,
        north,
        east,
        -down,
        *(math.degrees(angle) for angle in (motion.roll, motion.pitch, motion.heading % math.tau)),
        around.airspeed_kt,
        height,
    )


def _describe_exact(data: bytes) -> str:
    _, latitude, longitude, altitude, north, east, up, roll, pitch, heading, airspeed, height = struct.unpack(
        _EXACT_FORMAT, data
    )

    return (
        f'position {latitude / 1e7:.6f} {longitude / 1e7:.6f}, {altitude:.1f} m, '
        f'velocity {north:.1f} {east:.1f} {up:.1f} m/s, roll {roll:.1f}, pitch {pitch:.1f}, heading {heading:.1f}, '
        f'airspeed {airspeed:.1f} kt, ground {height:.1f} m'
    )


def _describe_sensor(name: str, data: bytes) -> str:
    match name:
        case sensors.IMU:
            counts = struct.unpack('>6h', data)
            force = ' '.join(f'{count * sensors.Imu.ACCELERATION_LSB:.2f}' for count in counts[:3])
            turn = ' '.join(f'{math.degrees(count * sensors.Imu.GYRO_LSB):.2f}' for count in counts[3:])
            return f'acceleration {force} m/s2, turning {turn} deg/s'
        case sensors.COMPASS:
            x, z, y = struct.unpack('>3h', data)
            return f'field {x / 1100:.3f} {y / 1100:.3f} {z / 980:.3f} gauss'
        case sensors.BAROMETER:
            return f'{sensors.Barometer.pressure(*sensors.Barometer.counts(data)):.3f} hPa'
        case sensors.AIRSPEED:
            count, temperature = struct.unpack('>HH', data)
            share = (count / 16383 - 0.1) / 0.8
            return f'{(2 * share - 1) * 5 * sensors.PA_PER_PSI:.0f} Pa, {(temperature >> 5) / 2047 * 200 - 50:.0f} C'

    centimetres, light = struct.unpack('<HH', data)
    return f'{centimetres / 100:.2f} m, light {light}'


def describe(line: bytes) -> str:
    """A message in words, for people."""
    message = unpack(line)

    if message is None:
        return 'damaged'

    kind, number, data = message

    if kind == CONTROLS:
        return f'controls {number}: {parse_controls(data)}'

    if kind == PAUSED:
        return f'paused {number}'

    try:
        if kind == EXACT:
            return f'exact {number}: {_describe_exact(data)}'

        return f'{sensors.NAMES[kind]} {number}: {_describe_sensor(sensors.NAMES[kind], data)}'
    except IndexError, struct.error:
        return f'unknown kind {kind}, number {number}: {data.hex()}'


def decode_log(text: str) -> list[str]:
    """Replaces every fast message in a log of the link with its description."""
    lines = []

    for line in text.splitlines():
        before, mark, message = line.partition('#')
        lines.append(before + describe(mark.encode() + message.encode()) if mark else line)

    return lines


if __name__ == '__main__':
    sys.stdout.write('\n'.join(decode_log(Path(sys.argv[1]).read_text(encoding='utf-8', errors='replace'))) + '\n')
