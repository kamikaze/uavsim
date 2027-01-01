"""The lines between the app and the board.

- Fast data starts with #: sensors to the board, controls to the app. It is binary, written as base64, so that a line
  end stays a line end and Ctrl-C on the port still stops the program. See pack().
- Everything else is text that starts with $, with an NMEA checksum: the simulated GPS receiver, settings and reports.
"""

import struct
from binascii import a2b_base64, b2a_base64, crc32

from gps import checksum, checksum_ok, finite
from parameters import OPTIONAL, limits

# The app shows a warning when it was made for another version. Raise it with every change of a line.
VERSION = 3

MAX_LINE = 200

# Kinds of fast messages. The sensors are in the order of sensors.NAMES.
CONTROLS = 16
PAUSED = 32
EXACT = 33  # The true motion of the aircraft in the simulator

# In $EXRWY
DEPARTURE = 'D'
ARRIVAL = 'A'

# The longest route that fits in memory with room to spare.
MAX_WAYPOINTS = 50


class LineReader:
    """Collects incoming bytes into complete lines."""

    def __init__(self):
        self._rest = b''
        self._skipping = False

    def feed(self, data):
        *lines, rest = (self._rest + data).split(b'\n')

        if self._skipping and lines:
            lines.pop(0)  # The end of a line that was too long
            self._skipping = False

        if len(rest) > MAX_LINE:
            rest, self._skipping = b'', True

        self._rest = b'' if self._skipping else rest
        return [line for line in [line.strip() for line in lines] if 0 < len(line) <= MAX_LINE]


def pack(kind, number, data=b''):
    """Kind, number of the message from 0 to 255, data, and the low half of its CRC-32, as base64 after a #."""
    body = bytes((kind, number & 255)) + data
    return b'#' + b2a_base64(body + struct.pack('<H', crc32(body) & 0xFFFF))


def unpack(line):
    """Returns (kind, number, data), or None for a damaged line."""
    try:
        body = a2b_base64(line[1:])
    except ValueError:
        return None

    if len(body) < 4 or struct.unpack('<H', body[-2:])[0] != crc32(body[:-2]) & 0xFFFF:
        return None

    return body[0], body[1], body[2:-2]


def optional(text):
    return None if text == '' else finite(text)


def parse_request(line):
    """Returns what the app asks for: ('get',), ('set', name, value), ('runway', kind, runway or None) or
    ('waypoint', number, count, (lat, lon, height)). Returns None for a line that is unknown or damaged.
    """
    if not checksum_ok(line):
        return None

    try:
        fields = line.decode().split('*')[0].split(',')
        name = fields[0]

        if name == '$EXGET':
            return ('get',)
        if name == '$EXSET':
            return 'set', fields[1], optional(fields[2])
        if name == '$EXWPT':
            number, count = int(fields[1]), int(fields[2])
            if number == count == 0:
                return 'waypoint', 0, 0, None
            lat, lon, height = finite(fields[3]), finite(fields[4]), optional(fields[5])
            if not 1 <= number <= count <= MAX_WAYPOINTS or abs(lat) > 90 or abs(lon) > 180:
                return None
            return 'waypoint', number, count, (lat, lon, height)
        if name == '$EXRWY':
            kind = fields[1]
            if kind not in (DEPARTURE, ARRIVAL):
                return None
            if not fields[2]:
                return 'runway', kind, None
            values = [finite(field) for field in fields[3:9]]
            lat, lon, _, end_lat, end_lon, _ = values
            same = abs(lat - end_lat) + abs(lon - end_lon) < 1e-4
            if max(abs(lat), abs(end_lat)) > 89 or max(abs(lon), abs(end_lon)) > 180 or same:
                return None
            return 'runway', kind, (fields[2],) + tuple(values)
    except (ValueError, IndexError):  # UnicodeError is a ValueError
        pass

    return None


def controls_message(number, seen, controls):
    """All controls at once. The app gets back the number of the last motion message, which shows the delay."""
    c = controls
    gear, flaps, brakes = [255 if value is None else round(200 * value) for value in (c.gear, c.flaps, c.brakes)]
    surfaces = [round(10000 * value) for value in (c.throttle, c.aileron, c.elevator, c.rudder)]
    return pack(CONTROLS, number, struct.pack('<BhhhhBBB', seen or 0, *(surfaces + [gear, flaps, brakes])))


def sentence(*fields):
    """A line with a checksum. None becomes an empty field."""
    body = ','.join(['' if field is None else str(field) for field in fields]).encode()
    return b'$' + body + f'*{checksum(body):02X}\n'.encode()


def decimal(value):
    """Enough digits for a setting, without a trailing row of zeros."""
    return None if value is None else f'{value:.6g}'


def parameter_line(name, value, default):
    """The value, its limits, whether it may be empty, and the value in config.py."""
    lowest, highest = limits(name)
    fields = [decimal(v) for v in (value, lowest, highest)]
    return sentence('EXPAR', name, *fields, int(name in OPTIONAL), decimal(default))


def waypoint_line(number, count, waypoint):
    lat, lon, height = waypoint
    return sentence('EXWPT', number, count, f'{lat:.5f}', f'{lon:.5f}', decimal(height))


NO_WAYPOINTS = sentence('EXWPT', 0, 0, None, None, None)


def runway_line(kind, runway):
    if runway is None:
        return sentence('EXRWY', kind, None, None, None, None, None, None, None)

    name, lat, lon, elevation, end_lat, end_lon, end_elevation = runway
    ends = (f'{lat:.6f}', f'{lon:.6f}', decimal(elevation))
    ends += (f'{end_lat:.6f}', f'{end_lon:.6f}', decimal(end_elevation))
    return sentence('EXRWY', kind, name, *ends)


def message_line(text):
    return sentence('EXMSG', text.replace(',', ';'))


def state_line(app):
    """What the holds are doing, for the app. The targets are empty while the holds are off."""
    pilot, energy = app.pilot, app.energy
    on, holding = pilot.on, energy.engaged
    return sentence(
        'EXSTA',
        int(on),
        int(energy.low_speed),
        decimal(energy.target_kt) if holding else None,
        decimal(energy.target_m) if holding else None,
        f'{pilot.bank:.1f}' if on else None,
        pilot.waypoint_number(),
        len(pilot.waypoints),
        f'{energy.throttle:.3f}',
        f'{energy.elevator:.3f}',
        pilot.phase,
    )


def version_line(config, simulated):
    """The version, the aircraft, the range of the pitot sensor, and the sensors that the app has to simulate."""
    return sentence('EXVER', VERSION, config.AIRCRAFT, decimal(config.AIRSPEED_RANGE_PSI), *simulated)


def estimate_line(sensors, now):
    """What the board has worked out from the sensors, so that the app can compare it with the truth."""
    s = sensors.state
    known = s.lat is not None
    return sentence(
        'EXEST',
        *['' if value is None else f'{value:.2f}' for value in (s.roll, s.pitch, s.heading, s.altitude_m)],
        *['' if value is None else f'{value:.1f}' for value in (s.speed_kt, s.airspeed_kt, s.height_m)],
        *(['{}{:08.5f}'.format(*angle[:2]) + angle[2] for angle in (s.lat, s.lon)] if known else ['', '']),
        sensors.faults(now),
        sensors.lost(),
    )
