"""The text protocol between the app and the board. Every sentence that starts with $ has an NMEA checksum."""

from parameters import OPTIONAL, limits

MAX_LINE = 200

# Command ids understood by uavsim.flightgear.client
CMD_THROTTLE = (1, 2)
CMD_AILERON = 3
CMD_ELEVATOR = 4
CMD_RUDDER = 5
CMD_GEAR = 6
CMD_FLAPS = 7
CMD_BRAKES = 8

# In $EXRWY
DEPARTURE = 'D'
ARRIVAL = 'A'

# The longest route that fits in memory with room to spare.
MAX_WAYPOINTS = 50


class LineReader:
    """Collects incoming bytes into complete lines."""

    def __init__(self):
        self._buf = bytearray()
        self._skipping = False

    def feed(self, data):
        lines = []

        for byte in data:
            if byte in (10, 13):
                if self._buf and not self._skipping:
                    lines.append(bytes(self._buf))
                self._buf = bytearray()
                self._skipping = False
            elif len(self._buf) >= MAX_LINE:
                self._skipping = True
            elif not self._skipping:
                self._buf.append(byte)

        return lines


class Telemetry:
    """The latest values received from the app."""

    def __init__(self):
        self.lat = None  # (degrees, minutes, 'N' or 'S')
        self.lon = None  # (degrees, minutes, 'E' or 'W')
        self.altitude_m = None
        self.speed_kt = None  # Over the ground
        self.course = None  # Direction of movement. It differs from the heading in a crosswind.
        self.airspeed_kt = None
        self.height_m = None  # Above the ground, not above sea level
        self.heading = None
        self.roll = None
        self.pitch = None
        self.yaw = None
        self.time = None  # UTC, as 'hh:mm:ss'


def checksum_ok(line):
    """True when an NMEA line ends in the right checksum."""
    body, star, given = line[1:].partition(b'*')

    if not star:
        return False

    actual = 0
    for byte in body:
        actual ^= byte

    try:
        return int(given, 16) == actual
    except ValueError:
        return False


def finite(text):
    value = float(text)

    if value != value or value in (float('inf'), float('-inf')):
        raise ValueError(text)

    return value


def optional(text):
    return None if text == '' else finite(text)


def parse_angle(text, half, limit):
    """Splits NMEA (d)ddmm.mmmm. Kept in two parts because board floats are 32-bit."""
    point = text.index('.')
    degrees = int(text[:point - 2])
    minutes = finite(text[point - 2:])

    if not 0 <= degrees <= limit:
        raise ValueError(text)

    return degrees, minutes, half


def parse(line, telemetry, verify_checksum=False):
    """Applies one line to telemetry.

    Returns the sentence name for flight data. Returns a tuple for a request from the app: ('get',),
    ('set', name, value), ('runway', kind, runway or None) or ('waypoint', number, count, (lat, lon, height)).
    Returns None for a line that is unknown or damaged, and then leaves telemetry unchanged.
    """
    if not line.startswith(b'$'):
        return None

    if verify_checksum and not checksum_ok(line):
        return None

    try:
        fields = line.decode().split('*')[0].split(',')
        name = fields[0]

        if name == '$GPGGA':
            lat = parse_angle(fields[2], fields[3], 90)
            lon = parse_angle(fields[4], fields[5], 180)
            altitude = finite(fields[9])
            telemetry.lat, telemetry.lon, telemetry.altitude_m = lat, lon, altitude
        elif name == '$GPRMC':
            if fields[2] != 'A':
                return None
            t = '{:02d}:{:02d}:{:02d}'.format(int(fields[1][:2]), int(fields[1][2:4]), int(fields[1][4:6]))
            speed = finite(fields[7])
            course = finite(fields[8]) if fields[8] else None  # A receiver leaves it out when it stands still.
            telemetry.speed_kt, telemetry.course, telemetry.time = speed, course, t
        elif name == '$EXAIR':
            airspeed, height = finite(fields[1]), optional(fields[2])
            telemetry.airspeed_kt, telemetry.height_m = airspeed, height
        elif name == '$EXINJ':
            heading, roll, pitch, yaw = [finite(f) for f in fields[1:5]]
            telemetry.heading, telemetry.roll = heading, roll
            telemetry.pitch, telemetry.yaw = pitch, yaw
        elif name == '$EXGET':
            return ('get',)
        elif name == '$EXSET':
            return 'set', fields[1], optional(fields[2])
        elif name == '$EXWPT':
            number, count = int(fields[1]), int(fields[2])
            if number == count == 0:
                return 'waypoint', 0, 0, None
            lat, lon, height = finite(fields[3]), finite(fields[4]), optional(fields[5])
            if not 1 <= number <= count <= MAX_WAYPOINTS or abs(lat) > 90 or abs(lon) > 180:
                return None
            return 'waypoint', number, count, (lat, lon, height)
        elif name == '$EXRWY':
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
        else:
            return None
    except (ValueError, IndexError):  # UnicodeError is a ValueError
        return None

    return name


def command(number, value):
    return '{},{:.3f}\n'.format(number, value).encode()


def sentence(*fields):
    """A line with a checksum. None becomes an empty field."""
    body = ','.join(['' if field is None else str(field) for field in fields]).encode()
    checksum = 0

    for byte in body:
        checksum ^= byte

    return b'$' + body + '*{:02X}\n'.format(checksum).encode()


def decimal(value):
    """Enough digits for a setting, without a trailing row of zeros."""
    return None if value is None else '{:.6g}'.format(value)


def parameter_line(name, value, default):
    """The value, its limits, whether it may be empty, and the value in config.py."""
    lowest, highest = limits(name)
    fields = [decimal(v) for v in (value, lowest, highest)]
    return sentence('EXPAR', name, *fields, int(name in OPTIONAL), decimal(default))


def waypoint_line(number, count, waypoint):
    lat, lon, height = waypoint
    return sentence('EXWPT', number, count, '{:.5f}'.format(lat), '{:.5f}'.format(lon), decimal(height))


NO_WAYPOINTS = sentence('EXWPT', 0, 0, None, None, None)


def runway_line(kind, runway):
    if runway is None:
        return sentence('EXRWY', kind, None, None, None, None, None, None, None)

    name, lat, lon, elevation, end_lat, end_lon, end_elevation = runway
    ends = ('{:.6f}'.format(lat), '{:.6f}'.format(lon), decimal(elevation))
    ends += ('{:.6f}'.format(end_lat), '{:.6f}'.format(end_lon), decimal(end_elevation))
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
        '{:.1f}'.format(pilot.bank) if on else None,
        pilot.waypoint_number(),
        len(pilot.waypoints),
        '{:.3f}'.format(energy.throttle),
        '{:.3f}'.format(energy.elevator),
        pilot.phase,
    )
