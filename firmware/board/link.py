"""The text protocol between the simulator bridge and the board."""

MAX_LINE = 200

# Command ids understood by uavsim.flightgear.client
CMD_THROTTLE = (1, 2)
CMD_AILERON = 3
CMD_ELEVATOR = 4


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
    """The latest values received from the bridge."""

    def __init__(self):
        self.lat = None  # (degrees, minutes, 'N' or 'S')
        self.lon = None  # (degrees, minutes, 'E' or 'W')
        self.altitude_m = None
        self.speed_kt = None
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

    Returns the sentence name, or for $EXTPID the tuple (kp, ki, kd). Returns None
    for a line that is unknown or damaged, and then leaves telemetry unchanged.
    """
    if not line.startswith(b'$'):
        return None

    if verify_checksum and line.startswith(b'$GP') and not checksum_ok(line):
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
            telemetry.speed_kt, telemetry.time = finite(fields[7]), t
        elif name == '$EXINJ':
            heading, roll, pitch, yaw = [finite(f) for f in fields[1:5]]
            telemetry.heading, telemetry.roll = heading, roll
            telemetry.pitch, telemetry.yaw = pitch, yaw
        elif name == '$EXTPID':
            kp, ki, kd = [finite(f) for f in fields[1:4]]
            return kp, ki, kd
        else:
            return None
    except (ValueError, IndexError):  # UnicodeError is a ValueError
        return None

    return name


def throttle_command(engine, throttle):
    return '{},{:.3f}\n'.format(CMD_THROTTLE[engine], throttle).encode()


def aileron_command(aileron):
    return '{},{:.3f}\n'.format(CMD_AILERON, aileron).encode()


def elevator_command(elevator):
    return '{},{:.3f}\n'.format(CMD_ELEVATOR, elevator).encode()
