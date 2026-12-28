"""Reads the NMEA sentences of a GPS receiver. No hardware here."""

from math import cos, radians, sin

from estimator import MS_PER_KNOT


def checksum(body):
    result = 0
    for byte in body:
        result ^= byte
    return result


def checksum_ok(line):
    """True when a line ends in the right checksum."""
    body, star, given = line[1:].partition(b'*')

    try:
        return bool(star) and int(given, 16) == checksum(body)
    except ValueError:
        return False


def finite(text):
    value = float(text)

    if value != value or value in (float('inf'), float('-inf')):
        raise ValueError(text)

    return value


def parse_angle(text, half, limit):
    """Splits NMEA (d)ddmm.mmmm into [degrees, minutes], both with the sign of the half.

    In two parts because the board's 32-bit floats are not exact enough for one.
    """
    point = text.index('.')
    whole = int(text[: point - 2])
    minutes = finite(text[point - 2 :])

    if not 0 <= whole <= limit or half not in 'NSEW' or not half:
        raise ValueError(text)

    return [-whole, -minutes] if half in 'SW' else [whole, minutes]


class Receiver:
    """Puts the two sentences of one fix together. Their first two letters differ between receivers."""

    def __init__(self):
        self.lat = None
        self.lon = None
        self.altitude_m = None
        self.north = 0.0  # Speed in m/s
        self.east = 0.0
        self.time = None  # UTC, as 'hh:mm:ss'
        self._position_at = None  # The time in the sentence with the height
        self._speed_at = None
        self._last = None  # The time of the last complete fix

    def read(self, line):
        """Takes one line. Returns True when it completes a new fix."""
        if line[3:6] not in (b'GGA', b'RMC') or not checksum_ok(line):
            return False

        try:
            fields = line.decode().split('*')[0].split(',')
            at = fields[1]

            if line[3:6] == b'GGA':
                if fields[6] in ('', '0'):
                    return False  # No satellites
                lat, lon = parse_angle(fields[2], fields[3], 90), parse_angle(fields[4], fields[5], 180)
                altitude = finite(fields[9])
                self.lat, self.lon, self.altitude_m, self._position_at = lat, lon, altitude, at
            else:
                if fields[2] != 'A':
                    return False
                speed = finite(fields[7]) * MS_PER_KNOT
                # A receiver leaves the course out when it stands still.
                course = radians(finite(fields[8])) if fields[8] else 0
                time = f'{int(at[:2]):02d}:{int(at[2:4]):02d}:{int(at[4:6]):02d}'
                self.north, self.east = speed * cos(course), speed * sin(course)
                self.time, self._speed_at = time, at
        except (ValueError, IndexError):  # UnicodeError is a ValueError
            return False

        if self._position_at != self._speed_at or at == self._last:
            return False  # Half of a fix, or a receiver that hangs and repeats itself

        self._last = at
        return True
