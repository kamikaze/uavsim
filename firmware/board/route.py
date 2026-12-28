"""Follows a list of waypoints. No hardware here: position and speed in, the line to fly out."""

from math import asin, cos, radians, sin, sqrt, tan

from control import GRAVITY, MS_PER_KNOT, bearing, turn
from runway import EARTH_RADIUS_M

# Turns sharper than this start no earlier than a turn of this many degrees.
SHARPEST_LEAD = 90
# Turns gentler than this need only part of the time to bank.
GENTLE_TURN = 45
# A waypoint this many degrees off the nose is no longer getting closer. A little less than 90,
# so that circling exactly around a waypoint counts as well.
ABEAM = 80


def distance(lat, lon, to_lat, to_lon):
    """The great circle distance in metres."""
    # This form stays accurate at short range with the board's 32-bit floats.
    a = sin(radians(to_lat - lat) / 2) ** 2
    b = sin(radians(to_lon - lon) / 2) ** 2
    return 2 * EARTH_RADIUS_M * asin(sqrt(min(1.0, a + cos(radians(lat)) * cos(radians(to_lat)) * b)))


class Route:
    """Waypoints are (latitude, longitude, height in metres or None), flown in order."""

    def __init__(self, waypoints, max_bank, arrival_m, roll_seconds=0):
        self.waypoints = waypoints
        self.max_bank = max_bank
        self.arrival_m = arrival_m
        self.roll_seconds = roll_seconds
        self.index = 0
        # Where the line to the waypoint starts, as (latitude, longitude). None goes straight to the waypoint.
        self.start = None

    def replace(self, waypoints):
        """Starts over with other waypoints."""
        self.waypoints = waypoints
        self.index = 0
        self.start = None

    def begin(self, lat, lon):
        """Starts or continues the route with a line from here to the current waypoint."""
        self.start = (lat, lon)

    def waypoint(self):
        return self.waypoints[self.index]

    def height(self):
        """The height to fly now: the last one given so far, or None."""
        for i in range(min(self.index, len(self.waypoints) - 1), -1, -1):
            if self.waypoints[i][2] is not None:
                return self.waypoints[i][2]

        return None

    def update(self, lat, lon, track, speed_kt):
        """Moves on to the next waypoint when it is time to turn. Returns True when it did."""
        last = self.index + 1 >= len(self.waypoints)

        if last:
            # Nothing follows, so keep coming back to this point after flying over it.
            if self.start is not None and self._behind(lat, lon):
                self.start = None
            return False

        if not self._done(lat, lon, track, speed_kt):
            return False

        self.start = self.waypoint()[:2]
        self.index += 1
        return True

    def _behind(self, lat, lon):
        """True when the aircraft has flown past the end of the line."""
        to_lat, to_lon, _ = self.waypoint()
        line = bearing(to_lat, to_lon, *self.start)
        return abs(turn(line, bearing(to_lat, to_lon, lat, lon))) > 90

    def _done(self, lat, lon, track, speed_kt):
        to_lat, to_lon, _ = self.waypoint()
        next_lat, next_lon, _ = self.waypoints[self.index + 1]
        away = distance(lat, lon, to_lat, to_lon)
        ahead = bearing(lat, lon, to_lat, to_lon)
        radius = (speed_kt * MS_PER_KNOT) ** 2 / (GRAVITY * tan(radians(self.max_bank)))

        # Start early enough to roll out on the next leg, and allow for the time it takes to bank.
        corner = min(abs(turn(ahead, bearing(to_lat, to_lon, next_lat, next_lon))), SHARPEST_LEAD)
        rolling = speed_kt * MS_PER_KNOT * self.roll_seconds * min(1, corner / GENTLE_TURN)
        if away <= max(self.arrival_m, radius * tan(radians(corner / 2)) + rolling):
            return True

        if self.start is not None and self._behind(lat, lon):
            return True

        # Inside the turning circle, where steering toward the waypoint would go around it for ever.
        off = abs(turn(track, ahead))
        return off >= ABEAM and away < 2 * radius * sin(radians(off))
