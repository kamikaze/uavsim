"""Follows a list of waypoints. No hardware here: position and speed in, the current waypoint out."""

from math import asin, cos, radians, sin, sqrt, tan

from control import bearing, turn

EARTH_RADIUS_M = 6371000
GRAVITY = 9.81
MS_PER_KNOT = 0.5144

# Turns sharper than this start no earlier than a turn of this many degrees.
SHARPEST_LEAD = 90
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

    def __init__(self, waypoints, max_bank, arrival_m):
        self.waypoints = waypoints
        self.max_bank = max_bank
        self.arrival_m = arrival_m
        self.index = 0

    def waypoint(self):
        return self.waypoints[self.index]

    def height(self):
        """The height to fly now: the last one given so far, or None."""
        for i in range(self.index, -1, -1):
            if self.waypoints[i][2] is not None:
                return self.waypoints[i][2]

        return None

    def update(self, lat, lon, heading, speed_kt):
        """Moves on to the next waypoint when it is time to turn. Returns True when it did."""
        if self.index + 1 >= len(self.waypoints) or not self._done(lat, lon, heading, speed_kt):
            return False

        self.index += 1
        return True

    def _done(self, lat, lon, heading, speed_kt):
        to_lat, to_lon, _ = self.waypoint()
        next_lat, next_lon, _ = self.waypoints[self.index + 1]
        away = distance(lat, lon, to_lat, to_lon)
        ahead = bearing(lat, lon, to_lat, to_lon)
        radius = (speed_kt * MS_PER_KNOT) ** 2 / (GRAVITY * tan(radians(self.max_bank)))

        # Start early enough to roll out on the next leg.
        corner = min(abs(turn(ahead, bearing(to_lat, to_lon, next_lat, next_lon))), SHARPEST_LEAD)
        if away <= max(self.arrival_m, radius * tan(radians(corner / 2))):
            return True

        # Inside the turning circle, where steering toward the waypoint would go around it for ever.
        off = abs(turn(heading, ahead))
        return off >= ABEAM and away < 2 * radius * sin(radians(off))
