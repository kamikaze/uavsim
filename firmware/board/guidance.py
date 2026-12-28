"""L1 guidance: the bank that follows the line between two waypoints. No hardware here."""

from math import asin, atan, cos, degrees, pi, radians, sin

from control import GRAVITY, MS_PER_KNOT, bearing, limit, turn
from route import distance


class LineGuidance:
    """Aims at a point on the line a fixed time ahead, and banks for the circle that leads there."""

    MAX_INTERCEPT = 45  # Degrees between the line and the way back to it.

    def __init__(self, period, damping, max_bank):
        self.period = period
        self.damping = damping
        self.max_bank = max_bank

    def bank(self, lat, lon, track, speed_kt, start, end):
        """Degrees of bank, positive to the right. Without a start it goes straight to the end."""
        course = bearing(lat, lon, end[0], end[1])

        if start is None:
            return self.follow(turn(track, course), 0, speed_kt)

        # The angle at the end between the line and the aircraft gives the distance to the line.
        off = turn(bearing(end[0], end[1], start[0], start[1]), bearing(end[0], end[1], lat, lon))
        # Positive when the aircraft is to the left of the line.
        left = distance(lat, lon, end[0], end[1]) * sin(radians(off))
        return self.follow(turn(track, course - off), left, speed_kt)

    def follow(self, angle, left, speed_kt, period=None):
        """The bank for a line that is this many degrees to the right of the track, with the aircraft so many
        metres to the left of it. A shorter period follows it more closely."""
        speed = max(speed_kt * MS_PER_KNOT, 1)
        period = period or self.period
        ahead = self.damping * period * speed / pi
        intercept = limit(degrees(asin(limit(left / ahead, 1))), self.MAX_INTERCEPT)
        angle = limit(angle + intercept, 90)
        acceleration = 4 * pi * self.damping * speed / period * sin(radians(angle))
        return limit(degrees(atan(acceleration / GRAVITY)), self.max_bank)
