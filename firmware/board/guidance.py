"""L1 guidance: the bank that follows the line between two waypoints. No hardware here."""

from math import asin, atan, cos, degrees, pi, radians, sin

from control import GRAVITY, MS_PER_KNOT, bearing, limit, turn
from route import distance


def ground_track(last, lat, lon):
    """The direction of movement between two positions as (degrees, minutes, half), or None when too close.

    It differs from the heading in a crosswind. Minutes are subtracted before anything else, because the
    board's 32-bit floats can't hold a small step in decimal degrees.
    """
    north = _minutes_between(last[0], lat)
    east = _minutes_between(last[1], lon) * cos(radians(lat[0] + lat[1] / 60))

    if north * north + east * east < 0.01 ** 2:  # 19 metres
        return None

    return bearing(0, 0, north / 60, east / 60)


def _minutes_between(last, now):
    if last[2] == now[2]:
        minutes = (now[0] - last[0]) * 60 + (now[1] - last[1])
        return -minutes if now[2] in 'SW' else minutes

    # Across the equator or a meridian
    minutes = now[0] * 60 + now[1] + last[0] * 60 + last[1]
    minutes = -minutes if now[2] in 'SW' else minutes
    return (minutes + 10800) % 21600 - 10800


class LineGuidance:
    """Aims at a point on the line a fixed time ahead, and banks for the circle that leads there."""

    MAX_INTERCEPT = 45  # Degrees between the line and the way back to it.

    def __init__(self, period, damping, max_bank):
        self.period = period
        self.damping = damping
        self.max_bank = max_bank

    def bank(self, lat, lon, track, speed_kt, start, end):
        """Degrees of bank, positive to the right. Without a start it goes straight to the end."""
        speed = max(speed_kt * MS_PER_KNOT, 1)
        course = bearing(lat, lon, end[0], end[1])
        intercept = 0

        if start is not None:
            # The angle at the end between the line and the aircraft gives the distance to the line.
            off = turn(bearing(end[0], end[1], start[0], start[1]), bearing(end[0], end[1], lat, lon))
            # Positive when the aircraft is to the left of the line.
            left = distance(lat, lon, end[0], end[1]) * sin(radians(off))
            course -= off
            ahead = self.damping * self.period * speed / pi
            intercept = limit(degrees(asin(limit(left / ahead, 1))), self.MAX_INTERCEPT)

        angle = limit(turn(track, course) + intercept, 90)
        acceleration = 4 * pi * self.damping * speed / self.period * sin(radians(angle))
        return limit(degrees(atan(acceleration / GRAVITY)), self.max_bank)
