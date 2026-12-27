"""Speed hold (ground speed to throttle) and direction hold (position and attitude to aileron)."""

from math import atan2, cos, degrees, radians, sin


class SpeedHold:
    def __init__(self, kp, ki, kd, initial_throttle, min_throttle=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.min_throttle = min_throttle
        self.engaged = False
        self.target_kt = None
        self.throttle = initial_throttle
        self._integral = 0.0
        self._last_speed = None

    def set_gains(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd

    def engage(self, speed_kt, target_kt=None):
        """Holds target_kt, or the current speed, starting from the last throttle used."""
        self.target_kt = speed_kt if target_kt is None else target_kt
        self._integral = self.throttle
        self._last_speed = speed_kt
        self.engaged = True

    def release(self):
        """Stops controlling. The throttle stays where it is."""
        self.engaged = False

    def update(self, speed_kt, dt):
        if not self.engaged or dt <= 0:
            return self.throttle

        error = self.target_kt - speed_kt
        # Derivative of the speed, not the error, so a new target causes no kick.
        rate = (speed_kt - self._last_speed) / dt
        self._last_speed = speed_kt

        integral = self._integral + self.ki * error * dt
        wanted = self.kp * error + integral - self.kd * rate
        self.throttle = min(1.0, max(self.min_throttle, wanted))

        # Anti-windup: only integrate at a limit if that moves away from it.
        if wanted == self.throttle or (wanted > 1.0) != (error > 0):
            self._integral = integral

        return self.throttle


def decimal_degrees(angle):
    """Turns (degrees, minutes, half) from link.parse_angle into signed degrees."""
    value = angle[0] + angle[1] / 60
    return -value if angle[2] in 'SW' else value


def bearing(lat, lon, to_lat, to_lon):
    """The initial great circle bearing in degrees, from 0 to 360."""
    lat, to_lat, dlat, dlon = radians(lat), radians(to_lat), radians(to_lat - lat), radians(to_lon - lon)
    # This form stays accurate close to the target with the board's 32-bit floats.
    north = sin(dlat) + 2 * sin(lat) * cos(to_lat) * sin(dlon / 2) ** 2
    east = sin(dlon) * cos(to_lat)
    return degrees(atan2(east, north)) % 360


def turn(heading, wanted):
    """The shortest turn in degrees, from -180 to 180. Positive is right."""
    return (wanted - heading + 180) % 360 - 180


def limit(value, largest):
    return min(largest, max(-largest, value))


class DirectionHold:
    """Banks toward a point. Heading error sets the bank, and bank error sets the aileron."""

    def __init__(self, lat, lon, bank_gain, max_bank, aileron_gain, max_aileron):
        self.lat = lat
        self.lon = lon
        self.bank_gain = bank_gain
        self.max_bank = max_bank
        self.aileron_gain = aileron_gain
        self.max_aileron = max_aileron

    def bearing_from(self, lat, lon):
        return bearing(decimal_degrees(lat), decimal_degrees(lon), self.lat, self.lon)

    def aileron(self, lat, lon, heading, roll):
        bank = limit(self.bank_gain * turn(heading, self.bearing_from(lat, lon)), self.max_bank)
        return limit(self.aileron_gain * (bank - roll), self.max_aileron)
