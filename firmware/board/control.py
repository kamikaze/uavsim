"""Speed hold (throttle), direction hold (aileron) and height hold (elevator)."""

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


class HeightHold:
    """Holds an altitude. Height error sets the climb rate, and flight path error sets the elevator."""

    MIN_STEP = 0.1  # Seconds. Altitudes that arrive closer together give a useless climb rate.

    def __init__(self, climb_gain, max_climb, elevator_gain, trim_rate, max_elevator):
        self.climb_gain = climb_gain
        self.max_climb = max_climb
        self.elevator_gain = elevator_gain
        self.trim_rate = trim_rate
        self.max_elevator = max_elevator
        self.target_m = None
        self.elevator = 0.0
        self._trim = 0.0
        self._last_altitude = None
        self._elapsed = 0.0

    def engage(self, altitude_m, target_m=None):
        """Holds target_m, or the current altitude, starting from the last steady elevator."""
        self.target_m = altitude_m if target_m is None else target_m
        self.elevator = self._trim
        self._last_altitude = altitude_m
        self._elapsed = 0.0

    def release(self):
        """Drops the correction in progress and keeps the elevator that holds the aircraft level."""
        self.elevator = self._trim

    def update(self, altitude_m, speed_kt, dt):
        self._elapsed += dt

        if self._elapsed < self.MIN_STEP:
            return self.elevator

        climb = (altitude_m - self._last_altitude) / self._elapsed
        wanted = limit(self.climb_gain * (self.target_m - altitude_m), self.max_climb)
        # As an angle, because the same climb rate needs a steeper path at a lower speed.
        error = degrees((wanted - climb) / max(speed_kt * 0.5144, 30))

        # Positive elevator puts the nose down.
        self._trim = limit(self._trim - self.trim_rate * error * self._elapsed, self.max_elevator)
        self.elevator = limit(self._trim - self.elevator_gain * error, self.max_elevator)
        self._last_altitude = altitude_m
        self._elapsed = 0.0

        return self.elevator
