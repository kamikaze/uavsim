"""Total energy control: speed and height together, with the throttle and the elevator. No hardware here."""

from math import atan2, cos, degrees, radians, sin

GRAVITY = 9.81
MS_PER_KNOT = 0.5144
MAX_REACH = 3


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


def control_reach(airspeed_kt, control_speed_kt):
    """How much further the elevator and the ailerons have to move than at the speed that they were set up for.

    Their force grows with the square of the airspeed. The aircraft also reacts more slowly at a low speed, so
    the full square would be too much.
    """
    if airspeed_kt is None or not control_speed_kt:
        return 1

    return min(MAX_REACH, max(1, control_speed_kt / max(airspeed_kt, 1)))


class Reference:
    """Moves to the target at a limited rate, so that the controls follow a path the aircraft can fly."""

    def __init__(self, gain, max_rate):
        self.gain = gain
        self.max_rate = max_rate
        self.value = 0.0
        self.rate = 0.0

    def start(self, value):
        self.value = value
        self.rate = 0.0

    def update(self, target, actual, dt):
        self.rate = limit(self.gain * (target - self.value), self.max_rate)
        # Never far ahead of an aircraft that can't keep up.
        self.value = actual + limit(self.value + self.rate * dt - actual, self.max_rate / self.gain)


class EnergyHold:
    """Holds speed and height.

    The throttle controls the total energy: speed error plus height error. So a climb adds power before the
    aircraft slows down. The elevator controls the height. When the throttle is at a limit and can't correct
    the energy, the elevator also controls the balance: the aircraft climbs or descends less to keep its
    speed. It never climbs or descends only to correct the speed.
    """

    MIN_STEP = 0.1  # Seconds. Flight data that arrives closer together gives useless rates.
    MIN_SPEED = 30  # m/s. Keeps the angles finite.
    FASTEST_PITCH = 3  # Degrees per second
    QUICK = 2  # Degrees per second for each degree of flight path error, close to the ground
    PITCH_TRIM = 3  # How fast the steady elevator takes over, per second
    CATCH_UP = 1.1  # Times the largest climb rate, or the aircraft would stay behind for the whole climb.

    def __init__(self, config):
        self._speed_ref = Reference(config.ERROR_GAIN, config.MAX_ACCELERATION)
        self._height_ref = Reference(config.ERROR_GAIN, config.MAX_CLIMB)
        self.configure(config)
        self.engaged = False
        self.target_kt = config.TARGET_SPEED_KT
        self.target_m = None
        self.throttle = config.INITIAL_THROTTLE
        self.elevator = 0.0
        self._integral = 0.0
        self._trim = 0.0
        self.low_speed = False
        self._trade = 0.0  # From 0, only height, to 1, speed counts as much.
        self._last_speed = 0.0
        self._last_altitude = 0.0
        self._elapsed = 0.0
        self._path = None
        self.pitch_rate = 0.0  # Degrees per second. Set it before each update.

    def configure(self, config):
        """Takes over the settings, also in flight. The targets and the current controls stay."""
        self.kp, self.ki, self.kd = config.KP, config.KI, config.KD
        self.min_throttle = config.MIN_THROTTLE
        self.min_airspeed_kt = config.MIN_AIRSPEED_KT
        self.elevator_gain = config.ELEVATOR_PER_PATH_ERROR
        self.pitch_damping = config.ELEVATOR_PER_PITCH_RATE
        self.trim_rate = config.ELEVATOR_TRIM_RATE
        self.max_elevator = config.MAX_ELEVATOR
        self.error_gain = config.ERROR_GAIN
        self.trade_seconds = config.TRADE_SECONDS
        self.control_speed_kt = config.CONTROL_SPEED_KT
        self._speed_ref.gain = self._height_ref.gain = config.ERROR_GAIN
        self._speed_ref.max_rate = config.MAX_ACCELERATION
        self._height_ref.max_rate = config.MAX_CLIMB

    def engage(self, speed_kt, altitude_m, target_kt=None, target_m=None, elevator=None):
        """Holds the targets, or the current speed and height, starting from the last throttle and trim.

        Give the elevator if it is not the last one that this class has set.
        """
        if elevator is not None:
            self._trim = elevator
        self.target_kt = speed_kt if target_kt is None else target_kt
        self.target_m = altitude_m if target_m is None else target_m
        self._last_speed = speed_kt * MS_PER_KNOT
        self._last_altitude = altitude_m
        self._speed_ref.start(self._last_speed)
        self._height_ref.start(altitude_m)
        self._integral = self.throttle
        self.elevator = self._trim
        self._elapsed = 0.0
        self._trade = 0.0
        self.low_speed = False
        self._path = None
        self.engaged = True

    def centre(self):
        """Puts the elevator in the middle, for the start of a take-off."""
        self.elevator = self._trim = 0.0

    def release(self):
        """Leaves the throttle where it is and the elevator where it keeps the aircraft level."""
        self.engaged = False
        self.low_speed = False
        self.elevator = self._trim

    def follow(self, height_m, climb):
        """Holds a height that changes at this rate in m/s, such as a glide path. It needs a call for each update."""
        self._path = (height_m, climb)

    def measure_speed(self, speed_kt):
        """Goes on with a speed from another source, such as airspeed after speed over the ground."""
        self._last_speed = speed_kt * MS_PER_KNOT
        self._speed_ref.start(self._last_speed)

    def update(self, speed_kt, altitude_m, dt, airspeed_kt=None):
        """Sets throttle and elevator from new flight data, dt seconds after the last.

        The first speed is the one to hold. The airspeed guards against flying too slowly, and sets how far
        the elevator has to move.
        """
        self._elapsed += dt

        if not self.engaged or self._elapsed < self.MIN_STEP:
            return

        dt, self._elapsed = self._elapsed, 0.0
        missing = self._missing_airspeed(airspeed_kt)
        speed = speed_kt * MS_PER_KNOT
        self._speed_ref.update(self.target_kt * MS_PER_KNOT, speed, dt)

        if self._path is None:
            self._height_ref.update(self.target_m, altitude_m, dt)
        else:
            self._height_ref.value, self._height_ref.rate = self._path
            self._path = None

        acceleration = (speed - self._last_speed) / dt
        climb = (altitude_m - self._last_altitude) / dt
        self._last_speed = speed
        self._last_altitude = altitude_m
        speed_error = self._speed_ref.value - speed
        height_error = self._height_ref.value - altitude_m
        speed_rate_error = self._speed_ref.rate - acceleration

        # Height in units of speed: the change of speed that has the same energy.
        speed = max(speed, self.MIN_SPEED)
        per_metre = GRAVITY / speed
        limited = self._set_throttle(
            (speed_error + per_metre * height_error) / MS_PER_KNOT,
            (speed_rate_error + per_metre * (self._height_ref.rate - climb)) / MS_PER_KNOT,
            dt,
        )
        step = dt / self.trade_seconds
        self._trade = min(1.0, max(0.0, self._trade + (step if limited else -step)))

        fastest = self.CATCH_UP * self._height_ref.max_rate
        wanted = limit(self._height_ref.rate + self.error_gain * height_error, fastest)
        # The climb rate to give up for speed, but never more than all of it.
        given = self._trade * (speed_rate_error + self.error_gain * speed_error) / per_metre
        given = min(max(given, min(wanted, 0)), max(wanted, 0))

        if self.low_speed:
            self.throttle = 1.0
            # Descend faster the more speed is missing. The height returns once there is speed for it.
            wanted, given = min(wanted, 0) - self._height_ref.max_rate * missing, 0
            wanted = max(wanted, -fastest)
            self._height_ref.start(altitude_m)

        # As an angle, because the same climb rate needs a steeper path at a lower speed.
        self._set_elevator(degrees((wanted - given - climb) / speed), dt, airspeed_kt)

    def climb(self, wanted, speed_kt, altitude_m, dt, airspeed_kt=None):
        """Only holds a rate of climb in m/s, with the elevator. The throttle stays as it is."""
        self._elapsed += dt

        if self._elapsed < self.MIN_STEP:
            return

        dt, self._elapsed = self._elapsed, 0.0
        speed = max(speed_kt * MS_PER_KNOT, self.MIN_SPEED)
        climb = (altitude_m - self._last_altitude) / dt
        self._last_speed = speed_kt * MS_PER_KNOT
        self._last_altitude = altitude_m
        # Through the pitch rate, because close to the ground there is no time to wait for the trim.
        self.turn_nose(self.QUICK * degrees((wanted - climb) / speed), dt, airspeed_kt)

    def turn_nose(self, wanted, dt, airspeed_kt=None):
        """Moves the nose up at this rate in degrees per second, with the elevator."""
        reach = control_reach(airspeed_kt, self.control_speed_kt)
        largest = min(1, self.max_elevator * reach)
        change = reach * self.pitch_damping * (limit(wanted, self.FASTEST_PITCH) - self.pitch_rate)
        self._trim = limit(self._trim - self.PITCH_TRIM * change * dt, largest)
        self.elevator = limit(self._trim - change, largest)

    def _missing_airspeed(self, airspeed_kt):
        """From 0, fast enough, to 1, at the lowest airspeed or below it."""
        lowest = self.min_airspeed_kt

        if airspeed_kt is None or not lowest:
            self.low_speed = False
            return 0

        if airspeed_kt < lowest:
            self.low_speed = True
        elif airspeed_kt >= 1.1 * lowest:
            self.low_speed = False

        return min(1, max(0, (1.1 * lowest - airspeed_kt) / (0.1 * lowest)))

    def _set_throttle(self, error_kt, rate_error_kt, dt):
        """Returns True when the throttle is at a limit and can't correct the error."""
        integral = self._integral + self.ki * error_kt * dt
        wanted = self.kp * error_kt + integral + self.kd * rate_error_kt
        self.throttle = min(1.0, max(self.min_throttle, wanted))

        # Anti-windup: only integrate at a limit if that moves away from it.
        if wanted == self.throttle or (wanted > 1.0) != (error_kt > 0):
            self._integral = integral

        return wanted != self.throttle and (wanted > 1.0) == (error_kt > 0)

    def _set_elevator(self, path_error, dt, airspeed_kt):
        # Positive elevator puts the nose down.
        reach = control_reach(airspeed_kt, self.control_speed_kt)
        largest = min(1, self.max_elevator * reach)
        self._trim = limit(self._trim - reach * self.trim_rate * path_error * dt, largest)
        change = self.elevator_gain * path_error - self.pitch_damping * self.pitch_rate
        self.elevator = limit(self._trim - reach * change, largest)
