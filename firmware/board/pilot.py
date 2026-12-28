"""Flies from runway to runway: the phases of a flight, and what the controls do in each. No hardware here."""

from math import atan2, degrees, radians, tan

from control import GRAVITY, MS_PER_KNOT, EnergyHold, control_reach, decimal_degrees, limit, turn
from estimator import expected_airspeed
from guidance import LineGuidance
from route import Route, distance
from runway import Runway

OFF = 'OFF'
TAKEOFF = 'TAKEOFF'  # On the runway, until the aircraft is clearly off the ground
CLIMB = 'CLIMB'  # Straight ahead, until it is high enough to turn
ROUTE = 'ROUTE'  # From waypoint to waypoint, and down to the start of the approach
APPROACH = 'APPROACH'  # On the line of the runway, level first and then down the glide path
FLARE = 'FLARE'  # Slower and slower down to the ground
ROLLOUT = 'ROLLOUT'  # On the ground, braking. Also after a take-off that is given up
LANDED = 'LANDED'  # Standing still
GO_AROUND = 'GO ROUND'  # Climbing away from an approach that went wrong

ON_GROUND = (TAKEOFF, ROLLOUT, LANDED)


class Pilot:
    """Takes flight data and sets bank, throttle, elevator, rudder, gear, flaps and brakes."""

    SLOW_KT = 40  # Slower than this the aircraft stands or rolls on the ground.
    LINED_UP_DEG = 10  # For a take-off, the aircraft may be this far off the direction of the runway
    LINED_UP_M = 20  # and this far beside its centre line.
    NO_THRUST_SECONDS = 20  # A take-off is given up when the aircraft hardly moves after this time.
    OFF_GROUND_M = 10
    SAFE_TURN_M = 150  # Above the runway. No turns below this height after a take-off.
    STABLE_M = 150  # Below this height an approach has to stay close to the glide path and the centre line.
    LOW_BANK = 15  # The largest bank below that height, and close to the ground.
    TRIM_BANK = 40  # Degrees. Closer to the wanted bank than this, a steady aileron builds up
    TRIM_ROLL = 0.1  # this fast, per second.
    FLARE_BANK = 5
    STRAIGHTEN_M = 2
    STRAIGHTEN = 0.12  # Rudder per degree away from the runway's direction
    THROTTLE_BACK = 0.1  # Per second, in the flare
    TOUCHDOWN_SINK = 0.5  # m/s
    # A cheap laser sees the ground only from a few metres. Until then the height is a guess, so the aircraft sinks at
    # this rate in m/s and keeps its speed, and it lands well enough if the laser never sees anything.
    BLIND_SINK = 1.5
    BLIND_BANK = 8
    BLIND_SLOWING = 0.6  # How fast it gets there, in m/s per second
    BLIND_ERROR_M = 10  # The guess is never further off than this.
    SEEN_M = 4  # The laser sees the ground at least from here.
    LANDED_SINK = 0.5  # m/s. When it sinks more slowly than this for so many seconds, it stands on its wheels.
    LANDED_SECONDS = 1.5
    CIRCUIT_SPEED = 1.3  # Times the approach speed, on the way back to another approach.
    BACK_SECONDS = 3  # To come back to the centre line on the ground
    STEER_GAIN = 0.6  # Rate of turn for each degree
    FASTEST_TURN = 3  # Degrees per second, on the ground
    COURSE_KT = 40  # Below this speed the course is not exact enough to steer by.
    SLIDE_SECONDS = 3
    MOST_SLIDE = 4  # Degrees
    STEADY = 1  # How fast the steady rudder takes over, per second
    SLOWEST = 0.87  # Times the approach speed, when gear and flaps are out.
    TOO_LONG = 'No touchdown on the first half of the runway, trying again'
    SHARP_TURN = 100  # Degrees. A sharper turn onto the approach gets an extra point beside it.

    def __init__(self, config):
        self.config = config
        self.energy = EnergyHold(config)
        self.guidance = LineGuidance(config.L1_PERIOD, config.L1_DAMPING, config.MAX_BANK)
        self.waypoints = config.WAYPOINTS
        self.departure = Runway(*config.DEPARTURE) if config.DEPARTURE else None
        self.arrival = Runway(*config.ARRIVAL) if config.ARRIVAL else None
        self.route = Route(self.waypoints, config.MAX_BANK, config.ARRIVAL_M, config.ROLL_SECONDS)
        self.phase = OFF
        self.message = None  # Something to tell the user, until the app has sent it
        self.bank = 0.0  # The bank to fly
        self.roll_trim = 0.0  # Steady aileron
        self.rudder = 0.0
        self.gear = None  # None as long as the pilot has not touched it
        self.flaps = None
        self.brakes = None
        self.wheels_m = config.WHEEL_HEIGHT_M  # The height that flight data shows when standing on the ground
        self._runway = None  # The one in use now
        self._rest = ()  # Metres from each point of the route to the start of the approach
        self._hold_m = None  # The height without one in the route
        self._wanted_m = None  # A height that came later than the one in the route
        self._by_airspeed = False  # Near an airport the airspeed counts, not the speed over the ground.
        self._circuit = False  # On the way to another approach
        self._fast = False  # Fast enough for gear and flaps to stay in
        self._rotating = False
        self._airspeed = 0.0  # knots
        self._measured = False  # True while the airspeed comes from a sensor
        self._steady = 0.0  # Rudder against a crosswind
        self._slide = 0.0  # Degrees from the heading to the course on the ground
        self._seconds = 0.0  # In this phase
        self._last_pitch = 0.0
        self._last_heading = 0.0
        self._yaw_rate = 0.0  # Degrees per second
        self._touching = 0.0
        self._sink = 0.0  # m/s, in the flare
        self._path_m = 0.0  # The height to fly at, in the flare
        self._guess_error = 0.0  # How much the height from the runway's elevation is too high
        self._off_ground = False

    @property
    def on(self):
        return self.phase not in (OFF, LANDED)

    @property
    def on_ground(self):
        return self.phase in ON_GROUND

    @property
    def airspeed(self):
        """Knots. Without an airspeed sensor it is a guess from the speed over the ground."""
        return self._airspeed

    def _airspeed_of(self, t):
        return expected_airspeed(t.speed_kt, t.altitude_m) if t.airspeed_kt is None else t.airspeed_kt

    def configure(self):
        """Takes over changed settings, also in flight."""
        c = self.config
        self.energy.configure(c)
        self.route.max_bank, self.route.arrival_m, self.route.roll_seconds = c.MAX_BANK, c.ARRIVAL_M, c.ROLL_SECONDS
        self.guidance.period, self.guidance.damping, self.guidance.max_bank = c.L1_PERIOD, c.L1_DAMPING, c.MAX_BANK

    # Switching on and off

    def engage(self, t):
        """Takes off from the departure runway, or goes on with the route when the aircraft is flying."""
        self._airspeed = self._airspeed_of(t)
        self.bank = self.rudder = 0.0
        self._circuit = self._fast = self._by_airspeed = False
        self._wanted_m = None
        ground = t.speed_kt < self.SLOW_KT and (t.height_m is None or t.height_m < self.config.WHEEL_HEIGHT_M + 5)

        if ground:
            problem = self._not_ready(t)
            if problem:
                self.message = problem
                return
            self._start_takeoff(t)
        else:
            self._off_ground = self._fast = True
            self._hold_m = self.config.TARGET_ALTITUDE_M
            if self._hold_m is None:
                self._hold_m = t.altitude_m
            if self.route.index >= len(self.waypoints):
                self.route.index = 0  # The last flight ended with an approach.
            self._start_route(t, self.route.index)
            self.energy.engage(t.speed_kt, t.altitude_m, self.config.TARGET_SPEED_KT, self._height())

    def _not_ready(self, t):
        if self.departure is None:
            return 'No departure runway is set'

        along, right = self.departure.locate(t.lat, t.lon)
        off = turn(t.heading, self.departure.course)

        if abs(off) > self.LINED_UP_DEG or abs(right) > self.LINED_UP_M or not -200 < along < self.departure.length:
            return 'Not lined up on the departure runway'

        return None

    def release(self):
        """Hands over the controls. On the ground the aircraft stops, in the air it goes on as steadily as it can."""
        if self.on_ground or self.phase == FLARE:
            self.energy.throttle = 0.0
        if self.on_ground:
            self.brakes = self.config.BRAKING

        self.energy.release()
        self.phase = OFF
        self.bank = self.rudder = self.roll_trim = 0.0

    # The plan

    def replace(self, waypoints, departure, arrival, t):
        """Takes a new plan. Returns False when this is not the time for it."""
        if self.phase in (TAKEOFF, FLARE, ROLLOUT):
            self.message = 'No new route during take-off and landing'
            return False

        low = self.phase == APPROACH and self._above_runway(t) < self.SAFE_TURN_M
        self.waypoints, self.departure, self.arrival = waypoints, departure, arrival
        self._circuit = False
        self._wanted_m = None
        self.route.replace(waypoints)

        if low:
            self._go_around(t, None)
        elif self.phase in (ROUTE, APPROACH):
            self._by_airspeed = False
            self._start_route(t, 0)

        return True

    def _start_route(self, t, index):
        """Flies the route from this waypoint on, with a line from here to it."""
        points = () if self._circuit else self.waypoints
        lat, lon = decimal_degrees(t.lat), decimal_degrees(t.lon)

        if self.arrival is not None:
            last = points[-1] if points else (lat, lon)
            points = tuple(points) + self._way_in(last)

        self.route.replace(points)
        self.route.index = min(index, len(points) - 1)
        self.route.begin(lat, lon)
        rest = [0.0] * len(points)

        for i in range(len(points) - 3, -1, -1):
            a, b = points[i], points[i + 1]
            rest[i] = rest[i + 1] + distance(a[0], a[1], b[0], b[1])

        self._rest = rest
        self._to(ROUTE)

    def _way_in(self, last):
        """The points from the last waypoint to the arrival runway."""
        c, runway = self.config, self.arrival
        # Level on the line of the runway first, then down the glide path.
        start = -(c.APPROACH_HEIGHT_M / tan(radians(c.GLIDE_SLOPE)) + c.APPROACH_LEVEL_M)
        along, right = runway.place(last[0], last[1])
        points = (runway.point(start, 0) + (None,), (runway.lat, runway.lon, None))

        if abs(degrees(atan2(-right, start - along))) > self.SHARP_TURN:
            speed = self.CIRCUIT_SPEED * c.APPROACH_SPEED_KT * MS_PER_KNOT
            beside = 2.5 * speed * speed / (GRAVITY * tan(radians(c.MAX_BANK)))
            points = (runway.point(start, -beside if right < 0 else beside) + (None,),) + points

        return points

    def _height(self):
        """The height that the plan asks for now."""
        if self._wanted_m is not None:
            return self._wanted_m

        height = self.route.height()
        return self._hold_m if height is None else height

    def change_height(self, height_m):
        """Flies at this height until the route gives another one."""
        self._hold_m = self._wanted_m = height_m

    def waypoint_number(self):
        """The next waypoint, from 1. One more than there are means the arrival runway."""
        if self._circuit:
            return len(self.waypoints) + 1

        return min(self.route.index, len(self.waypoints)) + 1

    # In every phase

    def _to(self, phase):
        self.phase = phase
        self._seconds = 0.0

    def _above_runway(self, t):
        """Metres between the wheels and the runway in use."""
        along, _ = self._runway.locate(t.lat, t.lon)
        guess = t.altitude_m - self._runway.height(along)

        if t.height_m is None:
            return guess - self._guess_error - self.wheels_m

        self._guess_error = guess - t.height_m
        return t.height_m - self.wheels_m

    def update(self, t, dt):
        """Sets the controls from new flight data, dt seconds after the last."""
        if not self.on:
            return

        self._seconds += dt
        self._airspeed = self._airspeed_of(t)
        measured = t.airspeed_kt is not None
        if measured != self._measured:
            self._measured = measured
            if self._by_airspeed:
                self.energy.measure_speed(self._airspeed)  # Another source, so the jump is not a real one.
        self.energy.pitch_rate = (t.pitch - self._last_pitch) / dt if 0 < dt < 0.5 else 0
        self._yaw_rate = turn(self._last_heading, t.heading) / dt if 0 < dt < 0.5 else 0
        lowest = self.config.MIN_AIRSPEED_KT

        if self._airspeed >= 1.1 * lowest:
            self._fast = True
        if not self._fast or self._by_airspeed:
            lowest = min(lowest, self.SLOWEST * self.config.APPROACH_SPEED_KT)
        self.energy.min_airspeed_kt = lowest

        if self.phase == TAKEOFF:
            self._fly_takeoff(t, dt)
        elif self.phase == CLIMB:
            self._fly_climb(t, dt)
        elif self.phase == ROUTE:
            self._fly_route(t, dt)
        elif self.phase == APPROACH:
            self._fly_approach(t, dt)
        elif self.phase == FLARE:
            self._fly_flare(t, dt)
        elif self.phase == GO_AROUND:
            self._fly_go_around(t, dt)
        else:
            self._roll_out(t, dt)

        if self.on_ground:
            self.roll_trim = 0.0
        elif abs(self.bank - t.roll) < self.TRIM_BANK:
            # Against uneven thrust, for example with one engine.
            reach = control_reach(self._airspeed, self.config.CONTROL_SPEED_KT)
            change = self.TRIM_ROLL * reach * self.config.AILERON_PER_BANK_ERROR * (self.bank - t.roll) * dt
            self.roll_trim = limit(self.roll_trim + change, self.config.MAX_AILERON)

        self._last_pitch, self._last_heading = t.pitch, t.heading

    def _hold_energy(self, t, dt):
        speed = self._airspeed if self._by_airspeed else t.speed_kt
        self.energy.update(speed, t.altitude_m, dt, self._airspeed)

    def _use_airspeed(self):
        if not self._by_airspeed:
            self._by_airspeed = True
            self.energy.measure_speed(self._airspeed)

    def _follow_runway(self, t, largest=None):
        """Banks to stay above the centre line. Returns where the aircraft is."""
        along, right = self._runway.locate(t.lat, t.lon)
        angle = turn(self._track(t), self._runway.course)
        self.bank = self.guidance.follow(angle, -right, t.speed_kt, self.config.FINAL_L1_PERIOD)
        if largest is not None:
            self.bank = limit(self.bank, largest)
        return along, right

    def _track(self, t):
        return t.heading if t.course is None else t.course

    def _steer(self, t, dt):
        """Keeps the nose wheel on the centre line, with the rudder. Returns where the aircraft is."""
        along, right = self._runway.locate(t.lat, t.lon)
        speed = max(t.speed_kt * MS_PER_KNOT, 5)
        back = limit(degrees(atan2(-right, self.BACK_SECONDS * speed)), 10)
        # The course over the ground is more exact than a compass, so it corrects the heading. Slowly, because the
        # aircraft also slides a little.
        if t.speed_kt > self.COURSE_KT and t.course is not None:
            difference = turn(t.heading, t.course)
            self._slide = limit(self._slide + (difference - self._slide) * dt / self.SLIDE_SECONDS, self.MOST_SLIDE)
        error = turn(t.heading + self._slide, self._runway.course) + back
        # Through the rate of turn, so that the aircraft does not weave.
        change = self.config.STEERING * (limit(self.STEER_GAIN * error, self.FASTEST_TURN) - self._yaw_rate)
        # The steady part holds the aircraft against a crosswind, which pushes the nose into the wind.
        self._steady = limit(self._steady + self.STEADY * change * dt, 1)
        self.rudder = limit(self._steady + change, 1)
        return along, right

    # Take-off

    def _start_takeoff(self, t):
        self._runway = self.departure
        self.gear, self.flaps, self.brakes = 1, self.config.TAKEOFF_FLAPS, 0
        self.energy.throttle = 1.0
        self.energy.centre()
        self._by_airspeed = self._rotating = self._off_ground = False
        self._last_pitch, self._last_heading = t.pitch, t.heading
        self._steady = self._slide = 0.0
        if t.height_m is not None:
            self.wheels_m = t.height_m
        self._from = self._runway.locate(t.lat, t.lon)[0]
        self._hold_m = self.config.TARGET_ALTITUDE_M
        if self._hold_m is None:
            self._hold_m = t.altitude_m + self.config.APPROACH_HEIGHT_M
        self.route.replace(self.waypoints)
        self._to(TAKEOFF)

    def _fly_takeoff(self, t, dt):
        along, right = self._steer(t, dt)
        height = self._above_runway(t)

        if height > self.OFF_GROUND_M:
            self._start_climb(t)
            return
        if height > 1:
            self.rudder = 0.0  # The air holds the nose straight now.
        if self._rotating:
            self._rotate(t, dt)
            return

        problem = None
        if abs(right) > self.LINED_UP_M:
            problem = 'Take-off stopped, too far from the centre line'
        elif t.speed_kt < 10 and self._seconds > self.NO_THRUST_SECONDS:
            problem = 'Take-off stopped, no thrust. Are the engines running?'
        elif not self._runway_is_enough(t, along):
            problem = 'Take-off stopped, the runway is too short'

        if problem:
            self.message = problem
            self._start_rollout()
        elif self._airspeed >= self.config.ROTATE_SPEED_KT:
            self._rotating = True
            self._last_pitch, self._last_heading = t.pitch, t.heading

    def _runway_is_enough(self, t, along):
        """Compares the runway ahead with what this acceleration needs to reach the speed to lift off."""
        needed = self.config.ROTATE_SPEED_KT
        rolled = along - self._from

        # Too early to tell, or too late to stop.
        if rolled < 50 or not 0.4 * needed < self._airspeed < 0.8 * needed:
            return True

        wind = self._airspeed - t.speed_kt
        acceleration = t.speed_kt**2 / (2 * rolled)
        ahead = ((needed - wind) ** 2 - t.speed_kt**2) / (2 * acceleration)
        return along + ahead + self.config.LIFT_OFF_M < self._runway.length

    def _rotate(self, t, dt):
        """Raises the nose to the angle for the take-off and keeps it there."""
        c, energy = self.config, self.energy
        energy.turn_nose(c.TAKEOFF_PITCH - t.pitch, dt, self._airspeed)

    def _start_climb(self, t):
        self._off_ground = True
        self.energy.engage(
            t.speed_kt, t.altitude_m, self.config.TARGET_SPEED_KT, self._height(), self.energy.elevator
        )
        self.gear = 0
        self.rudder = 0.0
        self._to(CLIMB)

    def _fly_climb(self, t, dt):
        self._follow_runway(t, self.LOW_BANK)
        self._retract_flaps()
        self._hold_energy(t, dt)

        if self._above_runway(t) > self.SAFE_TURN_M:
            self._start_route(t, 0)

    def _retract_flaps(self):
        if self._airspeed > self.CIRCUIT_SPEED * self.config.ROTATE_SPEED_KT:
            self.flaps = self.flaps and 0

    # On the way

    def _fly_route(self, t, dt):
        c = self.config
        lat, lon = decimal_degrees(t.lat), decimal_degrees(t.lon)

        if self.route.update(lat, lon, self._track(t), t.speed_kt) and self.route.waypoint()[2] is not None:
            self._wanted_m = None

        if self.arrival is not None and self.route.index == len(self.route.waypoints) - 1:
            self._start_approach()
            self._fly_approach(t, dt)
            return

        self.bank = self.guidance.bank(lat, lon, self._track(t), t.speed_kt, self.route.start, self.route.waypoint())
        height = self._height()
        speed = c.TARGET_SPEED_KT if c.TARGET_SPEED_KT is not None else self.energy.target_kt

        if self.arrival is not None:
            to_lat, to_lon, _ = self.route.waypoint()
            left = distance(lat, lon, to_lat, to_lon) + self._rest[self.route.index]
            height, speed = self._way_down(t, left, height, speed)

        if self._fast and not self._by_airspeed:
            self.gear = self.gear and 0  # None stays None.
            self._retract_flaps()

        self.energy.target_m, self.energy.target_kt = height, speed
        self._hold_energy(t, dt)

    def _way_down(self, t, left, height, speed):
        """Height and speed with this many metres left to the start of the approach."""
        c = self.config
        lowest = self.arrival.elevation + c.APPROACH_HEIGHT_M
        slowest = c.APPROACH_SPEED_KT
        now = self._airspeed

        # Slow down over the last part, and descend before that.
        braking = max(0, now * now - slowest * slowest) * MS_PER_KNOT**2 / (2 * c.APPROACH_DECELERATION)
        slope = 0.8 * c.MAX_CLIMB / max(t.speed_kt * MS_PER_KNOT, 30)
        if self._circuit:
            height = lowest
        height = min(height, lowest + max(0, left - braking) * slope)

        allowed = (slowest * slowest + 2 * c.APPROACH_DECELERATION * max(0, left) / MS_PER_KNOT**2) ** 0.5
        if self._circuit:
            allowed = min(allowed, self.CIRCUIT_SPEED * slowest)
        if allowed < now or self._circuit:
            self._use_airspeed()
        if self._by_airspeed:
            speed = allowed
            self._extend(now)

        return height, speed

    def _extend(self, airspeed):
        """Gear and flaps for the landing, as soon as the aircraft is slow enough for them."""
        if airspeed <= self.config.GEAR_SPEED_KT:
            self.gear = self.flaps = 1

    # Landing

    def _start_approach(self):
        self._runway = self.arrival
        self._guess_error = 0.0
        self.rudder = 0.0
        self._use_airspeed()
        self._to(APPROACH)

    def _fly_approach(self, t, dt):
        c = self.config
        height = self._above_runway(t)
        along, right = self._follow_runway(t, self.LOW_BANK if height < self.STABLE_M else None)
        self._extend(self._airspeed)
        slope = tan(radians(c.GLIDE_SLOPE))
        ground = self._runway.elevation + self.wheels_m
        path = ground + max(0, c.AIM_M - along) * slope
        level = self._runway.elevation + c.APPROACH_HEIGHT_M
        sink = t.speed_kt * MS_PER_KNOT * slope
        self.energy.target_m = level
        self.energy.target_kt = c.APPROACH_SPEED_KT

        if path < level and abs(right) < 1000:
            self.energy.follow(path, -sink)

        self._hold_energy(t, dt)

        if height < self.STABLE_M and not self._stable(t, along, right, height, path):
            self._go_around(t, 'Approach was not steady, trying again')
        elif along > self._runway.length / 2:
            self._go_around(t, self.TOO_LONG)  # Too high to flare, so the runway's elevation must be wrong.
        elif height < sink * c.FLARE_SECONDS:
            self._touching = 0.0
            self._sink, self._path_m = sink, path
            self._to(FLARE)

    def _stable(self, t, along, right, height, path):
        # Allow more, the more time is left to correct it.
        return (
            abs(right) < 15 + 0.1 * height
            and abs(t.altitude_m - path) < 15 + 0.1 * height
            and abs(self._airspeed - self.config.APPROACH_SPEED_KT) < 25
            and self.gear == 1
        )

    def _fly_flare(self, t, dt):
        c = self.config
        height = self._above_runway(t)
        along, _ = self._follow_runway(t, self.BLIND_BANK if t.height_m is None else self.FLARE_BANK)
        blind = t.height_m is None

        if blind:
            self._sink = max(self.BLIND_SINK, self._sink - self.BLIND_SLOWING * dt)
            self._path_m -= self._sink * dt
            self.energy.follow(self._path_m, -self._sink)
            self._hold_energy(t, dt)
        else:
            self.energy.throttle = max(0, self.energy.throttle - self.THROTTLE_BACK * dt)
            sink = max(0, height) / c.FLARE_SECONDS + self.TOUCHDOWN_SINK
            self.energy.climb(-sink, t.speed_kt, t.altitude_m, dt, self._airspeed)
            self._sink, self._path_m = sink, t.altitude_m  # If the laser loses the ground again

        # In a crosswind the aircraft points beside the runway. It turns the nose just before the wheels touch,
        # because the wind starts to push it aside from then on.
        if height < self.STRAIGHTEN_M and not blind:
            self.rudder = limit(self.STRAIGHTEN * turn(t.heading, self._runway.course), 1)
        if blind:
            runway = self._runway
            uphill = (runway.end_elevation - runway.elevation) / runway.length * t.speed_kt * MS_PER_KNOT
            sinking = t.climb is None or t.climb - uphill < -self.LANDED_SINK
            down = height < self.BLIND_ERROR_M and not sinking
        else:
            down = height < 0.3
        self._touching = self._touching + dt if down else 0.0

        if not blind:
            enough = 0.3
        elif t.too_high:  # Unlikely, because a laser that works sees the ground from this close.
            enough = 3 * self.LANDED_SECONDS
        else:
            enough = self.LANDED_SECONDS

        if self._touching > enough:
            self._start_rollout()
        elif along > self._runway.length / 2 and (height > 0.5 or t.too_high) and not down:
            self._go_around(t, self.TOO_LONG)

    def _start_rollout(self):
        self.bank = 0.0
        self.energy.throttle = 0.0
        self.brakes = 0
        if self.phase == FLARE:
            self._steady = self._slide = 0.0
        elevator = self.energy.elevator
        self.energy.release()
        self.energy.elevator = elevator
        self._to(ROLLOUT)

    def _roll_out(self, t, dt):
        c = self.config
        self._steer(t, dt)
        # Lets the nose down gently. Without flaps there is more weight on the wheels, so they steer better.
        self.energy.elevator -= limit(self.energy.elevator, 0.15 * dt)
        if t.pitch < 1:
            self.flaps = 0

        if t.speed_kt < c.BRAKE_SPEED_KT and self._seconds > 1:
            self.brakes = min(c.BRAKING, self.brakes + 0.3 * dt)

        if t.speed_kt < 1:
            self.rudder = 0.0
            self.energy.elevator = 0.0
            self.brakes = 1
            self._to(LANDED)

    def _go_around(self, t, message):
        """Climbs away along the runway. Without a message it goes on with the new route, not to another approach."""
        c = self.config
        self._circuit = message is not None
        if message:
            self.message = message
            self._correct_elevation(t)
        self._use_airspeed()
        self.rudder = 0.0
        self.flaps = c.TAKEOFF_FLAPS
        self.energy.throttle = 1.0
        self.energy.engage(
            self._airspeed,
            t.altitude_m,
            self.CIRCUIT_SPEED * c.APPROACH_SPEED_KT,
            self._runway.elevation + c.APPROACH_HEIGHT_M,
            self.energy.elevator,
        )
        self._to(GO_AROUND)

    def _correct_elevation(self, t):
        """Over the runway the flight data shows its real elevation, for the next approach."""
        runway = self._runway
        along, right = runway.locate(t.lat, t.lon)

        if not 0 < along < runway.length or abs(right) > self.LINED_UP_M:
            return

        if t.height_m is not None:
            change = t.altitude_m - t.height_m - runway.height(along)
        elif t.too_high:
            change = min(0, t.altitude_m - self.SEEN_M - runway.height(along))  # At least so much lower
        else:
            return

        if change:
            runway.elevation += change
            runway.end_elevation += change

    def _fly_go_around(self, t, dt):
        along, _ = self._follow_runway(t, self.LOW_BANK)
        self._hold_energy(t, dt)
        height = self._above_runway(t)

        if height > 50:
            self.gear = 0
            self._retract_flaps()

        if height > self.SAFE_TURN_M and along > self._runway.length:
            if not self._circuit:
                self._by_airspeed = False
                self.energy.measure_speed(t.speed_kt)
            self._start_route(t, 0)
