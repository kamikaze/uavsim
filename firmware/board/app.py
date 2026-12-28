"""Ties the link, the route, the holds and the dashboard together. Hardware is passed in."""

import time

import dashboard
import link
from control import EnergyHold, decimal_degrees, limit
from guidance import LineGuidance
from parameters import LIMITS, allowed
from route import Route


class App:
    def __init__(self, port, display, button, imu, config, ticks_ms=time.ticks_ms):
        self.port = port
        self.display = display
        self.button = button
        self.imu = imu
        self.config = config
        self.ticks_ms = ticks_ms
        self.defaults = {name: getattr(config, name) for name, _, _ in LIMITS}
        self.reader = link.LineReader()
        self.telemetry = link.Telemetry()
        self.energy = EnergyHold(config)
        self.route = Route(config.WAYPOINTS, config.MAX_BANK, config.ARRIVAL_M, config.ROLL_SECONDS)
        self.guidance = LineGuidance(config.L1_PERIOD, config.L1_DAMPING, config.MAX_BANK)
        self.bank = 0.0  # The bank to fly
        self._last_set = None  # The flight data used last
        self._replies = []  # Requests to answer, one in each step so that the control loop goes on
        self._new_route = []
        self.north = None
        self.screen = 0
        self.link_ok = False

        now = ticks_ms()
        self._last_speed_at = now
        self._last_update_at = now
        self._received_at = {}  # sentence name: time
        self._last_throttle_at = now
        self._last_aileron_at = now
        self._last_elevator_at = now
        self._last_state_at = now
        self._last_draw_at = now
        self._pressed_at = None
        self._long_press_done = False

    def step(self):
        now = self.ticks_ms()
        self._receive(now)

        if self.link_ok and time.ticks_diff(now, self._last_speed_at) > self.config.TELEMETRY_TIMEOUT_MS:
            self.link_ok = False

        if self.energy.engaged and not self._can_hold(now):
            self._release()

        self._check_button(now)
        self._send(now)
        self._report(now)

        if time.ticks_diff(now, self._last_draw_at) >= self.config.OLED_REFRESH_MS:
            self._last_draw_at = now
            self._read_compass()
            dashboard.draw(self.display, self)

    def _read_compass(self):
        if self.imu is None:
            return

        try:
            self.north = self.imu.heading()
        except OSError:
            self.north = None  # A loose wire must not stop the control loop.

    def _receive(self, now):
        data = self.port.read(256)

        if not data:
            return

        for line in self.reader.feed(data):
            result = link.parse(line, self.telemetry, self.config.VERIFY_CHECKSUM)

            if isinstance(result, tuple):
                self._handle_request(*result)
            elif result:
                self._received_at[result] = now

            if result == '$GPRMC':
                self._last_speed_at = now
                self.link_ok = True
            elif result == '$EXINJ' and self._can_hold(now):  # The last one of each set.
                self._update(now)

    def _update(self, now):
        """Applies one set of position, speed and attitude."""
        t = self.telemetry
        dt = time.ticks_diff(now, self._last_update_at) / 1000
        self._last_update_at = now
        current = (t.lat, t.lon, t.altitude_m, t.speed_kt, t.heading, t.roll, t.pitch)

        if current == self._last_set:  # The simulator is paused, so the errors must not add up.
            return

        self._last_set = current

        if not self.energy.engaged:
            return

        lat, lon = decimal_degrees(t.lat), decimal_degrees(t.lon)
        track = t.heading if t.course is None else t.course

        if self.route.update(lat, lon, track, t.speed_kt):
            height = self.route.waypoint()[2]
            if height is not None:
                self.energy.target_m = height

        self.bank = self.guidance.bank(lat, lon, track, t.speed_kt, self.route.start, self.route.waypoint())
        self.energy.update(t.speed_kt, t.altitude_m, dt, t.airspeed_kt if self._recent('$EXAIR', now) else None)

    def _handle_request(self, kind, *args):
        """Answers the app, or changes a setting or the route for it."""
        if kind == 'get':
            count = len(self.route.waypoints)
            self._replies = [('parameter', name) for name, _, _ in LIMITS]
            self._replies += [('waypoint', i) for i in range(count)]
        elif kind == 'set':
            name, value = args
            if allowed(name, value):
                self._set_parameter(name, value)
            if any(name == known for known, _, _ in LIMITS):
                self._replies.append(('parameter', name))  # The old value, if the new one was refused
        elif kind == 'waypoint':
            self._collect_waypoint(*args)

    def _set_parameter(self, name, value):
        c = self.config
        setattr(c, name, value)
        self.energy.configure(c)
        self.route.max_bank, self.route.arrival_m, self.route.roll_seconds = c.MAX_BANK, c.ARRIVAL_M, c.ROLL_SECONDS
        self.guidance.period, self.guidance.damping, self.guidance.max_bank = c.L1_PERIOD, c.L1_DAMPING, c.MAX_BANK

        if self.energy.engaged and value is not None:
            if name == 'TARGET_SPEED_KT':
                self.energy.target_kt = value
            elif name == 'TARGET_ALTITUDE_M':
                self.energy.target_m = value

    def _collect_waypoint(self, number, count, waypoint):
        """Takes over a new route once all its waypoints have arrived in order."""
        if number == 1:
            self._new_route = []

        if len(self._new_route) != number - 1:
            self._new_route = []
            return

        self._new_route.append(waypoint)

        if number < count:
            return

        self.route.replace(tuple(self._new_route))
        self._new_route = []
        self._replies += [('waypoint', i) for i in range(count)]
        t = self.telemetry

        if self.energy.engaged:
            self.route.begin(decimal_degrees(t.lat), decimal_degrees(t.lon))
            height = self.route.height()
            if height is not None:
                self.energy.target_m = height

    def _report(self, now):
        if self._replies:
            kind, item = self._replies.pop(0)
            if kind == 'parameter':
                self.port.write(link.parameter_line(item, getattr(self.config, item), self.defaults[item]))
            elif item < len(self.route.waypoints):
                self.port.write(link.waypoint_line(item + 1, len(self.route.waypoints), self.route.waypoints[item]))
        elif self._recent('$EXINJ', now) and time.ticks_diff(now, self._last_state_at) >= self.config.STATE_INTERVAL_MS:
            self._last_state_at = now
            self.port.write(link.state_line(self))

    def _check_button(self, now):
        """A short press shows the next screen. A long press switches the holds."""
        if self.button():
            if self._pressed_at is None:
                self._pressed_at = now
                self._long_press_done = False
            elif not self._long_press_done and time.ticks_diff(now, self._pressed_at) >= self.config.LONG_PRESS_MS:
                self._long_press_done = True
                self._switch_hold(now)
        elif self._pressed_at is not None:
            if not self._long_press_done:
                self.screen = (self.screen + 1) % len(dashboard.SCREENS)
            self._pressed_at = None

    def _can_hold(self, now):
        """True while position, speed and attitude all keep arriving."""
        return all(self._recent(name, now) for name in ('$GPGGA', '$GPRMC', '$EXINJ'))

    def _recent(self, name, now):
        received_at = self._received_at.get(name)
        return received_at is not None and time.ticks_diff(now, received_at) <= self.config.TELEMETRY_TIMEOUT_MS

    def _release(self):
        self.energy.release()
        # The simulator keeps the last values, so centre the ailerons and leave the elevator steady.
        self.port.write(link.aileron_command(0))
        self.port.write(link.elevator_command(self.energy.elevator))

    def _switch_hold(self, now):
        if self.energy.engaged:
            self._release()
        elif self._can_hold(now):
            t = self.telemetry
            height = self.route.height()
            self.energy.engage(
                t.speed_kt,
                t.altitude_m,
                self.config.TARGET_SPEED_KT,
                self.config.TARGET_ALTITUDE_M if height is None else height,
            )
            self.route.begin(decimal_degrees(t.lat), decimal_degrees(t.lon))
            self.bank = 0.0

    def _send(self, now):
        if not self.energy.engaged:
            return

        if time.ticks_diff(now, self._last_throttle_at) >= self.config.THROTTLE_INTERVAL_MS:
            self._last_throttle_at = now
            for engine in range(len(link.CMD_THROTTLE)):  # Together, or uneven thrust turns the aircraft.
                self.port.write(link.throttle_command(engine, self.energy.throttle))

        if time.ticks_diff(now, self._last_aileron_at) >= self.config.AILERON_INTERVAL_MS:
            self._last_aileron_at = now
            aileron = self.config.AILERON_PER_BANK_ERROR * (self.bank - self.telemetry.roll)
            self.port.write(link.aileron_command(limit(aileron, self.config.MAX_AILERON)))

        if time.ticks_diff(now, self._last_elevator_at) >= self.config.ELEVATOR_INTERVAL_MS:
            self._last_elevator_at = now
            self.port.write(link.elevator_command(self.energy.elevator))
