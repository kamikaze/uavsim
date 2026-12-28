"""Ties the link, the route, the holds and the dashboard together. Hardware is passed in."""

import time

import dashboard
import link
from control import control_reach, limit
from parameters import LIMITS, allowed
from pilot import ON_GROUND, Pilot
from runway import Runway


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
        self.pilot = Pilot(config)
        self.energy = self.pilot.energy
        self.route = self.pilot.route
        self.runways = {link.DEPARTURE: config.DEPARTURE, link.ARRIVAL: config.ARRIVAL}
        self._last_set = None  # The flight data used last
        self._replies = []  # Requests to answer, one in each step so that the control loop goes on
        self._new_route = []
        self._new_runways = {}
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
        self._last_rudder_at = now
        self._last_state_at = now
        self._last_draw_at = now
        self._pressed_at = None
        self._long_press_done = False

    def step(self):
        now = self.ticks_ms()
        self._receive(now)

        if self.link_ok and time.ticks_diff(now, self._last_speed_at) > self.config.TELEMETRY_TIMEOUT_MS:
            self.link_ok = False

        if self.pilot.on and not self._can_hold(now):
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

        # The simulator is paused, so the errors must not add up. An aircraft
        # on the ground stands still too.
        if current == self._last_set and self.pilot.phase not in ON_GROUND:
            return

        self._last_set = current

        if not self._recent('$EXAIR', now):
            t.airspeed_kt = t.height_m = None

        if self.pilot.on:
            self.pilot.update(t, dt)
            if not self.pilot.on:  # The aircraft has landed and stands still.
                self._send_all()

    def _handle_request(self, kind, *args):
        """Answers the app, or changes a setting or the route for it."""
        if kind == 'get':
            self._replies = [('parameter', name) for name, _, _ in LIMITS]
            self._reply_plan()
        elif kind == 'set':
            name, value = args
            if allowed(name, value):
                self._set_parameter(name, value)
            if any(name == known for known, _, _ in LIMITS):
                self._replies.append(('parameter', name))  # The old value, if the new one was refused
        elif kind == 'runway':
            self._new_runways[args[0]] = args[1]
        elif kind == 'waypoint':
            self._collect_waypoint(*args)

    def _reply_plan(self):
        self._replies += [('runway', link.DEPARTURE), ('runway', link.ARRIVAL)]
        # Without waypoints a single line with the number 0 says so.
        self._replies += [('waypoint', i) for i in range(max(1, len(self.pilot.waypoints)))]

    def _set_parameter(self, name, value):
        c = self.config
        setattr(c, name, value)
        self.pilot.configure()

        if self.pilot.on and name == 'TARGET_ALTITUDE_M' and value is not None:
            self.pilot.change_height(value)

    def _collect_waypoint(self, number, count, waypoint):
        """Takes over a new route once all its waypoints have arrived in order."""
        if number <= 1:
            self._new_route = []

        if count:
            if len(self._new_route) != number - 1:
                self._new_route = []
                return

            self._new_route.append(waypoint)

            if number < count:
                return

        waypoints, self._new_route = tuple(self._new_route), []
        self._change_plan(waypoints)

    def _change_plan(self, waypoints):
        """Waypoints come last, so they complete the plan. A runway that was not sent stays."""
        runways = dict(self.runways)
        runways.update(self._new_runways)
        self._new_runways = {}
        departure, arrival = [
            Runway(*runways[kind]) if runways[kind] else None for kind in (link.DEPARTURE, link.ARRIVAL)
        ]

        if not waypoints and arrival is None:
            self.pilot.message = 'A plan needs a waypoint or an arrival runway'
        elif self.pilot.replace(waypoints, departure, arrival, self.telemetry):
            self.runways = runways

        self._reply_plan()  # The old plan, if the new one was refused

    def _report(self, now):
        if self._replies:
            kind, item = self._replies.pop(0)
            if kind == 'parameter':
                self.port.write(link.parameter_line(item, getattr(self.config, item), self.defaults[item]))
            elif kind == 'runway':
                self.port.write(link.runway_line(item, self.runways[item]))
            elif item < len(self.pilot.waypoints):
                waypoints = self.pilot.waypoints
                self.port.write(link.waypoint_line(item + 1, len(waypoints), waypoints[item]))
            elif item == 0:
                self.port.write(link.NO_WAYPOINTS)
        elif self.pilot.message:
            self.port.write(link.message_line(self.pilot.message))
            self.pilot.message = None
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
        """Hands the aircraft over. The simulator keeps the last values, so this sends the final ones."""
        self.pilot.release()
        self._send_all()

    def _switch_hold(self, now):
        if self.pilot.on:
            self._release()
        elif self._can_hold(now):
            if not self._recent('$EXAIR', now):
                self.telemetry.airspeed_kt = self.telemetry.height_m = None
            self.pilot.engage(self.telemetry)

    def _write(self, number, value):
        self.port.write(link.command(number, value))

    def _send(self, now):
        if not self.pilot.on:
            return

        if time.ticks_diff(now, self._last_throttle_at) >= self.config.THROTTLE_INTERVAL_MS:
            self._last_throttle_at = now
            self._send_slow()

        if time.ticks_diff(now, self._last_aileron_at) >= self.config.AILERON_INTERVAL_MS:
            self._last_aileron_at = now
            self._send_aileron()

        if time.ticks_diff(now, self._last_elevator_at) >= self.config.ELEVATOR_INTERVAL_MS:
            self._last_elevator_at = now
            self._write(link.CMD_ELEVATOR, self.energy.elevator)

        if time.ticks_diff(now, self._last_rudder_at) >= self.config.RUDDER_INTERVAL_MS:
            self._last_rudder_at = now
            self._write(link.CMD_RUDDER, self.pilot.rudder)

    def _send_all(self):
        self._send_slow()
        self._send_aileron()
        self._write(link.CMD_ELEVATOR, self.energy.elevator)
        self._write(link.CMD_RUDDER, self.pilot.rudder)

    def _send_slow(self):
        """Throttle, gear, flaps and brakes."""
        for engine in link.CMD_THROTTLE:  # Together, or uneven thrust turns the aircraft.
            self._write(engine, self.energy.throttle)

        pilot = self.pilot
        for number, value in ((link.CMD_GEAR, pilot.gear), (link.CMD_FLAPS, pilot.flaps), (link.CMD_BRAKES, pilot.brakes)):
            if value is not None:
                self._write(number, value)

    def _send_aileron(self):
        aileron = 0
        if self.pilot.on:
            c, t = self.config, self.telemetry
            reach = control_reach(t.airspeed_kt, c.CONTROL_SPEED_KT)
            aileron = self.pilot.roll_trim + reach * c.AILERON_PER_BANK_ERROR * (self.pilot.bank - t.roll)
            aileron = limit(aileron, min(1, c.MAX_AILERON * reach))
        self._write(link.CMD_AILERON, aileron)
