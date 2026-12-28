"""Ties the link, the sensors, the autopilot and the dashboard together. Hardware is passed in."""

import time

import dashboard
import link
import sensors
from control import control_reach, limit
from parameters import LIMITS, allowed
from pilot import Pilot
from runway import Runway


class Controls:
    """All controls of the aircraft. Throttle, gear, flaps and brakes are from 0 to 1, the others from -1 to 1.

    None for one that the pilot has not touched. A positive elevator puts the nose down, the others turn to the right.
    """

    throttle = aileron = elevator = rudder = 0.0
    gear = flaps = brakes = None


class SimulatedServos:
    """Sends the controls to the app, which moves the aircraft in the simulator."""

    def __init__(self, port, motion):
        self._port = port
        self._motion = motion
        self._number = 0

    def write(self, controls):
        self._number += 1
        self._port.write(link.controls_message(self._number, getattr(self._motion, 'number', 0), controls))


class App:
    ON_GROUND = 4  # How much stronger the ailerons work

    def __init__(self, port, display, button, config, sources=None, servos=None, ticks_ms=time.ticks_ms):
        """The app simulates every sensor that has no source here, and the servos when there are none."""
        self.port = port
        self.display = display
        self.button = button
        self.config = config
        self.ticks_ms = ticks_ms
        self.defaults = {name: getattr(config, name) for name, _, _ in LIMITS}
        self.reader = link.LineReader()
        self.sources = sources or {}
        self.simulated = [name for name in sensors.NAMES if name not in self.sources]
        self.boxes = {name: sensors.Mailbox(0.02 if name == sensors.IMU else 0) for name in self.simulated}
        self.sources.update(self.boxes)
        self.sensors = sensors.Sensors(config, self.sources)
        self.telemetry = self.sensors.state
        self.servos = servos or SimulatedServos(port, self.sources[sensors.IMU])
        self.controls = Controls()
        self.pilot = Pilot(config)
        self.energy = self.pilot.energy
        self.route = self.pilot.route
        self.runways = {link.DEPARTURE: config.DEPARTURE, link.ARRIVAL: config.ARRIVAL}
        self._replies = []  # Requests to answer, one in each step so that the control loop goes on
        self._new_route = []
        self._new_runways = {}
        self.screen = 0
        self.link_ok = False

        now = ticks_ms()
        self._flown = 0.0  # Seconds since the controls were moved
        self._last_state_at = now
        self._last_estimate_at = now
        self._last_draw_at = now
        self._pressed_at = None
        self._long_press_done = False

    def step(self):
        now = self.ticks_ms()
        self._receive(now)
        self._flown += self.sensors.poll(now)
        self.link_ok = self.sensors.recent(sensors.GPS, now) or self.sensors.recent(sensors.EXACT, now)

        if self.pilot.on and not self._can_hold(now):
            self._release()

        self._check_button(now)

        # In time with the motion sensor, so that the controls follow new data at once. The time in the simulator can
        # stand still, and then nothing changes here either.
        if self._flown * 1000 >= self.config.CONTROL_INTERVAL_MS - 1:
            dt, self._flown = self._flown, 0.0
            self.sensors.update_state(now)
            if self.pilot.on:
                self.pilot.update(self.telemetry, dt)
                self._move_controls()  # Also after a landing, for the last time

        self._report(now)

        if time.ticks_diff(now, self._last_draw_at) >= self.config.OLED_REFRESH_MS:
            self._last_draw_at = now
            dashboard.draw(self.display, self)

    def _receive(self, now):
        data = self.port.read(512)

        if not data:
            return

        for line in self.reader.feed(data):
            if line[:1] == b'#':
                self._handle_message(line, now)
            elif line[:2] == b'$G':
                if sensors.GPS in self.boxes:
                    self.boxes[sensors.GPS].put(None, line)
            elif line[:1] == b'$':
                request = link.parse_request(line)
                if request:
                    self._handle_request(*request)

    def _handle_message(self, line, now):
        message = link.unpack(line)

        if message is None:
            return

        kind, number, data = message
        if kind == link.PAUSED:
            self.sensors.wait(now)
        elif kind == link.EXACT:
            if self.config.CONTROLS == 'app':  # Never on a real aircraft
                self.sensors.exact(data, now)
        elif kind < len(sensors.NAMES) and sensors.NAMES[kind] in self.boxes:
            self.boxes[sensors.NAMES[kind]].put(number, data)

    def _handle_request(self, kind, *args):
        """Answers the app, or changes a setting or the route for it."""
        if kind == 'get':
            self._replies = [('version', None)] + [('parameter', name) for name, _, _ in LIMITS]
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
            elif kind == 'version':
                self.port.write(link.version_line(self.simulated))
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
        elif time.ticks_diff(now, self._last_state_at) >= self.config.STATE_INTERVAL_MS:
            self._last_state_at = now
            self.port.write(link.state_line(self))
        elif time.ticks_diff(now, self._last_estimate_at) >= self.config.ESTIMATE_INTERVAL_MS:
            self._last_estimate_at = now
            self.port.write(link.estimate_line(self.sensors, now))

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
        """True while position, speed and attitude are known."""
        return self.sensors.ready(now)

    def _release(self):
        """Hands the aircraft over. The controls keep their last position, so this sets the final ones."""
        self.pilot.release()
        self._move_controls()

    def _switch_hold(self, now):
        if self.pilot.on:
            self._release()
        elif self._can_hold(now):
            self.sensors.update_state(now)
            self.pilot.engage(self.telemetry)
        else:
            self.pilot.message = 'Wait for attitude, position and speed'

    def _move_controls(self):
        pilot, energy, controls = self.pilot, self.energy, self.controls
        controls.throttle, controls.elevator, controls.rudder = energy.throttle, energy.elevator, pilot.rudder
        controls.gear, controls.flaps, controls.brakes = pilot.gear, pilot.flaps, pilot.brakes
        controls.aileron = self._aileron() if pilot.on else 0
        self.servos.write(controls)

    def _aileron(self):
        c, t = self.config, self.telemetry
        reach = control_reach(self.pilot.airspeed, c.CONTROL_SPEED_KT)
        if self.pilot.on_ground:
            reach *= self.ON_GROUND  # A crosswind must not lift a wing.
        aileron = self.pilot.roll_trim + reach * c.AILERON_PER_BANK_ERROR * (self.pilot.bank - t.roll)
        return limit(aileron, min(1, c.MAX_AILERON * reach))
