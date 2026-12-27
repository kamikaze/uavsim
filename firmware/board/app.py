"""Ties the link, the route, the holds and the dashboard together. Hardware is passed in."""

import time

import dashboard
import link
from control import EnergyHold, decimal_degrees, limit
from guidance import LineGuidance, ground_track
from route import Route


class App:
    def __init__(self, port, display, button, imu, config, ticks_ms=time.ticks_ms):
        self.port = port
        self.display = display
        self.button = button
        self.imu = imu
        self.config = config
        self.ticks_ms = ticks_ms
        self.reader = link.LineReader()
        self.telemetry = link.Telemetry()
        self.energy = EnergyHold(config)
        self.route = Route(config.WAYPOINTS, config.MAX_BANK, config.ARRIVAL_M, config.ROLL_SECONDS)
        self.guidance = LineGuidance(config.L1_PERIOD, config.L1_DAMPING, config.MAX_BANK)
        self.track = None  # Direction of movement, in degrees
        self.bank = 0.0  # The bank to fly
        self._track_from = None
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
                self.energy.set_gains(*result)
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
        self._update_track()

        if not self.energy.engaged:
            return

        lat, lon = decimal_degrees(t.lat), decimal_degrees(t.lon)

        if self.route.update(lat, lon, self.track, t.speed_kt):
            height = self.route.waypoint()[2]
            if height is not None:
                self.energy.target_m = height

        self.bank = self.guidance.bank(lat, lon, self.track, t.speed_kt, self.route.start, self.route.waypoint())
        self.energy.update(t.speed_kt, t.altitude_m, dt)

    def _update_track(self):
        """Works out the direction of movement from the last two positions, or uses the heading at first."""
        t = self.telemetry
        track = None if self._track_from is None else ground_track(self._track_from, t.lat, t.lon)

        if track is not None or self._track_from is None:
            self._track_from = (t.lat, t.lon)
            self.track = t.heading if track is None else track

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
        return all(
            name in self._received_at
            and time.ticks_diff(now, self._received_at[name]) <= self.config.TELEMETRY_TIMEOUT_MS
            for name in ('$GPGGA', '$GPRMC', '$EXINJ')
        )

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
