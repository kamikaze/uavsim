"""Ties the link, the route, the holds and the dashboard together. Hardware is passed in."""

import time

import dashboard
import link
from control import DirectionHold, HeightHold, SpeedHold, decimal_degrees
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
        self.hold = SpeedHold(config.KP, config.KI, config.KD, config.INITIAL_THROTTLE, config.MIN_THROTTLE)
        self.hold.target_kt = config.TARGET_SPEED_KT
        self.route = Route(config.WAYPOINTS, config.MAX_BANK, config.ARRIVAL_M)
        lat, lon, _ = self.route.waypoint()
        self.direction = DirectionHold(
            lat,
            lon,
            config.BANK_PER_HEADING_ERROR,
            config.MAX_BANK,
            config.AILERON_PER_BANK_ERROR,
            config.MAX_AILERON,
        )
        self.height = HeightHold(
            config.CLIMB_PER_HEIGHT_ERROR,
            config.MAX_CLIMB,
            config.ELEVATOR_PER_PATH_ERROR,
            config.ELEVATOR_TRIM_RATE,
            config.MAX_ELEVATOR,
        )
        self.north = None
        self.screen = 0
        self.link_ok = False

        now = ticks_ms()
        self._last_speed_at = now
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

        if self.hold.engaged and not self._can_hold(now):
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
                self.hold.set_gains(*result)
            elif result:
                if result == '$GPGGA' and self.hold.engaged:
                    self._follow_route()
                    dt = time.ticks_diff(now, self._received_at[result]) / 1000
                    self.height.update(self.telemetry.altitude_m, self.telemetry.speed_kt, dt)
                self._received_at[result] = now

            if result == '$GPRMC':
                dt = time.ticks_diff(now, self._last_speed_at) / 1000
                self._last_speed_at = now
                self.link_ok = True
                self.hold.update(self.telemetry.speed_kt, dt)

    def _follow_route(self):
        t = self.telemetry

        if self.route.update(decimal_degrees(t.lat), decimal_degrees(t.lon), t.heading, t.speed_kt):
            self.direction.lat, self.direction.lon, height = self.route.waypoint()
            if height is not None:
                self.height.target_m = height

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
        self.hold.release()
        self.height.release()
        # The simulator keeps the last values, so centre the ailerons and leave the elevator steady.
        self.port.write(link.aileron_command(0))
        self.port.write(link.elevator_command(self.height.elevator))

    def _switch_hold(self, now):
        if self.hold.engaged:
            self._release()
        elif self._can_hold(now):
            self.hold.engage(self.telemetry.speed_kt, self.config.TARGET_SPEED_KT)
            height = self.route.height()
            self.height.engage(self.telemetry.altitude_m, self.config.TARGET_ALTITUDE_M if height is None else height)

    def _send(self, now):
        if not self.hold.engaged:
            return

        if time.ticks_diff(now, self._last_throttle_at) >= self.config.THROTTLE_INTERVAL_MS:
            self._last_throttle_at = now
            for engine in range(len(link.CMD_THROTTLE)):  # Together, or uneven thrust turns the aircraft.
                self.port.write(link.throttle_command(engine, self.hold.throttle))

        if time.ticks_diff(now, self._last_aileron_at) >= self.config.AILERON_INTERVAL_MS:
            self._last_aileron_at = now
            t = self.telemetry
            self.port.write(link.aileron_command(self.direction.aileron(t.lat, t.lon, t.heading, t.roll)))

        if time.ticks_diff(now, self._last_elevator_at) >= self.config.ELEVATOR_INTERVAL_MS:
            self._last_elevator_at = now
            self.port.write(link.elevator_command(self.height.elevator))
