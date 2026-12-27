"""Ties the link, speed hold and dashboard together. Hardware is passed in."""

import time

import dashboard
import link
from control import SpeedHold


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
        self.north = None
        self.screen = 0
        self.link_ok = False

        now = ticks_ms()
        self._last_speed_at = now
        self._last_command_at = now
        self._last_draw_at = now
        self._next_engine = 0
        self._pressed_at = None
        self._long_press_done = False

    def step(self):
        now = self.ticks_ms()
        self._receive(now)

        if self.link_ok and time.ticks_diff(now, self._last_speed_at) > self.config.TELEMETRY_TIMEOUT_MS:
            self.link_ok = False
            self.hold.release()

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
            elif result == '$GPRMC':
                dt = time.ticks_diff(now, self._last_speed_at) / 1000
                self._last_speed_at = now
                self.link_ok = True
                self.hold.update(self.telemetry.speed_kt, dt)

    def _check_button(self, now):
        """A short press shows the next screen. A long press switches speed hold."""
        if self.button():
            if self._pressed_at is None:
                self._pressed_at = now
                self._long_press_done = False
            elif not self._long_press_done and time.ticks_diff(now, self._pressed_at) >= self.config.LONG_PRESS_MS:
                self._long_press_done = True
                self._switch_hold()
        elif self._pressed_at is not None:
            if not self._long_press_done:
                self.screen = (self.screen + 1) % len(dashboard.SCREENS)
            self._pressed_at = None

    def _switch_hold(self):
        if self.hold.engaged:
            self.hold.release()
        elif self.link_ok:
            self.hold.engage(self.telemetry.speed_kt, self.config.TARGET_SPEED_KT)

    def _send(self, now):
        if not self.hold.engaged:
            return

        if time.ticks_diff(now, self._last_command_at) < self.config.COMMAND_INTERVAL_MS:
            return

        self._last_command_at = now
        self.port.write(link.throttle_command(self._next_engine, self.hold.throttle))
        self._next_engine = 1 - self._next_engine
