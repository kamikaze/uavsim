"""Speed hold: a PID loop from ground speed to throttle."""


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
