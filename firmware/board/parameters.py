"""The settings that the app can read and change in flight. No hardware here."""

# Name in config.py: (lowest, highest). The board refuses anything outside, whatever sends it.
LIMITS = (
    ('TARGET_SPEED_KT', 30, 1000),
    ('TARGET_ALTITUDE_M', 0, 20000),
    ('MIN_AIRSPEED_KT', 0, 500),
    ('KP', 0, 1),
    ('KI', 0, 1),
    ('KD', 0, 1),
    ('MIN_THROTTLE', 0, 1),
    ('ERROR_GAIN', 0.01, 1),
    ('MAX_CLIMB', 1, 50),
    ('MAX_ACCELERATION', 0.1, 10),
    ('TRADE_SECONDS', 1, 60),
    ('ELEVATOR_PER_PATH_ERROR', 0, 0.2),
    ('ELEVATOR_TRIM_RATE', 0, 0.05),
    ('FASTEST_PITCH', 1, 60),
    ('ELEVATOR_PER_PITCH_RATE', 0, 0.1),
    ('MAX_ELEVATOR', 0.05, 1),
    ('ARRIVAL_M', 10, 20000),
    ('ROLL_SECONDS', 0, 30),
    ('L1_PERIOD', 5, 300),
    ('L1_DAMPING', 0.3, 2),
    ('MAX_BANK', 5, 60),
    ('AILERON_PER_BANK_ERROR', 0, 0.1),
    ('MAX_AILERON', 0.05, 1),
    ('CONTROL_SPEED_KT', 0, 1000),
    ('ROTATE_SPEED_KT', 20, 300),
    ('TAKEOFF_PITCH', 1, 25),
    ('TAKEOFF_FLAPS', 0, 1),
    ('LIFT_OFF_M', 0, 3000),
    ('APPROACH_SPEED_KT', 20, 300),
    ('APPROACH_HEIGHT_M', 20, 3000),
    ('APPROACH_LEVEL_M', 0, 30000),
    ('GLIDE_SLOPE', 1, 10),
    ('AIM_M', 0, 1000),
    ('APPROACH_DECELERATION', 0.1, 5),
    ('GEAR_SPEED_KT', 20, 500),
    ('FINAL_L1_PERIOD', 5, 100),
    ('FLARE_SECONDS', 1, 10),
    ('STEERING', 0, 0.5),
    ('BRAKING', 0, 1),
    ('BRAKE_SPEED_KT', 5, 300),
)
# These may be None: hold the speed or height at the moment of engaging.
OPTIONAL = ('TARGET_SPEED_KT', 'TARGET_ALTITUDE_M')


def limits(name):
    for known, lowest, highest in LIMITS:
        if known == name:
            return lowest, highest

    return None


def allowed(name, value):
    if value is None:
        return name in OPTIONAL

    found = limits(name)
    return found is not None and found[0] <= value <= found[1]
