"""Board settings. Change these to match the wiring and the aircraft."""

# OLED: SSD1322, 256x64, on SPI bus 2 (SCK=Y6, MOSI=Y8).
OLED_SPI_BUS = 2
OLED_DC_PIN = 'Y2'
OLED_RESET_PIN = 'Y1'
OLED_CS_PIN = 'Y5'
OLED_REFRESH_MS = 100

# LSM303 compass on I2C bus 2 (SCL=Y9, SDA=Y10). The board also works without it.
IMU_I2C_BUS = 2

# Drop position and speed sentences that have a wrong NMEA checksum.
VERIFY_CHECKSUM = True

# Speed hold. Gains are throttle fraction per knot, and the map's PID panel replaces them.
# Set the target to None to hold the speed at the moment of engaging.
TARGET_SPEED_KT = 500
KP = 0.4
KI = 0.2
KD = 0.1
MIN_THROTTLE = 0.2
# The bridge does not report the throttle position, so speed hold starts from this value.
INITIAL_THROTTLE = 0.6

# Route: fly to these points in order, then stay around the last one. At least one is needed.
# Latitude and longitude in decimal degrees, south and west are negative. The third value is the height
# to fly on the way there, in metres above sea level, or None to keep the height.
WAYPOINTS = (
    (56.51750, 21.09694, None),  # Liepaja airport (EVLA)
    (57.35778, 21.54417, None),  # Ventspils airport (EVVA)
    (56.92361, 23.97111, None),  # Riga airport (EVRA)
)
# A waypoint counts as reached at this distance in metres, or earlier when the next leg needs a turn.
ARRIVAL_M = 1000

# Direction hold.
# Degrees of bank per degree of heading error, and the steepest bank.
BANK_PER_HEADING_ERROR = 1.0
MAX_BANK = 25
# Aileron per degree of bank error, and the largest aileron. Lower the first if the aircraft rocks.
AILERON_PER_BANK_ERROR = 0.003
MAX_AILERON = 0.3

# Height hold, until the route gives a height. Set the target, in metres above sea level, to None to hold
# the height at the moment of engaging.
TARGET_ALTITUDE_M = None
# Climb rate in m/s per metre of height error, and the fastest climb or descent.
CLIMB_PER_HEIGHT_ERROR = 0.1
MAX_CLIMB = 10
# Elevator per degree of flight path error, how fast the steady elevator follows that error per second,
# and the largest elevator. Lower the first two if the nose keeps going up and down.
ELEVATOR_PER_PATH_ERROR = 0.02
ELEVATOR_TRIM_RATE = 0.002
MAX_ELEVATOR = 0.3

# Each command takes FlightGear about 60 ms, and telemetry shares that connection.
THROTTLE_INTERVAL_MS = 600
AILERON_INTERVAL_MS = 200
ELEVATOR_INTERVAL_MS = 200
# Release the holds when position, speed or attitude has not arrived for this long.
TELEMETRY_TIMEOUT_MS = 2000

# Holding the USR button this long switches the holds. A shorter press changes the screen.
LONG_PRESS_MS = 1000
