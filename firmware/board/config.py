"""Board settings. Change these to match the wiring and the aircraft."""

# OLED: SSD1322, 256x64, on SPI bus 2 (SCK=Y6, MOSI=Y8).
OLED_SPI_BUS = 2
OLED_DC_PIN = 'Y2'
OLED_RESET_PIN = 'Y1'
OLED_CS_PIN = 'Y5'
OLED_REFRESH_MS = 100

# LSM303 compass on I2C bus 2 (SCL=Y9, SDA=Y10). The board also works without it.
IMU_I2C_BUS = 2

# Drop sentences that have a wrong or no NMEA checksum.
VERIFY_CHECKSUM = True

# Speed and height hold work together (total energy control): the throttle corrects both errors, and the
# elevator holds the height, or gives some of it up for speed when the throttle is at a limit.
# Set a target to None to hold the speed, or the height in metres above sea level, at the moment of engaging.
# A height in the route comes before TARGET_ALTITUDE_M.
TARGET_SPEED_KT = 500
TARGET_ALTITUDE_M = None
# Throttle per knot of energy error, per knot and second, and per knot per second.
# With the height right, the energy error is the speed error.
KP = 0.05
KI = 0.002
KD = 0.02
MIN_THROTTLE = 0.2
# Below this airspeed the board gives up height for speed, with full throttle, until the aircraft is a tenth
# faster. Set it above the stall speed of your aircraft. 0 switches this protection off.
MIN_AIRSPEED_KT = 180
# The app does not send the throttle position, so the throttle starts from this value.
INITIAL_THROTTLE = 0.6
# How fast errors of speed and height are corrected, per second.
ERROR_GAIN = 0.1
# The fastest climb or descent in m/s, and the fastest change of speed in m/s per second.
MAX_CLIMB = 10
MAX_ACCELERATION = 1.0
# When the throttle can't keep the speed in a climb or descent, the elevator starts to help within this many
# seconds, by climbing or descending more slowly.
TRADE_SECONDS = 5
# Elevator per degree of flight path error, how fast the steady elevator follows that error per second,
# and the largest elevator. Lower the first two if the nose keeps going up and down.
ELEVATOR_PER_PATH_ERROR = 0.02
ELEVATOR_TRIM_RATE = 0.002
MAX_ELEVATOR = 0.3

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
# Turns start this many seconds earlier, the time the aircraft needs to reach its bank.
ROLL_SECONDS = 5

# Following the line between waypoints (L1 guidance). A shorter period corrects faster, but the aircraft
# weaves when it is too short for the delay of the flight data. Raise the damping if it overshoots the line.
L1_PERIOD = 100
L1_DAMPING = 0.9
MAX_BANK = 25
# Aileron per degree of bank error, and the largest aileron. Lower the first if the aircraft rocks.
AILERON_PER_BANK_ERROR = 0.003
MAX_AILERON = 0.3

THROTTLE_INTERVAL_MS = 200
AILERON_INTERVAL_MS = 100
ELEVATOR_INTERVAL_MS = 100
# How often the app hears what the board is doing.
STATE_INTERVAL_MS = 500
# Release the holds when position, speed or attitude has not arrived for this long.
TELEMETRY_TIMEOUT_MS = 2000

# Holding the USR button this long switches the holds. A shorter press changes the screen.
LONG_PRESS_MS = 1000
