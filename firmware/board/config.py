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
# Elevator per degree per second that the nose moves up or down too fast. It calms the nose.
ELEVATOR_PER_PITCH_RATE = 0.02
MAX_ELEVATOR = 0.3

# How far the elevator and the ailerons move is set up for this airspeed. The board moves them further when the
# aircraft flies slower. 0 switches this off.
CONTROL_SPEED_KT = 400

# Flight plan. The runways are (name, latitude, longitude, elevation in metres, and the latitude, longitude and
# elevation of the other end). The first point is where the take-off starts, or where the runway for the landing
# starts. None for DEPARTURE switches on only in the air. None for ARRIVAL stays around the last waypoint.
DEPARTURE = ('EVLA 07', 56.514486, 21.081756, 5, 56.520561, 21.112364, 5)  # Liepaja
ARRIVAL = ('EVRA 18', 56.935069, 23.973075, 10, 56.912256, 23.969311, 10)  # Riga
# Fly to these points in order. Without an ARRIVAL at least one is needed.
# Latitude and longitude in decimal degrees, south and west are negative. The third value is the height
# to fly on the way there, in metres above sea level, or None to keep the height.
WAYPOINTS = (
    (57.35778, 21.54417, 3000),  # Ventspils airport (EVVA)
    (57.35000, 23.10000, None),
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

# Take-off. All speeds are airspeeds in knots. These values fit the T-38 test jet, so change them for your aircraft.
ROTATE_SPEED_KT = 145  # The speed to raise the nose
TAKEOFF_PITCH = 8  # Degrees
TAKEOFF_FLAPS = 0.5
# The runway needed after the nose starts to come up. The take-off stops early when the runway is too short.
LIFT_OFF_M = 400

# Landing
APPROACH_SPEED_KT = 160
# The approach starts at this height above the runway, straight and level for so many metres, then down the glide
# path of so many degrees to a point so many metres behind the start of the runway.
APPROACH_HEIGHT_M = 600
APPROACH_LEVEL_M = 6000
GLIDE_SLOPE = 3
AIM_M = 250
# How fast the aircraft slows down on the way to the approach, in m/s per second.
APPROACH_DECELERATION = 0.6
GEAR_SPEED_KT = 220  # Gear and flaps come out below this airspeed.
# Like L1_PERIOD, for the line of the runway.
FINAL_L1_PERIOD = 30
# The flare starts when the wheels are this many seconds from the ground. A smaller value lands harder.
FLARE_SECONDS = 4
# Rudder per degree per second of missing turn, on the ground, where it also turns the nose wheel. Lower it if the
# aircraft weaves on the runway.
STEERING = 0.05
BRAKING = 0.7  # From 0 to 1
BRAKE_SPEED_KT = 140  # The brakes start below this speed.
# The height above the ground in the flight data when the aircraft stands on its wheels. Measured before a take-off.
WHEEL_HEIGHT_M = 1

THROTTLE_INTERVAL_MS = 200
AILERON_INTERVAL_MS = 100
ELEVATOR_INTERVAL_MS = 100
RUDDER_INTERVAL_MS = 100
# How often the app hears what the board is doing.
STATE_INTERVAL_MS = 500
# Release the holds when position, speed or attitude has not arrived for this long.
TELEMETRY_TIMEOUT_MS = 2000

# Holding the USR button this long switches the holds. A shorter press changes the screen.
LONG_PRESS_MS = 1000
