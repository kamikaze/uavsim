"""A foam F-35 with an electric ducted fan: wingspan 82 cm, 2.6 kg, like the Freewing F-35 V3.

The values were found with the model in flightgear/f35-foam, which is an estimate. Start a real one with lower gains.
"""

AIRCRAFT = 'f35-foam'

# The pitot sensor measures up to this pressure: 1 psi is enough for 210 kt, 5 psi for 450 kt. The app simulates the
# sensor with this range too.
AIRSPEED_RANGE_PSI = 1
# A larger difference than this between airspeed and speed over the ground means a blocked pitot tube, not wind.
MOST_WIND_KT = 30

# Speed and height hold work together (total energy control): the throttle corrects both errors, and the
# elevator holds the height, or gives some of it up for speed when the throttle is at a limit.
# Set a target to None to hold the speed, or the height in metres above sea level, at the moment of engaging.
# A height in the route comes before TARGET_ALTITUDE_M.
TARGET_SPEED_KT = 60
TARGET_ALTITUDE_M = None
# Throttle per knot of energy error, per knot and second, and per knot per second.
# With the height right, the energy error is the speed error.
KP = 0.05
KI = 0.005
KD = 0.02
MIN_THROTTLE = 0.1
# Below this airspeed the board gives up height for speed, with full throttle, until the aircraft is a tenth
# faster. Set it above the stall speed of your aircraft. 0 switches this protection off.
MIN_AIRSPEED_KT = 30
# The app does not send the throttle position, so the throttle starts from this value.
INITIAL_THROTTLE = 0.6
# How fast errors of speed and height are corrected, per second.
ERROR_GAIN = 0.3
# The fastest climb or descent in m/s, and the fastest change of speed in m/s per second.
MAX_CLIMB = 4
MAX_ACCELERATION = 1.5
# When the throttle can't keep the speed in a climb or descent, the elevator starts to help within this many
# seconds, by climbing or descending more slowly.
TRADE_SECONDS = 2
# Elevator per degree of flight path error, how fast the steady elevator follows that error per second,
# and the largest elevator. Lower the first two if the nose keeps going up and down.
ELEVATOR_PER_PATH_ERROR = 0.015
ELEVATOR_TRIM_RATE = 0.01
# The fastest turn of the nose up or down in a take-off and a flare, in degrees per second.
FASTEST_PITCH = 15
# Elevator per degree per second that the nose moves up or down too fast. It calms the nose.
ELEVATOR_PER_PITCH_RATE = 0.003
MAX_ELEVATOR = 0.7

# How far the elevator and the ailerons move is set up for this airspeed. The board moves them further when the
# aircraft flies slower. 0 switches this off.
CONTROL_SPEED_KT = 60

# Flight plan. The runways are (name, latitude, longitude, elevation in metres, and the latitude, longitude and
# elevation of the other end). The first point is where the take-off starts, or where the runway for the landing
# starts. None for DEPARTURE switches on only in the air. None for ARRIVAL stays around the last waypoint.
DEPARTURE = ('EVLA 07', 56.514486, 21.081756, 5, 56.520561, 21.112364, 5)  # Liepaja
ARRIVAL = DEPARTURE
# Fly to these points in order. Without an ARRIVAL at least one is needed.
# Latitude and longitude in decimal degrees, south and west are negative. The third value is the height
# to fly on the way there, in metres above sea level, or None to keep the height.
# A circuit of about 5 km beside the runway, because the battery of such a jet lasts for 4 to 5 minutes.
WAYPOINTS = (
    (56.51753, 21.09709, 80),
    (56.52024, 21.09533, None),
    (56.51567, 21.07232, None),
)
# A waypoint counts as reached at this distance in metres, or earlier when the next leg needs a turn.
ARRIVAL_M = 30
# Turns start this many seconds earlier, the time the aircraft needs to reach its bank.
ROLL_SECONDS = 1

# Following the line between waypoints (L1 guidance). A shorter period corrects faster, but the aircraft
# weaves when it is too short for the delay of the flight data. Raise the damping if it overshoots the line.
L1_PERIOD = 14
L1_DAMPING = 0.9
MAX_BANK = 35
# Aileron per degree of bank error, and the largest aileron. Lower the first if the aircraft rocks.
AILERON_PER_BANK_ERROR = 0.006
MAX_AILERON = 0.4
AILERON_ON_GROUND = 4  # Times as much, on the runway and during the take-off

# Take-off. All speeds are airspeeds in knots.
ROTATE_SPEED_KT = 34  # The speed to raise the nose
TAKEOFF_PITCH = 8  # Degrees
TAKEOFF_FLAPS = 0
# The elevator during the take-off run, negative for nose up. It takes the weight off the nose wheel, so that the nose
# comes up in time.
TAKEOFF_ELEVATOR = -0.4
# The runway needed after the nose starts to come up. The take-off stops early when the runway is too short.
LIFT_OFF_M = 40
SLOW_KT = 10  # Slower than this the aircraft stands or rolls on the ground.
COURSE_KT = 10  # Below this speed the course from GPS is not exact enough to steer by.
LIFTED_M = 0.1  # Above this height the wheels are in the air, and the rudder stops steering.
OFF_GROUND_M = 3  # Above this height the take-off is over and the climb starts.
SAFE_TURN_M = 30  # Above the runway. No turns below this height after a take-off.

# Landing
APPROACH_SPEED_KT = 38
# The approach starts at this height above the runway, straight and level for so many metres, then down the glide
# path of so many degrees to a point so many metres behind the start of the runway.
APPROACH_HEIGHT_M = 50
APPROACH_LEVEL_M = 150
GLIDE_SLOPE = 4
AIM_M = 40
# How fast the aircraft slows down on the way to the approach, in m/s per second.
APPROACH_DECELERATION = 1
GEAR_SPEED_KT = 60  # Gear and flaps come out below this airspeed.
# Like L1_PERIOD, for the line of the runway.
FINAL_L1_PERIOD = 10
# Below this height above the runway the approach has to stay close to the glide path and the centre line, and the
# airspeed within so many knots of APPROACH_SPEED_KT. Otherwise the aircraft climbs away and tries again.
STABLE_M = 25
STABLE_KT = 10
# The flare starts when the wheels are this many seconds from the ground. A smaller value lands harder.
FLARE_SECONDS = 2.5
FLARE_GAIN = 4  # How fast the nose comes up, in degrees per second for each degree of flight path error
TOUCHDOWN_SINK = 0.3  # m/s
# A cheap laser sees the ground only from a few metres. Until then the height is a guess, so the aircraft sinks at this
# rate in m/s and keeps its speed, and it lands well enough if the laser never sees anything.
BLIND_SINK = 0.8
# In a crosswind the aircraft points beside the runway. Below this height the rudder turns the nose to the runway, so
# much per degree, because the wind starts to push the aircraft aside from then on.
STRAIGHTEN_M = 0.4
STRAIGHTEN = 0.03
FLARE_BANK = 5  # The largest bank in the flare
THROTTLE_BACK = 0.1  # Per second, in the flare
# Steering on the ground: the seconds to come back to the centre line, the rate of turn for each degree that the nose is
# off, and the fastest turn in degrees per second.
BACK_SECONDS = 2
STEER_GAIN = 1.5
FASTEST_TURN = 15
STEERING_TRIM = 5  # How fast a steady rudder builds up against a crosswind, per second
# Rudder per degree per second of missing turn, on the ground, where it also turns the nose wheel. Lower it if the
# aircraft weaves on the runway.
STEERING = 0.005
BRAKING = 0  # From 0 to 1
BRAKE_SPEED_KT = 20  # The brakes start below this speed.
# The height above the ground in the flight data when the aircraft stands on its wheels. Measured before a take-off.
WHEEL_HEIGHT_M = 0.17
