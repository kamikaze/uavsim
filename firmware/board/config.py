"""Board settings. Change these to match the wiring. The ones of the aircraft are in a file of its own."""

# The aircraft: speeds, gains and the flight plan. Start the same one in FlightGear.
from f35_foam import *  # A foam F-35 with a wingspan of 82 cm
# from t38 import *  # The T-38, a full-size jet

# OLED: SSD1322, 256x64, on SPI bus 2 (SCK=Y6, MOSI=Y8).
OLED_SPI_BUS = 2
OLED_DC_PIN = 'Y2'
OLED_RESET_PIN = 'Y1'
OLED_CS_PIN = 'Y5'
OLED_REFRESH_MS = 100

# Where the data of each sensor comes from: 'app' for one that the desktop app simulates, or 'board' for a real one
# that is wired to the board. Nothing else changes with it.
SENSORS = {
    'imu': 'app',  # Gyroscope and accelerometer ICM-42688-P, on SPI bus 1 (SCK=X6, MISO=X7, MOSI=X8)
    'compass': 'app',  # LSM303DLHC, on the I2C bus
    'baro': 'app',  # Barometer BMP280, on the I2C bus
    'airspeed': 'app',  # Pitot tube with an MS4525DO, on the I2C bus
    'height': 'app',  # Laser Benewake TF-Luna, pointing down, on the I2C bus
    'gps': 'app',  # A receiver that sends NMEA sentences, on a serial port
}
# Where the controls go: 'app' moves the aircraft in the simulator, 'servos' the real one.
CONTROLS = 'app'

# Wiring and calibration of the real sensors. The simulated ones need none of it.
I2C_BUS = 2  # SCL=Y9, SDA=Y10
IMU_SPI_BUS = 1
IMU_CS_PIN = 'X5'
GPS_UART = 4  # TX=X1, RX=X2
GPS_BAUD = 115200  # The board sets the receiver, an ATGM336H, to this speed.
# How the real chips are mounted: the axes of the chip that point forward, right and down, from 1 to 3, with a minus
# for the opposite direction. (1, -2, -3) is a chip with x forward and z up, as the app simulates it.
IMU_AXES = (1, -2, -3)
COMPASS_AXES = (1, -2, -3)
# What the compass shows because of iron and magnets in the aircraft, in gauss, for x, y and z of the chip.
COMPASS_OFFSET = (0, 0, 0)
# How old a position from the GPS receiver is when it arrives.
GPS_DELAY_MS = 120
# What it shows without wind, in Pa. The board measures it too, whenever the aircraft stands still.
AIRSPEED_ZERO_PA = 0
# The laser sees nothing further away. Over a dark runway it is much less.
HEIGHT_RANGE_M = 8

# Real controls. For each: pin, timer, channel, pulse length in microseconds in the middle (throttle, gear, flaps and
# brakes: at 0) and its change up to 1, negative for the other direction. None for a missing control.
SERVOS = {
    'throttle': ('X3', 9, 1, 1000, 1000),
    'aileron': ('X4', 9, 2, 1500, 400),
    'elevator': ('X9', 4, 1, 1500, 400),
    'rudder': ('X10', 4, 2, 1500, 400),
    'gear': None,
    'flaps': None,
    'brakes': None,
}

# How often the autopilot moves the controls.
CONTROL_INTERVAL_MS = 40
# How often the app hears what the board is doing.
STATE_INTERVAL_MS = 500
ESTIMATE_INTERVAL_MS = 250
# A sensor that is silent for this long has failed. Without GPS or motion sensor the autopilot switches off.
TELEMETRY_TIMEOUT_MS = 2000

# Holding the USR button this long switches the holds. A shorter press changes the screen.
LONG_PRESS_MS = 1000
