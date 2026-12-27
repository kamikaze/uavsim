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

# Direction hold: steer to this point. Decimal degrees, south and west are negative.
TARGET_LAT, TARGET_LON = 56.92361, 23.97111  # Riga airport (EVRA)
# Degrees of bank per degree of heading error, and the steepest bank.
BANK_PER_HEADING_ERROR = 1.0
MAX_BANK = 25
# Aileron per degree of bank error, and the largest aileron. Lower the first if the aircraft rocks.
AILERON_PER_BANK_ERROR = 0.003
MAX_AILERON = 0.3

# Each command takes FlightGear about 60 ms, and telemetry shares that connection.
THROTTLE_INTERVAL_MS = 600
AILERON_INTERVAL_MS = 200
# Release both holds when position, speed or attitude has not arrived for this long.
TELEMETRY_TIMEOUT_MS = 2000

# Holding the USR button this long switches both holds. A shorter press changes the screen.
LONG_PRESS_MS = 1000
