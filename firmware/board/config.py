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

# The bridge reads at most one line every 500 ms, so send slower than that.
COMMAND_INTERVAL_MS = 600
# Release speed hold when no speed has arrived for this long.
TELEMETRY_TIMEOUT_MS = 2000

# Holding the USR button this long switches speed hold. A shorter press changes the screen.
LONG_PRESS_MS = 1000
