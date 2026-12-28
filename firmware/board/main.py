"""Entry point on the PyBoard. The USB serial port carries data, so do not print here."""

import time

import pyb
from machine import I2C, SPI, Pin

import config
import pilot  # noqa: F401  The largest file. The board compiles it here, while most of its memory is still free.
from app import App
from lsm303 import LSM303
from ssd1322 import SSD1322


def create_display():
    spi = SPI(config.OLED_SPI_BUS, baudrate=10_500_000, polarity=0, phase=0)
    return SSD1322(spi, Pin(config.OLED_DC_PIN), Pin(config.OLED_CS_PIN), Pin(config.OLED_RESET_PIN))


def find_imu():
    try:
        return LSM303(I2C(config.IMU_I2C_BUS, freq=400_000))
    except OSError:
        return None


def main():
    app = App(pyb.USB_VCP(), create_display(), pyb.Switch(), find_imu(), config)
    data_led = pyb.LED(2)

    while True:
        app.step()
        if app.link_ok:
            data_led.on()
        else:
            data_led.off()
        time.sleep_ms(5)


main()
