"""Entry point on the PyBoard. The USB serial port carries data, so do not print here."""

import time

import config
import pyb
from machine import SPI, Pin
from ssd1322 import SSD1322


def create_display():
    spi = SPI(config.OLED_SPI_BUS, baudrate=10_500_000, polarity=0, phase=0)
    return SSD1322(spi, Pin(config.OLED_DC_PIN), Pin(config.OLED_CS_PIN), Pin(config.OLED_RESET_PIN))


def main():
    # First, because its picture needs one large piece of memory, which there no longer is after the rest is compiled.
    display = create_display()

    import pilot  # noqa: F401, I001  The largest file, so it comes before the others.
    from app import App

    real = [name for name, source in config.SENSORS.items() if source == 'board']
    sources, servos = {}, None

    if real or config.CONTROLS == 'servos':
        import drivers

        sources = drivers.sources(config, real)
        servos = drivers.Servos(config) if config.CONTROLS == 'servos' else None

    app = App(pyb.USB_VCP(), display, pyb.Switch(), config, sources, servos)
    data_led = pyb.LED(2)

    while True:
        app.step()
        if app.link_ok:
            data_led.on()
        else:
            data_led.off()
        time.sleep_ms(5)


main()
