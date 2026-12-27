import asyncio
import logging

from serial import Serial
from serial.tools.list_ports import comports

from uavsim.bus import bus

logger = logging.getLogger(__name__)

# USB ids of a PyBoard running the official MicroPython firmware in its default mode (serial and storage).
PYBOARD_USB_IDS = (0xF055, 0x9800)

POLL_INTERVAL = 0.02
RECONNECT_INTERVAL = 1
# The app shares one event loop with the UI, so a board that stops reading must not hold up a write for long.
WRITE_TIMEOUT = 0.2


def _generate_nmea_sentences(telemetry: dict) -> list[str]:
    from time import gmtime, strftime
    from decimal import Decimal

    dt = gmtime()
    t = strftime('%H%M%S', dt)
    d = strftime('%d%m%y', dt)
    alt = Decimal(telemetry['altitude-ft']) * Decimal('0.3048')
    lat = telemetry['latitude-deg']
    lon = telemetry['longitude-deg']
    lat_half = 'N' if lat > 0 else 'S'
    lon_half = 'E' if lon > 0 else 'W'
    lat = lat * 100 if lat > 0 else lat * -100
    lon = lon * 100 if lon > 0 else lon * -100

    heading = telemetry['heading-deg']
    roll_x = telemetry['roll-deg']
    pitch_y = telemetry['pitch-deg']
    yaw_z = heading
    speed_over_ground = telemetry['groundspeed-kt']

    gpgga = f'$GPGGA,{t}.000,{lat:09.4f},{lat_half},{lon:010.4f},{lon_half},1,7,1.15,{alt},M,23.7,M,,*6F'
    gprmc = f'$GPRMC,{t}.000,A,{lat:09.4f},{lat_half},{lon:010.4f},{lon_half},{speed_over_ground:.2f},267.70,{d},,,A*6D'
    exinj = f'$EXINJ,{heading},{roll_x},{pitch_y},{yaw_z},NA'
    return [gpgga, gprmc, exinj]


def detect_device_path() -> str | None:
    """Returns the serial port of the first connected PyBoard."""
    for port in comports():
        if (port.vid, port.pid) == PYBOARD_USB_IDS:
            return port.device

    return None


class UAVLink:
    """Serial connection to the board, which may be missing, plugged in later or unplugged at any time."""

    def __init__(self, serial_path: str | None = None):
        self._serial_path = serial_path
        self._serial: Serial | None = None
        self._buffer = b''

    @property
    def connected(self) -> bool:
        return self._serial is not None

    def connect(self) -> bool:
        path = self._serial_path or detect_device_path()

        if path is None:
            return False

        try:
            self._serial = Serial(path, timeout=0, write_timeout=WRITE_TIMEOUT)
        except OSError as e:
            logger.debug('Unable to open serial port %s: %s', path, e)
            return False

        logger.info('Connected to serial port %s', path)

        return True

    def close(self) -> None:
        if self._serial:
            self._serial.close()

        self._serial = None
        self._buffer = b''

    def write_line(self, line: str) -> None:
        """Sends a line, or drops it when there is no board: old flight data is of no use later."""
        if not self._serial:
            return

        try:
            self._serial.write(f'{line}\n'.encode())
        except OSError as e:
            self._drop_connection(e)

    def read_lines(self) -> list[str]:
        """Returns the complete lines received so far without waiting for more."""
        if not self._serial:
            return []

        try:
            self._buffer += self._serial.read(self._serial.in_waiting)
        except OSError as e:
            self._drop_connection(e)
            return []

        *lines, self._buffer = self._buffer.split(b'\n')

        return [line.decode(errors='replace').strip() for line in lines]

    def _drop_connection(self, error: OSError) -> None:
        logger.warning('Connection with the serial port failed, reconnecting: %s', error)
        self.close()


async def _forward_pid(link: UAVLink, queue: asyncio.Queue) -> None:
    while True:
        kp, ki, kd = await queue.get()
        link.write_line(f'$EXTPID,{kp},{ki},{kd},NA')


async def _forward_telemetry(link: UAVLink, queue: asyncio.Queue) -> None:
    while True:
        telemetry = await queue.get()

        try:
            sentences = _generate_nmea_sentences(telemetry)
        except Exception as e:
            logger.debug('Failed to build NMEA: %s', e)
            continue

        for sentence in sentences:
            link.write_line(sentence)


async def _connect_and_read(link: UAVLink) -> None:
    waiting = False

    while True:
        if not link.connected and not link.connect():
            if not waiting:
                logger.info('No board found, waiting for it')
                waiting = True

            await asyncio.sleep(RECONNECT_INTERVAL)
            continue

        waiting = False

        for line in link.read_lines():
            await bus.publish('uav.cmd', line)

        await asyncio.sleep(POLL_INTERVAL)


async def run_uav(serial_path: str | None = None):
    """Links the board to the bus. Looks for a PyBoard on USB when no serial_path is given."""
    link = UAVLink(serial_path)
    pid_queue = bus.subscribe('map.pid')
    telemetry_queue = bus.subscribe('sim.telemetry')

    try:
        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(_forward_pid(link, pid_queue))
            tasks.create_task(_forward_telemetry(link, telemetry_queue))
            tasks.create_task(_connect_and_read(link))
    finally:
        link.close()
