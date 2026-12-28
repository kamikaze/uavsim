import asyncio
import logging
import os
from collections import deque

from serial import Serial
from serial.tools.list_ports import comports

from uavsim import board
from uavsim.bus import bus
from uavsim.nmea import attitude_sentences, gps_sentences

logger = logging.getLogger(__name__)

# USB ids of a PyBoard running the official MicroPython firmware in its default mode (serial and storage).
PYBOARD_USB_IDS = (0xF055, 0x9800)

POLL_INTERVAL = 0.02
RECONNECT_INTERVAL = 1
# How often to ask a board for its settings until it answers.
ASK_INTERVAL = 2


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
            self._serial = Serial(path, timeout=0)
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
            # Not Serial.write, which waits while a board is not reading, for example at its REPL. The UI would freeze.
            # The board drops a line that is cut short, because its checksum is wrong.
            os.write(self._serial.fileno(), f'{line}\n'.encode())
        except BlockingIOError:
            logger.debug('The board is not reading')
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


class FlightData:
    """Passes flight data on to the board, with the faults of the experiment."""

    def __init__(self, link: UAVLink):
        self._link = link
        self._waiting = deque()  # (time to send, lines)
        self.gps_lost = False
        self.delay = 0.0

    def add(self, telemetry: dict, now: float) -> None:
        try:
            lines = [] if self.gps_lost else gps_sentences(telemetry)
            lines += attitude_sentences(telemetry)
        except (KeyError, TypeError, ValueError) as e:
            logger.debug('Incomplete flight data: %r', e)
            return

        self._waiting.append((now + self.delay, lines))
        self.send(now)

    def send(self, now: float) -> None:
        while self._waiting and self._waiting[0][0] <= now:
            for line in self._waiting.popleft()[1]:
                self._link.write_line(line)


def _requests(action: dict) -> list[str]:
    """The lines for the board that an action needs. Raises an exception for a damaged action."""
    match action:
        case {'action': 'parameter', 'name': name, 'value': value}:
            return [board.parameter_request(name, value)]
        case {'action': 'route', 'waypoints': waypoints, **runways}:
            departure, arrival = (
                board.Runway(*runways[kind]) if runways.get(kind) else None for kind in ('departure', 'arrival')
            )
            return board.plan_requests([board.Waypoint(*point) for point in waypoints], departure, arrival)

    return []


async def _forward_actions(link: UAVLink, data: FlightData, queue: asyncio.Queue) -> None:
    while True:
        action = await queue.get()

        match action:
            case {'action': 'gps', 'lost': lost}:
                data.gps_lost = lost
            case {'action': 'delay', 'seconds': seconds}:
                data.delay = seconds

        try:
            for line in _requests(action):
                link.write_line(line)
        except (TypeError, ValueError) as e:
            logger.warning('Unable to do %s: %s', action, e)


async def _forward_telemetry(data: FlightData, queue: asyncio.Queue) -> None:
    while True:
        telemetry = await queue.get()
        data.add(telemetry, asyncio.get_running_loop().time())


async def _connect_and_read(link: UAVLink, data: FlightData) -> None:
    waiting = False
    loop = asyncio.get_running_loop()
    connected = answered = False
    asked_at = 0.0

    while True:
        if connected != link.connected:
            connected = link.connected
            answered = False
            asked_at = 0.0
            bus.publish('board.connected', connected)

        if not connected and not link.connect():
            if not waiting:
                logger.info('No board found, waiting for it')
                waiting = True

            await asyncio.sleep(RECONNECT_INTERVAL)
            continue

        waiting = False

        if not answered and loop.time() - asked_at > ASK_INTERVAL:
            asked_at = loop.time()
            link.write_line(board.READ_SETTINGS)

        for line in link.read_lines():
            if not line.startswith('$'):
                bus.publish('uav.cmd', line)
            elif report := board.parse_report(line):
                answered = answered or isinstance(report, board.Parameter)
                bus.publish('board.report', report)

        data.send(loop.time())
        await asyncio.sleep(POLL_INTERVAL)


async def run_uav(serial_path: str | None = None):
    """Links the board to the bus. Looks for a PyBoard on USB when no serial_path is given."""
    link = UAVLink(serial_path)
    data = FlightData(link)
    action_queue = bus.subscribe('experiment.action')
    telemetry_queue = bus.subscribe('sim.telemetry')

    try:
        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(_forward_actions(link, data, action_queue))
            tasks.create_task(_forward_telemetry(data, telemetry_queue))
            tasks.create_task(_connect_and_read(link, data))
    finally:
        link.close()
