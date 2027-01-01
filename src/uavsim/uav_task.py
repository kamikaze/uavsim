"""Links the board to the app: sends what its sensors would send, and takes its controls and reports."""

import asyncio
import logging
import math
import os
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from serial import Serial
from serial.tools.list_ports import comports

from uavsim import board, nmea, sensors, wire
from uavsim.bus import bus
from uavsim.flightgear import truth
from uavsim.sensors import Motion, SensorSuite, Surroundings

logger = logging.getLogger(__name__)

# USB ids of a PyBoard running the official MicroPython firmware in its default mode (serial and storage).
PYBOARD_USB_IDS = (0xF055, 0x9800)

RECONNECT_INTERVAL = 1
# How often to ask a board for its settings until it answers.
ASK_INTERVAL = 2
CHECK_INTERVAL = 0.5
# How often to tell the board that the simulator is paused.
PAUSED_INTERVAL = 0.5
# FlightGear can be faster than the board needs. In seconds of the simulator.
EXACT_INTERVAL = 0.019
# A line without an end this long is not from the board's program.
LONGEST_LINE = 4096
# Every line in both directions goes to this file. python -m uavsim.wire makes it readable.
LOG_VARIABLE = 'UAVSIM_LINK_LOG'


def detect_device_path() -> str | None:
    """Returns the serial port of the first connected PyBoard."""
    for port in comports():
        if (port.vid, port.pid) == PYBOARD_USB_IDS:
            return port.device

    return None


class UAVLink:
    """Serial connection to the board, which may be missing, plugged in later or unplugged at any time."""

    def __init__(self, serial_path: str | None = None, log_path: str | None = None):
        self._serial_path = serial_path
        self._serial: Serial | None = None
        self._buffer = b''
        self._cut = False  # True when the end of the last line did not fit
        self._log = Path(log_path).open('ab') if log_path else None  # noqa: SIM115
        self.handle: Callable[[bytes], None] = lambda line: None  # Gets every line from the board
        self.dropped = 0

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

        # The event loop calls back as soon as something arrives.
        asyncio.get_running_loop().add_reader(self._serial.fileno(), self._read)
        logger.info('Connected to serial port %s', path)

        return True

    def close(self) -> None:
        if self._serial:
            asyncio.get_running_loop().remove_reader(self._serial.fileno())
            self._serial.close()

        self._serial = None
        self._buffer = b''
        self._cut = False

    def close_log(self) -> None:
        if self._log:
            self._log.close()

    def _write_log(self, direction: bytes, lines: bytes) -> None:
        if self._log:
            at = f'{asyncio.get_running_loop().time():.4f} '.encode()
            self._log.writelines(at + direction + line + b'\n' for line in lines.splitlines())

    def write(self, lines: bytes) -> None:
        """Sends complete lines, or drops them when there is no board: old sensor data is of no use later."""
        if not self._serial:
            return

        if self._cut:
            lines = b'\n' + lines  # Otherwise the first line would stick to the rest of the last one.

        try:
            # Not Serial.write, which waits while a board is not reading, for example at its REPL. The UI would freeze.
            # The board drops a line that is cut short, because its checksum is wrong.
            written = os.write(self._serial.fileno(), lines)
        except BlockingIOError:
            self.dropped += 1
        except OSError as e:
            self._drop_connection(e)
        else:
            self._cut = written < len(lines) if written else self._cut
            self.dropped += written < len(lines)
            self._write_log(b'> ', lines)

    def _read(self) -> None:
        try:
            data = os.read(self._serial.fileno(), LONGEST_LINE)
        except BlockingIOError:
            return
        except OSError as e:
            self._drop_connection(e)
            return

        if not data:
            self._drop_connection(OSError('The port is gone'))
            return

        *lines, rest = (self._buffer + data).split(b'\n')
        self._buffer = rest[-LONGEST_LINE:]

        for line in lines:
            self._write_log(b'< ', line)
            self.handle(line.strip())

    def _drop_connection(self, error: OSError) -> None:
        logger.warning('Connection with the serial port failed, reconnecting: %s', error)
        self.close()


@dataclass(frozen=True)
class Check:
    """How good the board's estimates and the link are. None means that the board does not know the value."""

    roll_error_deg: float | None
    pitch_error_deg: float | None
    heading_error_deg: float | None
    height_error_m: float | None
    speed_error_kt: float | None
    airspeed_error_kt: float | None
    position_error_m: float | None
    faults: tuple[str, ...]
    lost: int  # Messages, in both directions
    delay_ms: float | None  # From the motion sensor to the controls and back


def _turn(value: float) -> float:
    return (value + 180) % 360 - 180


def _difference(value: float | None, true: float | None) -> float | None:
    return None if value is None or true is None else value - true


def compare(estimate: board.Estimate, true: Motion, around: Surroundings, lost: int, delay_ms: float | None) -> Check:
    e = estimate
    angles = [
        None if value is None else _turn(value - math.degrees(angle))
        for value, angle in ((e.roll_deg, true.roll), (e.pitch_deg, true.pitch), (e.heading_deg, true.heading))
    ]
    distance = None

    if e.latitude is not None and e.longitude is not None:
        north = e.latitude - true.latitude
        east = _turn(e.longitude - true.longitude) * math.cos(math.radians(true.latitude))
        distance = math.hypot(north, east) * board.METRES_PER_DEGREE

    return Check(
        *angles,
        _difference(e.altitude_m, true.altitude_m),
        _difference(e.speed_kt, math.hypot(*true.velocity[:2]) / nmea.MS_PER_KNOT),
        _difference(e.airspeed_kt, around.airspeed_kt),
        distance,
        e.faults,
        e.lost + lost,
        delay_ms,
    )


class SimulatedSensors:
    """Sends the board what its sensors would send, each with its own message and at its own rate."""

    def __init__(self, link: UAVLink):
        self._link = link
        self._suite = SensorSuite()
        self._waiting = deque()  # (time to send, lines)
        self._numbers = dict.fromkeys(sensors.NAMES, 0)
        self._sent_at = {}  # When each motion message was sent, by its number
        self._paused_at = 0.0
        self._exact_at = -math.inf  # In the simulator
        self._exact_number = 0
        self.names: tuple[str, ...] = ()  # The ones that the board wants. The others are real.
        self.wanted = False  # True once the board has said which
        self.exact = True  # Send the true motion as well, and the board flies by it
        self._board_aircraft = ''
        self._compared: str | None = None  # The aircraft in FlightGear when it was last compared
        self.delay = 0.0
        self.motion: Motion | None = None
        self.surroundings: Surroundings | None = None

    def start(self, version: board.Version) -> None:
        """Simulates what this board wants."""
        self.names, self.wanted = version.simulated, True
        self._suite.set_airspeed_range(version.airspeed_range_psi)
        self._board_aircraft = version.aircraft
        self._compared = None

    def _compare_aircraft(self, flown: str | None) -> None:
        """Warns when the board has the settings of another aircraft than the one in FlightGear."""
        if not self.wanted or not flown or flown == self._compared:
            return

        self._compared = flown

        if flown != self._board_aircraft:
            text = f'The board has the settings for {self._board_aircraft}, but FlightGear flies {flown}.'
            logger.warning(text)
            bus.publish('board.report', board.Message(text))

    def act(self, action: dict) -> None:
        """Raises an exception for a damaged action."""
        match action:
            case {'action': 'sensor', 'name': name, 'condition': condition}:
                if name not in sensors.NAMES or condition not in sensors.CONDITIONS:
                    msg = f'Unknown sensor or condition: {name}, {condition}'
                    raise ValueError(msg)

                self._suite.conditions[name] = condition
            case {'action': 'sensor_errors', 'scale': scale}:
                self._suite.errors.scale = max(0.0, float(scale))
            case {'action': 'exact', 'on': on}:
                self.exact = bool(on)
            case {'action': 'delay', 'seconds': seconds}:
                self.delay = max(0.0, float(seconds))

    def add_telemetry(self, telemetry: dict, now: float) -> None:
        try:
            self.surroundings = truth.surroundings(telemetry)
        except (KeyError, TypeError) as e:
            logger.debug('Incomplete flight data: %r', e)
            return

        self._suite.set_surroundings(self.surroundings)
        self._compare_aircraft(telemetry.get('aircraft'))

        if telemetry.get('paused') and self.wanted and now - self._paused_at >= PAUSED_INTERVAL:
            self._paused_at = now
            self._link.write(wire.pack(wire.PAUSED, 0))

    def add_motion(self, motion: Motion, now: float) -> None:
        self.motion = motion
        lines = []

        if self.wanted and self.exact and self.surroundings and abs(motion.time - self._exact_at) >= EXACT_INTERVAL:
            self._exact_at = motion.time
            self._exact_number = (self._exact_number + 1) & 255
            # First, so that the board has it when the motion sensor starts the next control step.
            lines.append(wire.pack(wire.EXACT, self._exact_number, wire.exact(motion, self.surroundings)))

        for name, data in self._suite.add(motion):
            if name not in self.names:
                continue

            if name == sensors.GPS:
                lines.append(data + b'\n')
                continue

            number = self._numbers[name] = (self._numbers[name] + 1) & 255
            lines.append(wire.pack(sensors.NAMES.index(name), number, data))

            if name == sensors.IMU:
                self._sent_at[number] = now

        if lines:
            self._waiting.append((now + self.delay, b''.join(lines)))

        self.send(now)

    def send(self, now: float) -> None:
        while self._waiting and self._waiting[0][0] <= now:
            self._link.write(self._waiting.popleft()[1])

    def seconds_since(self, number: int, now: float) -> float | None:
        """How long ago the motion message with this number was made."""
        sent_at = self._sent_at.pop(number, None)

        return None if sent_at is None else now - sent_at


class Board:
    """Handles what the board sends."""

    DELAY_SMOOTHING = 0.1

    def __init__(self, link: UAVLink, simulated: SimulatedSensors):
        self._link = link
        self._simulated = simulated
        self.reset()

    def reset(self) -> None:
        """Another board, or the same one again."""
        self.answered = False
        self._version_known = False
        self._simulated.names, self._simulated.wanted = (), False
        self._number = None  # Of the last controls
        self._lost = 0
        self._delay_ms = None

    def handle(self, line: bytes) -> None:
        if line.startswith(b'#'):
            self._handle_message(line)
        elif report := board.parse_report(line.decode(errors='replace')):
            self._handle_report(report)
        elif line and not line.startswith(b'$'):
            # Such as an error of the program on the board
            logger.info('Board: %s', line.decode(errors='replace'))

    def _handle_message(self, line: bytes) -> None:
        message = wire.unpack(line)

        if message is None or message[0] != wire.CONTROLS:
            return

        _, number, data = message
        controls = wire.parse_controls(data)

        if controls is None:
            return

        if self._number is not None:
            self._lost += (number - self._number - 1) & 255
        self._number = number
        delay = self._simulated.seconds_since(controls.seen, asyncio.get_running_loop().time())

        if delay is not None:
            before = delay * 1000 if self._delay_ms is None else self._delay_ms
            self._delay_ms = before + self.DELAY_SMOOTHING * (delay * 1000 - before)

        bus.publish('board.controls', controls)

    def _handle_report(self, report: board.Report) -> None:
        match report:
            case board.Version():
                self._take_version(report)
            case board.Parameter():
                self.answered = True
                if not self._version_known:
                    self._take_version(board.Version(0))  # From before there were versions
            case board.Estimate() if self._simulated.motion and self._simulated.surroundings:
                check = compare(
                    report, self._simulated.motion, self._simulated.surroundings, self._lost, self._delay_ms
                )
                bus.publish('board.check', check)

        bus.publish('board.report', report)

    def _take_version(self, version: board.Version) -> None:
        self._version_known = True

        if version.number == board.VERSION:
            self._simulated.start(version)
            return

        self._simulated.names, self._simulated.wanted = (), False
        text = 'The program on the board has another version than this app. Copy the files in firmware/board to it.'
        logger.warning(text)
        bus.publish('board.report', board.Message(text))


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


async def _forward_actions(link: UAVLink, simulated: SimulatedSensors, queue: asyncio.Queue) -> None:
    while True:
        action = await queue.get()

        try:
            simulated.act(action)

            for line in _requests(action):
                link.write(f'{line}\n'.encode())
        except (TypeError, ValueError) as e:
            logger.warning('Unable to do %s: %s', action, e)


async def _pass_on(handle: Callable[..., None], queue: asyncio.Queue) -> None:
    loop = asyncio.get_running_loop()

    while True:
        item = await queue.get()
        handle(item, loop.time())


async def _send_late(simulated: SimulatedSensors) -> None:
    """Data with a delay also has to leave when nothing new arrives."""
    while True:
        await asyncio.sleep(0.01 if simulated.delay else CHECK_INTERVAL)
        simulated.send(asyncio.get_running_loop().time())


async def _connect(link: UAVLink, program: Board) -> None:
    waiting = connected = False
    asked_at = -math.inf
    loop = asyncio.get_running_loop()

    while True:
        if connected != link.connected:
            connected = link.connected
            asked_at = -math.inf
            program.reset()
            bus.publish('board.connected', connected)

        if connected:
            if not program.answered and loop.time() - asked_at >= ASK_INTERVAL:
                asked_at = loop.time()
                link.write(f'{board.READ_SETTINGS}\n'.encode())

            await asyncio.sleep(CHECK_INTERVAL)
        elif not link.connect():
            if not waiting:
                logger.info('No board found, waiting for it')
                waiting = True

            await asyncio.sleep(RECONNECT_INTERVAL)
        else:
            waiting = False


async def run_uav(serial_path: str | None = None):
    """Links the board to the bus. Looks for a PyBoard on USB when no serial_path is given."""
    link = UAVLink(serial_path, os.environ.get(LOG_VARIABLE))
    simulated = SimulatedSensors(link)
    program = Board(link, simulated)
    link.handle = program.handle
    actions = bus.subscribe('experiment.action')
    motion = bus.subscribe('sim.motion', maxsize=100)
    telemetry = bus.subscribe('sim.telemetry', maxsize=10)

    try:
        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(_forward_actions(link, simulated, actions))
            tasks.create_task(_pass_on(simulated.add_motion, motion))
            tasks.create_task(_pass_on(simulated.add_telemetry, telemetry))
            tasks.create_task(_send_late(simulated))
            tasks.create_task(_connect(link, program))
    finally:
        link.close()
        link.close_log()
