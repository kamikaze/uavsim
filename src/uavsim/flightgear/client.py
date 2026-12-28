"""Talks to FlightGear's telnet server without waiting for each answer.

FlightGear handles everything that it has received once per frame. So a whole set of values takes one or two
frames when it is asked for at once, but dozens of frames when it is asked for one by one.
"""

import asyncio
import logging
import math
import re
from collections.abc import Iterable
from datetime import UTC, datetime

logger = logging.getLogger(__name__)


AP_CMD_ENGINE0_THROTTLE = 1
AP_CMD_ENGINE1_THROTTLE = 2
AP_CMD_AILERON = 3
AP_CMD_ELEVATOR = 4
AP_CMD_RUDDER = 5
AP_CMD_GEAR = 6
AP_CMD_FLAPS = 7
AP_CMD_BRAKES = 8

# Command id: (FlightGear properties, lowest value, highest value). See docs/board-commands.md.
FG_COMMANDS = {
    AP_CMD_ENGINE0_THROTTLE: (('/controls/engines/engine[0]/throttle',), 0.0, 1.0),
    AP_CMD_ENGINE1_THROTTLE: (('/controls/engines/engine[1]/throttle',), 0.0, 1.0),
    AP_CMD_AILERON: (('/controls/flight/aileron',), -1.0, 1.0),
    AP_CMD_ELEVATOR: (('/controls/flight/elevator',), -1.0, 1.0),
    AP_CMD_RUDDER: (('/controls/flight/rudder',), -1.0, 1.0),
    AP_CMD_GEAR: (('/controls/gear/gear-down',), 0.0, 1.0),
    AP_CMD_FLAPS: (('/controls/flight/flaps',), 0.0, 1.0),
    AP_CMD_BRAKES: (('/controls/gear/brake-left', '/controls/gear/brake-right'), 0.0, 1.0),
}

CLOCK = '/sim/time/elapsed-sec'
# On as long as the brakes are fully on, and off otherwise, or the aircraft could not take off.
PARKING_BRAKE = '/controls/gear/brake-parking'
# FlightGear property: name in the telemetry and in flight recordings. Add a line here to record another value.
SIGNALS = {
    '/position/latitude-deg': 'latitude-deg',
    '/position/longitude-deg': 'longitude-deg',
    '/position/altitude-ft': 'altitude-ft',
    '/position/altitude-agl-ft': 'altitude-agl-ft',
    '/orientation/heading-deg': 'heading-deg',
    '/orientation/roll-deg': 'roll-deg',
    '/orientation/pitch-deg': 'pitch-deg',
    '/orientation/track-deg': 'track-deg',
    '/orientation/alpha-deg': 'alpha-deg',
    '/velocities/airspeed-kt': 'airspeed-kt',
    '/velocities/groundspeed-kt': 'groundspeed-kt',
    '/velocities/vertical-speed-fps': 'vertical-speed-fps',
    '/velocities/mach': 'mach',
    '/velocities/uBody-fps': 'uBody-fps',
    '/controls/engines/engine[0]/throttle': 'throttle',
    '/controls/engines/engine[1]/throttle': 'throttle-2',
    '/controls/flight/aileron': 'aileron',
    '/controls/flight/elevator': 'elevator',
    '/controls/flight/rudder': 'rudder',
    '/controls/flight/flaps': 'flaps',
    '/controls/gear/gear-down': 'gear-down',
    '/controls/gear/brake-left': 'brake',
    '/engines/engine[0]/running': 'engine-running',
    '/engines/engine[1]/running': 'engine-2-running',
    '/environment/wind-from-heading-deg': 'wind-from-heading-deg',
    '/environment/wind-speed-kt': 'wind-speed-kt',
    '/environment/turbulence/magnitude-norm': 'turbulence-norm',
    '/sim/frame-rate': 'frame-rate',
    '/sim/freeze/master': 'paused',
    '/sim/sceneryloaded': 'scenery-loaded',
    CLOCK: 'elapsed-sec',  # Last, because it completes a set.
}
REQUEST = ''.join(f'get {name}\r\n' for name in SIGNALS).encode()

FG_PROP_REGEXP = re.compile(r'(/[^=>]*?)\s+=\s*\'([^\']*)\'\s*\(([^)]*)\)')

# More requests than this under way would only make the answers older.
MAX_PENDING = 2


def parse_command(line):
    """Splits a board command such as '3,0.250' into its id, FlightGear properties and value.

    A value outside the control's range is limited to it. Raises ValueError for a damaged or unknown command.
    """
    try:
        cmd_id, data = line.split(',')
        cmd_id = int(cmd_id)
        names, lowest, highest = FG_COMMANDS[cmd_id]
        data = data.strip()
        value = float(data)
    except (KeyError, ValueError) as e:
        msg = f'Bad command: {line!r}'
        raise ValueError(msg) from e

    if not math.isfinite(value):
        msg = f'Bad command: {line!r}'
        raise ValueError(msg)

    if not lowest <= value <= highest:
        data = str(min(highest, max(lowest, value)))

    return cmd_id, names, data


def parse_property(line: str) -> tuple[str, float | bool | str] | None:
    """Splits an answer such as "/position/altitude-ft = '15000' (double)" into name and value."""
    match = FG_PROP_REGEXP.search(line)

    if not match or not match[2]:
        return None

    name, value, kind = match.groups()

    if kind == 'bool':
        return name, value == 'true'

    if kind in ('double', 'float', 'int', 'long'):
        try:
            return name, float(value)
        except ValueError:
            return None

    return name, value


class TelnetClient:
    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        self._reader = reader
        self._writer = writer
        self._last_commands = {}
        self._pending = 0

    @classmethod
    async def connect(cls, host: str, port: int) -> TelnetClient:
        return cls(*await asyncio.open_connection(host, port))

    def close(self) -> None:
        self._writer.close()

    def set_properties(self, properties: Iterable[tuple[str, object]]) -> None:
        for name, value in properties:
            text = str(value).lower() if isinstance(value, bool) else value
            self._writer.write(f'set {name} {text}\r\n'.encode('ascii'))

    def send_command(self, line: str) -> None:
        cmd_id, names, data = parse_command(line)

        if self._last_commands.get(cmd_id) != data:
            self._last_commands[cmd_id] = data
            self.set_properties((name, data) for name in names)

            if cmd_id == AP_CMD_BRAKES:
                self.set_properties([(PARKING_BRAKE, float(data) == 1)])

    def forget_commands(self) -> None:
        """Sends the next commands even if they repeat the last ones. Call it when something else moved the controls."""
        self._last_commands.clear()

    def request_telemetry(self) -> None:
        """Asks for a set of values, unless FlightGear is still busy with earlier requests."""
        if self._pending < MAX_PENDING:
            self._pending += 1
            self._writer.write(REQUEST)

    async def read_telemetry(self) -> dict:
        """Waits for the next complete set of values. A value that the aircraft doesn't have is left out."""
        telemetry = {}

        while True:
            line = await self._reader.readline()

            if not line.endswith(b'\n'):
                msg = 'FlightGear closed the connection'
                raise ConnectionResetError(msg)

            found = parse_property(line.decode('ascii', errors='replace'))

            if found is None or found[0] not in SIGNALS:
                continue

            name, value = found
            telemetry[SIGNALS[name]] = value

            if name == CLOCK:
                self._pending -= 1
                telemetry['dt'] = datetime.now(tz=UTC).timestamp()
                return telemetry
