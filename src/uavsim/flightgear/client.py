"""Talks to FlightGear's telnet server without waiting for each answer.

FlightGear handles everything that it has received once per frame. So a whole set of values takes one or two
frames when it is asked for at once, but dozens of frames when it is asked for one by one.
"""

import asyncio
import logging
import re
from collections.abc import Iterable
from datetime import UTC, datetime
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from uavsim import wire

logger = logging.getLogger(__name__)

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
    '/velocities/speed-north-fps': 'speed-north-fps',
    '/velocities/speed-east-fps': 'speed-east-fps',
    '/velocities/speed-down-fps': 'speed-down-fps',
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
    '/environment/pressure-inhg': 'pressure-inhg',
    '/environment/temperature-degc': 'temperature-degc',
    '/environment/magnetic-variation-deg': 'magnetic-variation-deg',
    '/environment/magnetic-dip-deg': 'magnetic-dip-deg',
    '/sim/aero': 'aircraft',  # The name of the flight model
    '/sim/model/height-on-wheels-m': 'height-on-wheels-m',  # Only the foam F-35 of this repository has it.
    '/sim/frame-rate': 'frame-rate',
    '/sim/freeze/master': 'paused',
    '/sim/sceneryloaded': 'scenery-loaded',
    CLOCK: 'elapsed-sec',  # Last, because it completes a set.
}
REQUEST = ''.join(f'get {name}\r\n' for name in SIGNALS).encode()

FG_PROP_REGEXP = re.compile(r'(/[^=>]*?)\s+=\s*\'([^\']*)\'\s*\(([^)]*)\)')

# More requests than this under way would only make the answers older.
MAX_PENDING = 2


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


def control_properties(controls: wire.Controls) -> dict[str, float | bool]:
    """The FlightGear properties for the controls. It leaves out what the board has not touched."""
    c = controls
    properties = {
        '/controls/engines/engine[0]/throttle': c.throttle,
        '/controls/engines/engine[1]/throttle': c.throttle,
        '/controls/flight/aileron': c.aileron,
        '/controls/flight/elevator': c.elevator,
        '/controls/flight/rudder': c.rudder,
    }

    if c.gear is not None:
        properties['/controls/gear/gear-down'] = c.gear > 0
    if c.flaps is not None:
        properties['/controls/flight/flaps'] = c.flaps
    if c.brakes is not None:
        properties |= {'/controls/gear/brake-left': c.brakes, '/controls/gear/brake-right': c.brakes}
        properties[PARKING_BRAKE] = c.brakes == 1

    return properties


class TelnetClient:
    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        self._reader = reader
        self._writer = writer
        self._last_controls = {}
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

    def send_controls(self, controls: wire.Controls) -> None:
        """Sends only what has changed."""
        properties = control_properties(controls)
        changed = [(name, value) for name, value in properties.items() if self._last_controls.get(name) != value]
        self._last_controls |= properties
        self.set_properties(changed)

    def forget_controls(self) -> None:
        """Sends the next controls even if they repeat the last ones. Call it when something else moved the controls."""
        self._last_controls.clear()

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
