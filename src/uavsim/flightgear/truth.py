"""The true motion of the aircraft, from FlightGear.

FlightGear sends it over UDP once per frame when it is started with

    --generic=socket,out,100,127.0.0.1,5503,udp,insgns-truth

The protocol file insgns-truth comes with FlightGear. Without that option the telemetry has to do, 20 times per second.
"""

import asyncio
import logging
import math
from collections.abc import Callable

from uavsim.nmea import FEET_TO_METRES
from uavsim.sensors import HPA_PER_INHG, Motion, Surroundings

logger = logging.getLogger(__name__)

PORT = 5503
_FIELDS = 10


def parse(line: str) -> Motion:
    """Raises ValueError for a damaged line."""
    values = [float(field) for field in line.split('\t')]

    if len(values) != _FIELDS or not all(map(math.isfinite, values)):
        msg = f'Bad motion: {line!r}'
        raise ValueError(msg)

    time, latitude, longitude, down, north, east, sink, heading, pitch, roll = values

    return Motion(
        time, math.degrees(latitude), math.degrees(longitude), -down, (north, east, sink), roll, pitch, heading
    )


def motion(telemetry: dict) -> Motion:
    """The same from the telemetry. Raises KeyError when a value is missing."""
    t = telemetry

    return Motion(
        t['elapsed-sec'],
        t['latitude-deg'],
        t['longitude-deg'],
        t['altitude-ft'] * FEET_TO_METRES,
        tuple(t[f'speed-{axis}-fps'] * FEET_TO_METRES for axis in ('north', 'east', 'down')),
        math.radians(t['roll-deg']),
        math.radians(t['pitch-deg']),
        math.radians(t['heading-deg']),
    )


def surroundings(telemetry: dict) -> Surroundings:
    """Raises KeyError when a value is missing."""
    t = telemetry
    height = t.get('altitude-agl-ft')

    return Surroundings(
        t['altitude-ft'] * FEET_TO_METRES,
        None if height is None else height * FEET_TO_METRES,
        t['pressure-inhg'] * HPA_PER_INHG,
        t['temperature-degc'],
        t['airspeed-kt'],
        t['magnetic-variation-deg'],
        t['magnetic-dip-deg'],
    )


class _Listener(asyncio.DatagramProtocol):
    def __init__(self, handle: Callable[[Motion], None]):
        self._handle = handle

    def datagram_received(self, data: bytes, addr) -> None:
        try:
            found = parse(data.decode('ascii', errors='replace').strip())
        except ValueError as e:
            logger.debug('%s', e)
            return

        self._handle(found)


async def listen(handle: Callable[[Motion], None], port: int = PORT) -> asyncio.DatagramTransport | None:
    """Calls handle for every motion that arrives. Returns None when the port is taken."""
    loop = asyncio.get_running_loop()

    try:
        transport, _ = await loop.create_datagram_endpoint(lambda: _Listener(handle), ('127.0.0.1', port))
    except OSError as e:
        logger.warning('Unable to receive the motion from FlightGear on port %s: %s', port, e)
        return None

    return transport
