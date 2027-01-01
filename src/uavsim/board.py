"""What the board tells about itself, and the requests that it takes. See docs/board-commands.md."""

import math
from dataclasses import dataclass

from uavsim.nmea import add_checksum, split_sentence
from uavsim.sensors import NAMES

MAX_WAYPOINTS = 50
METRES_PER_DEGREE = 111195
# Of the lines and messages between the app and the board. Both have to be the same.
VERSION = 3

# Which runway of the flight plan a sentence is about
DEPARTURE = 'D'
ARRIVAL = 'A'

READ_SETTINGS = add_checksum('EXGET')


@dataclass(frozen=True)
class Waypoint:
    latitude: float
    longitude: float
    height_m: float | None = None


@dataclass(frozen=True)
class Runway:
    """In the direction of the take-off or landing. The first point is where that starts."""

    name: str
    latitude: float
    longitude: float
    elevation_m: float
    end_latitude: float
    end_longitude: float
    end_elevation_m: float

    def line_up(self, distance_m: float = 30) -> tuple[float, float, float]:
        """Latitude and longitude this far past the start, and the direction of the runway in degrees."""
        north = self.end_latitude - self.latitude
        east = (self.end_longitude - self.longitude + 180) % 360 - 180
        shrink = math.cos(math.radians(self.latitude))
        share = distance_m / (METRES_PER_DEGREE * math.hypot(north, east * shrink))
        heading = math.degrees(math.atan2(east * shrink, north)) % 360

        return self.latitude + share * north, self.longitude + share * east, heading


@dataclass(frozen=True)
class BoardState:
    hold: bool
    low_speed: bool
    target_speed_kt: float | None
    target_altitude_m: float | None
    target_bank_deg: float | None
    waypoint: int
    waypoint_count: int
    throttle: float
    elevator: float
    phase: str  # Such as TAKEOFF or ROUTE. See firmware/board/pilot.py.


@dataclass(frozen=True)
class Parameter:
    name: str
    value: float | None
    lowest: float
    highest: float
    optional: bool
    default: float | None


@dataclass(frozen=True)
class RoutePoint:
    """One waypoint. A route without any is a single one with the number 0."""

    number: int
    count: int
    waypoint: Waypoint | None


@dataclass(frozen=True)
class PlannedRunway:
    kind: str
    runway: Runway | None


@dataclass(frozen=True)
class Message:
    text: str


@dataclass(frozen=True)
class Version:
    number: int
    aircraft: str = ''  # That the settings on the board are for, by the name of its flight model
    airspeed_range_psi: float = 0
    simulated: tuple[str, ...] = ()  # The sensors that the app has to simulate, by the names in sensors.NAMES


@dataclass(frozen=True)
class Estimate:
    """What the board has worked out from its sensors. None means unknown."""

    roll_deg: float | None
    pitch_deg: float | None
    heading_deg: float | None
    altitude_m: float | None
    speed_kt: float | None
    airspeed_kt: float | None
    height_m: float | None
    latitude: float | None
    longitude: float | None
    faults: tuple[str, ...]  # The sensors that send nothing useful
    lost: int  # Messages from the app that did not arrive


Report = BoardState | Parameter | RoutePoint | PlannedRunway | Message | Version | Estimate


def _optional(text: str) -> float | None:
    return float(text) if text else None


def _angle(text: str) -> float | None:
    """Converts degrees and minutes such as 5654.12345N."""
    if not text:
        return None

    point = text.index('.')
    angle = int(text[: point - 2]) + float(text[point - 2 : -1]) / 60

    return -angle if text[-1] in 'SW' else angle


def parse_report(line: str) -> Report | None:
    """Returns None for a line that is damaged or unknown."""
    fields = split_sentence(line)

    if fields is None:
        return None

    try:
        match fields:
            case ['EXSTA', hold, low, speed, height, bank, number, count, throttle, elevator, phase]:
                return BoardState(
                    hold == '1',
                    low == '1',
                    _optional(speed),
                    _optional(height),
                    _optional(bank),
                    int(number),
                    int(count),
                    float(throttle),
                    float(elevator),
                    phase,
                )
            case ['EXPAR', name, value, lowest, highest, optional, default]:
                return Parameter(
                    name, _optional(value), float(lowest), float(highest), optional == '1', _optional(default)
                )
            case ['EXWPT', '0', '0', *_]:
                return RoutePoint(0, 0, None)
            case ['EXWPT', number, count, lat, lon, height]:
                return RoutePoint(int(number), int(count), Waypoint(float(lat), float(lon), _optional(height)))
            case ['EXRWY', ('D' | 'A') as kind, '', *_]:
                return PlannedRunway(kind, None)
            case ['EXRWY', ('D' | 'A') as kind, name, lat, lon, elevation, end_lat, end_lon, end_elevation]:
                values = (float(value) for value in (lat, lon, elevation, end_lat, end_lon, end_elevation))
                return PlannedRunway(kind, Runway(name, *values))
            case ['EXVER', number, *_] if number != str(VERSION):
                return Version(int(number))  # The rest can have another meaning.
            case ['EXVER', number, aircraft, psi, *simulated]:
                return Version(int(number), aircraft, float(psi), tuple(simulated))
            case ['EXEST', roll, pitch, heading, altitude, speed, airspeed, height, lat, lon, faults, lost]:
                values = (_optional(value) for value in (roll, pitch, heading, altitude, speed, airspeed, height))
                silent = tuple(name for name, digit in zip(NAMES, faults, strict=True) if digit == '1')
                return Estimate(*values, _angle(lat), _angle(lon), silent, int(lost))
            case ['EXMSG', text]:
                return Message(text)
    except ValueError:
        pass

    return None


def _text(value: float | None) -> str:
    return '' if value is None else f'{value:.6g}'


def parameter_request(name: str, value: float | None) -> str:
    return add_checksum(f'EXSET,{name},{_text(value)}')


def _runway_request(kind: str, runway: Runway | None) -> str:
    if runway is None:
        return add_checksum(f'EXRWY,{kind},,,,,,,')

    r = runway

    return add_checksum(
        f'EXRWY,{kind},{r.name},{r.latitude:.6f},{r.longitude:.6f},{r.elevation_m:.6g},'
        f'{r.end_latitude:.6f},{r.end_longitude:.6f},{r.end_elevation_m:.6g}'
    )


def plan_requests(waypoints: list[Waypoint], departure: Runway | None, arrival: Runway | None) -> list[str]:
    """The waypoints come last, because the board takes over the plan when it has all of them."""
    if len(waypoints) > MAX_WAYPOINTS:
        msg = f'A route has at most {MAX_WAYPOINTS} waypoints'
        raise ValueError(msg)

    if not waypoints and arrival is None:
        msg = 'A flight plan needs a waypoint or an arrival runway'
        raise ValueError(msg)

    runways = [_runway_request(DEPARTURE, departure), _runway_request(ARRIVAL, arrival)]

    if not waypoints:
        return [*runways, add_checksum('EXWPT,0,0,,,')]

    return runways + [
        add_checksum(f'EXWPT,{i},{len(waypoints)},{p.latitude:.5f},{p.longitude:.5f},{_text(p.height_m)}')
        for i, p in enumerate(waypoints, 1)
    ]
