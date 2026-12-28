"""What the board tells about itself, and the requests that it takes. See docs/board-commands.md."""

from dataclasses import dataclass

from uavsim.nmea import add_checksum, split_sentence

MAX_WAYPOINTS = 50

READ_SETTINGS = add_checksum('EXGET')


@dataclass(frozen=True)
class Waypoint:
    latitude: float
    longitude: float
    height_m: float | None = None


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
    number: int
    count: int
    waypoint: Waypoint


def _optional(text: str) -> float | None:
    return float(text) if text else None


def parse_report(line: str) -> BoardState | Parameter | RoutePoint | None:
    """Returns None for a line that is damaged or unknown."""
    fields = split_sentence(line)

    if fields is None:
        return None

    try:
        match fields:
            case ['EXSTA', hold, low, speed, height, bank, number, count, throttle, elevator]:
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
                )
            case ['EXPAR', name, value, lowest, highest, optional, default]:
                return Parameter(
                    name, _optional(value), float(lowest), float(highest), optional == '1', _optional(default)
                )
            case ['EXWPT', number, count, lat, lon, height]:
                return RoutePoint(int(number), int(count), Waypoint(float(lat), float(lon), _optional(height)))
    except ValueError:
        pass

    return None


def _text(value: float | None) -> str:
    return '' if value is None else f'{value:.6g}'


def parameter_request(name: str, value: float | None) -> str:
    return add_checksum(f'EXSET,{name},{_text(value)}')


def route_requests(waypoints: list[Waypoint]) -> list[str]:
    if not 1 <= len(waypoints) <= MAX_WAYPOINTS:
        msg = f'A route needs 1 to {MAX_WAYPOINTS} waypoints'
        raise ValueError(msg)

    return [
        add_checksum(f'EXWPT,{i},{len(waypoints)},{p.latitude:.5f},{p.longitude:.5f},{_text(p.height_m)}')
        for i, p in enumerate(waypoints, 1)
    ]
