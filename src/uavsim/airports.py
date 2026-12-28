"""The airports of the world with their runways, to choose from in a flight plan.

resources/airports.csv.gz comes from FlightGear's own list, so that a runway here is where FlightGear shows it.
That list has one elevation for each airport. The elevations of the runway ends come from OurAirports
(https://ourairports.com/data/, public domain) where it has them. To make the file again:

    uv run -m uavsim.airports <FlightGear data>/Airports/apt.dat.gz runways.csv
"""

import csv
import gzip
import io
import math
import sys
from collections import defaultdict
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from functools import cache
from importlib.resources import files
from pathlib import Path

from uavsim.board import Runway
from uavsim.nmea import FEET_TO_METRES

RESOURCE = files('uavsim.resources') / 'airports.csv.gz'
EARTH_RADIUS_M = 6371000
# Two sources mean the same runway end when they put it this close.
SAME_END_M = 300
LARGEST_SLOPE_FT = 200

# Row codes in apt.dat, see https://developer.x-plane.com/article/airport-data-apt-dat-file-format-specification/
AIRPORTS = {'1', '16', '17'}  # Land airport, seaplane base, heliport
RUNWAY = '100'
SURFACES = {'1': 'asphalt', '2': 'concrete', '3': 'grass', '4': 'earth', '5': 'gravel', '12': 'lake bed'}


@dataclass(frozen=True)
class RunwayEnd:
    name: str
    latitude: float
    longitude: float
    displaced_m: float  # Landings start this far behind the end.
    elevation_m: float


@dataclass(frozen=True)
class Strip:
    """A runway in both directions."""

    surface: str
    width_m: float
    ends: tuple[RunwayEnd, RunwayEnd]


@dataclass(frozen=True)
class Airport:
    ident: str
    name: str
    elevation_m: float
    strips: tuple[Strip, ...]


def _metres(lat: float, lon: float, to_lat: float, to_lon: float) -> float:
    north = math.radians(to_lat - lat)
    east = math.radians((to_lon - lon + 180) % 360 - 180) * math.cos(math.radians(lat))

    return EARTH_RADIUS_M * math.hypot(north, east)


def _distance(a: RunwayEnd, b: RunwayEnd) -> float:
    return _metres(a.latitude, a.longitude, b.latitude, b.longitude)


def _read_apt_dat(lines: Iterable[str]) -> Iterator[list]:
    """Gives a row for each airport: ident, name, elevation in feet, then surface, width and ends of each runway."""
    row = []

    for line in lines:
        fields = line.split()

        if not fields:
            continue

        if fields[0] in AIRPORTS:
            if len(row) > 3:
                yield row
            row = [fields[4], ' '.join(fields[5:]), fields[1]]
        elif fields[0] == RUNWAY and fields[2] in SURFACES:
            row += [SURFACES[fields[2]], f'{float(fields[1]):.0f}']
            for start in 8, 17:
                name, lat, lon, displaced = fields[start : start + 4]
                row += [name, f'{float(lat):.6f}', f'{float(lon):.6f}', f'{float(displaced):.0f}', '']

    if len(row) > 3:
        yield row


def _airport(row: list[str]) -> Airport:
    strips = []

    for i in range(3, len(row), 12):
        surface, width, *ends = row[i : i + 12]
        first, second = (
            RunwayEnd(
                name, *(float(value) for value in (lat, lon, displaced)), float(elevation or row[2]) * FEET_TO_METRES
            )
            for name, lat, lon, displaced, elevation in (ends[:5], ends[5:])
        )
        strips.append(Strip(surface, float(width), (first, second)))

    return Airport(row[0], row[1], float(row[2]) * FEET_TO_METRES, tuple(strips))


@cache
def rows() -> dict[str, list[str]]:
    with gzip.open(io.BytesIO(RESOURCE.read_bytes()), 'rt', encoding='utf-8', newline='') as f:
        return {row[0]: row for row in csv.reader(f)}


def find(text: str, limit: int = 20) -> list[tuple[str, str]]:
    """Returns the ident and name of airports. The ones with the ident that was asked for come first."""
    text = text.strip().lower()

    if len(text) < 2:
        return []

    found = [
        (ident.lower() != text, not ident.lower().startswith(text), not name.lower().startswith(text), ident, name)
        for ident, (_, name, *_) in rows().items()
        if text in ident.lower() or text in name.lower()
    ]

    return [(ident, name) for *_, ident, name in sorted(found)[:limit]]


def airport(ident: str) -> Airport:
    """Raises KeyError for an unknown airport."""
    return _airport(rows()[ident])


def directions(ident: str) -> list[dict]:
    """The runways of an airport in each direction, the longest first."""
    found = []

    for strip in airport(ident).strips:
        length = _distance(*strip.ends)
        for end, other in (strip.ends, strip.ends[::-1]):
            text = f'{end.name}, {length:.0f} m, {strip.surface}'
            found.append((-length, end.name, {'name': end.name, 'text': text, 'length_m': length, 'other': other.name}))

    return [runway for *_, runway in sorted(found, key=lambda item: item[:2])]


def runway(ident: str, name: str, *, landing: bool) -> Runway:
    """The runway for a flight plan. A landing starts behind the part that is only for take-offs.

    Raises KeyError for an unknown airport or runway.
    """
    place = airport(ident)

    for strip in place.strips:
        for end, other in (strip.ends, strip.ends[::-1]):
            if end.name == name:
                share = end.displaced_m / _distance(end, other) if landing else 0
                turn = (other.longitude - end.longitude + 180) % 360 - 180
                return Runway(
                    f'{ident} {name}',
                    round(end.latitude + share * (other.latitude - end.latitude), 6),
                    round((end.longitude + share * turn + 180) % 360 - 180, 6),
                    round(end.elevation_m + share * (other.elevation_m - end.elevation_m), 1),
                    other.latitude,
                    other.longitude,
                    round(other.elevation_m, 1),
                )

    msg = f'{ident} has no runway {name}'
    raise KeyError(msg)


def _read_elevations(lines: Iterable[str]) -> dict[str, list[tuple[float, float, str]]]:
    """Latitude, longitude and elevation in feet of the runway ends of each airport."""
    found = defaultdict(list)

    for row in csv.DictReader(lines):
        for end in 'le', 'he':
            place = [row[f'{end}_{name}'] for name in ('latitude_deg', 'longitude_deg', 'elevation_ft')]
            if all(place):
                found[row['airport_ident']].append((float(place[0]), float(place[1]), place[2]))

    return found


def _add_elevations(row: list[str], ends: list[tuple[float, float, str]]) -> None:
    """Fills in the elevation of the closest runway end, because the names change with the years."""
    for i in range(3, len(row), 12):
        for j in i + 2, i + 7:
            lat, lon = float(row[j + 1]), float(row[j + 2])
            metres, elevation = min(((_metres(lat, lon, *end[:2]), end[2]) for end in ends), default=(math.inf, ''))
            # Some elevations are plainly wrong.
            if metres < SAME_END_M and abs(float(elevation) - float(row[2])) < LARGEST_SLOPE_FT:
                row[j + 4] = elevation


def convert(apt_dat: str, runways: str) -> bytes:
    """Makes the resource file from FlightGear's apt.dat.gz and the runways.csv of OurAirports."""
    text = io.StringIO(newline='')

    with Path(runways).open(encoding='utf-8', newline='') as f:
        elevations = _read_elevations(f)

    with gzip.open(apt_dat, 'rt', encoding='latin-1') as f:
        rows = sorted(_read_apt_dat(f))

    for row in rows:
        _add_elevations(row, elevations[row[0]])

    csv.writer(text, lineterminator='\n').writerows(rows)

    return gzip.compress(text.getvalue().encode(), mtime=0)


if __name__ == '__main__':
    RESOURCE.write_bytes(convert(*sys.argv[1:]))
