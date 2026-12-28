import math
from datetime import datetime

FEET_TO_METRES = 0.3048
MS_PER_KNOT = 0.514444
SLOWEST_COURSE = 0.3  # m/s


def checksum(body: str) -> int:
    result = 0

    for byte in body.encode('ascii', errors='replace'):
        result ^= byte

    return result


def add_checksum(body: str) -> str:
    return f'${body}*{checksum(body):02X}'


def split_sentence(line: str) -> list[str] | None:
    """Returns the fields of a sentence, or None when it is damaged."""
    body, star, given = line.removeprefix('$').partition('*')

    if not line.startswith('$') or not star or given != f'{checksum(body):02X}':
        return None

    return body.split(',')


def format_angle(value: float, degree_digits: int, halves: str) -> str:
    """Converts decimal degrees to NMEA (d)ddmm.mmmmm and a hemisphere letter."""
    # Work in whole 1/100000 minutes, so that rounding can never give 60 minutes.
    units = round(abs(value) * 60 * 100000)
    degrees, units = divmod(units, 60 * 100000)
    half = halves[0] if value >= 0 else halves[1]

    return f'{degrees:0{degree_digits}d}{units / 100000:08.5f},{half}'


def gps_sentences(
    latitude: float, longitude: float, altitude_m: float, north: float, east: float, now: datetime
) -> list[str]:
    """One fix as a GPS receiver sends it. North and east are the speed over the ground in m/s."""
    # GN means that the receiver uses more than one satellite system.
    at = f'{now:%H%M%S}.{now.microsecond // 1000:03d}'
    place = f'{format_angle(latitude, 2, "NS")},{format_angle(longitude, 3, "EW")}'
    speed = math.hypot(north, east)
    # Receivers leave the course out when it is only noise.
    course = f'{math.degrees(math.atan2(east, north)) % 360:.2f}' if speed > SLOWEST_COURSE else ''

    return [
        add_checksum(f'GNRMC,{at},A,{place},{speed / MS_PER_KNOT:.3f},{course},{now:%d%m%y},,,A'),
        add_checksum(f'GNGGA,{at},{place},1,12,0.80,{altitude_m:.1f},M,23.7,M,,'),
    ]
