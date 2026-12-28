from time import gmtime, strftime

FEET_TO_METRES = 0.3048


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
    """Converts decimal degrees to NMEA (d)ddmm.mmmm and a hemisphere letter."""
    # Work in whole 1/10000 minutes, so that rounding can never give 60 minutes.
    units = round(abs(value) * 60 * 10000)
    degrees, units = divmod(units, 60 * 10000)
    half = halves[0] if value >= 0 else halves[1]

    return f'{degrees:0{degree_digits}d}{units / 10000:07.4f},{half}'


def gps_sentences(telemetry: dict) -> list[str]:
    dt = gmtime()
    t = strftime('%H%M%S', dt)
    d = strftime('%d%m%y', dt)
    alt = telemetry['altitude-ft'] * FEET_TO_METRES
    lat = format_angle(telemetry['latitude-deg'], 2, 'NS')
    lon = format_angle(telemetry['longitude-deg'], 3, 'EW')
    speed = telemetry['groundspeed-kt']
    course = telemetry['track-deg'] % 360

    return [
        add_checksum(f'GPGGA,{t}.000,{lat},{lon},1,7,1.15,{alt:.2f},M,23.7,M,,'),
        add_checksum(f'GPRMC,{t}.000,A,{lat},{lon},{speed:.2f},{course:.2f},{d},,,A'),
    ]


def attitude_sentences(telemetry: dict) -> list[str]:
    """Airspeed and height above the ground, then attitude.

    The board acts on a set when the attitude arrives, so that comes last.
    """
    heading = telemetry['heading-deg']
    above_ground = telemetry.get('altitude-agl-ft')
    height = '' if above_ground is None else f'{above_ground * FEET_TO_METRES:.2f}'

    return [
        add_checksum(f'EXAIR,{telemetry["airspeed-kt"]:.2f},{height}'),
        add_checksum(f'EXINJ,{heading:.3f},{telemetry["roll-deg"]:.3f},{telemetry["pitch-deg"]:.3f},{heading:.3f},NA'),
    ]
