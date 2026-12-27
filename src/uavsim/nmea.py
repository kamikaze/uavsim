from time import gmtime, strftime

FEET_TO_METRES = 0.3048


def add_checksum(body: str) -> str:
    checksum = 0

    for byte in body.encode('ascii'):
        checksum ^= byte

    return f'${body}*{checksum:02X}'


def format_angle(value: float, degree_digits: int, halves: str) -> str:
    """Converts decimal degrees to NMEA (d)ddmm.mmmm and a hemisphere letter."""
    # Work in whole 1/10000 minutes, so that rounding can never give 60 minutes.
    units = round(abs(value) * 60 * 10000)
    degrees, units = divmod(units, 60 * 10000)
    half = halves[0] if value >= 0 else halves[1]

    return f'{degrees:0{degree_digits}d}{units / 10000:07.4f},{half}'


def generate_nmea_sentences(telemetry: dict) -> list[str]:
    dt = gmtime()
    t = strftime('%H%M%S', dt)
    d = strftime('%d%m%y', dt)
    alt = telemetry['altitude-ft'] * FEET_TO_METRES
    lat = format_angle(telemetry['latitude-deg'], 2, 'NS')
    lon = format_angle(telemetry['longitude-deg'], 3, 'EW')

    heading = telemetry['heading-deg']
    roll_x = telemetry['roll-deg']
    pitch_y = telemetry['pitch-deg']
    yaw_z = heading
    speed_over_ground = telemetry['groundspeed-kt']

    gpgga = add_checksum(f'GPGGA,{t}.000,{lat},{lon},1,7,1.15,{alt:.2f},M,23.7,M,,')
    gprmc = add_checksum(f'GPRMC,{t}.000,A,{lat},{lon},{speed_over_ground:.2f},267.70,{d},,,A')
    exinj = f'$EXINJ,{heading},{roll_x},{pitch_y},{yaw_z},NA'

    return [gpgga, gprmc, exinj]
