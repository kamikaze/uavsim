import re
from functools import reduce
from operator import xor

import pytest

from uavsim.nmea import add_checksum, attitude_sentences, format_angle, gps_sentences, split_sentence

# NMEA keeps 4 decimals of a minute, so rounding moves a position by at most half of the last one.
TOLERANCE_DEG = 0.00005 / 60 + 1e-9

POSITIONS = [
    pytest.param(56.92, 23.9711, id='north-east'),
    pytest.param(40.6413, -73.7781, id='north-west'),
    pytest.param(-33.9461, 151.1772, id='south-east'),
    pytest.param(-34.8222, -58.5358, id='south-west'),
    pytest.param(-0.25, -0.5, id='less-than-one-degree'),
    pytest.param(0.0, 0.0, id='zero'),
    pytest.param(90.0, 180.0, id='upper-limits'),
    pytest.param(-90.0, -180.0, id='lower-limits'),
    pytest.param(9.99999999, -99.99999999, id='rounds-up-to-a-whole-degree'),
]


def telemetry(lat: float = 56.92, lon: float = 23.9711) -> dict:
    return {
        'altitude-ft': 100.0,
        'latitude-deg': lat,
        'longitude-deg': lon,
        'heading-deg': 271.5,
        'roll-deg': -3.25,
        'pitch-deg': 4.5,
        'groundspeed-kt': 251.7,
        'airspeed-kt': 230.25,
        'track-deg': 275.125,
        'altitude-agl-ft': 50.0,
    }


def decode(sentence: str) -> list[str]:
    """Checks the checksum the way a receiver does, and returns the fields."""
    body, checksum = re.fullmatch(r'\$([^*]+)\*([0-9A-F]{2})', sentence).groups()
    assert int(checksum, 16) == reduce(xor, body.encode())

    return body.split(',')


def decode_angle(text: str, half: str, degree_digits: int) -> float:
    assert re.fullmatch(rf'\d{{{degree_digits}}}[0-5]\d\.\d{{4}}', text)
    degrees = int(text[:degree_digits]) + float(text[degree_digits:]) / 60

    return -degrees if half in 'SW' else degrees


@pytest.mark.parametrize(('lat', 'lon'), POSITIONS)
def test_sentences_decode_to_the_input_position(lat, lon):
    gpgga, gprmc = gps_sentences(telemetry(lat, lon))

    for fields in (decode(gpgga)[2:6], decode(gprmc)[3:7]):
        assert decode_angle(fields[0], fields[1], 2) == pytest.approx(lat, abs=TOLERANCE_DEG)
        assert decode_angle(fields[2], fields[3], 3) == pytest.approx(lon, abs=TOLERANCE_DEG)


@pytest.mark.parametrize(
    ('value', 'digits', 'halves', 'expected'),
    [
        (56.92, 2, 'NS', '5655.2000,N'),
        (-33.5, 2, 'NS', '3330.0000,S'),
        (23.9711, 3, 'EW', '02358.2660,E'),
        (-0.5, 3, 'EW', '00030.0000,W'),
        (9.99999999, 2, 'NS', '1000.0000,N'),
    ],
)
def test_format_angle(value, digits, halves, expected):
    assert format_angle(value, digits, halves) == expected


def test_checksum_of_a_published_sentence():
    body = 'GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,'

    assert add_checksum(body) == f'${body}*47'


def test_other_fields():
    gpgga, gprmc = gps_sentences(telemetry())
    exair, exinj = attitude_sentences(telemetry())

    assert decode(gpgga)[9:11] == ['30.48', 'M']
    assert decode(gprmc)[2] == 'A'
    assert decode(gprmc)[7:9] == ['251.70', '275.12']
    assert decode(exair) == ['EXAIR', '230.25', '15.24']
    assert decode(exinj) == ['EXINJ', '271.500', '-3.250', '4.500', '271.500', 'NA']


def test_split_sentence_refuses_damaged_lines():
    line = add_checksum('EXPAR,KP,0.05')

    assert split_sentence(line) == ['EXPAR', 'KP', '0.05']

    for damaged in ('', '$', 'EXPAR,KP', line[:-1], line.replace('KP', 'KI'), line[1:], '$EXPAR,KP,\ufffd*00'):
        assert split_sentence(damaged) is None
