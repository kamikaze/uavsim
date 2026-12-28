import re
from datetime import UTC, datetime
from functools import reduce
from operator import xor

import pytest

from uavsim.nmea import add_checksum, format_angle, gps_sentences, split_sentence

# The sentences have 5 decimals of a minute, so rounding moves a position by at most half of the last one.
TOLERANCE_DEG = 0.000005 / 60 + 1e-9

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


NOW = datetime(2026, 12, 28, 9, 5, 7, 120000, tzinfo=UTC)


def decode(sentence: str) -> list[str]:
    """Checks the checksum the way a receiver does, and returns the fields."""
    body, checksum = re.fullmatch(r'\$([^*]+)\*([0-9A-F]{2})', sentence).groups()
    assert int(checksum, 16) == reduce(xor, body.encode())

    return body.split(',')


def decode_angle(text: str, half: str, degree_digits: int) -> float:
    assert re.fullmatch(rf'\d{{{degree_digits}}}[0-5]\d\.\d{{5}}', text)
    degrees = int(text[:degree_digits]) + float(text[degree_digits:]) / 60

    return -degrees if half in 'SW' else degrees


@pytest.mark.parametrize(('lat', 'lon'), POSITIONS)
def test_sentences_decode_to_the_input_position(lat, lon):
    rmc, gga = gps_sentences(lat, lon, 30, 0, 0, NOW)

    for fields in (decode(gga)[2:6], decode(rmc)[3:7]):
        assert decode_angle(fields[0], fields[1], 2) == pytest.approx(lat, abs=TOLERANCE_DEG)
        assert decode_angle(fields[2], fields[3], 3) == pytest.approx(lon, abs=TOLERANCE_DEG)


@pytest.mark.parametrize(
    ('value', 'digits', 'halves', 'expected'),
    [
        (56.92, 2, 'NS', '5655.20000,N'),
        (-33.5, 2, 'NS', '3330.00000,S'),
        (23.9711, 3, 'EW', '02358.26600,E'),
        (-0.5, 3, 'EW', '00030.00000,W'),
        (9.99999999, 2, 'NS', '1000.00000,N'),
    ],
)
def test_format_angle(value, digits, halves, expected):
    assert format_angle(value, digits, halves) == expected


def test_checksum_of_a_published_sentence():
    body = 'GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,'

    assert add_checksum(body) == f'${body}*47'


def test_other_fields():
    rmc, gga = gps_sentences(1, 2, 30.48, -10, 0, NOW)

    assert decode(gga)[9:11] == ['30.5', 'M']
    assert decode(rmc)[1:3] == ['090507.120', 'A']
    assert decode(rmc)[7:10] == ['19.438', '180.00', '281226']


def test_receiver_that_stands_still_gives_no_course():
    rmc, _ = gps_sentences(1, 2, 0, 0.1, 0.1, NOW)

    assert decode(rmc)[8] == ''


def test_split_sentence_refuses_damaged_lines():
    line = add_checksum('EXPAR,KP,0.05')

    assert split_sentence(line) == ['EXPAR', 'KP', '0.05']

    for damaged in ('', '$', 'EXPAR,KP', line[:-1], line.replace('KP', 'KI'), line[1:], '$EXPAR,KP,\ufffd*00'):
        assert split_sentence(damaged) is None
