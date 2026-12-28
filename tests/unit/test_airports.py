import gzip

import pytest

from uavsim import airports

APT_DAT = """I
1000 Version

1     98 1 0 XTST Test Field
100 45.00 1 0 0.25 1 3 0 09 50.00000000 010.00000000 0100 0 3 0 0 1 27 50.00000000 010.02000000 0 0 3 0 0 1
100 30.00 13 0 0.25 0 0 0 18 50.01 010.0 0 0 1 0 0 0 36 50.00 010.0 0 0 1 0 0 0

17    98 1 0 XHEL A heliport without runways
99
"""
# ruff: noqa: E501
RUNWAYS = """airport_ident,le_latitude_deg,le_longitude_deg,le_elevation_ft,he_latitude_deg,he_longitude_deg,he_elevation_ft
XTST,50.0001,10.0001,90,50.0,10.02,
"""


def test_finds_airports_by_ident_and_name():
    assert airports.find('evra')[0] == ('EVRA', 'Riga Intl')
    assert 'EVLA' in [ident for ident, _ in airports.find('Liepaja')]
    assert airports.find('e') == airports.find('no such airport') == []


def test_runways_in_both_directions_with_the_longest_first():
    found = airports.directions('EVRA')

    assert [runway['name'] for runway in found] == ['18', '36']
    assert 2500 < found[0]['length_m'] < 2600
    assert '18, 25' in found[0]['text']


def test_landing_starts_behind_the_displaced_part():
    take_off = airports.runway('PHTO', '26', landing=False)
    landing = airports.runway('PHTO', '08', landing=True)

    assert take_off.name == 'PHTO 26'
    assert take_off.longitude > take_off.end_longitude  # To the west
    assert take_off.line_up()[2] == pytest.approx(270, abs=2)
    assert landing.line_up()[2] == pytest.approx(90, abs=2)


@pytest.mark.parametrize(('ident', 'name'), [('XXXXX', '18'), ('EVRA', '99')])
def test_unknown_runway(ident, name):
    with pytest.raises(KeyError):
        airports.runway(ident, name, landing=True)


def test_converts_the_source_files(tmp_path, monkeypatch):
    (tmp_path / 'apt.dat.gz').write_bytes(gzip.compress(APT_DAT.encode()))
    (tmp_path / 'runways.csv').write_text(RUNWAYS)
    resource = tmp_path / 'airports.csv.gz'
    resource.write_bytes(airports.convert(str(tmp_path / 'apt.dat.gz'), str(tmp_path / 'runways.csv')))
    monkeypatch.setattr(airports, 'RESOURCE', resource)
    airports.rows.cache_clear()

    try:
        assert airports.find('xhel') == []
        assert airports.find('xt') == [('XTST', 'Test Field')]
        runway = airports.runway('XTST', '09', landing=True)
        whole = airports.runway('XTST', '09', landing=False)
    finally:
        airports.rows.cache_clear()

    # The elevation comes from the second file for one end, and from the airport for the other one.
    assert (whole.elevation_m, whole.end_elevation_m) == (27.4, 29.9)
    assert whole.longitude == 10
    assert runway.longitude == pytest.approx(10 + 0.02 * 100 / 1430, abs=1e-5)
