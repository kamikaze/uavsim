import pytest

from uavsim.board import BoardState, Parameter, RoutePoint, Waypoint, parameter_request, parse_report, route_requests
from uavsim.nmea import add_checksum, split_sentence


def test_state_while_the_holds_are_off():
    state = parse_report(add_checksum('EXSTA,0,0,,,,2,3,0.600,-0.012'))

    assert state == BoardState(
        hold=False,
        low_speed=False,
        target_speed_kt=None,
        target_altitude_m=None,
        target_bank_deg=None,
        waypoint=2,
        waypoint_count=3,
        throttle=0.6,
        elevator=-0.012,
    )


def test_parameter_and_waypoint():
    assert parse_report(add_checksum('EXPAR,TARGET_ALTITUDE_M,,0,20000,1,')) == Parameter(
        'TARGET_ALTITUDE_M', None, 0, 20000, optional=True, default=None
    )
    assert parse_report(add_checksum('EXWPT,1,3,56.51750,-21.09694,')) == RoutePoint(1, 3, Waypoint(56.5175, -21.09694))


@pytest.mark.parametrize('body', ['EXSTA,1', 'EXPAR,KP,x,0,1,0,0', 'EXWPT,1,3,a,b,', 'GPGGA,1', ''])
def test_unknown_reports(body):
    assert parse_report(add_checksum(body)) is None


def test_requests():
    assert split_sentence(parameter_request('KP', 0.002)) == ['EXSET', 'KP', '0.002']
    assert split_sentence(parameter_request('TARGET_SPEED_KT', None)) == ['EXSET', 'TARGET_SPEED_KT', '']
    assert [split_sentence(line) for line in route_requests([Waypoint(56.5, 21, 900), Waypoint(57, 22)])] == [
        ['EXWPT', '1', '2', '56.50000', '21.00000', '900'],
        ['EXWPT', '2', '2', '57.00000', '22.00000', ''],
    ]


def test_an_empty_route_is_refused():
    with pytest.raises(ValueError, match='waypoints'):
        route_requests([])
