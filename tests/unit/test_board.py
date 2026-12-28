import pytest

from uavsim.board import (
    BoardState,
    Message,
    Parameter,
    PlannedRunway,
    RoutePoint,
    Runway,
    Waypoint,
    parameter_request,
    parse_report,
    plan_requests,
)
from uavsim.nmea import add_checksum, split_sentence

EVRA = Runway('EVRA 18', 56.935069, 23.973075, 10, 56.912256, 23.969311, 9.5)


def test_state_while_the_holds_are_off():
    state = parse_report(add_checksum('EXSTA,0,0,,,,2,3,0.600,-0.012,OFF'))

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
        phase='OFF',
    )


def test_parameter_and_waypoint():
    assert parse_report(add_checksum('EXPAR,TARGET_ALTITUDE_M,,0,20000,1,')) == Parameter(
        'TARGET_ALTITUDE_M', None, 0, 20000, optional=True, default=None
    )
    assert parse_report(add_checksum('EXWPT,1,3,56.51750,-21.09694,')) == RoutePoint(1, 3, Waypoint(56.5175, -21.09694))
    assert parse_report(add_checksum('EXWPT,0,0,,,')) == RoutePoint(0, 0, None)


def test_runway_and_message():
    line = add_checksum('EXRWY,A,EVRA 18,56.935069,23.973075,10,56.912256,23.969311,9.5')

    assert parse_report(line) == PlannedRunway('A', EVRA)
    assert parse_report(add_checksum('EXRWY,D,,,,,,,')) == PlannedRunway('D', None)
    assert parse_report(add_checksum('EXMSG,No thrust')) == Message('No thrust')


@pytest.mark.parametrize(
    'body',
    ['EXSTA,1', 'EXPAR,KP,x,0,1,0,0', 'EXWPT,1,3,a,b,', 'EXRWY,X,,,,,,,', 'EXRWY,A,B,x,1,1,1,1,1', 'GPGGA,1', ''],
)
def test_unknown_reports(body):
    assert parse_report(add_checksum(body)) is None


def test_requests():
    assert split_sentence(parameter_request('KP', 0.002)) == ['EXSET', 'KP', '0.002']
    assert split_sentence(parameter_request('TARGET_SPEED_KT', None)) == ['EXSET', 'TARGET_SPEED_KT', '']
    assert [
        split_sentence(line) for line in plan_requests([Waypoint(56.5, 21, 900), Waypoint(57, 22)], None, EVRA)
    ] == [
        ['EXRWY', 'D', '', '', '', '', '', '', ''],
        ['EXRWY', 'A', 'EVRA 18', '56.935069', '23.973075', '10', '56.912256', '23.969311', '9.5'],
        ['EXWPT', '1', '2', '56.50000', '21.00000', '900'],
        ['EXWPT', '2', '2', '57.00000', '22.00000', ''],
    ]


def test_plan_without_waypoints():
    assert split_sentence(plan_requests([], None, EVRA)[-1]) == ['EXWPT', '0', '0', '', '', '']

    with pytest.raises(ValueError, match='needs a waypoint'):
        plan_requests([], EVRA, None)


def test_aircraft_lines_up_past_the_start_of_the_runway():
    latitude, longitude, heading = EVRA.line_up(100)

    assert latitude == pytest.approx(EVRA.latitude - 100 / 111195, abs=2e-5)
    assert longitude == pytest.approx(EVRA.longitude, abs=2e-4)
    assert heading == pytest.approx(185.1, abs=0.2)
